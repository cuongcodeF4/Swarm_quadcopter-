"""Talk to one flight controller over MAVLink.

Nothing here assumes that a command worked because it was sent: every step
waits for the acknowledgement and then for the telemetry that proves it.

All traffic, including our heartbeat, goes through _receive(), so the drone's
ground station failsafe triggers whenever this program stops running.
"""

import math
import time
from dataclasses import dataclass, replace

from pymavlink import mavutil
from pymavlink.dialects.v20 import ardupilotmega as mav

from .geometry import distance_m
from .mission import GROUND_STATION_ID, Item, fence_items, landing_items, mission_items, safety_params
from .planner import allowed_areas

HEARTBEAT_S = 1.0
MAX_LAUNCH_ERROR_M = 30.0
MAX_BATTERY_RATIO = 1.5  # measured voltage / battery_low_volt; a full LiPo has about 1.2
# Both mean "metres above home"; ArduPilot takes the second and reports the first.
ALLOWED_AREA = (mav.MAV_CMD_NAV_FENCE_POLYGON_VERTEX_INCLUSION, mav.MAV_CMD_NAV_FENCE_CIRCLE_INCLUSION)
ABOVE_HOME = (mav.MAV_FRAME_GLOBAL_RELATIVE_ALT, mav.MAV_FRAME_GLOBAL_RELATIVE_ALT_INT)


class VehicleError(RuntimeError):
    pass


def _closed():
    raise ConnectionError("closed by the other side")


@dataclass(frozen=True)
class Status:
    time_s: float  # since the flight controller started
    lat: float
    lon: float
    height_m: float  # above home
    mode: str
    mission_item: int
    link_ok: bool = True


@dataclass(frozen=True)
class Result:
    completed: bool  # every survey line was flown
    lat: float  # where the drone landed
    lon: float
    mode: str


class Vehicle:
    def __init__(self, drone, timeout_s=10.0):
        self.drone = drone
        self.heartbeat_s = HEARTBEAT_S
        self._next_heartbeat = 0.0
        self._mode = ""
        self.armed = False
        self.home = None  # (lat, lon) where it was armed
        self.landing = None  # (lat, lon) where it lands, if not at home
        self.no_fly_zones = 0  # drawn on the drone by the operator
        self.replaced_area = False  # there was an allowed area on board, from the operator or an earlier flight
        self._mission_item = 0
        self._last_survey_item = math.inf  # known once a mission is prepared
        self._texts = []
        try:
            self._link = mavutil.mavlink_connection(
                drone.connection, baud=drone.baud,
                source_system=GROUND_STATION_ID, source_component=mav.MAV_COMP_ID_MISSIONPLANNER,
            )
        except (OSError, ValueError) as error:  # ValueError: malformed address
            raise VehicleError(f"drone {drone.id}: cannot open {drone.connection}: {error}") from error
        self._link.handle_eof = _closed  # pymavlink would print a line and try again, forever
        try:
            self._wait("HEARTBEAT", timeout_s, f"no heartbeat on {drone.connection}")
            for message, hertz in [
                (mav.MAVLINK_MSG_ID_GLOBAL_POSITION_INT, 4),
                (mav.MAVLINK_MSG_ID_MISSION_CURRENT, 2),
                (mav.MAVLINK_MSG_ID_SYS_STATUS, 1),
            ]:
                self._command(mav.MAV_CMD_SET_MESSAGE_INTERVAL, message, 1e6 / hertz)
        except BaseException:
            self.close()
            raise

    def __enter__(self):
        return self

    def __exit__(self, *_):
        self.close()

    def close(self):
        self._link.close()

    # --- before the flight -------------------------------------------------

    def prepare(self, route, survey):
        """Check the drone, then write and read back its safety settings and mission."""
        if self.armed:
            raise self._error("already armed")
        if self.get_param("BATT_MONITOR") == 0:
            raise self._error("BATT_MONITOR is 0, so the battery failsafe cannot work")
        start = self.position()
        away = distance_m(survey.launch, start)
        if away > MAX_LAUNCH_ERROR_M:
            raise self._error(f"is {away:.0f} m from the planned launch point")
        volt = self._wait("SYS_STATUS", 5, "no battery voltage").voltage_battery / 1000
        if volt > MAX_BATTERY_RATIO * self.drone.battery_low_volt:
            raise self._error(
                f"battery has {volt:.1f} V, but battery_low_volt is {self.drone.battery_low_volt:g}; "
                "give the voltage of the whole battery, not of one cell"
            )
        self.set_params(safety_params(route, survey.launch, self.drone, survey.max_altitude_m))
        # If the fence was already on, the drone ignores a new FENCE_TYPE until this command.
        self._command(mav.MAV_CMD_DO_FENCE_ENABLE, 1)
        self._write_fence(allowed_areas(route, start))
        items = mission_items(route, survey.launch)
        self.upload(items)
        self.verify(items)
        if landing := landing_items(route):
            self.upload(landing, mav.MAV_MISSION_TYPE_RALLY)
            self.verify(landing, mav.MAV_MISSION_TYPE_RALLY)
        self.landing = route.landing
        self._last_survey_item = len(items) - 2  # the last item is the return

    def _write_fence(self, areas):
        """Replace the allowed areas on the drone, which are from an earlier flight. Keep its no-fly zones."""
        kind = mav.MAV_MISSION_TYPE_FENCE
        on_board = self.read(kind)
        self.replaced_area = any(got.command in ALLOWED_AREA for got in on_board)
        kept = [
            Item(got.command, got.x / 1e7, got.y / 1e7, 0.0, (got.param1, got.param2, got.param3, got.param4))
            for got in on_board
            if got.command not in ALLOWED_AREA
        ]
        # A polygon has one item per corner, with the number of corners in the first parameter.
        polygon = mav.MAV_CMD_NAV_FENCE_POLYGON_VERTEX_EXCLUSION
        circle = mav.MAV_CMD_NAV_FENCE_CIRCLE_EXCLUSION
        self.no_fly_zones = round(
            sum(1 / item.params[0] for item in kept if item.command == polygon)
            + sum(1 for item in kept if item.command == circle)
        )
        items = [*kept, *fence_items(areas)]
        self.upload(items, kind)
        self.verify(items, kind)

    def position(self):
        """Wait for GPS and return (lat, lon). The flight controller has finished booting by then."""
        fix = self._wait("GLOBAL_POSITION_INT", 60, "no GPS position", lambda m: m.lat != 0)
        return fix.lat / 1e7, fix.lon / 1e7

    def get_param(self, name):
        for _ in range(3):
            self._send.param_request_read_send(*self._target, name.encode(), -1)
            reply = self._receive("PARAM_VALUE", 2, lambda m: m.param_id == name)
            if reply:
                return reply.param_value
        raise self._error(f"parameter {name} not found; ArduPilot Copter 4.7 or newer is required")

    def set_params(self, params):
        for name, value in params.items():
            self.get_param(name)
            for _ in range(3):
                self._send.param_set_send(*self._target, name.encode(), value, mav.MAV_PARAM_TYPE_REAL32)
                reply = self._receive("PARAM_VALUE", 2, lambda m: m.param_id == name)
                if reply and math.isclose(reply.param_value, value, rel_tol=1e-5, abs_tol=1e-5):
                    break
            else:
                raise self._error(f"parameter {name} did not take the value {value}")

    def upload(self, items, kind=mav.MAV_MISSION_TYPE_MISSION):
        """Write the mission, or with another kind the rally points or the fence."""
        replies = ("MISSION_REQUEST", "MISSION_REQUEST_INT", "MISSION_ACK")
        problem = "mission upload stopped"

        def same_kind(message):
            return message.mission_type == kind

        request = self._ask(
            lambda: self._send.mission_count_send(*self._target, len(items), kind), replies, problem, same_kind
        )
        while True:
            if request.get_type() == "MISSION_ACK":
                if request.type != mav.MAV_MISSION_ACCEPTED:
                    raise self._error(f"mission refused (MAV_MISSION_RESULT {request.type})")
                return
            item = items[request.seq]
            self._send.mission_item_int_send(
                *self._target, request.seq, mav.MAV_FRAME_GLOBAL_RELATIVE_ALT_INT, item.command, 0, 1,
                *item.params, round(item.lat * 1e7), round(item.lon * 1e7), item.alt, kind,
            )
            request = self._wait(replies, 10, problem, same_kind)

    def read(self, kind=mav.MAV_MISSION_TYPE_MISSION):
        """Return the items on board as MAVLink messages."""
        count = self._ask(
            lambda: self._send.mission_request_list_send(*self._target, kind),
            "MISSION_COUNT", "cannot read the mission back", lambda m: m.mission_type == kind,
        ).count
        items = []
        for seq in range(count):
            for _ in range(3):
                self._send.mission_request_int_send(*self._target, seq, kind)
                got = self._receive(
                    "MISSION_ITEM_INT", 2, lambda m: m.seq == seq and m.mission_type == kind
                )
                if got:
                    break
            else:
                raise self._error(f"cannot read mission item {seq} back")
            items.append(got)
        self._send.mission_ack_send(*self._target, mav.MAV_MISSION_ACCEPTED, kind)
        return items

    def verify(self, items, kind=mav.MAV_MISSION_TYPE_MISSION):
        """Read the mission back and compare it with what should be on board."""
        on_board = self.read(kind)
        if len(on_board) != len(items):
            raise self._error(f"holds {len(on_board)} mission items instead of {len(items)}")
        for seq, (item, got) in enumerate(zip(items, on_board)):
            same = (
                got.command == item.command
                and (item.alt == 0 or got.frame in ABOVE_HOME)
                and abs(got.x - item.lat * 1e7) <= 1
                and abs(got.y - item.lon * 1e7) <= 1
                and abs(got.z - item.alt) < 0.02
                and all(
                    abs(a - b) < 0.02
                    for a, b in zip((got.param1, got.param2, got.param3, got.param4), item.params)
                )
            )
            home = seq == 0 and kind == mav.MAV_MISSION_TYPE_MISSION  # set by the autopilot
            if not home and not same:
                raise self._error(f"mission item {seq} on board differs from the plan: {got}")

    # --- flight ------------------------------------------------------------

    def get_ready(self, timeout_s):
        """Wait until the drone would accept arming. Does not arm it."""
        # First GUIDED: the checks only ask for a position estimate in a mode that needs one.
        self._command(
            mav.MAV_CMD_DO_SET_MODE, mav.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED, mav.COPTER_MODE_GUIDED
        )
        self._wait("HEARTBEAT", 5, "did not enter GUIDED", lambda m: self._mode == "GUIDED")
        self._command(mav.MAV_CMD_RUN_PREARM_CHECKS)  # replaces the result from the previous mode
        ready = mav.MAV_SYS_STATUS_PREARM_CHECK
        if not self._receive("SYS_STATUS", timeout_s, lambda m: m.onboard_control_sensors_health & ready):
            self._texts.clear()
            self._command(mav.MAV_CMD_RUN_PREARM_CHECKS)
            self._receive("SYS_STATUS", 3, lambda m: False)  # collect the reasons
            raise self._error("not ready to arm")

    def arm(self):
        self.home = self.position()
        self._command(mav.MAV_CMD_COMPONENT_ARM_DISARM, 1)
        self._wait("HEARTBEAT", 5, "did not arm", lambda m: self.armed)

    def disarm(self):
        """Stop the motors. The flight controller refuses this in the air."""
        self._command(mav.MAV_CMD_COMPONENT_ARM_DISARM, 0)
        self._wait("HEARTBEAT", 5, "did not disarm", lambda m: not self.armed)

    def keep_alive(self):
        """Send the heartbeat and read messages while waiting for other drones."""
        self._receive((), 0.02)

    def begin(self, should_stop=lambda: False):
        """Take off and fly the uploaded mission."""
        self._command(mav.MAV_CMD_MISSION_START, should_stop=should_stop)
        self._wait("HEARTBEAT", 5, "did not enter AUTO", lambda m: self._mode == "AUTO")
        self._mission_item = 0  # forget what was reported before the start

    def supervise(self, on_status=lambda status: None, should_stop=lambda: False):
        """Watch the flight until the drone has landed. Never sends a flight command."""
        completed = False
        status = None
        while self.armed:
            if should_stop():
                raise self._error("no longer supervised; it returns by its own failsafe")
            message = self._receive("GLOBAL_POSITION_INT", 5)
            if message:
                status = Status(
                    message.time_boot_ms / 1000, message.lat / 1e7, message.lon / 1e7,
                    message.relative_alt / 1000, self._mode, self._mission_item,
                )
            elif status:
                status = replace(status, link_ok=False)
            completed = completed or self._mission_item > self._last_survey_item
            if status:
                on_status(status)
        if status is None:
            raise self._error("disarmed before any position was received")
        return Result(completed, status.lat, status.lon, self._mode)

    # --- messages ----------------------------------------------------------

    @property
    def _send(self):
        return self._link.mav

    @property
    def _target(self):
        return self.drone.id, mav.MAV_COMP_ID_AUTOPILOT1

    def _error(self, text):
        reasons = "".join(f"\n  {t}" for t in self._texts)
        return VehicleError(f"drone {self.drone.id}: {text}{reasons}")

    def _command(self, command, *params, should_stop=lambda: False):
        self._texts.clear()
        params = [*params, *[0] * (7 - len(params))]
        for attempt in range(3):
            if should_stop():
                raise self._error(f"stopped before command {command} was confirmed")
            self._send.command_long_send(*self._target, command, attempt, *params)
            ack = self._receive(
                "COMMAND_ACK", 3,
                lambda m: m.command == command and m.result != mav.MAV_RESULT_IN_PROGRESS,
            )
            if ack and ack.result == mav.MAV_RESULT_ACCEPTED:
                return
            if ack:
                self._receive("COMMAND_ACK", 0.5, lambda m: False)  # collect the reasons
                raise self._error(f"refused command {command} (MAV_RESULT {ack.result})")
        raise self._error(f"did not answer command {command}")

    def _ask(self, send, types, problem, accept):
        """Send a request and return the answer. Sends it again, because a radio can lose messages."""
        for _ in range(3):
            send()
            if answer := self._receive(types, 3, accept):
                return answer
        raise self._error(problem)

    def _wait(self, types, timeout_s, problem, accept=lambda message: True):
        message = self._receive(types, timeout_s, accept)
        if message is None:
            raise self._error(problem)
        return message

    def _receive(self, types, timeout_s, accept=lambda message: True):
        """Next message of the given type from this drone that accept() likes, or None."""
        types = (types,) if isinstance(types, str) else types
        deadline = time.monotonic() + timeout_s
        while (now := time.monotonic()) < deadline:
            if now >= self._next_heartbeat:
                self._send.heartbeat_send(mav.MAV_TYPE_GCS, mav.MAV_AUTOPILOT_INVALID, 0, 0, 0)
                self._next_heartbeat = now + self.heartbeat_s
            wait = min(deadline, self._next_heartbeat) - now
            try:
                message = self._link.recv_match(blocking=True, timeout=max(0.001, min(wait, 0.5)))
            except OSError as error:  # radio unplugged or connection closed
                raise self._error(f"connection lost: {error}") from error
            if message is None:
                continue
            if (message.get_srcSystem(), message.get_srcComponent()) != self._target:
                continue
            self._remember(message)
            if message.get_type() in types and accept(message):
                return message
        return None

    def _remember(self, message):
        kind = message.get_type()
        if kind == "HEARTBEAT":
            self._mode = mavutil.mode_string_v10(message)
            self.armed = bool(message.base_mode & mav.MAV_MODE_FLAG_SAFETY_ARMED)
        elif kind == "MISSION_CURRENT":
            self._mission_item = message.seq
        elif kind == "STATUSTEXT" and message.severity <= mav.MAV_SEVERITY_WARNING:
            self._texts = [*self._texts, message.text][-5:]

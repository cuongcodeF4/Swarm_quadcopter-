"""Command line: plan, upload or fly a survey."""

import argparse
import sys
import threading
import time
from concurrent.futures import ThreadPoolExecutor, wait

from .config import ConfigError, load_fleet, load_survey
from .geometry import distance_m
from .mission import FIRST_SURVEY_ITEM
from .planner import PlanError, check_starts, plan
from .vehicle import Vehicle, VehicleError

REPORT_EVERY_S = 10.0
LANDING_ERROR_M = 5.0
READY_TIMEOUT_S = 60.0
RECHECK_TIMEOUT_S = 5.0
WARNING_DISTANCE_M = 8.0  # plans keep 10 m
WARN_EVERY_S = 2.0
OLD_POSITION_S = 3.0
MOVED_M = 5.0  # more than GPS alone
OWN_MODES = ("AUTO", "RTL", "LAND")  # of the mission and its failsafes; any other is a pilot's


def main(argv=None):
    parser = argparse.ArgumentParser(prog="swarm-survey")
    parser.add_argument(
        "command", choices=["plan", "upload", "fly"],
        help="plan: show the routes; upload: also write and check them on the drones; fly: also start them",
    )
    parser.add_argument("survey", help="survey file, e.g. config/survey.example.toml")
    parser.add_argument("fleet", help="fleet file, e.g. config/fleet.toml")
    args = parser.parse_args(argv)
    try:
        return _run(args.command, load_survey(args.survey), load_fleet(args.fleet))
    except (ConfigError, PlanError, VehicleError, OSError) as error:
        print(f"error: {error}", file=sys.stderr)
        return 1


def _run(command, survey, drones):
    routes = plan(survey, len(drones))
    for drone, route in zip(drones, routes):
        print(
            f"drone {drone.id}: {len(route.waypoints) // 2} lines, {route.length_m:.0f} m, "
            f"about {route.duration_s / 60:.1f} min, transit at {route.transit_altitude_m:g} m"
        )
    if len(drones) > 1:
        print("put the drones in a row at the launch point, 3 m or more apart, and keep these places clear:")
        for drone, route in _in_order(drones, routes):
            away = distance_m(survey.launch, route.landing)
            print(
                f"drone {drone.id}: takes off after about {route.start_s / 60:.1f} min, lands at "
                f"{route.landing[0]:.7f}, {route.landing[1]:.7f}, {away:.0f} m from the launch point"
            )
    if command == "plan":
        return 0

    vehicles = []
    try:
        for drone, route in zip(drones, routes):
            vehicle = Vehicle(drone)
            vehicles.append(vehicle)
            vehicle.prepare(route, survey)
            print(
                f"drone {drone.id}: safety settings, allowed area and mission written and checked, "
                f"{vehicle.no_fly_zones} no-fly zones on board"
            )
            if vehicle.no_fly_zones:
                print(f"drone {drone.id}: no-fly zones do not stop a pilot who has taken over; keep out of them yourself")
            if vehicle.replaced_area:
                print(
                    f"drone {drone.id}: the allowed area that was on board has been replaced; "
                    "if you drew it yourself, draw the limit as a no-fly zone instead"
                )
        starts = [vehicle.position() for vehicle in vehicles]
        if len(vehicles) > 1:
            check_starts(routes, starts)
        if command == "upload":
            return 0
        print("waiting until every drone is ready")
        if not _on_all(vehicles, lambda vehicle: vehicle.get_ready(READY_TIMEOUT_S)):
            print("no drone was started")
            return 1
        if input("Propellers and landing places clear? Type FLY to arm and take off: ").strip() != "FLY":
            print("not started")
            return 1
        # Check again: something may have changed while the operator was deciding.
        if not _on_all(vehicles, lambda vehicle: vehicle.get_ready(RECHECK_TIMEOUT_S)):
            print("no drone was started")
            return 1
        for vehicle, start in zip(vehicles, starts):
            if distance_m(vehicle.position(), start) > MOVED_M:
                print(f"drone {vehicle.drone.id} was moved after the upload; no drone was started, run fly again")
                return 1
        return _fly([vehicle for vehicle, _ in _in_order(vehicles, routes)])
    except KeyboardInterrupt:  # in flight, _fly() handles it
        print("stopped: no drone was started")
        return 1
    finally:
        for vehicle in vehicles:
            vehicle.close()


def _in_order(items, routes):
    """Pairs of item and route in the order of take-off."""
    return sorted(zip(items, routes), key=lambda pair: pair[1].start_s)


def _on_all(vehicles, step):
    """Do one step on every drone at the same time. True if it worked on all of them."""

    def attempt(vehicle, step):
        try:
            step(vehicle)
            return True
        except VehicleError as error:
            print(f"error: {error}", file=sys.stderr)
            return False

    with ThreadPoolExecutor(len(vehicles)) as pool:
        attempts = [pool.submit(attempt, vehicle, step) for vehicle in vehicles]
        working = dict.fromkeys(vehicles, True)
        while wait(attempts, timeout=0.02).not_done:
            for vehicle, done in zip(vehicles, attempts):
                if working[vehicle] and done.done():
                    working[vehicle] = done.result() and attempt(vehicle, Vehicle.keep_alive)
    return all(working.values()) and all(done.result() for done in attempts)


class _Turn:
    """Tells the next drone when the way out is free."""

    def __init__(self, drone=None):
        self.drone = drone
        self.in_lane = threading.Event()
        self.over = threading.Event()


class _Airspace:
    """Knows where every drone in the air is, and warns when two of them come close."""

    def __init__(self):
        self._lock = threading.Lock()
        self._seen = {}  # drone id: (time, position)
        self._warned = {}  # pair of drone ids: time
        self.hold = threading.Event()  # after a warning or a take-over: no further drone may take off

    def update(self, drone, status, now=None):
        """Take over a position and return the warnings to show."""
        now = time.monotonic() if now is None else now
        messages = []
        with self._lock:
            self._seen.pop(drone, None)
            if status.height_m < 1:
                return messages
            here = status.lat, status.lon
            for other, (seen, there) in self._seen.items():
                pair = min(drone, other), max(drone, other)
                apart = distance_m(here, there)
                if (
                    apart < WARNING_DISTANCE_M
                    and now - seen < OLD_POSITION_S
                    and now - self._warned.get(pair, -WARN_EVERY_S) >= WARN_EVERY_S
                ):
                    self._warned[pair] = now
                    self.hold.set()
                    messages.append(f"WARNING: drone {pair[0]} and drone {pair[1]} are {apart:.0f} m apart")
            self._seen[drone] = now, here
        return messages

    def remove(self, drone):
        with self._lock:
            self._seen.pop(drone, None)


def _fly(vehicles):
    """Fly all drones. Each one takes off when the one before it has reached its lane."""
    stop = threading.Event()
    turns = [_Turn(vehicle.drone.id) for vehicle in vehicles]
    airspace = _Airspace()
    try:
        with ThreadPoolExecutor(len(vehicles)) as pool:
            try:
                flights = [
                    pool.submit(_fly_one, vehicle, stop, before, turn, airspace)
                    for vehicle, before, turn in zip(vehicles, [None, *turns], turns)
                ]
                return 0 if all([flight.result() for flight in flights]) else 1
            except KeyboardInterrupt:
                # Without our heartbeat every drone returns after FS_GCS_TIMEOUT,
                # unless another ground station with the same id is connected.
                print("stopped: drones return by their ground station failsafe", file=sys.stderr)
                stop.set()
                return 1
    except KeyboardInterrupt:  # pressed again while the threads end
        return 1


def _fly_one(vehicle, stop, before, turn, airspace):
    try:
        if before and not _wait_for_turn(vehicle, stop, before) or not _take_off(vehicle, stop, airspace.hold):
            print(f"drone {vehicle.drone.id}: not started")
            return False
        return _supervise(vehicle, stop, turn, airspace)
    except VehicleError as error:
        print(f"error: {error}", file=sys.stderr)
        return False
    finally:
        turn.over.set()
        airspace.remove(vehicle.drone.id)


def _wait_for_turn(vehicle, stop, before):
    """True once the drone before is in its lane, False if it will not get there."""
    said = -REPORT_EVERY_S
    while not before.in_lane.is_set():
        if before.over.is_set() or stop.is_set():
            return False
        if time.monotonic() - said >= REPORT_EVERY_S:
            said = time.monotonic()
            print(f"drone {vehicle.drone.id}: waits until drone {before.drone} has reached its lane")
        vehicle.keep_alive()
    return True


def _take_off(vehicle, stop, hold):
    """True if it flies, False if it stayed on the ground because of stop or hold."""

    def cancelled():
        return stop.is_set() or hold.is_set()

    try:
        vehicle.get_ready(RECHECK_TIMEOUT_S)
        if cancelled():
            return False
        vehicle.arm()
    except VehicleError:
        vehicle.disarm()  # it may have armed without telling us
        raise
    if cancelled():
        vehicle.disarm()
        return False
    try:
        vehicle.begin(cancelled)
    except VehicleError as error:
        try:
            vehicle.disarm()
        except VehicleError:  # refused in the air: it did take off, so follow it
            print(f"error: {error}", file=sys.stderr)
            return True
        raise
    return True


def _supervise(vehicle, stop, turn, airspace):
    name = f"drone {vehicle.drone.id}"
    last = {"report": None, "time": 0.0}

    def report(status):
        if status.mode == "AUTO" and status.mission_item >= FIRST_SURVEY_ITEM:
            turn.in_lane.set()
        if status.mode not in OWN_MODES and not airspace.hold.is_set():
            airspace.hold.set()
            print(f"{name} is flown by its pilot ({status.mode}): no further drone takes off")
        if status.link_ok:
            for message in airspace.update(vehicle.drone.id, status):
                print(f"\a{message}: take over with the radio control")
        state = (status.mode, status.link_ok)
        now = time.monotonic()  # the time in the status stands still while the link is lost
        if state != last["report"] or now - last["time"] >= REPORT_EVERY_S:
            last.update(report=state, time=now)
            link = "" if status.link_ok else ", LINK LOST"
            print(f"{name}: {status.mode}, item {status.mission_item}, {status.height_m:.0f} m{link}")

    try:
        result = vehicle.supervise(report, stop.is_set)
    except VehicleError:
        if stop.is_set():  # after Ctrl+C the link may be closed already
            return False
        raise
    away = distance_m(vehicle.landing or vehicle.home, (result.lat, result.lon))
    if away > LANDING_ERROR_M:
        print(f"{name}: NOT AT ITS LANDING POINT, disarmed {away:.0f} m away at {result.lat:.7f}, {result.lon:.7f}")
        return False
    print(f"{name}: survey {'complete' if result.completed else 'NOT COMPLETE'}, landed")
    return result.completed

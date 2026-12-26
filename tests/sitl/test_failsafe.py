import math
import time

import pytest
from conftest import FRAME, SURVEY, leave_on_board, metres_from_launch, take_off
from pymavlink.dialects.v20 import ardupilotmega as mav

from swarm_survey.planner import plan
from swarm_survey.vehicle import Vehicle, VehicleError


def fly_until_first_line(vehicle, then=lambda: None):
    """Fly the survey and call then() once, in the middle of it. Returns result and modes seen."""
    (route,) = plan(SURVEY, 1)
    vehicle.prepare(route, SURVEY)
    take_off(vehicle)
    modes, done = [], []
    deadline = time.monotonic() + 60  # a complete flight takes about 25 s

    def watch(status):
        if status.mission_item >= 5 and not done:
            done.append(True)
            then()
        if not modes or modes[-1] != status.mode:
            modes.append(status.mode)

    result = vehicle.supervise(watch, lambda: time.monotonic() > deadline)
    assert done
    return result, modes


def go_silent(vehicle):
    vehicle.heartbeat_s = math.inf


# The settings are left from earlier use and would break the return.
@pytest.mark.parametrize("settings", [{}, {"MAV_GCS_SYSID": 250}, {"RTL_ALT_FINAL_M": 10}])
def test_drone_returns_when_the_ground_station_goes_silent(sitl, settings):
    with Vehicle(sitl(settings=settings)) as vehicle:
        result, modes = fly_until_first_line(vehicle, lambda: go_silent(vehicle))
    assert modes == ["AUTO", "RTL"]
    assert not result.completed
    assert metres_from_launch(result.lat, result.lon) < 2


@pytest.mark.parametrize("settings", [{}, {"BATT_LOW_TIMER": 0}])
def test_drone_returns_on_low_battery(sitl, settings):
    with Vehicle(sitl(settings=settings)) as vehicle:
        result, modes = fly_until_first_line(
            vehicle, lambda: vehicle.set_params({"SIM_BATT_VOLTAGE": 10.7})
        )
    assert modes == ["AUTO", "RTL"]
    assert not result.completed
    assert metres_from_launch(result.lat, result.lon) < 2


def test_drone_returns_to_the_launch_point_and_not_to_an_old_rally_point(sitl):
    with Vehicle(sitl()) as vehicle:
        vehicle.position()
        leave_on_board(vehicle, mav.MAV_MISSION_TYPE_RALLY, mav.MAV_CMD_NAV_RALLY_POINT, 0, 80)
        assert vehicle.get_param("RALLY_TOTAL") == 1
        result, _ = fly_until_first_line(vehicle, lambda: go_silent(vehicle))
    assert metres_from_launch(result.lat, result.lon) < 2


# With the fence already switched on, writing FENCE_TYPE alone changes nothing before a restart.
@pytest.mark.parametrize("settings", [{}, {"FENCE_ENABLE": 1, "FENCE_TYPE": 4}])
def test_drone_returns_at_the_distance_fence(sitl, settings):
    with Vehicle(sitl(settings=settings)) as vehicle:
        result, modes = fly_until_first_line(vehicle, lambda: vehicle.set_params({"FENCE_RADIUS": 40}))
    assert modes == ["AUTO", "RTL"]
    assert not result.completed


@pytest.mark.parametrize("settings", [{}, {"FENCE_ENABLE": 1, "FENCE_TYPE": 3}])
def test_a_no_fly_zone_on_the_drone_stays_active(sitl, settings):
    with Vehicle(sitl(settings=settings)) as vehicle:
        vehicle.position()
        leave_on_board(  # 15 m around a point on the second survey line
            vehicle, mav.MAV_MISSION_TYPE_FENCE, mav.MAV_CMD_NAV_FENCE_CIRCLE_EXCLUSION, 0, 67.5, 15
        )
        result, modes = fly_until_first_line(vehicle)
    assert modes == ["AUTO", "RTL"]
    assert not result.completed


def test_a_drone_that_leaves_its_lane_returns_to_its_landing_point(sitl):
    routes = plan(SURVEY, 2)
    first = min(routes, key=lambda route: route.start_s)
    lane_west = min(FRAME.to_xy(*point)[0] for point in first.waypoints)  # the other lane is further west
    with Vehicle(sitl()) as vehicle:
        vehicle.prepare(first, SURVEY)
        vehicle.set_params({"AVOID_ENABLE": 0})  # it would stop at the fence by itself
        take_off(vehicle)
        track = []

        def push_out(status):  # as if something carried it away
            track.append((FRAME.to_xy(status.lat, status.lon)[0], status.mode))
            if status.mission_item >= 5 and status.mode == "AUTO" and len(track) > 1:
                vehicle._send.set_mode_send(vehicle.drone.id, 1, mav.COPTER_MODE_GUIDED)
            if status.mode == "GUIDED":
                vehicle._send.set_position_target_local_ned_send(
                    0, *vehicle._target, mav.MAV_FRAME_LOCAL_NED, 0b110111000111, 0, 0, 0, 0, -5, 0, 0, 0, 0, 0, 0
                )

        deadline = time.monotonic() + 60
        result = vehicle.supervise(push_out, lambda: time.monotonic() > deadline)
    modes = [mode for _, mode in track]
    assert "GUIDED" in modes and modes[-1] == "RTL"
    assert lane_west - 12 < min(x for x, _ in track) < lane_west - 5  # the lane ends 5 m beyond its last line
    assert math.dist(FRAME.to_xy(result.lat, result.lon), FRAME.to_xy(*first.landing)) < 2


def test_a_pilot_can_fly_out_of_the_lane(sitl):
    first = min(plan(SURVEY, 2), key=lambda route: route.start_s)
    lane_west = min(FRAME.to_xy(*point)[0] for point in first.waypoints)
    with Vehicle(sitl()) as vehicle:
        vehicle.prepare(first, SURVEY)
        vehicle._command(mav.MAV_CMD_SET_MESSAGE_INTERVAL, mav.MAVLINK_MSG_ID_ATTITUDE, 1e5)
        heading = []
        remember = vehicle._remember

        def remember_heading(message):
            if message.get_type() == "ATTITUDE":
                heading[:] = [message.yaw]
            remember(message)

        vehicle._remember = remember_heading
        take_off(vehicle)
        track = []

        def fly_west(status):  # full stick in LOITER, the way a pilot would avoid another drone
            track.append((FRAME.to_xy(status.lat, status.lon)[0], status.mode))
            if status.mission_item >= 5 and status.mode == "AUTO":
                vehicle._send.set_mode_send(vehicle.drone.id, 1, mav.COPTER_MODE_LOITER)
            sticks = (1500, 1500)
            if status.mode == "LOITER":
                sticks = round(1500 - 400 * math.cos(heading[0])), round(1500 + 400 * math.sin(heading[0]))
            vehicle._send.rc_channels_override_send(*vehicle._target, *sticks, 1500, 1500, 0, 0, 0, 0)

        started = time.monotonic()
        with pytest.raises(VehicleError, match="no longer supervised"):
            vehicle.supervise(fly_west, lambda: "RTL" in [m for _, m in track] or time.monotonic() > started + 30)
    assert track[-1][1] == "RTL"  # it left the lane, and only then the fence acted
    assert min(x for x, _ in track) < lane_west - 5


def test_an_old_allowed_area_on_the_drone_is_replaced(sitl):
    with Vehicle(sitl()) as vehicle:
        vehicle.position()
        leave_on_board(
            vehicle, mav.MAV_MISSION_TYPE_FENCE, mav.MAV_CMD_NAV_FENCE_CIRCLE_INCLUSION, 500, 500, 20
        )
        result, modes = fly_until_first_line(vehicle)
        assert vehicle.replaced_area  # the operator is told
    assert result.completed and modes == ["AUTO"]


def test_a_no_fly_zone_is_kept_by_every_upload(sitl):
    (route,) = plan(SURVEY, 1)
    fence = mav.MAV_MISSION_TYPE_FENCE
    with Vehicle(sitl()) as vehicle:
        vehicle.position()
        leave_on_board(vehicle, fence, mav.MAV_CMD_NAV_FENCE_CIRCLE_EXCLUSION, 500, 500, 20)
        for _ in range(2):
            vehicle.prepare(route, SURVEY)
            commands = [item.command for item in vehicle.read(fence)]
            assert vehicle.no_fly_zones == 1
            assert commands.count(mav.MAV_CMD_NAV_FENCE_CIRCLE_EXCLUSION) == 1
            corners = commands.count(mav.MAV_CMD_NAV_FENCE_POLYGON_VERTEX_INCLUSION)
            assert corners == len(commands) - 1 >= 4

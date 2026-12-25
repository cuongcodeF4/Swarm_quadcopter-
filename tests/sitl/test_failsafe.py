import math
import time

import pytest
from conftest import SURVEY, leave_on_board, metres_from_launch, take_off
from pymavlink.dialects.v20 import ardupilotmega as mav

from swarm_survey.planner import plan
from swarm_survey.vehicle import Vehicle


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

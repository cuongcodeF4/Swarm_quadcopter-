import math

import pytest
from conftest import SURVEY, metres_from_launch, take_off

from swarm_survey.planner import plan
from swarm_survey.vehicle import Vehicle


def fly_until_first_line(vehicle, then):
    """Fly the survey and call then() once, in the middle of it. Returns result and modes seen."""
    (route,) = plan(SURVEY, 1)
    vehicle.prepare(route, SURVEY)
    take_off(vehicle)
    modes, done = [], []

    def watch(status):
        if status.mission_item >= 5 and not done:
            done.append(True)
            then()
        if not modes or modes[-1] != status.mode:
            modes.append(status.mode)

    result = vehicle.supervise(watch)
    assert done
    return result, modes


def test_drone_returns_when_the_ground_station_goes_silent(sitl):
    with Vehicle(sitl()) as vehicle:
        result, modes = fly_until_first_line(
            vehicle, lambda: setattr(vehicle, "heartbeat_s", math.inf)
        )
    assert modes == ["AUTO", "RTL"]
    assert not result.completed
    assert metres_from_launch(result.lat, result.lon) < 2


def test_drone_returns_on_low_battery(sitl):
    with Vehicle(sitl()) as vehicle:
        result, modes = fly_until_first_line(
            vehicle, lambda: vehicle.set_params({"SIM_BATT_VOLTAGE": 10.7})
        )
    assert modes == ["AUTO", "RTL"]
    assert not result.completed
    assert metres_from_launch(result.lat, result.lon) < 2

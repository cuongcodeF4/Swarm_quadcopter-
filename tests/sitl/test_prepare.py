import dataclasses

import pytest
from conftest import SURVEY

from swarm_survey.mission import mission_items
from swarm_survey.planner import plan
from swarm_survey.vehicle import Vehicle, VehicleError


def test_mission_is_refused_away_from_the_planned_launch_point(sitl):
    (route,) = plan(SURVEY, 1)
    with Vehicle(sitl(east_m=200)) as vehicle:
        with pytest.raises(VehicleError, match="launch"):
            vehicle.prepare(route, SURVEY)


def test_a_different_mission_on_board_is_detected(sitl):
    (route,) = plan(SURVEY, 1)
    items = mission_items(route, SURVEY.launch)
    with Vehicle(sitl()) as vehicle:
        vehicle.position()
        vehicle.upload(items)
        vehicle.verify(items)
        items[4] = dataclasses.replace(items[4], alt=26.0)
        with pytest.raises(VehicleError, match="item 4"):
            vehicle.verify(items)


def test_unknown_parameter_and_wrong_drone_id_are_reported(sitl):
    drone = sitl(sysid=7)
    with Vehicle(drone) as vehicle:
        with pytest.raises(VehicleError, match="NO_SUCH_PARAM"):
            vehicle.set_params({"NO_SUCH_PARAM": 1})
    with pytest.raises(VehicleError, match="drone 3"):
        Vehicle(dataclasses.replace(drone, id=3), timeout_s=3)


def test_battery_monitor_must_be_configured(sitl):
    (route,) = plan(SURVEY, 1)
    with Vehicle(sitl()) as vehicle:
        vehicle.set_params({"BATT_MONITOR": 0})
        with pytest.raises(VehicleError, match="BATT_MONITOR"):
            vehicle.prepare(route, SURVEY)


def test_ready_means_that_arming_works_even_right_after_boot(sitl):
    with Vehicle(sitl()) as vehicle:
        vehicle.position()  # GPS works, but the position estimate is not finished yet
        vehicle.get_ready(60)
        vehicle.arm()
        assert vehicle.armed
        vehicle.disarm()
        assert not vehicle.armed

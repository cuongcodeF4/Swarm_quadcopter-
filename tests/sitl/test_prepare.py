import dataclasses

import pytest
from conftest import LAUNCH, SURVEY
from pymavlink.dialects.v20 import ardupilotmega as mav

from swarm_survey.mission import Item, mission_items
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


@pytest.mark.parametrize("coordinate", ["lat", "lon"])
def test_a_waypoint_stored_in_another_place_is_refused(sitl, monkeypatch, coordinate):
    (route,) = plan(SURVEY, 1)
    upload = Vehicle.upload

    def upload_with_an_error(self, items, kind=mav.MAV_MISSION_TYPE_MISSION):
        if kind != mav.MAV_MISSION_TYPE_MISSION:
            return upload(self, items, kind)
        moved = dataclasses.replace(items[4], **{coordinate: getattr(items[4], coordinate) + 0.0001})
        upload(self, [*items[:4], moved, *items[5:]])

    monkeypatch.setattr(Vehicle, "upload", upload_with_an_error)
    with Vehicle(sitl()) as vehicle:
        with pytest.raises(VehicleError, match="item 4"):
            vehicle.prepare(route, SURVEY)


def test_an_allowed_area_stored_in_another_place_is_refused(sitl, monkeypatch):
    (route,) = plan(SURVEY, 1)
    upload = Vehicle.upload

    def upload_with_an_error(self, items, kind=mav.MAV_MISSION_TYPE_MISSION):
        if kind == mav.MAV_MISSION_TYPE_FENCE:
            items = [*items[:-1], dataclasses.replace(items[-1], lat=items[-1].lat + 0.0001)]
        upload(self, items, kind)

    monkeypatch.setattr(Vehicle, "upload", upload_with_an_error)
    with Vehicle(sitl()) as vehicle:
        with pytest.raises(VehicleError, match="differs from the plan"):
            vehicle.prepare(route, SURVEY)


def test_a_drone_that_stands_away_from_the_launch_point_is_inside_its_allowed_area(sitl):
    route = min(plan(SURVEY, 2), key=lambda route: route.start_s)
    with Vehicle(sitl(east_m=20)) as vehicle:
        vehicle.prepare(route, SURVEY)
        vehicle.get_ready(60)


def test_what_the_drone_refuses_is_reported(sitl):
    with Vehicle(sitl()) as vehicle:
        vehicle.position()
        with pytest.raises(VehicleError, match="FENCE_ACTION did not take the value 300"):
            vehicle.set_params({"FENCE_ACTION": 300})  # it keeps the largest value it can store
        impossible = Item(mav.MAV_CMD_NAV_WAYPOINT, lat=100.0, lon=105.0, alt=25.0)
        with pytest.raises(VehicleError, match="mission refused"):
            vehicle.upload([Item(mav.MAV_CMD_NAV_WAYPOINT, *LAUNCH), impossible])


@pytest.mark.parametrize("message", ["mission_count_send", "mission_request_list_send"])
def test_a_request_that_the_radio_loses_is_sent_again(sitl, monkeypatch, message):
    (route,) = plan(SURVEY, 1)
    items = mission_items(route, SURVEY.launch)
    with Vehicle(sitl()) as vehicle:
        vehicle.position()
        send = getattr(vehicle._link.mav, message)
        sent = []

        def lose_the_first(*fields):
            sent.append(fields)
            if len(sent) > 1:
                send(*fields)

        monkeypatch.setattr(vehicle._link.mav, message, lose_the_first)
        vehicle.upload(items)
        vehicle.verify(items)
    assert len(sent) == 2


def test_an_armed_drone_gets_no_new_mission(sitl):
    (route,) = plan(SURVEY, 1)
    with Vehicle(sitl()) as vehicle:
        vehicle.get_ready(60)
        vehicle.arm()
        with pytest.raises(VehicleError, match="already armed"):
            vehicle.prepare(route, SURVEY)


def test_a_battery_that_is_not_full_enough_cannot_take_off(sitl):
    (route,) = plan(SURVEY, 1)
    with Vehicle(sitl()) as vehicle:
        vehicle.prepare(route, SURVEY)
        vehicle.set_params({"SIM_BATT_VOLTAGE": 11.5})  # above battery_low_volt, below battery_takeoff_volt
        with pytest.raises(VehicleError, match="below minimum arming voltage"):
            vehicle.get_ready(5)
        with pytest.raises(VehicleError):
            vehicle.arm()
        assert not vehicle.armed


def test_voltages_for_another_battery_are_refused(sitl):
    (route,) = plan(SURVEY, 1)
    per_cell = dataclasses.replace(sitl(), battery_low_volt=3.6, battery_critical_volt=3.5)
    with Vehicle(per_cell) as vehicle:
        with pytest.raises(VehicleError, match="battery_low_volt"):
            vehicle.prepare(route, SURVEY)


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

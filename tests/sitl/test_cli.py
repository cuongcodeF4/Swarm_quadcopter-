import dataclasses
import math
import os
import signal
import socket
import time

import pytest
from conftest import FRAME, SURVEY

from swarm_survey.cli import main
from swarm_survey.config import Drone
from swarm_survey.mission import mission_items
from swarm_survey.planner import PlanError, plan
from swarm_survey.vehicle import Vehicle, VehicleError


def write_config(folder, drones):
    survey = folder / "survey.toml"
    survey.write_text(
        f'name = "sitl"\narea = {[list(c) for c in SURVEY.area]}\nlaunch = {list(SURVEY.launch)}\n'
        "altitude_m = 25.0\nspeed_mps = 5.0\nline_spacing_m = 25.0\n"
        "max_altitude_m = 120.0\nmax_flight_min = 15.0\n"
    )
    fleet = folder / "fleet.toml"
    fleet.write_text(
        "".join(
            f'[[drones]]\nid = {d.id}\nconnection = "{d.connection}"\nbaud = {d.baud}\n'
            f"battery_takeoff_volt = {d.battery_takeoff_volt}\nbattery_low_volt = {d.battery_low_volt}\nbattery_critical_volt = {d.battery_critical_volt}\n"
            for d in drones
        )
    )
    return [str(survey), str(fleet)]


def record_flights(monkeypatch):
    """Positions of every drone while it is supervised: {id: [(wall seconds, x, y, height, item)]}."""
    tracks = {}
    supervise = Vehicle.supervise

    def record(self, on_status, should_stop):
        track = tracks.setdefault(self.drone.id, [])

        def watch(status):
            track.append((time.monotonic(), *FRAME.to_xy(status.lat, status.lon), status.height_m, status.mission_item))
            on_status(status)

        return supervise(self, watch, should_stop)

    monkeypatch.setattr(Vehicle, "supervise", record)
    return tracks


def closest(tracks):
    """Smallest distance between two drones in the air, seen from above."""
    return min(
        math.dist(a[1:3], b[1:3])
        for a in tracks[1] if a[3] > 1
        for b in tracks[2] if b[3] > 1 and abs(a[0] - b[0]) < 0.05
    )


def test_two_drones_fly_from_one_place_and_land_at_their_own_spots(sitl, tmp_path, monkeypatch, capsys):
    files = write_config(tmp_path, [sitl(1, east_m=-1.5), sitl(2, east_m=1.5)])
    tracks = record_flights(monkeypatch)

    def slow_operator(prompt):
        time.sleep(3)  # 30 simulated seconds without a heartbeat, on the ground
        return "FLY"

    monkeypatch.setattr("builtins.input", slow_operator)
    assert main(["fly", *files]) == 0
    out = capsys.readouterr().out
    assert "drone 1: survey complete, landed" in out
    assert "drone 2: survey complete, landed" in out

    routes = plan(SURVEY, 2)
    for drone, route in zip((1, 2), routes):
        assert math.dist(tracks[drone][-1][1:3], FRAME.to_xy(*route.landing)) < 2
    first, second = sorted((1, 2), key=lambda drone: routes[drone - 1].start_s)
    in_lane = next(at for at, *_, item in tracks[first] if item >= 4)
    assert tracks[second][0][0] > in_lane
    assert closest(tracks) > 10


def test_all_drones_return_to_their_own_spots_when_the_ground_station_stops(sitl, tmp_path, monkeypatch, capsys):
    drones = [sitl(1, east_m=-1.5), sitl(2, east_m=1.5)]
    supervise = Vehicle.supervise
    routes = plan(SURVEY, 2)
    second = max((1, 2), key=lambda drone: routes[drone - 1].start_s)
    pressed = []

    def until_both_survey(self, on_status, should_stop):
        def watch(status):
            on_status(status)
            if self.drone.id == second and status.mission_item >= 5 and not pressed:
                pressed.append(True)
                os.kill(os.getpid(), signal.SIGINT)

        return supervise(self, watch, should_stop)

    monkeypatch.setattr(Vehicle, "supervise", until_both_survey)
    monkeypatch.setattr("builtins.input", lambda prompt: "FLY")
    assert main(["fly", *write_config(tmp_path, drones)]) == 1
    assert pressed

    monkeypatch.setattr("swarm_survey.vehicle.HEARTBEAT_S", math.inf)  # only listen
    for drone, route in zip(drones, routes):
        with Vehicle(drone) as vehicle:
            if vehicle.armed:
                supervise(vehicle)
            assert math.dist(FRAME.to_xy(*vehicle.position()), FRAME.to_xy(*route.landing)) < 2


def test_nothing_is_armed_without_confirmation(sitl, tmp_path, monkeypatch, capsys):
    files = write_config(tmp_path, [sitl()])
    monkeypatch.setattr("builtins.input", lambda prompt: "no")
    assert main(["fly", *files]) == 1
    assert "not started" in capsys.readouterr().out


def test_no_drone_starts_if_one_is_unreachable(sitl, tmp_path, monkeypatch, capsys):
    good = sitl(1)
    bad = dataclasses.replace(good, id=2, connection="tcp:127.0.0.1:1")
    files = write_config(tmp_path, [good, bad])
    monkeypatch.setattr("builtins.input", lambda prompt: pytest.fail("asked to fly"))
    assert main(["fly", *files]) == 1
    assert "drone 2" in capsys.readouterr().err


def after_prepare(monkeypatch, drone_id, params):
    """Change settings of one drone as soon as its mission is on board."""
    prepare = Vehicle.prepare

    def prepare_and_change(self, route, survey):
        prepare(self, route, survey)
        if self.drone.id == drone_id:
            self.set_params(params)

    monkeypatch.setattr(Vehicle, "prepare", prepare_and_change)


def test_no_drone_is_armed_if_one_is_not_ready(sitl, tmp_path, monkeypatch, capsys):
    drones = [sitl(1, east_m=-3), sitl(2, east_m=3)]
    monkeypatch.setattr("swarm_survey.cli.READY_TIMEOUT_S", 6)
    after_prepare(monkeypatch, 2, {"SIM_RC_FAIL": 1})  # radio control switched off
    monkeypatch.setattr("builtins.input", lambda prompt: pytest.fail("asked to fly"))
    monkeypatch.setattr(Vehicle, "arm", lambda self: pytest.fail("armed"))
    assert main(["fly", *write_config(tmp_path, drones)]) == 1
    captured = capsys.readouterr()
    assert "drone 2: not ready to arm" in captured.err
    assert "no drone was started" in captured.out


def test_no_other_drone_takes_off_if_the_one_before_cannot_arm(sitl, tmp_path, monkeypatch, capsys):
    drones = [sitl(1, east_m=-1.5), sitl(2, east_m=1.5)]
    first = min((1, 2), key=lambda drone: plan(SURVEY, 2)[drone - 1].start_s)
    asked = []

    def cannot_arm(self):
        asked.append(self.drone.id)
        raise VehicleError(f"drone {self.drone.id}: motor fault")

    monkeypatch.setattr(Vehicle, "arm", cannot_arm)
    monkeypatch.setattr("builtins.input", lambda prompt: "FLY")
    assert main(["fly", *write_config(tmp_path, drones)]) == 1
    assert asked == [first]
    assert f"drone {3 - first}: not started" in capsys.readouterr().out


def test_the_way_out_is_checked_from_where_the_drones_really_stand(sitl, tmp_path, monkeypatch, capsys):
    drones = [sitl(1, east_m=-1.5), sitl(2, east_m=1.5)]
    stand = []

    def refuse(routes, starts):
        stand.extend(FRAME.to_xy(*start) for start in starts)
        raise PlanError("too close")

    monkeypatch.setattr("swarm_survey.cli.check_starts", refuse)
    monkeypatch.setattr("builtins.input", lambda prompt: pytest.fail("asked to fly"))
    assert main(["fly", *write_config(tmp_path, drones)]) == 1
    assert "too close" in capsys.readouterr().err
    assert [x for x, _ in stand] == pytest.approx([-1.5, 1.5], abs=0.5)


@pytest.mark.parametrize("step", ["get_ready", "arm"])
def test_ctrl_c_before_take_off_leaves_every_drone_disarmed(sitl, tmp_path, monkeypatch, step):
    drones = [sitl(1, east_m=-3), sitl(2, east_m=3)]
    after_prepare(monkeypatch, 1, {"DISARM_DELAY": 0})  # it would stay armed by itself
    original = getattr(Vehicle, step)

    def step_then_ctrl_c(self, *args):
        original(self, *args)
        if self.drone.id == 1:
            os.kill(os.getpid(), signal.SIGINT)
            time.sleep(0.2)  # the main thread notices it while this step still runs

    monkeypatch.setattr(Vehicle, step, step_then_ctrl_c)
    monkeypatch.setattr(Vehicle, "begin", lambda *_: pytest.fail("took off"))
    monkeypatch.setattr("builtins.input", lambda prompt: "FLY")
    assert main(["fly", *write_config(tmp_path, drones)]) == 1
    for drone in drones:
        with Vehicle(drone) as vehicle:
            assert not vehicle.armed


def test_a_waiting_drone_that_loses_its_connection_stays_on_the_ground(sitl, tmp_path, monkeypatch, capsys):
    drones = [sitl(1, east_m=-1.5), sitl(2, east_m=1.5)]
    first = min((1, 2), key=lambda drone: plan(SURVEY, 2)[drone - 1].start_s)
    second = 3 - first
    begin, get_ready = Vehicle.begin, Vehicle.get_ready
    vehicles = {}

    def remember(self, timeout_s):
        vehicles[self.drone.id] = self
        get_ready(self, timeout_s)

    def begin_and_lose_the_second(self, *args):
        assert self.drone.id == first
        begin(self, *args)
        vehicles[second]._link.port.shutdown(socket.SHUT_RDWR)

    monkeypatch.setattr(Vehicle, "get_ready", remember)
    monkeypatch.setattr(Vehicle, "begin", begin_and_lose_the_second)
    monkeypatch.setattr("builtins.input", lambda prompt: "FLY")
    assert main(["fly", *write_config(tmp_path, drones)]) == 1
    captured = capsys.readouterr()
    assert f"drone {second}: connection lost" in captured.err
    assert f"drone {first}: survey complete, landed" in captured.out
    with Vehicle(drones[second - 1]) as vehicle:
        assert not vehicle.armed


def test_plan_needs_no_drone(tmp_path, capsys):
    files = write_config(tmp_path, [Drone(1, "tcp:127.0.0.1:1", 57600, 24.0, 21.6, 21.0)])
    assert main(["plan", *files]) == 0
    assert "drone 1: 4 lines" in capsys.readouterr().out


def test_upload_leaves_the_mission_on_the_drone_without_starting_it(sitl, tmp_path, monkeypatch):
    drone = sitl()
    monkeypatch.setattr("builtins.input", lambda prompt: pytest.fail("asked to fly"))
    assert main(["upload", *write_config(tmp_path, [drone])]) == 0
    (route,) = plan(SURVEY, 1)
    with Vehicle(drone) as vehicle:
        vehicle.verify(mission_items(route, SURVEY.launch))
        assert vehicle.position()
        assert not vehicle.armed


@pytest.mark.parametrize("presses", [1, 2])
def test_ctrl_c_in_flight_brings_the_drone_home(sitl, tmp_path, monkeypatch, capsys, presses):
    drone = sitl()
    supervise = Vehicle.supervise
    pressed = []

    def supervise_until_ctrl_c(self, on_status, should_stop):
        def watch(status):
            on_status(status)
            if status.mission_item == 5 and not pressed:
                pressed.append(True)
                os.kill(os.getpid(), signal.SIGINT)

        try:
            return supervise(self, watch, should_stop)
        finally:
            if presses == 2:  # again, while the program waits for this thread
                os.kill(os.getpid(), signal.SIGINT)
                time.sleep(0.5)
                self.keep_alive()  # the program has closed the link by now

    monkeypatch.setattr(Vehicle, "supervise", supervise_until_ctrl_c)
    monkeypatch.setattr("builtins.input", lambda prompt: "FLY")
    assert main(["fly", *write_config(tmp_path, [drone])]) == 1
    time.sleep(1)  # let the flight thread end; after a second Ctrl+C the program does not wait for it
    captured = capsys.readouterr()
    assert pressed and "failsafe" in captured.err
    assert "connection lost" not in captured.err
    assert "no drone was started" not in captured.out

    monkeypatch.setattr("swarm_survey.vehicle.HEARTBEAT_S", math.inf)  # only listen
    with Vehicle(drone) as vehicle:
        modes = []
        supervise(vehicle, lambda status: modes.append(status.mode))
    assert modes[-1] == "RTL"

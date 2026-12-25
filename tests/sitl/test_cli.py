import dataclasses
import math
import os
import signal
import socket
import time

import pytest
from conftest import SURVEY

from swarm_survey.cli import main
from swarm_survey.config import Drone
from swarm_survey.mission import mission_items
from swarm_survey.planner import plan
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
            f"battery_low_volt = {d.battery_low_volt}\nbattery_critical_volt = {d.battery_critical_volt}\n"
            for d in drones
        )
    )
    return [str(survey), str(fleet)]


def test_two_drones_fly_together(sitl, tmp_path, monkeypatch, capsys):
    # Each drone comes back to its own spot, 8 m from the launch point in the survey file.
    files = write_config(tmp_path, [sitl(1, east_m=-8), sitl(2, east_m=8)])

    def slow_operator(prompt):
        time.sleep(3)  # 30 simulated seconds without a heartbeat, on the ground
        return "FLY"

    monkeypatch.setattr("builtins.input", slow_operator)
    assert main(["fly", *files]) == 0
    out = capsys.readouterr().out
    assert "drone 1: survey complete, landed" in out
    assert "drone 2: survey complete, landed" in out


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


def test_armed_drones_are_disarmed_if_another_cannot_arm(sitl, tmp_path, monkeypatch, capsys):
    drones = [sitl(1, east_m=-3), sitl(2, east_m=3)]
    after_prepare(monkeypatch, 1, {"DISARM_DELAY": 0})  # it would stay armed by itself
    arm = Vehicle.arm
    armed = []

    def arm_only_the_first(self):
        if self.drone.id == 2:
            raise VehicleError("drone 2: motor fault")
        arm(self)
        armed.append(self.armed)

    monkeypatch.setattr(Vehicle, "arm", arm_only_the_first)
    monkeypatch.setattr(Vehicle, "begin", lambda self: pytest.fail("took off"))
    monkeypatch.setattr("builtins.input", lambda prompt: "FLY")
    assert main(["fly", *write_config(tmp_path, drones)]) == 1
    assert armed == [True]
    assert "no drone was started" in capsys.readouterr().out
    with Vehicle(drones[0]) as vehicle:
        assert not vehicle.armed


@pytest.mark.parametrize("step", ["get_ready", "arm"])
def test_ctrl_c_before_take_off_leaves_every_drone_disarmed(sitl, tmp_path, monkeypatch, capsys, step):
    drones = [sitl(1, east_m=-3), sitl(2, east_m=3)]
    after_prepare(monkeypatch, 1, {"DISARM_DELAY": 0})  # it would stay armed by itself
    original = getattr(Vehicle, step)

    def step_then_ctrl_c(self, *args):
        original(self, *args)
        if self.drone.id == 1:
            os.kill(os.getpid(), signal.SIGINT)

    monkeypatch.setattr(Vehicle, step, step_then_ctrl_c)
    monkeypatch.setattr(Vehicle, "begin", lambda self: pytest.fail("took off"))
    monkeypatch.setattr("builtins.input", lambda prompt: "FLY")
    assert main(["fly", *write_config(tmp_path, drones)]) == 1
    assert "no drone was started" in capsys.readouterr().out
    for drone in drones:
        with Vehicle(drone) as vehicle:
            assert not vehicle.armed


@pytest.mark.parametrize("lost", ["before arming", "after arming"])
def test_no_drone_takes_off_if_a_connection_is_lost(sitl, tmp_path, monkeypatch, capsys, lost):
    drones = [sitl(1, east_m=-3), sitl(2, east_m=3)]
    after_prepare(monkeypatch, 1, {"DISARM_DELAY": 0})  # it would stay armed by itself
    arm = Vehicle.arm

    def arm_and_lose_the_second(self):
        if self.drone.id == 1:
            time.sleep(0.5)  # the second drone waits for this one
        if self.drone.id == 2 and lost == "before arming":
            self._link.port.shutdown(socket.SHUT_RDWR)
        arm(self)
        if self.drone.id == 2:
            self._link.port.shutdown(socket.SHUT_RDWR)

    monkeypatch.setattr(Vehicle, "arm", arm_and_lose_the_second)
    monkeypatch.setattr(Vehicle, "begin", lambda self: pytest.fail("took off"))
    monkeypatch.setattr("builtins.input", lambda prompt: "FLY")
    assert main(["fly", *write_config(tmp_path, drones)]) == 1
    captured = capsys.readouterr()
    assert "drone 2: connection lost" in captured.err
    assert "no drone was started" in captured.out
    with Vehicle(drones[0]) as vehicle:
        assert not vehicle.armed


def test_plan_needs_no_drone(tmp_path, capsys):
    files = write_config(tmp_path, [Drone(1, "tcp:127.0.0.1:1", 57600, 21.6, 21.0)])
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

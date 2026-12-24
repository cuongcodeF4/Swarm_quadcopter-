import dataclasses
import math
import os
import signal
import time

import pytest
from conftest import SURVEY

from swarm_survey.cli import main
from swarm_survey.config import Drone
from swarm_survey.mission import mission_items
from swarm_survey.planner import plan
from swarm_survey.vehicle import Vehicle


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
    files = write_config(tmp_path, [sitl(1, east_m=-3), sitl(2, east_m=3)])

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
    monkeypatch.setattr("builtins.input", lambda prompt: "")
    assert main(["fly", *files]) == 1
    assert "not started" in capsys.readouterr().out


def test_no_drone_starts_if_one_is_unreachable(sitl, tmp_path, monkeypatch, capsys):
    good = sitl(1)
    bad = dataclasses.replace(good, id=2, connection="tcp:127.0.0.1:1")
    files = write_config(tmp_path, [good, bad])
    monkeypatch.setattr("builtins.input", lambda prompt: pytest.fail("asked to fly"))
    assert main(["fly", *files]) == 1
    assert "drone 2" in capsys.readouterr().err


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


def test_ctrl_c_in_flight_brings_the_drone_home(sitl, tmp_path, monkeypatch, capsys):
    drone = sitl()
    supervise = Vehicle.supervise
    pressed = []

    def supervise_until_ctrl_c(self, on_status, should_stop):
        def watch(status):
            on_status(status)
            if status.mission_item == 5 and not pressed:
                pressed.append(True)
                os.kill(os.getpid(), signal.SIGINT)

        return supervise(self, watch, should_stop)

    monkeypatch.setattr(Vehicle, "supervise", supervise_until_ctrl_c)
    monkeypatch.setattr("builtins.input", lambda prompt: "FLY")
    assert main(["fly", *write_config(tmp_path, [drone])]) == 1
    assert pressed and "failsafe" in capsys.readouterr().err

    monkeypatch.setattr("swarm_survey.vehicle.HEARTBEAT_S", math.inf)  # only listen
    with Vehicle(drone) as vehicle:
        modes = []
        supervise(vehicle, lambda status: modes.append(status.mode))
    assert modes[-1] == "RTL"

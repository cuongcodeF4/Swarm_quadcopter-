import dataclasses
import pathlib
import threading
from types import SimpleNamespace

import pytest

from swarm_survey.cli import _Airspace, _fly, _run, _supervise, _take_off, _Turn
from swarm_survey.config import Drone, load_survey
from swarm_survey.vehicle import Result, Status, VehicleError

CONFIG = pathlib.Path(__file__).parents[2] / "config"
TOOK_OFF, LANDED = (21.0, 105.8), (21.0001, 105.8)  # 11 m further north


@pytest.mark.parametrize("landing, right", [(None, False), (LANDED, True), (TOOK_OFF, False)])
def test_a_drone_that_lands_somewhere_else_is_reported(capsys, landing, right):
    vehicle = SimpleNamespace(
        drone=SimpleNamespace(id=1),
        home=TOOK_OFF,
        landing=landing,
        supervise=lambda on_status, should_stop: Result(True, *LANDED, "AUTO"),
    )
    assert _supervise(vehicle, threading.Event(), _Turn(), _Airspace()) == right
    reported = "drone 1: NOT AT ITS LANDING POINT, disarmed 11 m away" in capsys.readouterr().out
    assert reported != right


def fake_drone(id=1, completed=True, link_ok=True):
    """A drone that reports once from its survey, and then lands where it took off."""

    def supervise(on_status, should_stop):
        on_status(Status(1.0, *TOOK_OFF, 25.0, "AUTO", 5, link_ok))
        return Result(completed, *TOOK_OFF, "AUTO")

    def nothing(*_):
        pass

    return SimpleNamespace(
        drone=SimpleNamespace(id=id), home=TOOK_OFF, landing=None, supervise=supervise,
        get_ready=nothing, arm=nothing, disarm=nothing, begin=nothing, keep_alive=nothing,
    )


@pytest.mark.parametrize("first, second, code", [(True, True, 0), (True, False, 1), (False, True, 1)])
def test_the_exit_code_says_whether_every_survey_is_complete(capsys, first, second, code):
    assert _fly([fake_drone(1, completed=first), fake_drone(2, completed=second)]) == code
    out = capsys.readouterr().out
    assert f"drone 1: survey {'complete' if first else 'NOT COMPLETE'}, landed" in out
    assert f"drone 2: survey {'complete' if second else 'NOT COMPLETE'}, landed" in out


def test_a_lost_link_is_shown(capsys):
    _fly([fake_drone(link_ok=False)])
    assert "drone 1: AUTO, item 5, 25 m, LINK LOST" in capsys.readouterr().out


def at(metres_north, height_m=25.0):
    return Status(0.0, 21.0 + metres_north / 111320, 105.8, height_m, "AUTO", 5)


@pytest.mark.parametrize(
    "first, second, seconds_later, warned",
    [
        (at(0), at(7), 0.5, True),
        (at(0), at(12), 0.5, False),
        (at(0), at(7, height_m=40.0), 0.5, True),  # one above the other is not safe either
        (at(0), at(7, height_m=0.1), 0.5, False),  # still on the ground
        (at(0), at(7), 10.0, False),  # the position of the first drone is old
    ],
)
def test_two_drones_that_come_close_cause_a_warning(first, second, seconds_later, warned):
    airspace = _Airspace()
    assert airspace.update(1, first, now=100.0) == []
    messages = airspace.update(2, second, now=100.0 + seconds_later)
    assert messages == (["WARNING: drone 1 and drone 2 are 7 m apart"] if warned else [])


def test_the_warning_is_repeated_but_not_with_every_position():
    airspace = _Airspace()
    airspace.update(1, at(0), now=100.0)
    warnings = 0
    for step in range(1, 41):  # ten seconds, four positions per second
        warnings += len(airspace.update(1, at(0), now=100.0 + step / 4))
        warnings += len(airspace.update(2, at(5), now=100.0 + step / 4))
    assert 4 <= warnings <= 6


def test_a_landed_drone_is_forgotten():
    airspace = _Airspace()
    airspace.update(1, at(0), now=100.0)
    airspace.remove(1)
    assert airspace.update(2, at(5), now=100.5) == []


def test_the_warning_is_shown_during_the_flight(capsys):
    airspace = _Airspace()
    airspace.update(2, at(0))

    def supervise(on_status, should_stop):
        on_status(at(7))
        return Result(True, *LANDED, "AUTO")

    vehicle = SimpleNamespace(drone=SimpleNamespace(id=1), home=TOOK_OFF, landing=LANDED, supervise=supervise)
    assert _supervise(vehicle, threading.Event(), _Turn(), airspace)
    assert "drone 1 and drone 2 are 7 m apart: take over" in capsys.readouterr().out


def test_two_flights_share_what_they_know_about_positions(capsys):
    second_seen = threading.Event()
    first, second = fake_drone(1), fake_drone(2)

    def fly_until_the_second_is_seen(on_status, should_stop):
        on_status(at(0))
        assert second_seen.wait(5)
        return Result(True, *TOOK_OFF, "AUTO")

    def fly_close_to_the_first(on_status, should_stop):
        on_status(at(5))
        second_seen.set()
        return Result(True, *TOOK_OFF, "AUTO")

    first.supervise, second.supervise = fly_until_the_second_is_seen, fly_close_to_the_first
    assert _fly([first, second]) == 0
    assert "WARNING: drone 1 and drone 2 are 5 m apart" in capsys.readouterr().out


def test_a_lost_link_is_shown_again_and_again(capsys, monkeypatch):
    clock = iter(range(0, 1000, 4))  # each status comes 4 seconds after the last
    monkeypatch.setattr("swarm_survey.cli.time.monotonic", lambda: next(clock))
    lost = Status(1.0, *TOOK_OFF, 25.0, "AUTO", 5, link_ok=False)  # its time stands still

    def supervise(on_status, should_stop):
        for _ in range(10):
            on_status(lost)
        return Result(True, *TOOK_OFF, "AUTO")

    vehicle = SimpleNamespace(drone=SimpleNamespace(id=1), home=TOOK_OFF, landing=None, supervise=supervise)
    _supervise(vehicle, threading.Event(), _Turn(), _Airspace())
    assert capsys.readouterr().out.count("LINK LOST") >= 3


def recording_drone(calls, **steps):
    """A drone that writes down what it is told to do."""
    names = ("get_ready", "arm", "disarm", "begin")
    return SimpleNamespace(**{name: lambda *_, name=name: (calls.append(name), steps.get(name, int)()) for name in names})


def test_motors_do_not_start_after_ctrl_c():
    stop, calls = threading.Event(), []
    assert not _take_off(recording_drone(calls, get_ready=stop.set), stop, threading.Event())
    assert calls == ["get_ready"]


def test_motors_stop_if_the_mission_does_not_start():
    def refuse():
        raise VehicleError("drone 1: refused command 300")

    calls = []
    with pytest.raises(VehicleError, match="refused command 300"):
        _take_off(recording_drone(calls, begin=refuse), threading.Event(), threading.Event())
    assert calls == ["get_ready", "arm", "begin", "disarm"]


def test_a_drone_that_took_off_without_telling_is_followed(capsys):
    def no_answer():
        raise VehicleError("drone 1: did not answer command 300")

    def refused_in_the_air():
        raise VehicleError("drone 1: refused command 400")

    drone = recording_drone([], begin=no_answer, disarm=refused_in_the_air)
    assert _take_off(drone, threading.Event(), threading.Event())
    assert "did not answer command 300" in capsys.readouterr().err


def test_motors_do_not_start_if_there_was_a_warning_meanwhile():
    hold, calls = threading.Event(), []
    assert not _take_off(recording_drone(calls, get_ready=hold.set), threading.Event(), hold)
    assert calls == ["get_ready"]


@pytest.mark.parametrize(
    "second_reports, message",
    [
        ([at(5)], "WARNING"),  # too close to the first drone
        ([at(50), Status(0.0, *TOOK_OFF, 25.0, "LOITER", 5)], "drone 2 is flown by its pilot (LOITER)"),
    ],
)
def test_no_further_drone_takes_off_after_a_warning_or_a_take_over(capsys, second_reports, message):
    drones = [fake_drone(id) for id in (1, 2, 3)]
    second_done = threading.Event()
    armed = []

    def first(on_status, should_stop):
        on_status(at(0))
        assert second_done.wait(5)
        return Result(True, *TOOK_OFF, "AUTO")

    def second(on_status, should_stop):  # it gets into trouble before it is in its lane
        for status in second_reports:
            on_status(dataclasses.replace(status, mission_item=3))
        on_status(at(50))
        second_done.set()
        return Result(True, *TOOK_OFF, "AUTO")

    drones[0].supervise, drones[1].supervise = first, second
    for drone in drones:
        drone.arm = lambda id=drone.drone.id: armed.append(id)
    assert _fly(drones) == 1
    out = capsys.readouterr().out
    assert armed == [1, 2]
    assert message in out and "drone 3: not started" in out


@pytest.mark.parametrize("mode", ["AUTO", "RTL", "LAND"])
def test_a_normal_flight_or_return_does_not_hold_the_others(mode):
    airspace = _Airspace()

    def supervise(on_status, should_stop):
        on_status(Status(1.0, *TOOK_OFF, 25.0, mode, 5))
        return Result(True, *TOOK_OFF, mode)

    vehicle = SimpleNamespace(drone=SimpleNamespace(id=1), home=TOOK_OFF, landing=None, supervise=supervise)
    _supervise(vehicle, threading.Event(), _Turn(), airspace)
    assert not airspace.hold.is_set()


def test_a_waiting_drone_says_whom_it_waits_for(capsys):
    first, second = fake_drone(1), fake_drone(2)
    waited = threading.Event()
    second.keep_alive = waited.set

    def supervise(on_status, should_stop):
        assert waited.wait(5)
        on_status(at(0))
        return Result(True, *TOOK_OFF, "AUTO")

    first.supervise = supervise
    assert _fly([first, second]) == 0
    assert "drone 2: waits until drone 1 has reached its lane" in capsys.readouterr().out


def fake_run(monkeypatch, positions, zones=0):
    """Run fly for the example area with three fake drones. Returns the order in which they would fly."""
    survey = load_survey(CONFIG / "survey.example.toml")
    order = []
    places = {id: iter([*places, *[places[-1]] * 9]) for id, places in positions(survey.launch).items()}

    def vehicle(drone):
        fake = fake_drone(drone.id)
        fake.prepare = lambda *_: None
        fake.close = lambda: None
        fake.no_fly_zones, fake.replaced_area = zones, False
        fake.position = lambda: next(places[drone.id])
        return fake

    monkeypatch.setattr("swarm_survey.cli.Vehicle", vehicle)
    monkeypatch.setattr("swarm_survey.cli._on_all", lambda vehicles, step: True)
    monkeypatch.setattr("swarm_survey.cli._fly", lambda vehicles: order.extend(v.drone.id for v in vehicles) or 0)
    monkeypatch.setattr("builtins.input", lambda prompt: "FLY")
    code = _run("fly", survey, [Drone(id, str(id), 57600, 24.0, 21.6, 21.0) for id in (1, 2, 3)])
    return code, order


def test_drones_fly_in_the_order_of_the_plan(monkeypatch, capsys):
    assert fake_run(monkeypatch, lambda launch: {id: [launch] for id in (1, 2, 3)}, zones=1) == (0, [1, 3, 2])
    assert "do not stop a pilot" in capsys.readouterr().out


def test_a_drone_that_was_moved_after_the_upload_is_refused(monkeypatch, capsys):
    def positions(launch):
        moved = launch[0] + 0.0001, launch[1]  # 11 m
        return {1: [launch], 2: [launch, moved], 3: [launch]}

    assert fake_run(monkeypatch, positions) == (1, [])
    out = capsys.readouterr().out
    assert "drone 2 was moved" in out and "no drone was started" in out

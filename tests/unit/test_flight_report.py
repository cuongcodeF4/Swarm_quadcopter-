import threading
from types import SimpleNamespace

import pytest

from swarm_survey.cli import _Airspace, _fly, _supervise, _Turn
from swarm_survey.vehicle import Result, Status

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

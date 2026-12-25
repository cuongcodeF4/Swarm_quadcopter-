import threading
from types import SimpleNamespace

import pytest

from swarm_survey.cli import _fly, _supervise, _Turn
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
    assert _supervise(vehicle, threading.Event(), _Turn()) == right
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

import threading
from types import SimpleNamespace

import pytest

from swarm_survey.cli import _supervise, _Turn
from swarm_survey.vehicle import Result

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

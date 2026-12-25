import threading
from types import SimpleNamespace

from swarm_survey.cli import _fly_one
from swarm_survey.vehicle import Result


def test_a_drone_that_lands_somewhere_else_is_reported(capsys):
    vehicle = SimpleNamespace(
        drone=SimpleNamespace(id=1),
        home=(21.0, 105.8),
        begin=lambda: None,
        supervise=lambda on_status, should_stop: Result(True, 21.0001, 105.8, "AUTO"),  # 11 m north
    )
    assert not _fly_one(vehicle, threading.Event())
    assert "drone 1: NOT AT THE LAUNCH POINT, disarmed 11 m away" in capsys.readouterr().out

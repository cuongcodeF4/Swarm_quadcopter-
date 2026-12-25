import contextlib
import os
import pty
import socket
import threading
import time

import pytest
from pymavlink.dialects.v20 import ardupilotmega as mav

from swarm_survey.config import Drone
from swarm_survey.vehicle import Vehicle, VehicleError


def packed(name, *fields, system=1):
    """One message as a flight controller sends it."""
    sender = mav.MAVLink(None, srcSystem=system, srcComponent=1)
    return getattr(sender, f"{name}_encode")(*fields).pack(sender)


def armed_heartbeat():
    return packed(
        "heartbeat", mav.MAV_TYPE_QUADROTOR, mav.MAV_AUTOPILOT_ARDUPILOTMEGA,
        mav.MAV_MODE_FLAG_SAFETY_ARMED, 0, mav.MAV_STATE_ACTIVE,
    )


def disarmed_heartbeat(system=1):
    return packed(
        "heartbeat", mav.MAV_TYPE_QUADROTOR, mav.MAV_AUTOPILOT_ARDUPILOTMEGA, 0, 0, mav.MAV_STATE_STANDBY,
        system=system,
    )


def position():
    return packed("global_position_int", 1000, 210000000, 1058000000, 0, 25000, 0, 0, 0, 0)


@contextlib.contextmanager
def connected(monkeypatch, *messages):
    """A Vehicle on a network link that carries these messages, and the other side of the link."""
    with socket.create_server(("127.0.0.1", 0)) as server:
        address = f"tcp:127.0.0.1:{server.getsockname()[1]}"
        accepted = []

        def answer():
            accepted.append(server.accept()[0])
            accepted[0].sendall(b"".join(messages))

        thread = threading.Thread(target=answer)
        thread.start()
        with monkeypatch.context() as patch:
            patch.setattr(Vehicle, "_command", lambda self, *args: None)  # nobody acknowledges here
            vehicle = Vehicle(Drone(1, address, 57600, 24.0, 21.6, 21.0), timeout_s=3)
        thread.join()
        with vehicle, accepted[0]:
            yield vehicle, accepted[0]


def supervise_for_a_second(vehicle):
    deadline = time.monotonic() + 1
    vehicle.supervise(should_stop=lambda: time.monotonic() > deadline)


def test_a_radio_on_a_serial_port_can_be_opened():
    _, port = pty.openpty()
    with pytest.raises(VehicleError, match="no heartbeat"):  # opened, but nobody answers
        Vehicle(Drone(1, os.ttyname(port), 57600, 24.0, 21.6, 21.0), timeout_s=0.2)


def test_an_unplugged_radio_is_reported_for_its_drone(monkeypatch):
    monkeypatch.setattr(Vehicle, "_command", lambda self, *args: None)  # nobody acknowledges here
    radio, port = pty.openpty()
    threading.Timer(0.3, os.write, (radio, armed_heartbeat())).start()  # once the port is open
    with Vehicle(Drone(1, os.ttyname(port), 57600, 24.0, 21.6, 21.0), timeout_s=3) as vehicle:
        os.close(radio)
        with pytest.raises(VehicleError, match="drone 1: connection lost"):
            supervise_for_a_second(vehicle)


def test_a_closed_network_connection_is_reported_without_flooding_the_screen(monkeypatch, capsys):
    with connected(monkeypatch, armed_heartbeat()) as (vehicle, other_side):
        other_side.shutdown(socket.SHUT_WR)
        with pytest.raises(VehicleError, match="drone 1: connection lost"):
            supervise_for_a_second(vehicle)
    assert len(capsys.readouterr().out.splitlines()) <= 1


def test_a_malformed_address_is_reported_for_its_drone():
    with pytest.raises(VehicleError, match="drone 1: cannot open udpin:14550"):
        Vehicle(Drone(1, "udpin:14550", 57600, 24.0, 21.6, 21.0))


def test_messages_of_another_drone_are_ignored(monkeypatch):
    with connected(monkeypatch, armed_heartbeat(), disarmed_heartbeat(system=2), position()) as (vehicle, _):
        assert vehicle._receive("GLOBAL_POSITION_INT", 1)
        assert vehicle.armed


@pytest.mark.parametrize("last_item, completed", [(11, False), (12, True)])
def test_a_survey_is_complete_only_after_its_last_line(monkeypatch, last_item, completed):
    messages = [
        armed_heartbeat(), packed("mission_current", last_item), position(), disarmed_heartbeat(), position()
    ]
    with connected(monkeypatch, *messages) as (vehicle, _):
        vehicle._last_survey_item = 11
        assert vehicle.supervise().completed is completed


def test_a_silent_link_is_reported_while_the_drone_flies(monkeypatch):
    receive = Vehicle._receive
    monkeypatch.setattr(  # do not wait the full 5 seconds
        Vehicle, "_receive", lambda self, types, timeout_s, *accept: receive(self, types, timeout_s / 20, *accept)
    )
    seen = []
    with connected(monkeypatch, armed_heartbeat(), position()) as (vehicle, _):
        with pytest.raises(VehicleError, match="no longer supervised"):
            vehicle.supervise(lambda status: seen.append(status.link_ok), lambda: len(seen) == 2)
    assert seen == [True, False]


def test_the_mission_is_not_started_again_after_ctrl_c(monkeypatch):
    with connected(monkeypatch, armed_heartbeat()) as (vehicle, _):
        sent = []
        monkeypatch.setattr(vehicle._link.mav, "command_long_send", lambda *command: sent.append(command))
        monkeypatch.setattr(Vehicle, "_receive", lambda *_: None)  # the radio loses every answer
        with pytest.raises(VehicleError, match="stopped"):
            vehicle.begin(lambda: len(sent) == 1)
        assert len(sent) == 1

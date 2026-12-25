import os
import pty
import socket
import threading
import time

import pytest
from pymavlink.dialects.v20 import ardupilotmega as mav

from swarm_survey.config import Drone
from swarm_survey.vehicle import Vehicle, VehicleError


def armed_heartbeat():
    sender = mav.MAVLink(None, srcSystem=1, srcComponent=1)
    return sender.heartbeat_encode(
        mav.MAV_TYPE_QUADROTOR, mav.MAV_AUTOPILOT_ARDUPILOTMEGA, mav.MAV_MODE_FLAG_SAFETY_ARMED, 0,
        mav.MAV_STATE_ACTIVE,
    ).pack(sender)


def supervise_for_a_second(vehicle):
    deadline = time.monotonic() + 1
    vehicle.supervise(should_stop=lambda: time.monotonic() > deadline)


def test_a_radio_on_a_serial_port_can_be_opened():
    _, port = pty.openpty()
    with pytest.raises(VehicleError, match="no heartbeat"):  # opened, but nobody answers
        Vehicle(Drone(1, os.ttyname(port), 57600, 21.6, 21.0), timeout_s=0.2)


def test_an_unplugged_radio_is_reported_for_its_drone(monkeypatch):
    monkeypatch.setattr(Vehicle, "_command", lambda self, *args: None)  # nobody acknowledges here
    radio, port = pty.openpty()
    threading.Timer(0.3, os.write, (radio, armed_heartbeat())).start()  # once the port is open
    with Vehicle(Drone(1, os.ttyname(port), 57600, 21.6, 21.0), timeout_s=3) as vehicle:
        os.close(radio)
        with pytest.raises(VehicleError, match="drone 1: connection lost"):
            supervise_for_a_second(vehicle)


def test_a_closed_network_connection_is_reported_without_flooding_the_screen(monkeypatch, capsys):
    monkeypatch.setattr(Vehicle, "_command", lambda self, *args: None)
    accepted = []

    def answer():
        accepted.append(server.accept()[0])
        accepted[0].sendall(armed_heartbeat())

    with socket.create_server(("127.0.0.1", 0)) as server:
        threading.Thread(target=answer).start()
        address = f"tcp:127.0.0.1:{server.getsockname()[1]}"
        with Vehicle(Drone(1, address, 57600, 21.6, 21.0), timeout_s=3) as vehicle:
            accepted[0].shutdown(socket.SHUT_WR)
            with pytest.raises(VehicleError, match="drone 1: connection lost"):
                supervise_for_a_second(vehicle)
    assert len(capsys.readouterr().out.splitlines()) <= 1

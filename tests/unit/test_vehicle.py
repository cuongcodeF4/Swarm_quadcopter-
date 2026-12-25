import os
import pty

import pytest

from swarm_survey.config import Drone
from swarm_survey.vehicle import Vehicle, VehicleError


def test_a_radio_on_a_serial_port_can_be_opened():
    _, port = pty.openpty()
    with pytest.raises(VehicleError, match="no heartbeat"):  # opened, but nobody answers
        Vehicle(Drone(1, os.ttyname(port), 57600, 21.6, 21.0), timeout_s=0.2)

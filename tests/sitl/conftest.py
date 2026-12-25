import math
import pathlib
import random
import socket
import subprocess
import time

import pytest
from pymavlink.dialects.v20 import ardupilotmega as mav

from swarm_survey import vehicle
from swarm_survey.config import Drone, Survey
from swarm_survey.geometry import LocalFrame

SITL = pathlib.Path(__file__).parents[2] / ".sitl"
SPEEDUP = 10
LAUNCH = (21.0037, 105.8410)
FRAME = LocalFrame(*LAUNCH)

SURVEY = Survey(
    name="sitl",
    area=[FRAME.to_latlon(x, y) for x, y in [(-60, 30), (60, 30), (60, 130), (-60, 130)]],
    launch=LAUNCH,
    altitude_m=25.0,
    speed_mps=5.0,
    line_spacing_m=25.0,
    max_altitude_m=120.0,
    max_flight_min=15.0,
)


@pytest.fixture(autouse=True)
def fast_heartbeat(monkeypatch):
    # The failsafe counts simulated seconds, which pass SPEEDUP times faster.
    monkeypatch.setattr(vehicle, "HEARTBEAT_S", 1.0 / SPEEDUP)


def free_port_block():
    """First of 10 free ports. Below 32768, where the system does not hand out ports itself."""
    while True:
        first = random.randrange(10000, 32000, 10)
        try:
            for port in range(first, first + 10):
                for kind in (socket.SOCK_STREAM, socket.SOCK_DGRAM):
                    with socket.socket(type=kind) as probe:
                        probe.bind(("127.0.0.1", port))
            return first
        except OSError:
            continue


@pytest.fixture
def sitl(tmp_path):
    """Start simulated drones: sitl(sysid, east_m=0) returns the Drone entry to connect to.

    settings are parameters that the drone still has from earlier use.
    """
    if not (SITL / "arducopter").exists():
        pytest.skip("simulator missing: run scripts/get_sitl.sh")
    running = []

    def start(sysid=1, east_m=0.0, settings=None):
        port = free_port_block()
        folder = tmp_path / f"drone{sysid}"
        folder.mkdir()
        lat, lon = FRAME.to_latlon(east_m, 0)
        earlier = folder / "earlier.parm"
        earlier.write_text("".join(f"{name} {value}\n" for name, value in (settings or {}).items()))
        log = open(folder / "sitl.log", "w")
        running.append(
            subprocess.Popen(
                [
                    SITL / "arducopter", "--model", "+", "--speedup", str(SPEEDUP), "--wipe",
                    "--sysid", str(sysid), "--base-port", str(port),
                    "--sim-port-in", str(port + 6), "--sim-port-out", str(port + 7),
                    "--rc-in-port", str(port + 8), "--irlock-port", str(port + 9),
                    "--home", f"{lat},{lon},10,0",
                    "--defaults", f"{SITL / 'copter.parm'},{earlier}",
                ],
                cwd=folder, stdout=log, stderr=subprocess.STDOUT,
            )
        )
        deadline = time.time() + 10
        while "Waiting for connection" not in (folder / "sitl.log").read_text():
            assert time.time() < deadline, (folder / "sitl.log").read_text()
            time.sleep(0.05)
        # The simulated drone has a 3S battery. Feeding it 6S voltage makes it unstable.
        return Drone(sysid, f"tcp:127.0.0.1:{port}", 57600, 12.0, 10.8, 10.5)

    yield start
    for process in running:
        process.kill()
        process.wait()


def metres_from_launch(lat, lon):
    return math.hypot(*FRAME.to_xy(lat, lon))


def take_off(vehicle):
    vehicle.get_ready(60)
    vehicle.arm()
    vehicle.begin()


def leave_on_board(vehicle, mission_type, command, x, y, radius=0.0):
    """Store one rally point or fence item on the drone, as another ground station would."""
    lat, lon = FRAME.to_latlon(x, y)
    vehicle._send.mission_count_send(*vehicle._target, 1, mission_type)
    vehicle._wait(("MISSION_REQUEST", "MISSION_REQUEST_INT"), 10, "item not requested")
    vehicle._send.mission_item_int_send(
        *vehicle._target, 0, mav.MAV_FRAME_GLOBAL_RELATIVE_ALT_INT, command, 0, 1,
        radius, 0, 0, 0, round(lat * 1e7), round(lon * 1e7), 25, mission_type,
    )
    assert vehicle._wait("MISSION_ACK", 10, "item not accepted").type == mav.MAV_MISSION_ACCEPTED

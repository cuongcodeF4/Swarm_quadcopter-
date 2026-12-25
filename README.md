# Swarm survey

Ground station tools for LiDAR terrain mapping with one or more ArduPilot drones.
You describe the area once; the tool splits it between the drones, writes each
drone its own mission and safety settings, reads them back, and supervises the flight.

The mission runs on the flight controller. If the ground station, the radio or the
onboard computer fails, the drone still comes home by itself.

**Status:** planning, upload and flight supervision work in the ArduPilot simulator.
Nothing here has flown on a real drone yet, and LiDAR recording is not written yet.

Architecture, hardware, safety and field instructions are in [docs/](docs/README.md).

## Layout

| Path | Content |
|---|---|
| `src/swarm_survey/planner.py` | Area to one back-and-forth route per drone |
| `src/swarm_survey/mission.py` | Route to MAVLink mission items and safety parameters |
| `src/swarm_survey/vehicle.py` | MAVLink link to one drone: check, upload, verify, start, supervise |
| `src/swarm_survey/config.py`, `geometry.py` | Configuration files, coordinates |
| `src/swarm_survey/cli.py` | The `swarm-survey` command |
| `config/` | Survey area and drone list |
| `tests/unit`, `tests/sitl` | Fast tests, and flights in the ArduPilot simulator |
| `legacy/` | The original MQTT project, kept for reference. Do not fly it: the Raspberry Pi version ignores emergency stop. |

## Setup

Python 3.11 or newer.

```bash
python3 -m venv .venv
.venv/bin/pip install -e ".[dev]"
```

## Use

Copy `config/survey.example.toml`, set your area and launch point, and list your
drones in `config/fleet.toml`.

```bash
.venv/bin/swarm-survey plan   my-field.toml config/fleet.toml   # show the routes, no drone needed
.venv/bin/swarm-survey upload my-field.toml config/fleet.toml   # write and check missions, do not start
.venv/bin/swarm-survey fly    my-field.toml config/fleet.toml   # upload, ask for confirmation, fly
```

Adding a drone is one more `[[drones]]` block; the area is then split again.

## Before flying

- **Flat ground only.** Heights are above the launch point, not above the terrain.
- **Flight controller:** ArduPilot Copter 4.7 or newer, calibrated, battery monitor working.
- **`upload` and `fly` change parameters on the drone:** return altitude, fence, and the
  radio, ground station and battery failsafes. Rally points on the drone are deleted.
  The list is `safety_params()` in `mission.py`.
- **Ctrl+C stops supervision, and the drones then return.** This relies on the drone no longer
  hearing a ground station. If Mission Planner is connected too, it keeps the mission going:
  use its RTL button or the radio control instead.
- Always have a pilot ready with a radio control for each drone.

## Tests

```bash
.venv/bin/pytest tests/unit     # under a second
./scripts/get_sitl.sh           # once: download the simulator (Linux x86_64)
./scripts/test.sh               # everything, about a minute
```

# Documentation

The [project README](../README.md) covers setup and the three commands. These documents
explain how the system works, how to fly it, and why it was built this way.

| Document | Read it to |
|---|---|
| [Architecture](architecture.md) | See the whole system, the software components and what happens during a flight |
| [Hardware](hardware.md) | See the drone's block diagram, its wiring and which parts are still open |
| [Mission and safety](mission-and-safety.md) | Understand the routes, the failsafes and the known risks |
| [MAVLink interface](mavlink.md) | Look up messages, commands and timeouts |
| [Configuration](configuration.md) | Fill in the survey and fleet files |
| [Flying several drones](several-drones.md) | See how drones are kept apart, and how to set them up |
| [Operations](operations.md) | Fly a survey, and handle errors in the field |
| [Requirements and tests](requirements.md) | Check what is required, and which test proves it |
| [Design decisions](decisions.md) | Learn why the main choices were made |
| [3D simulation](../sim/README.md) | Fly the mission in Gazebo and check the simulated LiDAR map |

For a visual version, open [technical-overview.html](drone_artifact/technical-overview.html) in a browser. It works offline.

## Status on 2026-12-25

| Part | Status |
|---|---|
| Planning, upload, read-back, flight supervision | Works in the ArduPilot simulator |
| LiDAR map of known hills | Works in the Gazebo simulator, with exact drone positions |
| Flight on a real drone | Not done yet |
| LiDAR and GNSS recording on the Raspberry Pi | Planned, no code yet |
| Parts still to choose | F9P board, base station or correction service, battery, radio control, telemetry radio |

**Before flying more than one drone, read the [known risks](mission-and-safety.md#known-risks).**
Then follow [Flying several drones](several-drones.md).

## Changing the diagrams

Diagrams inside the documents are Mermaid text and can be edited in place. The others are SVG
files in `diagrams/`, made from the sources in `diagrams/src/`:

- `*.architecture.json` are [Archify](https://github.com/tt-a1i/archify) files, exported as light SVG.
- `example_plan.py` draws `example-plan.svg` with the real planner. Run it again when the planner changes.

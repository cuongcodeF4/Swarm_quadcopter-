# Architecture

## Purpose

The system maps terrain with LiDAR, using one drone at first and about ten later. The operator
describes the area once. The ground station splits it between the drones, writes a mission and
safety settings to each one, checks them, and watches the flight.

## System overview

![System architecture](diagrams/system-architecture.svg)

Dashed purple lines are planned and have no code yet.

Three rules shape the design:

| Rule | What it means |
|---|---|
| **The mission runs on the flight controller** | The ground station uploads it and then only watches. A drone that loses the ground station, the radio or its payload still comes home |
| **Nothing counts as done until the drone confirms it** | Each setting and mission item is read back, and each command waits for its acknowledgement and for telemetry that proves the effect |
| **Drones do not talk to each other** | They are kept apart by the plan: separate blocks at survey height and a different transit altitude for each drone |

## Software components

![Software components](diagrams/software-components.svg)

Arrows show the data passed between modules. `geometry` is not drawn, because every module uses it.

| Module | Responsibility | Uses |
|---|---|---|
| [cli.py](../src/swarm_survey/cli.py) | The `swarm-survey` command, the confirmation, one thread per flying drone, the final report | `config`, `planner`, `vehicle`, `geometry` |
| [config.py](../src/swarm_survey/config.py) | Load both TOML files and refuse missing, unknown or impossible values | `geometry` |
| [planner.py](../src/swarm_survey/planner.py) | Turn the area into one route per drone, or refuse | `geometry` |
| [mission.py](../src/swarm_survey/mission.py) | Turn a route into mission items and safety parameters | `geometry`, `pymavlink` |
| [vehicle.py](../src/swarm_survey/vehicle.py) | All communication with one drone | `mission`, `geometry`, `pymavlink` |
| [geometry.py](../src/swarm_survey/geometry.py) | Convert between latitude/longitude and metres, distance, convexity | nothing |

`config`, `planner`, `mission` and `geometry` never open a connection, so their tests need no
simulator. Only `vehicle` sends or receives messages.

## Data model

```mermaid
classDiagram
    direction LR
    class Survey {
        name
        area : corners
        launch : lat, lon
        altitude_m
        speed_mps
        line_spacing_m
        max_altitude_m
        max_flight_min
    }
    class Drone {
        id
        connection
        baud
        battery_takeoff_volt
        battery_low_volt
        battery_critical_volt
    }
    class Route {
        waypoints
        altitude_m
        transit_altitude_m
        speed_mps
        length_m
        duration_s
    }
    class Item {
        command
        lat, lon, alt
        params
    }
    class Status {
        time_s
        lat, lon, height_m
        mode
        mission_item
        link_ok
    }
    class Result {
        completed
        lat, lon
        mode
    }
    Survey "1" --> "1..*" Route : plan()
    Route "1" --> "1" Drone : flown by
    Route "1" --> "7..*" Item : mission_items()
    Drone "1" --> "*" Status : reports in flight
    Drone "1" --> "1" Result : after landing
```

All of these are immutable. The changing state of a flight (mode, armed, current mission item)
lives only in `Vehicle`.

## The `fly` command

```mermaid
sequenceDiagram
    actor O as Operator
    participant C as cli
    participant P as planner
    participant V as vehicle
    participant F as Flight controller

    O->>C: swarm-survey fly
    C->>P: plan(survey, number of drones)
    P-->>C: one Route per drone
    loop each drone, one after the other
        C->>V: connect, prepare(route, survey)
        V->>F: check armed state, battery monitor, position
        V->>F: write safety parameters and mission
        F-->>V: same values read back
    end
    C->>V: get_ready() on all drones
    V->>F: GUIDED, then wait for the pre-arm checks
    C->>O: Propellers clear?
    O->>C: FLY
    C->>V: get_ready() again on all drones
    par each drone, in its own thread
        Note over C: wait until the drone before is in its lane
        C->>V: arm(), begin()
        V->>F: arm, start mission
        F-->>V: mode is AUTO
        loop until disarmed
            V->>F: heartbeat, every second
            F-->>V: position, mode, mission item
            V-->>C: status line
        end
        V-->>C: completed, landing position
    end
    C-->>O: result per drone, exit code
```

| Stage | If one drone fails |
|---|---|
| Before the confirmation | No drone starts |
| After the confirmation | The drones start one after another. The ones after the failed drone stay on the ground |
| In the air | The drones are independent |

`plan` stops after the first step and needs no drone. `upload` stops before the confirmation.

| Exit code | Meaning |
|---|---|
| 0 | The command succeeded. For `fly`: every drone finished its survey and landed at its landing point |
| 1 | An error, no confirmation, Ctrl+C, an unfinished survey, or a landing more than 5 m from the landing point |
| 2 | Wrong command line arguments |

## Limits

| Limit | Detail |
|---|---|
| **Flat ground only** | Heights are above the launch point. There is no terrain data |
| **Convex areas only** | Split an L-shaped field into two surveys |
| **No resume** | After an unfinished survey, the whole area is planned again |
| **No security on the link** | The tool does not use MAVLink signing, so anyone who can reach the link can command the drone. Use a private radio link or network |
| **One ground station computer** | It connects to every drone |

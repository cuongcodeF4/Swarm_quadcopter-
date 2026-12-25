# MAVLink interface

How [vehicle.py](../src/swarm_survey/vehicle.py) talks to one flight controller. It uses `pymavlink`
with the `ardupilotmega` message set.

## Addresses

| Side | System ID | Component ID |
|---|---|---|
| Ground station | 255 | 190 (the "mission planner" component) |
| Drone | `id` from `fleet.toml`, 1 to 254 | 1 (autopilot) |

Messages from any other address are ignored. `connection` accepts every `pymavlink` address, for
example `udpin:0.0.0.0:14550`, `tcp:127.0.0.1:5760` or `/dev/ttyUSB0`.

## Messages sent

| Message | Why |
|---|---|
| `HEARTBEAT` | Every second while the program waits for or reads messages. If it stops, the drone returns |
| `COMMAND_LONG` | All commands in the table below |
| `PARAM_REQUEST_READ`, `PARAM_SET` | Read and write safety settings |
| `MISSION_COUNT`, `MISSION_ITEM_INT` | Upload the mission |
| `MISSION_REQUEST_LIST`, `MISSION_REQUEST_INT`, `MISSION_ACK` | Read the mission back |
| The same messages with mission type `RALLY` | Write the landing point and read it back, with several drones |
| The same messages with mission type `FENCE` | Read the no-fly zones on board, then write them back with the allowed area |

| Command | When |
|---|---|
| `SET_MESSAGE_INTERVAL` | On connection: position 4 per second, mission item 2, system status 1 |
| `DO_SET_MODE` to `GUIDED` | Before the pre-arm checks, which then also require a position estimate |
| `DO_FENCE_ENABLE` | After the settings. If the fence was already on, the drone would ignore the new `FENCE_TYPE` until a restart |
| `COMPONENT_ARM_DISARM` | Arm a drone when it is its turn. Disarm it if that fails, or after Ctrl+C before take-off |
| `MISSION_START` | After arming |
| `RUN_PREARM_CHECKS` | After the change to `GUIDED`, and to collect the reasons when a drone will not arm |

After `MISSION_START` the program sends only heartbeats.

## Messages read

| Message | Used for |
|---|---|
| `HEARTBEAT` | Flight mode, armed or not |
| `GLOBAL_POSITION_INT` | Position, height, whether the link works |
| `MISSION_CURRENT` | Progress, survey complete |
| `SYS_STATUS` | Battery voltage, pre-arm checks passed |
| `STATUSTEXT` | The last five warnings since the latest command, added to error messages |
| `COMMAND_ACK`, `PARAM_VALUE`, `MISSION_*` | Replies |

## Upload and read-back

```mermaid
sequenceDiagram
    participant V as vehicle
    participant F as Flight controller
    loop each safety parameter
        V->>F: PARAM_REQUEST_READ (does it exist?)
        F-->>V: PARAM_VALUE
        V->>F: PARAM_SET
        F-->>V: PARAM_VALUE, compared with the plan
    end
    V->>F: MISSION_COUNT
    loop each item the drone asks for
        F->>V: MISSION_REQUEST or MISSION_REQUEST_INT
        V->>F: MISSION_ITEM_INT
    end
    F-->>V: MISSION_ACK (accepted)
    V->>F: MISSION_REQUEST_LIST
    F-->>V: MISSION_COUNT, compared with the plan
    loop each item
        V->>F: MISSION_REQUEST_INT
        F-->>V: MISSION_ITEM_INT, compared with the plan
    end
    V->>F: MISSION_ACK
```

Item 0 is not compared, because the autopilot sets it to its own home position.

## Timeouts

| Step | Wait | Attempts |
|---|---|---|
| First heartbeat | 10 s | 1 |
| GPS position | 60 s | 1 |
| Parameter read or write | 2 s | 3 |
| Command acknowledgement | 3 s | 3 |
| First message of the mission upload and of the read-back | 3 s | 3 |
| Each further step of the mission upload | 10 s | 1 |
| Mission item read-back | 2 s | 3 |
| Pre-arm checks | 60 s | 1 |
| Mode change or arming visible in the heartbeat | 5 s | 1 |
| Position during the flight, before `LINK LOST` is shown | 5 s | Keeps waiting |

When a step runs out of attempts, the program stops with a message that names the drone.

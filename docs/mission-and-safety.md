# Mission and safety

## From area to routes

![Example plan with three drones](diagrams/example-plan.svg)

The example area from `config/survey.example.toml` with three drones, drawn by the real planner.
On the right, heights are to scale and distances are not.

```mermaid
flowchart TD
    A[Area corners, launch point] --> B[For the direction of each edge:<br/>cut into parallel lines no further<br/>apart than line_spacing_m]
    B --> D{At least one line per drone<br/>in one direction?}
    D -- no --> X[Refuse the plan]
    D -- yes --> E[Give each drone a block of neighbouring lines,<br/>joined back and forth, and its own transit altitude]
    E --> G[Keep the direction and blocks<br/>that bring the last drone back first]
    G --> H{Below the ceiling and<br/>within max_flight_min?}
    H -- no --> X
    H -- yes --> R[One Route per drone]
```

- Transit altitude is the survey height + 10 m for drone 1, and 5 m more for each next drone.
  It must stay at least 5 m below `max_altitude_m`.
- With the example file the altitudes are 35, 40, 45 m and so on. The 120 m limit allows 17 drones,
  but its area has only 9 lines, so 9 drones at most.
- Flight time includes the way out and back, climbs, descents and 4 seconds per waypoint. In the simulator the real time
  was between 60 % and 100 % of the estimate.

## What is written to the drone

For a route with *n* waypoints (two per line):

| Item | Command | Height |
|---|---|---|
| 0 | Home, filled in by the autopilot | |
| 1 | Take off | Transit altitude |
| 2 | Set ground speed | |
| 3 | Fly to the first waypoint | Transit altitude |
| 4 to *n* + 3 | Survey waypoints | Survey height |
| *n* + 4 | Return to launch | Transit altitude, then land |

The survey counts as complete when the drone moves on to the last item.

## Flight states

```mermaid
stateDiagram-v2
    [*] --> Disarmed
    Disarmed --> GUIDED : mission on board
    GUIDED --> AUTO : all drones ready, FLY typed, all armed
    AUTO --> Landed : last item flown, home reached
    AUTO --> RTL : link lost, low battery or fence
    AUTO --> LAND : battery critical
    RTL --> LAND : battery critical
    RTL --> Landed : at the launch point
    LAND --> Landed : where it is
    Landed --> [*]
```

RTL is ArduPilot's "return to launch" mode, used after a failsafe. On a normal flight the return is
the last mission item, so the mode stays `AUTO` until landing. The safety pilot can take over in any state with the radio control.

## Failsafes

All of them run on the flight controller. `upload` and `fly` write these values and read them back.
The list is `safety_params()` in [mission.py](../src/swarm_survey/mission.py).

| Event | Reaction | Measured delay | Parameters |
|---|---|---|---|
| Ground station silent for 5 s | Return | 5.5 s | `FS_GCS_ENABLE` = 1, `FS_GCS_TIMEOUT` = 5, `MAV_GCS_SYSID` = 255 |
| Radio control lost | Return | 1.2 s | `FS_THR_ENABLE` = 1 |
| Battery low | Return | 10.5 s | `BATT_LOW_VOLT` from `fleet.toml`, `BATT_FS_LOW_ACT` = 2, `BATT_LOW_TIMER` = 10 |
| Battery critical | Land where it is | 10.3 s | `BATT_CRT_VOLT` from `fleet.toml`, `BATT_FS_CRT_ACT` = 1, `BATT_LOW_TIMER` = 10 |
| Too high, too far away, or across the border of a zone drawn on the drone | Return | 0.2 s | `FENCE_ENABLE` = 1, `FENCE_TYPE` = 7, `FENCE_ACTION` = 1 |
| Any pre-arm check fails | Does not arm | | `ARMING_SKIPCHK` = 0 |

The delays come from one simulator flight per event on 2026-12-25. For the fence, only the distance
limit was tried. ArduPilot waits about 10 seconds before it reacts to a low voltage, so set the two
voltages with that delay in mind.

Other values:

| Parameter | Value | Effect |
|---|---|---|
| `FENCE_ALT_MAX` | `max_altitude_m` | Highest altitude allowed by the fence |
| `FENCE_RADIUS` | Farthest waypoint + 40 m | Largest distance allowed by the fence |
| `RTL_ALT_M` | The drone's own transit altitude | Height of the return |
| `RTL_CONE_SLOPE` | 0 | Keeps that altitude even close to home |
| `RTL_ALT_FINAL_M` | 0 | Lands the drone after the return. Any other value would leave it hovering |
| `RALLY_TOTAL` | 0 | **Deletes the rally points on the drone**. Otherwise it could return to one of them instead of the launch point |
| `FS_OPTIONS` | 16 | A drone that a pilot is flying by hand does not return when the ground station goes silent. A drone flying its mission still does, which a simulator test proves |

No-fly zones and polygon fences that were drawn on the drone stay there and stay active. The planner does not
know them: a route through one is flown until the edge, then the drone returns.

## Checks before take-off

`prepare()` stops with an error in any of these cases:

| Check | Stops if |
|---|---|
| Armed state | The drone is already armed |
| Battery monitor | There is none |
| Battery voltage | It is more than 1.5 times `battery_low_volt`, for example because that was given per cell |
| GPS position | There is none within 60 seconds |
| Launch point | The drone is more than 30 m from the planned one |
| Read-back | A setting or mission item does not read back exactly as planned |

## Known risks

These were found on 2026-12-25. Only the second is fixed.

### 1. Climbing drones pass through each other's transit altitudes

Each drone has its own transit altitude, but it climbs and descends *through* the lower ones: above
the launch point, and above the first and last waypoint of its block. Nothing checks whether a
lower drone is crossing there at that moment.

A calculation over 36 rectangular layouts (2 to 4 drones, launch spots 6 m apart, launch point on
each side of the area) looked at how close one drone's transit line passes to another's climb or descent:

| Where | Closest distance, sideways |
|---|---|
| Above the launch spots | Less than 1 m |
| Above a block's first or last waypoint | Less than 1 m |

The second value was 8 m before the survey was split by flight time. Now 15 of the 36 layouts are below 10 m there, before it was 2.

These are distances between flight paths. A collision also needs both drones to be there at the same
time. In three simulator flights of the example with three drones, which now start together, the closest
was 6 m, side by side in the first climb. After the first 30 seconds it was at least 15 m.
That depended only on the layout and the timing. **Until this is fixed, fly only one drone at a time**, with one `[[drones]]` block in the fleet file.
Do not start two copies of the program instead: each would give its drone the same transit altitude.

### 2. Fixed: Ctrl+C did not stop a drone that was still waiting to arm

Ctrl+C before take-off now leaves every drone disarmed. The program may need up to a minute to end,
and propellers that already turn are stopped first. Keep people clear until the program has ended and
all propellers have stopped. To stop a drone at once, use its radio control.

### 3. Others

| Risk | What to do |
|---|---|
| Ground higher than the launch point, trees, masts | Use only on flat, open ground. Survey the site first |
| Mission Planner is connected at the same time, with the same ID (255) | Ctrl+C then does not bring the drones back. Use RTL in Mission Planner or the radio control |
| The link is lost and never comes back | The drone returns by itself, but the program keeps showing `LINK LOST`. Watch the drone land, then press Ctrl+C |
| "Battery critical" lands the drone where it is | Leave enough margin between the two voltages. Avoid areas over water or roads |
| Several drones launch from one place | The program does not check the distance between them. Mark a separate launch spot for each |
| The old project in `legacy/` | Do not fly it. Its Raspberry Pi version ignores emergency stop |

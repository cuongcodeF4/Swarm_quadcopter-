# Mission and safety

## From area to routes

![Example plan with three drones](diagrams/example-plan.svg)

The example area from `config/survey.example.toml` with three drones, drawn by the real planner.
On the right, heights are to scale and distances are not.

```mermaid
flowchart TD
    A[Area corners, launch point] --> B[Try the direction of each edge<br/>keep the one with the fewest lines]
    B --> C[Cut into parallel lines<br/>no further apart than line_spacing_m]
    C --> D{At least one line<br/>per drone?}
    D -- no --> X[Refuse the plan]
    D -- yes --> E[Give each drone a block of neighbouring lines<br/>longest block as short as possible]
    E --> F[Join the lines back and forth<br/>start at the corner nearest the launch point]
    F --> G[Give each drone its own transit altitude]
    G --> H{Below the ceiling and<br/>within max_flight_min?}
    H -- no --> X
    H -- yes --> R[One Route per drone]
```

- Transit altitude is the survey height + 10 m for drone 1, and 5 m more for each next drone.
  It must stay at least 5 m below `max_altitude_m`.
- With the example file the altitudes are 35, 40, 45 m and so on. The 120 m limit allows 17 drones,
  but its area has only 9 lines, so 9 drones at most.
- Flight time includes climbs, descents and 4 seconds per waypoint. In the simulator the real time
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
    Disarmed --> GUIDED : FLY typed, pre-arm checks pass
    GUIDED --> AUTO : armed, mission started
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
| Ground station silent for 5 s | Return | 5.5 s | `FS_GCS_ENABLE` = 1, `FS_GCS_TIMEOUT` = 5 |
| Radio control lost | Return | 1.2 s | `FS_THR_ENABLE` = 1 |
| Battery low | Return | 10.5 s | `BATT_LOW_VOLT` from `fleet.toml`, `BATT_FS_LOW_ACT` = 2 |
| Battery critical | Land where it is | 10.3 s | `BATT_CRT_VOLT` from `fleet.toml`, `BATT_FS_CRT_ACT` = 1 |
| Too high or too far away | Return | 0.2 s | `FENCE_ENABLE` = 1, `FENCE_TYPE` = 3, `FENCE_ACTION` = 1 |
| Any pre-arm check fails | Does not arm | | `ARMING_SKIPCHK` = 0 |

The delays come from one simulator flight per event on 2026-12-25. For the fence, only the distance
limit was tried. ArduPilot waits about 10 seconds before it reacts to a low voltage, so set the two
voltages with that delay in mind.

Other values:

- `FENCE_ALT_MAX` is `max_altitude_m`. `FENCE_RADIUS` is the farthest waypoint + 40 m.
- `RTL_ALT_M` is the drone's own transit altitude. `RTL_CONE_SLOPE` = 0 keeps that altitude even close to home.
- `FS_OPTIONS` = 16 means a drone that a pilot is flying by hand does not return when the ground station
  goes silent. A drone flying its mission still does, which a simulator test proves.

## Checks before take-off

`prepare()` stops with an error if the drone is already armed, has no battery monitor, has no GPS
position within 60 seconds, or is more than 30 m from the planned launch point. It also stops if a
setting or mission item does not read back exactly as planned.

## Known risks

These are open. The first two were found while writing this document on 2026-12-25.

### 1. Climbing drones pass through each other's transit altitudes

Each drone has its own transit altitude, but it climbs and descends *through* the lower ones: above
the launch point, and above the first and last waypoint of its block. Nothing checks whether a
lower drone is crossing there at that moment.

A calculation over 36 rectangular layouts (2 to 4 drones, launch spots 6 m apart, launch point on
each side of the area) looked at how close one drone's transit line passes to another's climb or descent:

| Where | Closest distance, sideways |
|---|---|
| Above the launch spots | Less than 1 m |
| Above a block's first or last waypoint | About 8 m |

These are distances between flight paths. A collision also needs both drones to be there at the same
time. In one simulator flight with three drones, starting about 12 seconds apart, the closest was 20 m.
That depended only on the timing. **Until this is fixed, fly only one drone at a time**, with one `[[drones]]` block in the fleet file.
Do not start two copies of the program instead: each would give its drone the same transit altitude.

### 2. Ctrl+C does not stop a drone that is still waiting to arm

`fly` waits up to 60 seconds for a drone's pre-arm checks. If you press Ctrl+C during that time and
the checks then pass, the drone still arms and starts its mission. It returns about 5 seconds later,
when the ground station failsafe triggers. This was confirmed by running `_fly()` with stand-in drones.

**Until this is fixed, keep people clear of every drone after Ctrl+C until the program has ended and
all propellers have stopped.** To stop a drone at once, use its radio control.

### 3. Others

| Risk | What to do |
|---|---|
| Ground higher than the launch point, trees, masts | Use only on flat, open ground. Survey the site first |
| Mission Planner is connected at the same time, with the same ID (255) | Ctrl+C then does not bring the drones back. Use RTL in Mission Planner or the radio control |
| The link is lost and never comes back | The drone returns by itself, but the program keeps showing `LINK LOST`. Watch the drone land, then press Ctrl+C |
| "Battery critical" lands the drone where it is | Leave enough margin between the two voltages. Avoid areas over water or roads |
| Several drones launch from one place | The program does not check the distance between them. Mark a separate launch spot for each |
| The old project in `legacy/` | Do not fly it. Its Raspberry Pi version ignores emergency stop |

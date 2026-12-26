# Configuration

Two TOML files describe a flight. Every setting is required, and an unknown name is an error, so a
typing mistake cannot silently fall back to a default.

## Survey file

Example: [survey.example.toml](../config/survey.example.toml). Copy it for each field.

| Setting | Unit | Meaning | Rule |
|---|---|---|---|
| `name` | | Name of the survey | |
| `area` | degrees | Corners as `[latitude, longitude]`, in order around the edge | At least 3, convex |
| `launch` | degrees | Where the drones take off. A single drone also lands there | Each drone must be within 30 m of it |
| `altitude_m` | m | Survey height above the launch point | At least 5 |
| `speed_mps` | m/s | Ground speed | More than 0, at most 20 |
| `line_spacing_m` | m | Largest distance between two lines | 1 to 200 |
| `max_altitude_m` | m | Altitude fence. Also check the legal limit where you fly | At least 5 m above the highest transit altitude |
| `max_flight_min` | min | Longest estimated flight per drone | Set it well below what the battery allows |

The lines are usually a little closer together than `line_spacing_m`, so that they fit the area evenly. Where an
edge is slanted, they can end outside the area, by at most half of `line_spacing_m`. Leave that much room.

## Fleet file

Example: [fleet.toml](../config/fleet.toml). Add one `[[drones]]` block per drone.

| Setting | Meaning | Rule |
|---|---|---|
| `id` | Drone number | 1 to 254, different for each drone, equal to `MAV_SYSID` on the flight controller |
| `connection` | Address of the drone | Different for each drone |
| `baud` | Serial speed | Required, but used only for serial ports |
| `battery_takeoff_volt` | The drone does not take off below this voltage, measured at rest | Above `battery_low_volt` |
| `battery_low_volt` | The drone returns below this voltage. For the whole battery, not per cell | Above `battery_critical_volt`. The measured voltage may be at most 1.5 times this value |
| `battery_critical_volt` | The drone lands below this voltage | More than 0 |

Blocks go to the drones in order of `id`: the lowest gets the first block and the lowest transit altitude.
Two drones with the same `connection` are refused.

The example voltages are for a 6S LiPo (4.0 V, 3.6 V and 3.5 V per cell). Change them for any other battery.

# Hardware

## Block diagram

![Hardware block diagram](diagrams/hardware-blocks.svg)

This is the intended design for one drone. It has not been assembled or measured yet. Dashed
purple lines belong to the planned payload.

## Parts

| Part | Choice | State | Role |
|---|---|---|---|
| Frame, motors, ESCs | Holybro X650 | Chosen | Carries everything |
| Flight controller | Holybro Pixhawk 6C, ArduPilot Copter 4.7 or newer | Chosen | Flies the mission and handles every failsafe |
| Flight GNSS | M10 | Chosen | Position for flying only |
| LiDAR | Livox Mid-360 | Chosen | Point cloud, with its own IMU |
| Survey GNSS | F9P class, RTK or PPK | Class chosen, board open | Accurate position for the map |
| Onboard computer | Raspberry Pi 5 | Chosen | Records LiDAR and GNSS |
| Power module | Holybro PM02 | Proposed, comes with the X650 kit | Powers the Pixhawk and measures the battery |
| Payload supply | 12 V and 5 V regulators, behind their own fuse | Open | Powers the LiDAR and the Raspberry Pi |
| Battery | 6S LiPo | Capacity and model open | The example thresholds in `fleet.toml` assume 6S |
| Telemetry radio, radio control, base station or correction service | | Open | |

## Connections

| From | To | Signal | Notes |
|---|---|---|---|
| M10 | Pixhawk `GPS1` | Serial | `SERIAL3` in ArduPilot |
| Telemetry radio | Pixhawk `TELEM1` | MAVLink | `SERIAL1`. The speed must match `baud` in `fleet.toml` |
| PM02 | Pixhawk power port | 5 V, battery voltage and current | Analog, so `BATT_MONITOR` = 4. `upload` refuses to continue if it is 0 |
| Mid-360 | Raspberry Pi 5 | Ethernet, 100BASE-TX | Points and IMU data |
| F9P | Mid-360, pin 8 | One pulse per second, 3.3 V | High for more than 1 µs |
| F9P | Mid-360, pin 10 | `GPRMC` text, 3.3 V serial | 9600 baud, 8 data bits, no parity. By default an F9P sends `GNRMC` at 38400 baud: set its main talker to `GP`, and the speed |
| F9P | Raspberry Pi 5 | Raw GNSS data | USB or serial, open |

The payload has no data link to the flight controller, so it cannot command the flight. It does share the flight
battery: without a fuse on its branch, a short circuit in the payload could bring the drone down.

## Limits that affect the choices

| Fact | Consequence |
|---|---|
| Mid-360 accepts 9 to 27 V and recommends 12 V. A full 6S battery is 25.2 V | Direct battery power leaves only 1.8 V for spikes. Use a 12 V regulator |
| Mid-360 uses 6.5 W on average, but 18 W for about 8 seconds at start-up below 35 °C | Size the 12 V regulator for at least 18 W |
| Raspberry Pi 5 needs 5 V, 5 A for full USB power | Without it, all USB ports together are limited to 600 mA |
| X650 take-off limit is 6300 g. The kit weighs 2000 g without battery | Payload is about 3.1 kg with a 10,000 mAh battery |
| Mid-360 weighs 265 g and measures 40 m at 10 % reflectivity | At 25 m height, dark ground is within reach up to about 31 m to each side |
| Mid-360 sees 360° around its axis, but only −7° to 52° along it | Do not point the dome straight down: at 25 m that leaves a blind circle of about 20 m radius. With the axis level, along the flight direction, it also sees straight down |

## To decide or check

| # | Topic | What to decide or check |
|---|---|---|
| 1 | **F9P board** | It must bring out both the pulse and `GPRMC` at 3.3 V, and also send raw data to the Raspberry Pi |
| 2 | **Corrections** | Own base station, or a network service (CORS) |
| 3 | **Battery** | Weigh the complete drone, then set the three voltage thresholds from the battery's data sheet |
| 4 | **Power module** | Check that the PM02 version is analog, and that its current rating covers full throttle |
| 5 | **Mounting** | Mount the LiDAR with its axis level (see above) and check the view for legs and propellers. Measure the offset between the F9P antenna and the LiDAR. The map needs it |
| 6 | **LiDAR line spacing** | The example's 25 m is not based on a LiDAR coverage calculation. In the [Gazebo simulation](../sim/README.md) it covered the whole test area at 25 m height, but the simulated LiDAR does not copy the Mid-360's own scan pattern |

## Sources

- Livox Mid-360: [specifications](https://www.livoxtech.com/mid-360/specs), and the user manual from the
  [downloads page](https://www.livoxtech.com/mid-360/downloads) for the connector, start-up power and time signals
- Pixhawk 6C: [ArduPilot documentation](https://ardupilot.org/copter/docs/common-holybro-pixhawk6C.html)
- X650: [Holybro documentation](https://docs.holybro.com/drone-development-kit/x650-development-kit/overview)
- Raspberry Pi 5: [USB power white paper](https://pip-assets.raspberrypi.com/categories/685-app-notes-guides-whitepapers/documents/RP-009856-WP-1-USB%20Power%20delivery%20on%20Raspberry%20Pi%205.pdf)

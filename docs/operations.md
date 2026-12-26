# Operations

For the operator and the safety pilots. **The system has only flown in a simulator.** Treat every
flight as a test flight, and read the [known risks](mission-and-safety.md#known-risks) first.

## Once per drone

- [ ] ArduPilot Copter 4.7 or newer installed, all sensors calibrated, radio control calibrated
- [ ] `MAV_SYSID` set to the drone's `id` in the fleet file
- [ ] Battery monitor set up, and its voltage compared with a multimeter
- [ ] Manual flight tested, including taking over from an automatic mode
- [ ] Returns by itself when the radio control is switched off, tested low and close

## At the desk

- [ ] Area is flat, open and free of obstacles up to the transit altitude
- [ ] Permission to fly there, and the height limit is respected
- [ ] Survey file filled in, and the plan looks right:

```bash
.venv/bin/swarm-survey plan my-field.toml config/fleet.toml
```

## In the field

1. Put the drone at the launch point. For more than one, follow [Flying several drones](several-drones.md).
2. Each pilot switches on the radio control and is ready to take over.
3. Connect the battery and wait for a GPS position.
4. Close Mission Planner, or keep in mind that Ctrl+C will then not bring the drone back.
5. Write and check the mission without starting it:

   ```bash
   .venv/bin/swarm-survey upload my-field.toml config/fleet.toml
   ```

   After this, the drone refuses to arm until a ground station is connected again. `fly` takes care of that.

6. Clear the area, then start:

   ```bash
   .venv/bin/swarm-survey fly my-field.toml config/fleet.toml
   ```

7. Check the plan on the screen again. Type `FLY` only when the propellers and landing places are clear.
8. Watch the drone, not only the screen. A status line appears at every mode change and every 10 seconds.
9. After landing, wait until the propellers stop, then disconnect the battery.

## Stopping a flight

| Situation | Action |
|---|---|
| Danger, now | **Take over with the radio control** |
| Bring it home calmly | RTL on the radio control |
| The radio control does not work | Ctrl+C. The drone returns after about 5 seconds, if no other ground station is connected |

Ctrl+C is the slowest way. Before take-off it leaves every drone disarmed, but the program may need
up to a minute to end.

## Messages

| Message | Cause | Action |
|---|---|---|
| `no heartbeat on ...` | Drone off, wrong address, or wrong `id` | Check power, `connection`, `baud` and `MAV_SYSID` |
| `cannot open ...` | Port missing or in use, or malformed address | Check the cable and `connection`, close other programs |
| `parameter ... not found` | ArduPilot older than 4.7 | Update the firmware |
| `BATT_MONITOR is 0` | Battery monitor not set up | Set it up on the flight controller |
| `battery has ... V, but battery_low_volt is ...` | Voltages in the fleet file are per cell, or for another battery | Correct the fleet file |
| `is ... m from the planned launch point` | Wrong survey file, or wrong place | Move the drone or correct `launch` |
| `no GPS position` | No satellites yet | Wait under open sky and try again |
| `not ready to arm`, `below minimum arming voltage` | Battery below `battery_takeoff_volt` | Charge or change the battery |
| `not ready to arm`, followed by other reasons | Pre-arm checks failed | Solve the listed reasons. Do not switch the checks off |
| `the allowed area that was on board has been replaced` | Normal after an earlier upload | If you drew a limit yourself, draw it again as a no-fly zone |
| `mission item ... differs from the plan` | Upload went wrong | Run `upload` again. Do not fly if it repeats |
| `needs ... minutes, limit is ...`, `needs at least ... minutes` | Area too large, or a wrong corner | Check the corners, use a smaller area |
| `would fly ... m apart` | Lines of two drones too close together | Use a larger `line_spacing_m` or fewer drones |
| `on its way out` | A drone would pass another lane too closely | Move the drone or `launch`, or use fewer drones |
| `was moved after the upload` | A drone stands more than 5 m from where it was | Leave the drones in place and run `fly` again |
| `is flown by its pilot` | A pilot took over a drone | Normal then. Drones that still wait stay on the ground |
| `not started` | The drone before it did not reach its lane, a warning, a pilot who took over, or Ctrl+C | Find the reason with the first drone |
| `WARNING: drone ... and drone ... are ... m apart` | One of them left its lane, or a GPS error | **Take over with the radio control** and fly them apart. If a drone crosses its fence, it switches to RTL: select your mode again to keep control. From then on no-fly zones do not stop the drone |
| `LINK LOST` | No position for 5 seconds | Watch the drone. It returns by itself |
| `connection lost` | Radio unplugged, or the network connection was closed | In flight: watch the drone, it returns by itself. The program no longer follows it |
| `NOT AT ITS LANDING POINT` | Landed more than 5 m from its landing point. For a single drone that is where it took off | Go to the printed position. Find the reason before the next flight |
| `survey NOT COMPLETE` | Returned early | Find the reason, then plan the rest as a new survey |

## After a flight

Keep the survey file, the program's output and the flight controller's log together. The program
does not save its output, so copy it from the terminal.

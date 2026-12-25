# Requirements and tests

Each requirement below is derived from what the code and its tests do today. "Simulator" means the
real ArduPilot firmware (4.7.3) flying a simulated drone. Nothing has been tested on a real drone.

## Planning

| ID | Requirement | Proof |
|---|---|---|
| P1 | Every point of the area is within half a line spacing of a survey line | `test_every_point_of_the_area_is_within_half_a_spacing_of_a_line` |
| P2 | Lines run in the direction that needs the fewest of them | `test_lines_run_along_the_long_side_to_minimise_turns` |
| P3 | Drones get separate, balanced blocks | `test_ten_drones_get_separate_balanced_strips` |
| P4 | Each drone has its own transit altitude | `test_each_drone_has_its_own_transit_altitude_above_the_survey_height` |
| P5 | A plan that is too long, too high or has too many drones is refused | `test_impossible_plans_are_refused` |
| P6 | Wrong configuration is refused with a clear message | `test_bad_survey_is_refused`, `test_bad_fleet_is_refused` |
| P7 | The estimated time covers the whole flight, not only the lines | `test_duration_covers_the_whole_flight_not_only_the_lines` |
| P8 | The route starts at the end nearest the launch point | `test_route_starts_at_the_end_nearest_the_launch_point` |

## Before the flight

| ID | Requirement | Proof |
|---|---|---|
| B1 | Every failsafe is switched on and fits the route | `test_safety_params_enable_every_failsafe_and_fit_the_route` |
| B2 | A drone far from the launch point is refused | Simulator: `test_mission_is_refused_away_from_the_planned_launch_point` |
| B3 | A different mission on board is detected | Simulator: `test_a_different_mission_on_board_is_detected` |
| B4 | A drone without a battery monitor is refused | Simulator: `test_battery_monitor_must_be_configured` |
| B5 | `upload` never starts a drone | Simulator: `test_upload_leaves_the_mission_on_the_drone_without_starting_it` |
| B6 | Nothing arms without the word `FLY` | Simulator: `test_nothing_is_armed_without_confirmation` |
| B7 | No drone starts if one cannot be prepared | Simulator: `test_no_drone_starts_if_one_is_unreachable` |
| B8 | The drone climbs to its transit altitude before moving sideways | `test_mission_climbs_to_transit_height_before_moving_and_ends_with_return` |
| B9 | An unknown setting or a wrong drone ID is reported | Simulator: `test_unknown_parameter_and_wrong_drone_id_are_reported` |

## In flight

| ID | Requirement | Proof |
|---|---|---|
| F1 | The drone passes within 3 m of each waypoint, holds height within 0.5 m and lands within 2 m of the launch point | Simulator: `test_whole_mission_is_flown_and_ends_at_the_launch_point` |
| F2 | Two drones fly at the same time | Simulator: `test_two_drones_fly_together` |
| F3 | The drone returns when the ground station goes silent | Simulator: `test_drone_returns_when_the_ground_station_goes_silent` |
| F4 | The drone returns on low battery | Simulator: `test_drone_returns_on_low_battery` |
| F5 | Ctrl+C in flight brings the drone home | Simulator: `test_ctrl_c_in_flight_brings_the_drone_home` |

## Not proven

| Gap | Why it matters |
|---|---|
| Drones keep a safe distance from each other for the whole flight | [Known risk 1](mission-and-safety.md#1-climbing-drones-pass-through-each-others-transit-altitudes). F2 checks only that both finish |
| Ctrl+C before take-off stops every drone | [Known risk 2](mission-and-safety.md#2-ctrlc-does-not-stop-a-drone-that-is-still-waiting-to-arm) |
| Radio control loss, fence and critical battery reactions | Each worked in one simulator flight on 2026-12-25, but no test in the suite covers them |
| Behaviour with a real radio link: delay, lost messages | The simulator uses a perfect local connection |
| Wind, real GPS errors, real battery | Needs flight tests |
| LiDAR recording, time sync and map accuracy | Not written yet, and no accuracy target has been set |

## Running the tests

| Command | What it runs | Time |
|---|---|---|
| `.venv/bin/pytest tests/unit` | 24 tests, no simulator | Under a second |
| `./scripts/get_sitl.sh` | Downloads the simulator, once, Linux x86_64 only | |
| `./scripts/test.sh` | All 37 tests, simulator tests side by side | About 30 seconds |

On 2026-12-25 all 37 tests passed at commit `2c919f7`. Without the simulator, the tests that need it are skipped, not failed.

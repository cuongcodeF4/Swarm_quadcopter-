# Requirements and tests

Each requirement below is derived from what the code and its tests do today. "Simulator" means the
real ArduPilot firmware (4.7.3) flying a simulated drone. Nothing has been tested on a real drone.

## Planning

| ID | Requirement | Proof |
|---|---|---|
| P1 | Every point of the area is within half a line spacing of a survey line | `test_every_point_of_the_area_is_within_half_a_spacing_of_a_line` |
| P2 | The blocks keep the longest flight short, counting the way out. Of the directions, the one where the last drone is collected first | `test_the_split_counts_the_way_out_and_not_only_the_lines`, `test_lines_run_along_the_long_side_to_minimise_turns` |
| P3 | Drones get separate blocks | `test_ten_drones_get_separate_strips` |
| P4 | Each drone has its own transit altitude | `test_each_drone_has_its_own_transit_altitude_above_the_survey_height`, `test_transit_altitudes_are_whole_metres` |
| P11 | Drones stay 10 m apart even if all return at once, at any moment | `test_drones_stay_apart_even_if_all_return_at_once` |
| P13 | A single drone lands where it took off | `test_a_single_drone_lands_where_it_took_off` |
| P14 | Several drones take off one after another and land at their own spots | `test_several_drones_take_off_one_after_another_and_land_at_their_own_spots` |
| P15 | Lanes closer than 10 m are refused | `test_lines_too_close_together_are_refused_for_several_drones` |
| P16 | A plan works for a row of drones in any direction and order | `test_a_plan_works_for_every_row_of_drones_at_the_launch_point` |
| P17 | The flight and every return stay inside the allowed area, and the areas of two lanes do not overlap | `test_the_flight_and_every_return_stay_inside_the_allowed_areas`, `test_the_allowed_areas_of_two_lanes_do_not_overlap` |
| P18 | A return during the way out stays 10 m away from the lanes in use | `test_a_return_during_the_way_out_stays_away_from_lanes_in_use` |
| P5 | A plan that is too long, too high or has too many drones is refused | `test_impossible_plans_are_refused`, `test_an_area_that_nobody_can_fly_is_refused_at_once`, `test_a_direction_that_takes_too_long_does_not_hide_one_that_fits`, `test_a_plan_that_is_only_too_long_says_so` |
| P6 | Wrong configuration is refused with a clear message | `test_bad_survey_is_refused`, `test_bad_fleet_is_refused`, `test_wrong_kinds_of_values_in_the_fleet_are_refused`, `test_two_drones_on_one_connection_are_refused`, `test_a_file_in_another_encoding_is_refused` |
| P7 | The estimated time covers the whole flight, not only the lines | `test_duration_covers_the_whole_flight_not_only_the_lines` |
| P8 | The route starts at the end nearest the launch point | `test_route_starts_at_the_end_nearest_the_launch_point` |
| P9 | The example survey and fleet files can be loaded as they are | `test_shipped_examples_load` |
| P10 | `plan` works without a drone | `test_plan_needs_no_drone` |
| P12 | Distances agree with the real earth within 0.7 % | `test_distances_agree_with_the_real_earth` |

## Before the flight

| ID | Requirement | Proof |
|---|---|---|
| B1 | Every failsafe is switched on and fits the route | `test_safety_params_enable_every_failsafe_and_fit_the_route` |
| B2 | A drone far from the launch point is refused | Simulator: `test_mission_is_refused_away_from_the_planned_launch_point` |
| B3 | A different mission on board is detected, and stops the preparation | Simulator: `test_a_different_mission_on_board_is_detected`, `test_a_waypoint_stored_in_another_place_is_refused`, `test_an_allowed_area_stored_in_another_place_is_refused` |
| B4 | A drone without a battery monitor, or with voltages meant for another battery, is refused | Simulator: `test_battery_monitor_must_be_configured`, `test_voltages_for_another_battery_are_refused` |
| B5 | `upload` never starts a drone | Simulator: `test_upload_leaves_the_mission_on_the_drone_without_starting_it` |
| B6 | Nothing arms without the word `FLY` | Simulator: `test_nothing_is_armed_without_confirmation` |
| B7 | No drone starts if one cannot be prepared | Simulator: `test_no_drone_starts_if_one_is_unreachable` |
| B8 | The drone climbs to its transit altitude before moving sideways | `test_mission_climbs_to_transit_height_before_moving_and_ends_with_return` |
| B9 | An unknown setting, a wrong drone ID, and a setting or mission that the drone refuses are reported | Simulator: `test_unknown_parameter_and_wrong_drone_id_are_reported`, `test_what_the_drone_refuses_is_reported`, `test_a_malformed_address_is_reported_for_its_drone` |
| B10 | No drone starts if one is not ready when `FLY` is typed | Simulator: `test_no_drone_is_armed_if_one_is_not_ready` |
| B11 | A drone stays on the ground if the one before it cannot arm, or if it loses its own connection | Simulator: `test_no_other_drone_takes_off_if_the_one_before_cannot_arm`, `test_a_waiting_drone_that_loses_its_connection_stays_on_the_ground` |
| B12 | Ctrl+C before take-off leaves every drone disarmed | Simulator: `test_ctrl_c_before_take_off_leaves_every_drone_disarmed`, `test_motors_do_not_start_after_ctrl_c` |
| B13 | A drone reported as ready can be armed, even right after it was switched on | Simulator: `test_ready_means_that_arming_works_even_right_after_boot` |
| B14 | A serial port, as used by a USB telemetry radio, can be opened | `test_a_radio_on_a_serial_port_can_be_opened` |
| B15 | An armed drone gets no new settings or mission | Simulator: `test_an_armed_drone_gets_no_new_mission` |
| B16 | The way out is checked from where the drones really stand | `test_a_drone_that_stands_too_far_from_the_launch_point_is_refused`, Simulator: `test_the_way_out_is_checked_from_where_the_drones_really_stand`, `test_a_drone_that_stands_away_from_the_launch_point_is_inside_its_allowed_area` |
| B17 | A request that the radio loses is sent again | Simulator: `test_a_request_that_the_radio_loses_is_sent_again` |
| B18 | A drone whose battery is not full enough does not take off | Simulator: `test_a_battery_that_is_not_full_enough_cannot_take_off` |
| B19 | The motors stop if the mission does not start, and a drone that did take off is followed | `test_motors_stop_if_the_mission_does_not_start`, `test_a_drone_that_took_off_without_telling_is_followed` |
| B20 | After a distance warning or a pilot take-over no further drone takes off | `test_no_further_drone_takes_off_after_a_warning_or_a_take_over`, `test_motors_do_not_start_if_there_was_a_warning_meanwhile`, `test_a_normal_flight_or_return_does_not_hold_the_others` |
| B21 | A drone that was moved after the upload is refused | `test_a_drone_that_was_moved_after_the_upload_is_refused` |
| B22 | Drones take off in the order of the plan, and a waiting one says whom it waits for | `test_drones_fly_in_the_order_of_the_plan`, `test_a_waiting_drone_says_whom_it_waits_for` |

## In flight

| ID | Requirement | Proof |
|---|---|---|
| F1 | The drone passes within 3 m of each waypoint, holds height within 0.5 m and lands within 2 m of the launch point | Simulator: `test_whole_mission_is_flown_and_ends_at_the_launch_point` |
| F2 | Two drones start 3 m apart, one after another, stay more than 10 m apart in the air, and land at their own spots | Simulator: `test_two_drones_fly_from_one_place_and_land_at_their_own_spots` |
| F3 | The drone returns when the ground station goes silent, also if it was set up for another ground station ID or to hover after the return | Simulator: `test_drone_returns_when_the_ground_station_goes_silent` |
| F4 | The drone returns on low battery, also if the battery failsafe timer was switched off | Simulator: `test_drone_returns_on_low_battery` |
| F5 | Ctrl+C in flight, pressed once or twice, brings the drone home | Simulator: `test_ctrl_c_in_flight_brings_the_drone_home`, `test_the_mission_is_not_started_again_after_ctrl_c` |
| F6 | The drone returns to the launch point, not to an old rally point | Simulator: `test_drone_returns_to_the_launch_point_and_not_to_an_old_rally_point` |
| F10 | All drones return to their own spots when the ground station stops | Simulator: `test_all_drones_return_to_their_own_spots_when_the_ground_station_stops` |
| F7 | The distance fence and a no-fly zone stored on the drone are active, also if the fence was already on with other limits | Simulator: `test_drone_returns_at_the_distance_fence`, `test_a_no_fly_zone_on_the_drone_stays_active` |
| F8 | An unplugged radio or a closed connection is reported for its drone | `test_an_unplugged_radio_is_reported_for_its_drone`, `test_a_closed_network_connection_is_reported_without_flooding_the_screen` |
| F9 | A landing more than 5 m from the take-off spot is reported | `test_a_drone_that_lands_somewhere_else_is_reported` |
| F11 | A survey counts as complete only after its last line, and the exit code is 0 only if every survey is complete | `test_a_survey_is_complete_only_after_its_last_line`, `test_the_exit_code_says_whether_every_survey_is_complete` |
| F12 | A silent link is shown as `LINK LOST` | `test_a_silent_link_is_reported_while_the_drone_flies`, `test_a_lost_link_is_shown`, `test_a_lost_link_is_shown_again_and_again` |
| F13 | Messages of another drone are ignored | `test_messages_of_another_drone_are_ignored` |
| F14 | A drone that leaves its lane returns to its landing point | Simulator: `test_a_drone_that_leaves_its_lane_returns_to_its_landing_point` |
| F15 | An upload replaces the allowed area and keeps no-fly zones | Simulator: `test_an_old_allowed_area_on_the_drone_is_replaced`, `test_a_no_fly_zone_is_kept_by_every_upload` |
| F16 | Two drones closer than 8 m cause a warning | `test_two_drones_that_come_close_cause_a_warning`, `test_the_warning_is_shown_during_the_flight`, `test_two_flights_share_what_they_know_about_positions` |
| F17 | A pilot who takes over can fly out of the lane | Simulator: `test_a_pilot_can_fly_out_of_the_lane` |

## 3D simulation and map check

These cover the code in [sim/](../sim/README.md) that records a simulated LiDAR in Gazebo and compares the
map with the known ground.

| ID | Requirement | Proof |
|---|---|---|
| S1 | The launch area is flat, and the hills stay below the survey height | `test_launch_area_is_flat_and_hills_stay_below_the_survey_height` |
| S2 | The 3D ground matches the height formula used for checking | `test_mesh_matches_the_height_function` |
| S3 | Each point is placed with the drone's pose at the moment of the scan | `test_points_are_placed_with_the_pose_at_the_moment_of_the_scan`, `test_quaternion_sign_does_not_matter` |
| S4 | The LiDAR axis points forward, so its circle sweeps across the flight line | `test_mount_is_read_from_the_drone_model` |
| S5 | The report gives the height error and the covered share of the area | `test_report_measures_height_error_and_coverage` |
| S6 | The map file holds every point | `test_ply_file_holds_every_point` |
| S7 | A recording without usable points ends with an explanation | `test_a_recording_without_a_map_is_explained` |

The Gazebo flight itself is started by hand and is not part of the test suite. `sim/README.md` reports one
complete flight that covered the whole 100 × 75 m area with about 6 cm RMS height error. **This is not the
accuracy of the real system:** the points use the drone's exact simulated position, without GNSS, attitude
or timing errors.

## Not proven

| Gap | Why it matters |
|---|---|
| Drones keep a safe distance with real GPS errors and wind | The simulator has almost no GPS error. See [Flying several drones](several-drones.md#not-covered) |
| Radio control loss, altitude fence and critical battery reactions | Each worked in one simulator flight on 2026-12-25, but no test in the suite covers them |
| Behaviour with a real radio link: delay, lost messages | The simulator uses a perfect local connection |
| Wind, real GPS errors, real battery | Needs flight tests |
| LiDAR recording on the Raspberry Pi, time sync and real map accuracy | Not written yet, and no accuracy target has been set. The Gazebo result above does not cover them |

## Running the tests

| Command | What it runs | Time |
|---|---|---|
| `.venv/bin/pytest tests/unit` | 289 tests, no simulator | A few seconds |
| `./scripts/get_sitl.sh` | Downloads the simulator, once, Linux x86_64 only | |
| `./scripts/test.sh` | All 333 tests, simulator tests side by side | About a minute |

On 2026-12-25 all 333 tests passed. Without the simulator, the tests that need it are skipped, not failed.

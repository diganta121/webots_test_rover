# Tests and simulator runs still to run (work/competition-ready)

Run one at a time; the PC ran out of memory on 2027-01-01.

| Change | Unit tests run | Still to run |
|---|---|---|
| everything on the branch | only the files named below | every tests/test_*.py (200+), compared with nav/realsense-explorer |
| position fixes, far-tag turn, heading flip | position_bugs, search, map_keep, tag_pairs, tag_heading, drift_faults, recovery | sim_missions (1 known failure), learned_map after the last core.py patch |
| auto-recovery | fail_recover, recovery* | Webots fault runs; ROS node kill test |
| rear camera process | rear_process, rear_camera, hardware | rover.sh build; on the bot |
| skip stop at tags (fresh_m) | tag_fresh, zone_mission | Webots: cycle time and dig position error with it on and off |
| backing to the dump | reverse_leg, native, explorer | test_nav2* ; Webots with mission.reverse_dump on, with and without Nav2 |
| long reverse only when sure | reverse_sure, safety_reverse, safety_sweep | Webots near craters with drift |
| dump jerk | dump_jerk, fsm | on the bot with sand |
| timing log | cycle_time, zone_time, zone_bank | read it in a Webots run |
| start lines (sources, old user settings) | start_lines, config_yaml | no_walls, terrain_attitude |
| final bot profile and preflight | final_bot, comp_preflight, config_yaml | ROS start with --comp --bot final |
| route trail after a big fix | route_trail_jump, terrain_hidden | Webots with a forced 1 m correction |
| distance scale step | distance_scale_step, zone_pose | Webots with a wrong wheel radius |
| camera mount step keeps floor values | cam_mount_checks, vo_scale_limit | self-test on the bot |
| dig / dump points from the dashboard | zone_points, gui_split | click through the page; on the bot |
| review fixes: rear camera, arm message | extra_failures, rear_process, hardware | unplug the rear camera and the arm board on the bot |
| review fixes: reverse budget, recovery hold, keep_alive, carried tags | review_recovery_reverse, review_fixes, reverse_leg, fail_recover, real_log_faults, webots_faults, tag_pairs | Webots doubt recovery |

Also not run: Webots with LiDAR + depth + both cameras, --no-walls, easy / easy2 / easy3 x 3 seeds; colcon build from a clean copy; Python 3.10
compile; ARM64 build. Known red: test_native supervisor hash (old); test_sim_missions does_not_give_up (no IMU).

Run singly on 2027-01-01 and passing: cam_mount_checks, zone_points, extra_failures, review_recovery_reverse, route_trail_jump, distance_scale_step,
vo_scale_limit, reverse_leg, fail_recover, hardware, rear_camera, zone_pose, review_fixes, start_lines, terrain_hidden, gui_split, arm.
test_recovery: not finished (stopped for low memory). The table rows above still list the runs as first planned.

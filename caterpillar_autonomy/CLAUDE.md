# Stack handover (short). Full text: `../docs/agents/STACK_DETAILS.md`

Goal, scoring and hard limits: `../AGENTS.md`. This file: what you must know before changing stack code. Module maps, architecture diagram, the whole
"where to change things" table, testing notes, history and open items are in STACK_DETAILS.md: search it for the module name, do not read it whole.

**In one paragraph.** One Python core (`autonomy/core.py: AutonomyCore.step`) turns a `SensorFrame` into a `DriveCommand`; adapters feed it from the rover,
Webots, the kinematic simulator or a recording. Order in a step: IMU, odometry (`_odometry`, `odomfuse.py`), pose filter, vision, SLAM / grid, depth and floor
map (`terrain/`), mission + navigator, **SafetySupervisor last**. Default navigation: Nav2 (`ros2_ws/`) drives on our floor map and our route
(`terrain/fastpath.py`, `route.py` in its own process), `ladder.py` when blocked. Config is one dict: `config/robot.yaml` -> profile -> `user_overrides.yaml` -> code.

## Frames and units (most bugs come from here)
- Internal: x right, **y up**, yaw CCW rad, metres. Robot: x forward, y left. Layout / display: y **down**, heading in degrees, 90 = down. Only `world.py`,
  `app.world_json`, `app.world_edit`, `tools/make_world.py` and the web page convert.
- `marker.normal_yaw` = the way the tag FACES. Camera pitch is **positive down**; the depth mount must equal the camera mount on a RealSense.
- IMU samples are in the sensor frame, `imu.mount_matrix` maps to the robot; gyro in rad/s. Time is `time.monotonic()` of the MEASUREMENT, never `time.time()`.

## Invariants (numbers are used in code and docs; details under the same number in STACK_DETAILS.md)
1. `SafetySupervisor.filter` is the last thing before the motors. Manual, E-STOP, dead link, stale required sensor, tilt = zero. One allowed exception: `pivot_clear` (first scan).
2. Any exception in the core stops the rover.
3. The motor firmware protocol is the owner's: do not change it.
4. Sensor-board protocol: change `.ino`, `delta2c.py` and `test_imu.py::ParseTests` together.
5. Tests never touch `user_overrides.yaml` or `data/`; use `tests/harness.py`, `tests/apprun.py`.
6. Broken files in `data/` never stop the start.
7. Every setting is in `config/robot.yaml` (commented, `CALIBRATE` = placeholder); live ones also in `app.PARAMS` / `TOGGLES`.
8. Log with `core.log` / `_event_once` for anything that can repeat.
9. Never more than `search.spin_cap_deg` of pivoting at one spot.
10. Marker memory feeds the search, never the pose filter.
11. Closed-loop turns use the guards in `turnguard.py`; calibration motions are announced and inside a budget.
12. `spin_cap_deg` never above 720.
13. The watchdog holds the rover for a stalled worker; adapters report heartbeats.
14. One camera model per core, changed in place; every pixel goes through `CameraModel.normalize`.
15. Pose filters share one API (`PoseEKF`, `PoseUKF`, `PosePF`, `FilterBank`); every measurement reaches every member.
16. Body radius comes from `OccupancyGrid.body_radius_m()` only; bump `grid.rev` when evidence changes; no gradient descent to the goal.
17. YOLO never blocks and never raises; results are moved to now.
18. Tests that build an `App` derive from `tests.IsolatedTest`.
19. Reverse at most 0.5 m; 2 m only while digging / dumping; up to 1.5 m only over ground the floor map measured in this run.
20. One judge for route and safety (`terrain/classes.py`); the safety map stays local and position-free.
21. A step needs one picture; seams between visits are no walls; far glimpses never close a way.
22. IMU and state have their own thread (`brain_fast`); the route planner has its own process. Keep heavy work off the control loop.
23. On hardware the floor map steers by default (owner 2026-12-25; `--floor-map record` = one run without), `odometry.fuse.steer` true. All UNVERIFIED on the rover.
24. No attitude is better than a wrong one: the floor map takes roll / pitch only from `terrain/attitude.py` (picture time, checked against gravity and gyro).
25. A RealSense has ONE mount (`realsense_mount`); depth keeps the cautious forward position 0 until `x_verified: true` (tape). New times in `aux`: add to `ros_io.shift_aux`.
26. Reversing up to `lanes.reverse_max_m` (2 m, owner 2026-12-25) only while the whole tail stays on the rover's own fresh track (`lanes.py`, odometry frame, never the arena position). Sensors behind, tilt stop and E-STOP still win. Elsewhere the old limits.

## Where to start
| Change | File |
|---|---|
| route, speed over ground, blocked way | `terrain/fastpath.py`, `terrain/route.py`, `ladder.py`, `explorer.py`, `ros2_ws/.../nav2_explorer.yaml` |
| floor map, classes, safety stop from terrain | `terrain/elevation.py`, `classes.py`, `runtime.py` |
| position | `core._odometry`, `odomfuse.py`, `vo.py`, `ekf.py` / `ukf.py`, `wall_fix.py` (rule conflict, see AGENTS.md) |
| mission, dig and dump cycles | `zone_run.py`, `mission.py` |
| states shown in the Behaviour tab | `fsm_spec.py` (`tests/test_fsm.py` fails until spec and code agree) |
| hardware | `adapters/hardware.py`, `scripts/rover.sh`, `profiles.hardware` in `robot.yaml` |
| simulator courses and scoring | `tools/zone_eval.py`, `tools/sim_queue.py` |

Tests: `python -m unittest tests.test_<file>` (the full suite is 157 files, about 1.5 h; run it file by file). New syntax must work on Python 3.10.

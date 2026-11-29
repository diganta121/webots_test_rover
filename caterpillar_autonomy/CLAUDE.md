# CLAUDE.md: handover for the next developer (human or AI)

Read README.md (what and why), USAGE.md (how) and CALIBRATION.md (calibration, measured accuracy) first; FLOW.md has the flow diagrams. This file is about working **on** the code: architecture,
conventions, invariants that must not break, where to change things, how to test, and what is still open.

## Project in one paragraph

Autonomy stack for a Caterpillar / Lunabotics-style rover (1.5 x 0.75 m class, skid steer, 1-DOF arm + dump) in a
9 x 5 m arena with three AprilTag markers, rocks and craters. A laptop runs the Python core; ESP32 boards do motors
(iBUS RC, `motor_esp32.ino`, owner's firmware, do not change its protocol), sensors (Delta2C-PRO LiDAR + BNO055,
`firmware/lidar_imu_esp32`). The same core runs against Webots and a kinematic simulator. The owner
tests mainly on the **physical rover**; the hardware profile is the default. They want behaviour easy to tweak live
(dashboard sliders and switches), steep trapezoidal ramps, ESP32-only hardware (no SmartElex), and a self-test /
calibration page. The rulebook forbids the BNO055 magnetometer.

## Architecture

```
            +-------------------- App (autonomy/app.py) ----------------------+
 adapters   |  tick(): frame = io.read_frame(); cmd = core.step(frame); io.apply(cmd)
 hardware/  |  owns: Config, AutonomyCore, RunLogger, SeriesBuffer, SelfTest,  |
 webots /   |  PatternRunner, AutoTuner, Dashboard (HTTP), memory autosave    |
 sim  ----> +--------------------------------------------------------------- +
 SensorFrame             AutonomyCore.step (autonomy/core.py)
   image, imu (ImuSample), wheels (4), lidar (LidarScan), depth (DepthFrame), mech, manual, link_ok, truth, aux
     -> ImuHeading / ImuMotion (whole IMU batch) -> odometry choice -> PoseUKF predict / yaw update
     -> VisionWorker (thread on hardware, inline in sim): TagDetector + GroundVO + VisualGyro
        results moved from capture time to now (PoseHistory) -> tag fixes (+IMU re-zero, SLAM priors),
        MarkerMemory, CoverageMap
     -> Slam (landmarks, scan match -> EKF.update_pose, keyframes, loop closure) -> OccupancyGrid
     -> DepthProcessor -> YoloManager -> ObstacleMap -> grid.blind
     -> Navigator (inside Mission) -> SafetySupervisor -> DriveCommand
```

* **One core, three front ends.** Anything that differs between hardware, Webots and the simulator belongs in an
  adapter (`adapters/hardware.py`, `adapters/webots_io.py`, `autonomy/sim/kinsim.py:SimIO`). Adapters implement
  `read_frame() apply(cmd) health() emergency_stop() close() rebind(cfg)`, optionally `world_changed(cfg)`,
  `raw_scan() raw_imu()`, and on hardware `connect_* / disconnect / sensor_cmd / list_ports / probe_cameras / pwm_to_slots`.
* **Config is one dict** (`load_config` -> `Cfg`, attribute access allowed). Order: `config/robot.yaml` -> profile
  overlay (`profiles.webots|hardware`) -> `user_overrides.yaml` (written by the dashboard, per profile) -> code
  overrides -> world injection (`inject_world` puts `markers`, `start_pose`, `tasks`, `sim.arena/obstacles/craters`
  into the internal frame) -> overrides again -> features from the stage + `features:` + `slam/depth/yolo/vo.enabled`.
  `cfg["_world"]` is the live `WorldMap` object.
* **Features**: `camera imu encoders ekf lidar mechanism motion` from the stage (0-6), plus `slam depth yolo vo`.
  Code must check `core.f[...]`, never the stage number.
* **Rebuild, not mutate**: stage / feature / flip changes call `App.rebuild()`, which saves memory, reloads config
  with the same overrides and makes a new core (IO stays connected; `core.close()` stops the old vision worker).
  Small live changes (sliders, Setup edits) mutate `cfg` in place; Setup edits then call `App.refresh_world()`.
* **Multi-rate (v4)**: camera thread, vision worker thread, serial reader threads and the control loop run at their
  own rates. Everything carries the time it was MEASURED (host `time.monotonic()` on hardware; the IMU board clock is
  mapped to it). Delayed results are moved to "now" with `core.hist` (odometry-frame `PoseHistory`), never applied as
  if they were current. In the simulator / Webots / tests the worker runs inline so runs stay deterministic.

**v5 additions (module map)**: `timing.py` (per-section windows, budgets), `linetap.py` (serial line ring buffer, used by `adapters/hardware.py` and the simulated panel), `mixer.py` ((v, w) -> PWM, shared by the hardware adapter and the simulated traffic panel), `narrate.py` (pure function: status pieces -> sentence + situation key), `fsm_spec.py` (static description of the two state machines + editable thresholds), `watchdog.py` (worker heartbeats), `turnguard.py` (closed-loop turn guards, `guarded_turn`), `overlay.py` (camera check overlay), `tools/bench_vision.py`, `bench_rates.py`, `webots_calib_check.py`, `sim_calib_check.py`. `App` owns the traffic tap for the simulators (`sim_tap`), `fsm_state / fsm_action`, `drive_route`, `set_control_hz`, `clear_override`.

## Frames and units (most bugs come from here)

* Internal: x right, **y up**, yaw CCW radians, metres. Robot frame: x forward, y left. Webots == internal (after
  `make_world.py`).
* Layout / display: y **down**, heading degrees with 90 = down. Only `world.py`, `app.world_json`, `app.world_edit`,
  `tools/make_world.py` and the web page deal with them. Display <-> internal is `(x, H - y)` and
  `yaw = atan2(-sin h, cos h)`.
* `marker.normal_yaw` = direction the tag **faces** (outward normal). Stand-off point = tag + normal * distance.
* LiDAR: `lidar.mirror` / `yaw_deg` / `x_m,y_m` turn sensor angles into the robot frame (Delta2C parser and Webots adapter).
* IMU: `ImuSample` is in the **sensor** frame; `ImuMount.R_rs` (from `imu.mount_matrix`) maps sensor -> robot. Gyro
  must be rad/s (`imu.gyro_scale`). `ImuHeading.raw` = mount-corrected yaw with `yaw_sign`; arbitrary zero;
  `world_yaw = raw + offset`, the offset is set from the start pose and re-zeroed by close tag fixes.
* Camera pitch is **positive down** everywhere (`camera.pitch_deg`, `depth.pitch_deg`). `camera.yaw_deg` is CCW +.
* Time: hardware uses `time.monotonic()` everywhere (frames, scans = time of the LAST point, IMU samples). Do not mix
  in `time.time()` for data stamps.

## Invariants (do not break)

1. **Safety outranks everything**: `SafetySupervisor.filter` is the last thing before `io.apply`. Manual (CH5), e-stop,
   dead link, stale LiDAR (when required) and tilt-stop always produce zero. Do not add a path that drives around it.
   The self-test / tuner raw PWM (`app.raw_pwm`) bypasses the mixer, not the e-stop (the dashboard e-stop cancels them).
2. **Any exception in the core stops the rover** (`core.step` catches, faults the mission, zeroes). Keep it that way.
3. The motor firmware protocol is the owner's: `HELLO,1 / DRIVE,seq,l,r / STOP,seq / PING`, CH5 > 1500 = manual.
4. The sensor-board protocol is documented at the top of `firmware/lidar_imu_esp32/lidar_imu_esp32.ino` and in
   `autonomy/delta2c.py`. If you change one, change the other and `tests/test_imu.py::ParseTests`.
5. Tests must not touch the user's `config/user_overrides.yaml` or `data/`: `tests/__init__.py` sets
   `CATERPILLAR_CONFIG_DIR` and `CATERPILLAR_DATA_DIR`; `tests/harness.test_overrides()` adds a temp memory dir,
   a clean arena and a matching start pose. New simulator tests should go through `run_mission` or `tests/apprun.SimApp`.
6. Persistence must never stop the rover from starting: corrupt `data/` files are logged and ignored.
7. Everything a user may want to change is in `config/robot.yaml` (commented, `CALIBRATE` marks placeholders) and,
   if useful live, in `app.PARAMS` / `app.TOGGLES` (that is all it takes to get a slider / switch).
8. Log through `core.log(msg, level, cat, **data)` (alias of `_event`); categories are listed in `autonomy/logger.py`.
   Use `_event_once(key, ...)` for anything that could repeat every cycle.
9. **Spin limit**: the navigator never pivots more than `search.spin_cap_deg` (720) at one spot (`SpinGuard`); over it,
   turns are wide arcs. Do not add a search state that turns on the spot without going through `Navigator.step`.
10. Marker memory feeds the SEARCH only, never the pose filter (that would be a self-reinforcing loop).
11. **Closed-loop turns are guarded** (`turnguard.py`): a measured rotation with the wrong sign (> 10 deg) stops and faults ("turn sign mismatch"), the total rotation of one requested turn never exceeds |goal| + 45 deg, the stop is early by the stop lag. Any new code that turns by `remaining = goal - turned` must use these guards (navigator: `_turn_bad`, `_pivot_watch`; calibration: `guarded_turn`). Calibration motions are announced, small and inside a declared budget (`autotune.motion_budget`, enforced in `AutoTuner.now()`).
12. `search.spin_cap_deg` can never exceed 720: clamped in `load_config`, `App.set_param`, `SpinGuard.set_limits` (applied live every tick) and the Behaviour API.
13. The worker watchdog (`core._watch`) holds the rover via `safety.hold` and faults the mission for a critical stalled worker; adapters report heartbeats in `frame.aux["beats"]` (`{name: age_s}`), only for pieces that were alive.
14. There is ONE camera model per core (`core.cam`, `vision.CameraModel`). It is changed in place (`copy_from`, `resize_to`, bumping `rev`); scaled copies (ground VO, camera gyro) re-sync on `rev`. Every pixel -> ray conversion goes through `CameraModel.normalize` (removes distortion); never compute a focal length from a hard-coded FOV. The simulator may render a different camera (`sim.camera_true`) to test calibrations.

## Where to change things

| Want | Place |
|---|---|
| search strategy | `Navigator._new_search` / `_search` / `_recover` / `_plan_spot` (navigator.py), `explore.SearchPlanner`, `config search.* explore.*` |
| pose filter | `ukf.PoseUKF` (default) / `ekf.PoseEKF`, `config ekf.kind` |
| per-section timing / rates | `core._tic/_toc` -> `status.timing`; `runtime.control_hz`; `vision.quad_decimate / nthreads` |
| approach control | `Navigator._approach` (PID on bearing, D on measured yaw rate) |
| avoidance / planner | `Navigator._plan_avoid/_avoid`, `lidar_proc.astar`, `PathFollower` |
| mission sequence | `mission.py` (`_build_plan`, `step`) |
| which odometry drives the filter | `AutonomyCore._odometry` |
| slip / stall / tilt logic | `imu_motion.py` |
| SLAM acceptance / weighting | `slam.py`, `config slam.*` |
| new sensor | adapter field in `SensorFrame` -> processing module -> `core._step` hook -> `status` -> `app.flatten_status` (graphs) -> `web/app.js` |
| new self-test step | add to `SelfTest.STEPS` and write `t_<id>(self, s)` returning `(status, message[, data])`; use `self.ask`, `self.fix`, `self.sleep`, `self.now` (loop time) |
| new tuner experiment | `autotune.EXPERIMENTS`, `DEFAULTS`, method `x_<id>(self, r)`; propose with `self.propose(path, value)` |
| new dashboard slider / switch | `app.PARAMS` / `app.TOGGLES` |
| new graph signal | `app.flatten_status` |
| new timing section | `core._toc("name")` (laps add up per tick); budget share in `timing.BUDGET_SHARE` |
| mission step kind / field | `mission.STEP_KINDS / STEP_FIELDS`, `validate_plan`, `_enter_step`; the Behaviour editor reads the fields from the API |
| navigator threshold shown in the Behaviour tab | `fsm_spec.NAV_PARAMS` (range-checked) and the edge's `params` |
| waypoints / routes | `world.py` (`add_waypoint`, `routes`), `app.world_edit`, `Mission._begin_wp / _after_arrival`, `Navigator.begin(point_tol, pass_through)` |
| serial traffic tap | `LineLink.tap` in `adapters/hardware.py`; simulated lines in `App._sim_line` |
| camera calibration | `selftest.t_cam_focal / t_vo_scale / t_camera`; the overlay in `overlay.py` |

## Testing

`python -m unittest discover -s tests` (199 tests, about 9-10 minutes; `tests/test_arena.py` is the slow part; last full run: 2 known failures, `test_does_not_give_up_and_sit_when_the_tag_is_hidden_then_visible_again` (0.35 vs < 0.35) and the flaky `test_imu_mount_calibration_on_a_rotated_imu`; `test_slam_crosses_the_arena...` and `test_without_depth_or_yolo...` are flaky too). Each test file runs on
its own; the table in USAGE.md section 13 lists them. Useful helpers: `tests/harness.py` (`run_mission`,
`front_of_cfg`, `test_overrides`), `tests/apprun.py` (`SimApp`: whole App + background sim loop at N x speed),
`tests/fakes.py` (fake motor firmware). The self-test and tuner have `auto_answer` for tests.

The simulator is deliberately simple: no rocks in the camera image (simulated YOLO uses ground truth instead),
sand is a few gain / slip factors, the IMU vibration is Gaussian. Do not tune real-rover numbers in it.

## History (why things are the way they are)

* v5: observability (narrative, command chain, ESP traffic, timing graphs), editable mission plan + Behaviour tab, waypoints and routes, 30 fps vision budget (bench: vision job p95 38.9 -> 23.4 ms), control loop 20-200 Hz selectable with a Windows timer boost, one camera model + focal-length calibration without a chessboard (a zoomed webcam was being "fixed" through `vision.tag_size_m`), calibrations measured in Webots and the simulator, turn guards (found on the rover: the closed-loop turn had no sign check, so a swapped / inverted turn spun until a time-out), motion budgets for every calibration, worker watchdog, pivot stall abort, search time budget.

* v1 (staged build from the critical review): 3-state EKF instead of the handover's UKF, single-pass tag detection with
  fallback passes only on a miss, CH5 per firmware, LiDAR bandwidth check, GPIO12 warning, mechanism `LIMITS_CONFIRMED` gate.
* v2 (this round): rulebook arena + Setup editor + flips; continuous one-direction search with map aiming, frame-rate
  cap, retrace and recovery (the old stepped +/- sweep was slow and could skip the tag); persistent memory; BNO055 sensor
  firmware (IMUPLUS, hot-plug, LiDAR-only fallback) with mount calibration and IMU motion state; SLAM with prior map,
  landmarks, pose graph and loop closure; YOLO, depth and VO; pattern test; auto-tuner; graphs and a much longer log;
  Connections tab; part runner; Webots world generator.
* Fixed during v2: re-initialising the pose from far tags (now only < 3 m), avoidance deadlock at a rock corner (no
  corner cutting + back-off), pose-less AVOID crash, slip false positives (persistence), VO "tracking" sensor noise on a
  featureless floor (texture check), simulated craters being infinite planes (now pits with walls), YOLO range
  explosion near the horizon (min depression).

## Open items / known limits

* v5 is verified in the simulator and (calibration steps, `turn_check`) in headless Webots; the rover-side pieces (LineTap on real serial links, watchdog heartbeats, webcam exposure / backend, Windows timer) are covered by fake-link tests and the benchmarks on a Windows laptop but not yet by a rover run. First checks on the rover: Connections tab traffic panel (TX/RX rates, ACK age), `Turn direction and size`, `Camera focal length` (measure the printed tag first: the user's `vision.tag_size_m` 0.2683 is probably a compensation for the wrong FOV), the Timing table at 50 Hz.
* B2 (tag-following blend, inner gyro yaw-rate loop, single ramp stage, doubtful marker state, layout-vs-learned warning, PWM-to-speed tables, detection-rate calibration, calibration report page / Start blocking on placeholders, per-frame trace + replay, local/global map split) is NOT done.
* The IMU mount calibration is ~8-10 degrees off in the simulator at the control rate (one IMU sample per control step); the known flaky test `test_imu_mount_calibration_on_a_rotated_imu`. On the rover the 100 Hz batch is used by the motion state, not by the mount push.
* `cam_intrinsics` (chessboard) was not verified in Webots / the simulator (no chessboard in either world).
* Webots: the headless render is dim (tag decision margin ~24 vs the 25 gate): `tools/webots_calib_check.py` lowers `vision.min_decision_margin` for its runs; the tag boards sit ~0.24 m in front of their pole position, so tape distances must be measured to the board plane.

* v4 (speed / search / UKF) is verified in the simulator only. On the rover check first: camera really delivers 1280x720
  (the problems list says if not), `status.timing` / `vworker.ms`, IMU rate ~100 Hz in the health panel.
* Baseline before v4 already had 2 failing tests (test_arena SLAM crossing, test_sim_missions stalled wheel).

* **Hardware not verified**: both new ESP32 sketches are uncompiled; BNO055 gyro units depend on the Adafruit library
  version (the Gyro units self-test step checks); RealSense code untested on a device; no YOLO model exists yet.
* **Tag positions** in `config/arena.yaml` are placeholders; the rulebook gives zones, not tag poses.
* The sand-collection index is a heuristic until calibrated with weighed passes.
* Encoders on hardware need an `ENC,ts,fl,fr,rl,rr` feed (counts) and `encoders.counts_per_rev`.
* Loop closure searches only the last 6 candidate keyframes near the new one; fine for this arena size.
* SLAM keeps every keyframe's points in memory (about 140 points each); a very long run (> 2000 keyframes) would want pruning.
* Webots craters are visual only (no physical holes); the kinematic simulator counts "crater falls" instead.
* Dashboard has no authentication: keep `dashboard.host` at 127.0.0.1 unless on a trusted network.

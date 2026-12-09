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

**Behaviour tab design (v5.1)**: the navigator is in exactly ONE node at any time: `Navigator.node()` (the approach / end `mode`, `START` right after `begin()`, or the search sub-state `self.search["state"]`: RETRACE, SEARCH_AIM, SEARCH_DWELL, SEARCH_SWEEP, SEARCH_TURN, `MOVE_TURN`, RECOVER_MOVE, `GOTO_SPOT`). Every change is written to `core.timeline` (`timeline.Timeline`, ring of 200, entries `seq, t, which nav|mission, frm, to, why`) AT THE PLACE where it happens: the navigator uses `_go` / `_sub` (they call `_sync(why)`), the mission `_set` / `_to`; a change nobody annotated is still caught by the sync at the end of `Navigator.step` and shows as "(change not annotated ...)", which the tests reject. `fsm_spec.py` holds the nodes, their one-line explanations, the edges (conditions + config thresholds; an edge may name lists and the groups `@ANY @SEARCH @APPROACH`; `expand()` makes the pairs) and the approach flow; `resolve(which, frm, to)` says which edge explains a recorded change (the mission goes through the virtual node ENTER_STEP). `/api/fsm?since=&epoch=` returns the entries after the cursor (+ `edges`; empty = a jump) and `live.nav` = `Navigator.live()` gauges; the page (`web/app.js`, `B.*`) queues new entries and replays the highlight through each, in order. `tests/test_fsm.py::SpecCompletenessTests` parses navigator.py / mission.py (constants, string states, every `_go` / `_sub` / `mode =` target) and fails when the spec lacks a state or an edge into it; `TimelineSimTests` runs a hidden-tag search and checks that consecutive entries chain and every pair is an edge. `approach.hold_s` also defines VISUAL: the tag seen in this frame or within hold_s (no VISUAL / BLIND / MAP flicker at the camera rate).

**v5 additions (module map)**: `timing.py` (per-section windows, budgets), `linetap.py` (serial line ring buffer, used by `adapters/hardware.py` and the simulated panel), `mixer.py` ((v, w) -> PWM, shared by the hardware adapter and the simulated traffic panel), `narrate.py` (pure function: status pieces -> sentence + situation key), `fsm_spec.py` (static description of the two state machines + editable thresholds), `watchdog.py` (worker heartbeats), `turnguard.py` (closed-loop turn guards, `guarded_turn`), `overlay.py` (camera check overlay), `tools/bench_vision.py`, `bench_rates.py`, `webots_calib_check.py`, `sim_calib_check.py`. `App` owns the traffic tap for the simulators (`sim_tap`), `fsm_state / fsm_action`, `drive_route`, `set_control_hz`, `clear_override`.

**A11 additions (vision models, multi-pass tags, zones; module map)**: `yolo.py` is now MANY models: `Spec` (live view of one model's settings: the first model `rocks` is `yolo.*`, the others `yolo.models.<name>`), `ModelRunner` (one thread per model: lazy load, latest-job-wins, own `every_s` / `conf` / `enabled` / device / `imgsz` / `imgsz_cpu`), `SimRunner` (the simulated detector; with `backend: sim` ONLY this runs), `map_class` (class name -> `rock | crater | obstacle | label | unknown | ignore`; `"*"` wildcard, `unknown` policy `obstacle_in_path`), `YoloManager` (`submit` = rate check + hand-over, `poll` pops finished results one by one, `integrate(p, fov, pose=now, delta=hist.delta(p["t"]))` moves a result from capture time to now exactly like a tag sighting, `models_status()` / `problems()` for the health panel). `ObstacleMap` items may carry `label` and `dyn` (people: expire after `yolo.dynamic_ttl_s`, never saved); `mark_missed(only_src=...)` so one model never judges another's landmarks. The core keeps ONE safety extra per model (`yolo:<name>`). `zones.py`: `ZoneMap` (zone + confidence from the pose std, flips applied) and `PoseCheck` (tag expected-vs-seen, tag position against the pose BEFORE the fix, LiDAR vs the arena walls; advisory "pose doubtful", never drives); `narrate.narrate_context` appends zone / pose doubt / seen objects to the narrative text without changing its key. `vision.py`: `vision.pass_mode: all | fallback`, `merge_detections` (best margin, lowest error within 10 %, `passes` = agreement), `TagDetector._search` (single pass or `_detect_multi` on a thread pool, one detector object PER PASS: a pupil detector is not shareable between threads), `pass_report()`. `dashboard.camera_jpeg` renders the camera view at most `dashboard.overlay_hz` times a second for all browsers (never in the vision / control path). Weights + licences: `models/README.md`. `GroundProjector._project_cut`: a box whose bottom is in the last `yolo.cut_frac` of the image has no visible floor contact; it is placed by its width (2 x nominal_r), capped at the nearest visible floor, `Detection.cut` / `disc.cut` set (never project the cut edge: that reads far too far). `tools/vision_accuracy.py` measures tag / object distances on rendered images and calibrates the pitch from a photo.

**v6 additions (PLAN_v6.md; module map)**: `hostinfo.py` (which computer: `info()`, `host_name()`, `overlay()` = `platforms.<name>` of robot.yaml, applied by `load_config` for the hardware profile only, after the profile and BEFORE user_overrides; `platform.force` / `auto` may be set in any layer), `recorder.py` (`Recorder` writer thread + bounded queue: `add()` never blocks; `RecordingReader`), `adapters/replay_io.py` + `tools/replay.py` + `main_replay.py`, `runlog.py` (`Run`: parses world / sample / event lines, `activity()`, `summary()`; used by `tools/plot_run.py` and the dashboard `/api/runs`, `/api/run`, `/api/run.png` (basename only: no path traversal), `web/runs.js`), `core.world_snapshot / log_world` (first line of every run log and after Setup edits), `status.trace` (node, goal, plan), `App.FILTER_PRESETS / FILTER_KINDS` (the particle filter stays in filters.py for the API invariant but is no longer offered), `yolo.fp16_kwargs / tensorrt_engine`, `HardwareCamera` backends `v4l2 | gstreamer` (`GST_CSI`), `tools/make_world.py flat_node / replace_markers` (flat Webots tags; `webots_calib_check.Webots(flat_tags=True)`), `tools/filter_eval.py`. Python 3.10 is a hard requirement (Jetson): `tests/test_hostinfo.py` fails on newer syntax.

**A12 / A13 additions (potential-field map, filter bank; module map)**: `potential.py` (`PotentialField` of an `OccupancyGrid`, reached by `grid.field()`, cached on `grid.rev`): distance transform -> lethal mask (the old inflation) + repulsive potential; `grid.inflated()` returns the lethal mask when `lidar.map_mode == "potential"` (the old dilation otherwise), `lidar_proc.astar` multiplies the step cost with `field.cost_map()`, `_prune` refuses shortcuts that cost more than the route they replace, `PathFollower._steer_away` adds the repulsive heading term; the dashboard `_paint_field` draws it. `filters.py`: `PosePF` (same API as `PoseEKF`), `FilterBank` (what `core.ekf` is when `ekf.mode != single` or `kind == pf`: every update fans out to all members, reads come from the output = head / fused; `configure()` live, `status()`, `apply_calibration()`), `FilterCalibrator` (tag fix vs each member BEFORE the update: error, NIS, verdict, suggested `ekf.noise_scale.<name>`); `ukf.make_pose_filter(cfg, log)` returns the plain filter in the default config (zero overhead, old tests unchanged); `core.apply_filter_config()` swaps live and keeps the estimate; `App.filters_state / filters_action` and `GET/POST /api/filters`; `selftest.t_filter_cal` (tag scatter -> `ekf.tag_sigma_*`); `tools/bench_filters.py`.

**v9 rover-day additions**: `tools/rover_preflight.py` (read-only GO / NO-GO; writes ONLY `preflight.identify_line` = `HELLO,1` to a board, refuses any first word but HELLO / IDENT?, never uses `MotorEsp32` / `HardwareIO`; thresholds in the `preflight:` block of robot.yaml; tests `tests/test_rover_preflight.py`), `autonomy/cli_overrides.py` (the config flags shared by `main_real.py` and the preflight, `--mode debug|competition`), `main_real.startup_banner`. `load_config(stage=N)` now applies the explicit stage AFTER `user_overrides.yaml` (a saved `stage: 6` used to beat `--stage 0`). ROVER_DAY.md is written from this code: change a flag or an output line and update it in the same commit.

**calib-lab branch (CALIB_LAB.md, FINDINGS_FUZZ.md, RL_NOTES.md; module map)**: `extrinsics.py` (camera mount from a tag pattern: `solve_mount`, `pattern_tags`, conventions `R = Rz(yaw) Ry(pitch +down) Rx(roll) R0`), self-test step `cam_mount` + `calib_pattern` in robot.yaml, `tools/calib_lab.py` (Webots lab: chessboards + tag pattern, teleported poses, truth comparison), `tools/fuzz_core.py` (seeded random missions with faults, invariants I1-I7, `--replay N`), `tools/fuzz_api.py` (App + garbage settings + next-start check). Core: `AutonomyCore._sanitize` (non-finite / impossible sensor input = missing, never used), `EncoderHealth.opposite` (IMU vs encoders turning opposite ways for 2 s -> mission FAULT), `app.check_value` + `config._sanitize_user` (garbage settings refused / dropped at load), `run_forever` survives a tick exception (zero command, `tick_errors`), `LineLink` survives a handler exception. Arena edge (2026: acrylic walls, raised platform, spectators; USAGE.md 19): `arena_edge.py` (`ArenaEdge.fence_points` = virtual layout walls for the safety corridor as the extra `fence`, points inside the robot length moved to just beyond the bumper; `inside_robot` = outside filter for LiDAR (walls: acrylic) and YOLO (always; `person` within `people_band_m` inside the walls = outside)), `DepthResult.edges` (platform drop-off, placed where the ray crosses the floor height; safety extra `edge`), simulator `sim.walls / acrylic_reflect / platform_h_m / spectators` (own random stream `erng`: old seeded runs unchanged), `fuzz_core --gen 2` (random motion). `PoseGraph.optimize` is vectorised + sparse (`optimize_reference` = the old loop, tests compare them); `slam.loop_budget_ms`.

**ai-vlm branch (AI_RESULTS.md, PLAN_AI.md)**: `autonomy/ai/` = `backends.py` (Ollama / Florence / Mock, never raise; Qwen boxes are 0..1000), `prompts.py` (hybrid marker prompt, parsing), `advisor.py` (`VlmAdvisor`: thread on hardware, lockstep in simulators = answer applied after its latency of sim time), `monodepth.py` (`MonoDepth` floor-fitted Depth Anything -> metric points, `MonoDepthRunner` thread / lockstep, model loads on its own thread). Core: `_ai_submit / _ai_poll / _ai_ctx` (advice moved to now with `hist`), `_md_poll` (points -> safety extra `monodepth` + grid up to `map_max_m`; a grid is built when mono depth is on even without a LiDAR). Navigator: search sub-state `AI_AIM` with gates (`known_tag_gate_deg`, `hint_gate_deg`, re-aim = new guarded turn). Tools: `ai_probe.py` (frames + truth, model scoring), `ai_eval.py` (staged Webots runs; sends `reset_pose` after the teleport), `ai_monodepth_eval.py`, `ai_drive.py`. All OFF by default.
**AI panel (v10, `AI_LAN.md` "The AI tab")**: `advisor.py` keeps a bounded history (`ai.history`: question, thumbnail with the parsed answer drawn on it (`make_thumbnail` / `draw_answer`, worker thread), prompt, raw answer, outcome via `note(rid, state, text, reason)`; `Advice.rid`). The navigator gives a reason key for every gate (`Navigator._ai_gate` -> `ai_why`); the core reports the outcome once per answer (`_ai_nav_note`, replaced / stale in `_ai_poll`). `core.apply_ai_config()` rebuilds ONLY the advisor (live apply). `ai/control.py`: `validate_url`, `check_model`, `plan_settings` (only the chosen backend's paths), `plain_error`, `probe` (Test connection; its own backend object). `App.ai_state / ai_action / ai_image`; `GET/POST /api/ai`, `GET /api/ai/image?id=`; page `web/ai.js` (tab AI). Tests: `tests/test_ai_panel.py`.

**v8 CAL additions (CALIB_REVIEW.md; module map)**: `selfmask.py` (`SelfMask`: LiDAR per-bin / depth per-cell masks of the rover's own parts, file `<memory dir without arena>/self_mask.npz`; `filter_scan(scan, cfg, mask)` removes LiDAR self returns, `AutonomyCore._mask_depth` zeroes masked depth pixels (and applies `tagdepth.depth_scale`) once before every depth user; `watch()` = live "new part fixed to the rover" problem), `tagdepth.py` (tag range from the pose solution vs median depth in the tag quad: `sample_from_obs`, `solve`, `fov_from_rotation`, `TagDepthWatch` live in `core._vision`; `TagObs.cam_xyz`), `calreport.py` (ledger `calibration_log.json`, CALIBRATE placeholders, report), `core.live_warn` / `live_problems()` (health panel). Self-test framework (`selftest.py`): `META` (deps, mode, quick, passive, batch, est_s, todo), `_run` (guided order, blocked steps, passive groups in parallel threads, quick check = `readonly`), `fix()` records before / after, `discard()`, thresholds in `calibration:` of robot.yaml. Simulator: `sim.self_parts` (robot-frame cylinders seen by the sim LiDAR and depth, never collide), `sim.depth_tag_boards` (flat tag boards in the sim depth image). Invariants: the mask is applied inside the core (safety still last); a missing / corrupt mask file = no mask; `ask()` never blocks in the quick check or a passive batch.
**v10 HW additions (PLAN_2026-12-10.md, HARDWARE_V2.md section 2)**: `rplidar.py` is the hardware default LiDAR (`profiles.hardware.lidar.kind: rplidar`, A2M12 at 256000 baud, motor by SET_MOTOR_PWM 0xF0). `RPLidarDevice.probe` listens passively first and never writes to a text-speaking ESP32; `RPLidarDevice.health()` is in `lidar.rplidar` of the health dict (motor, bytes, bad bytes / packets, points, GET_INFO / GET_HEALTH, last error); a failed start closes the port. Invariants: the probe writes nothing to a board that answers in text; a failed start never leaves the port open.

**v10 IMU additions (IMU_FUSION.md "Hardware default and health")**: `profiles.hardware.imu.source: fused`. `HardwareIO._route_imu(f)` picks the IMU stream(s) (split out of `read_frame`), `_imu_lines` / `_imu_driver` / `_imu_problems` give the per-IMU health (`health()["imu"]`: `driver`, `lines`). Invariant: when both IMUs are silent no IMU sample is produced, the heartbeat goes stale and the watchdog holds the rover; nothing else may drive the heading then.

**2026-12-10 ports onto the v9 line**: `depth.floor_fit` (`DepthProcessor._update_floor` / `fit_floor` with tilt + height priors; median of the last `window` accepted fits; `res.floor_fit`; `core._depth` warns once a minute; hardware crater range cap 1.5 m in `profiles.hardware.depth`). `search.scan_first` (ON in `profiles.hardware.search`): `Mission._enter_step` passes `scan_first` to `Navigator.begin` for the FIRST tag step of a run; the navigator enters `SEARCH_SCAN` (`_start_scan` / `_scan`): one full `search.scan_first_deg` pivot a sighting does not cut short, then `_new_search`. Node + edges in `fsm_spec.py`.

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
   The ONE owner-authorised exception (2026-12-09): `DriveCommand.pivot_clear`, set only by the navigator's first full turn of a mission
   (`SEARCH_SCAN`, config `safety.scan_pivot_override`), skips the pivot-clearance veto and nothing else.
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
15. **Pose filter API**: everything the core calls on `core.ekf` must exist on `PoseEKF`, `PoseUKF`, `PosePF` AND `FilterBank` (`tests/test_filters.py::BankApiTests`). Never read `core.ekf` members that only one filter has; the bank's `x` / `P` are the OUTPUT estimate (head or fused), and every measurement must reach every member (fan-out), never only the head. The default config returns the plain filter, not a bank: keep it that way (zero overhead, the old tests).
16. **Potential field**: the lethal set must never be smaller than the old inflation (`PotentialField.ensure` uses the same radius in whole cells); the safety supervisor does not depend on the field; the global route stays A* (no gradient descent to the goal: local minima); `grid.rev` must be bumped (`_dirty()`) by anything that changes the occupancy evidence, or the field is stale.
17. **YOLO**: `YoloManager.submit` never waits and never raises (rate check + hand-over); a model that fails to load reports why and is skipped; results are moved to now with `core.hist` before they reach the map or the safety corridor; with `backend: sim` ONLY the simulated detector runs (tests, Webots).
18. **Tests that build an `App` / call `set_param` write `user_overrides.yaml` into the TEMP config dir shared by the whole test process**: derive them from `tests.IsolatedTest` (fresh config dir per test) or settings leak into the next test (found with `tests/test_filters.py`).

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
| a new navigator / mission state | the constant in navigator.py / mission.py, a node (+ `desc`, coordinates) and its edges in `fsm_spec.py`, `Navigator.node()` if it is a search sub-state, and annotate the change with `self._go(MODE, why)` / `self._sub(STATE, why)` (navigator) or `self._set(STATE, t, why)` / `self._to(...)` (mission). `tests/test_fsm.py::SpecCompletenessTests` fails until the spec has it |
| a live value in the Behaviour sub-diagrams | `Navigator.live()` (a gauge: id, label, value, max, marks, nodes) and the id in `fsm_spec.APPROACH_FLOW` / the search card |
| waypoints / routes | `world.py` (`add_waypoint`, `routes`), `app.world_edit`, `Mission._begin_wp / _after_arrival`, `Navigator.begin(point_tol, pass_through)` |
| serial traffic tap | `LineLink.tap` in `adapters/hardware.py`; simulated lines in `App._sim_line` |
| camera calibration | `selftest.t_cam_focal / t_vo_scale / t_camera`; the overlay in `overlay.py` |
| a YOLO model (add / switch / class map / rate) | `yolo.models.<name>` in `config/robot.yaml` (`model`, `class_map`, `unknown`, `conf`, `every_s`, `imgsz`, `imgsz_cpu`, `device`, `dynamic`); sliders / switches in `app.PARAMS / TOGGLES`; weights + licence note in `models/README.md` |
| what a detection becomes (obstacle / crater, in-path rule) | `yolo.map_class`, `YoloManager._finish / _in_path / integrate`, `core._yolo_poll` |
| pose filter (kind, mode, bank, chain, noise scales) | `ekf.*` in `config/robot.yaml`; `filters.FilterBank.configure / _update_chain / status`, `PosePF`; sliders in `app.PARAMS`; the card in the Vision tab (`renderFilters`) and `/api/filters` |
| potential field (clearance cost, repulsion, map picture) | `lidar.field.*`, `potential.PotentialField`, `lidar_proc.astar / _prune / PathFollower._steer_away`, `dashboard._paint_field` |
| tag multi-pass | `vision._pass_image / PASS_NAMES / merge_detections`, `TagDetector._detect_multi`, `vision.passes / pass_mode / pass_nthreads` |
| zone readout / "pose doubtful" | `zones.ZoneMap / PoseCheck`, `config plausibility.*`, `core._zone_update` |
| Arena card (clear map / reset everything, home page) | `App.arena_reset` (refusals, files, pose), `AutonomyCore.clear_arena_memory`, `TerrainRuntime.clear`, `tests/test_arena_reset.py` |
| self-test step detail (text under the clicked row: does / needs / measures / limits / proposes / what to do) | `selftest_detail.INFO` (static text, one entry per step; add one when you add a step), `live_limits` (reads `calibration:`), `detail_for`; attached in `SelfTest.snapshot`; panel `stDetail` / `stClick` in `web/app.js`; `tests/test_selftest_detail.py` |
| full self-test without hands (quick check + the unattended steps, box for small motions, results page, Apply all proposals) | `selftest.UNATTENDED / MOTION_ANSWERS`, `SelfTest.run_full / _run(full=True) / _default_answer / full_report / apply_proposals`, `dashboard.api_post` action `full` / `apply_proposals`; UI `renderFull`, `stFullRun`, `stFullApply`; `tests/test_selftest_full.py` |

## Testing

`python -m unittest discover -s tests` (2026-12-06, after v8: 674 tests, ~28 min, failures: slam_crosses, tag_hidden, depth_and_yolo, see ../TODO.md -> REGR. About 300 tests after v6; the v6 files `test_hostinfo`, `test_record_replay`, `test_runlog`, `test_filters` pass; 9 files were also run under Python 3.10.22: 99 OK. Before v6: 283 tests, about 20 minutes; `tests/test_arena.py` is the slow part; last full run: 2 failures, `test_does_not_give_up_and_sit_when_the_tag_is_hidden_then_visible_again` (0.381 vs < 0.35, known) and `test_rates.test_run_forever_reaches_the_rate` (timing: 10-18 overruns against a limit of 10, because `kinsim.render_camera` (6-12 ms) inside the tick spikes on a busy laptop; core p95 3.6 ms; it passed in the first full run and sometimes alone). Flaky and not failing in the last run: `test_imu_mount_calibration_on_a_rotated_imu`, `test_slam_crosses_the_arena...` (pose error 0.1-0.35 m depending on the route, limit 0.2: it is chaotic, also in `binary` map mode, seed 1 gives 0.226) and `test_without_depth_or_yolo...`). Each test file runs on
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

* calib-lab: **back-off livelock next to a wall** (fuzz_core --gen 2 --replay 28, FINDINGS_FUZZ.md): blocked ahead + a wall behind ->
  AVOID reverses, "obstacle behind" stops it, MAP drives forward again, forever. Pre-existing; AVOID should pivot / re-plan when the rear
  is blocked. 20 / 60 random cases timed out (not all classified).
* calib-lab: **stage 1 (camera only) is not wall-safe**: with the tag out of view the commanded-motion odometry drifted 0.6-1.0 m while
  the filter claimed 0.18 m (fuzz case 15); use stage 3+ near walls. Fix idea: honest `cmd_model` noise + no search spots while
  `pos_std` is large. The `"more than one new minima found"` stderr line is pupil_apriltags' C code, harmless (FINDINGS_FUZZ.md).

* 2026 rules (USAGE.md 18): `config/arena_2026.yaml` (tags only in the start zone; `p:reloc` sees all three), `mission.roles.relocalize`, `ekf.pair_fix` (`ekf.pair_yaw` / `tag_fix_with_yaw`: heading from two tags, used for every tag fix of that frame), `safety.camera_stall_s` (`core._camera_stall`). Verified in the simulator (`tools/rules2026_check.py`, `tests/test_rules2026.py`, `tests/test_camera_stall.py`) and headless Webots (`tools/rules2026_webots.py`); NOT on the rover. The tag positions are placeholders. Each non-default `world.arena_file` has its own memory folder (`config._arena_memory_dir`, `memory.per_arena`; an explicit `memory.dir` override wins), an arena file's `mission:` block gives mission defaults (applied in `load_config` after `inject_world`, skipped for keys set in user_overrides / code overrides), `mission.role_problems` -> `core.role_warnings` (health panel + run log), Setup "Arena file" = `App.world_edit(op="arena")` (only `App.arena_files()`, rebuild). Single-tag headings seen head-on at 1 m are 5-6 deg off (sd, up to 17) in the kinematic simulator (not in Webots): the IMU re-zero follows them; not changed (old layout behaviour kept).

* v6: Jetson pieces (TensorRT export, V4L2 / GStreamer camera, `platforms.jetson` numbers) are untested on a Jetson; Python 3.10 compatibility IS tested. No filter recovers from a wrong start pose (0.8 m / 25 deg -> 0.4-1.3 m at the end; `tools/filter_eval.py`), probably the tag gate. pupil_apriltags misses small / oblique tags that OpenCV ArUco reads (try an ArUco fallback pass). `worlds/lunar_arena.wbt` still has the AdvertisingBoard tags until it is regenerated with `tools/make_world.py`.

* `camera.pitch_deg` on the rover is still the profile's -10 deg (never measured): object distances depend on it (3 deg off = 20-330 % error); measure with `tools/vision_accuracy.py --photo`.
* A11 - A13 (vision models, zone readout / pose check, tag multi-pass, filter bank, potential-field map) are verified in the simulator, with mocked YOLO models and on this laptop (benchmarks in USAGE.md 9a / 9b); NOT on the rover. Known limits: the pothole weights were trained on road photos (expect misses / false alarms on sand until fine-tuned); torch on this laptop is the CPU build (CUDA install command in `models/README.md`, GPU speed not measured); `vision.pass_mode: all` stays opt-in because the pupil_apriltags detector scales only 2.2x over threads (5 processes scale linearly: a process pool for the passes is the next step); the pose-filter controls are not in the Behaviour tab yet (use `/api/filters`, the Vision tab card, or add them there against the same API); the PF has no scan-likelihood measurement model (it uses the same measurements as the Kalman filters); the lidar-walls plausibility check assumes the real arena has walls of the layout size (`plausibility.lidar_walls` switch); A* on the potential field costs about 2x the binary search (rate-limited to 5 Hz); SLAM and the safety corridor do not use the field.
* v5 is verified in the simulator and (calibration steps, `turn_check`) in headless Webots; the rover-side pieces (LineTap on real serial links, watchdog heartbeats, webcam exposure / backend, Windows timer) are covered by fake-link tests and the benchmarks on a Windows laptop but not yet by a rover run. First checks on the rover: Connections tab traffic panel (TX/RX rates, ACK age), `Turn direction and size`, `Camera focal length` (measure the printed tag first: the user's `vision.tag_size_m` 0.2683 is probably a compensation for the wrong FOV), the Timing table at 50 Hz.
* `NO_PATH` is set by `Navigator._plan_avoid` but both callers set the mode again in the same cycle, so it never reaches the mission today (an obstacle with no path is not faulted after `lidar.avoid_timeout_s`). Found while building the Behaviour tab; left as it was (changing it changes rover behaviour); the spec marks the edge `unreachable`.
* Status of the older reliability plan (v2 doc) vs PLAN_v5: see PLAN_v5.md "Status".
* B2 (tag-following blend, inner gyro yaw-rate loop, single ramp stage, doubtful marker state, layout-vs-learned warning, PWM-to-speed tables, detection-rate calibration, calibration report page / Start blocking on placeholders, per-frame trace + replay, local/global map split) is NOT done.
* The IMU mount calibration is ~8-10 degrees off in the simulator at the control rate (one IMU sample per control step); the known flaky test `test_imu_mount_calibration_on_a_rotated_imu`. On the rover the 100 Hz batch is used by the motion state, not by the mount push.
* `cam_intrinsics` (chessboard) was not verified in Webots / the simulator (no chessboard in either world).
* Webots: the headless render is dim (tag decision margin ~24 vs the 25 gate): `tools/webots_calib_check.py` lowers `vision.min_decision_margin` for its runs; the tag boards sit ~0.24 m in front of their pole position (explained in v6: the AdvertisingBoard proto resets frameThickness < 0.1 to 0.6 m; `make_world.py` now makes flat tags at the exact position), so with the old world tape distances must be measured to the board plane.

* v4 (speed / search / UKF) is verified in the simulator only. On the rover check first: camera really delivers 1280x720
  (the problems list says if not), `status.timing` / `vworker.ms`, IMU rate ~100 Hz in the health panel.
* Baseline before v4 already had 2 failing tests (test_arena SLAM crossing, test_sim_missions stalled wheel).

* **Hardware not verified**: both new ESP32 sketches are uncompiled; BNO055 gyro units depend on the Adafruit library
  version (the Gyro units self-test step checks); RealSense checked on a D435i (2026-11-30: colour 1280x720 ~27 fps, aligned depth ~25 fps, factory intrinsics fx 907.5 = 70.8 deg used by the core via `frame.aux["cam_intr"]` unless `camera.calibration_file`; depth stream always started, `cam.depth_on` follows the live switch; `tests/test_realsense.py` with a fake pyrealsense2; a dead pipeline (USB drop) is restarted after 0.5 s, `last_t` / `fps` feed the watchdog and health; `depth.required: auto` holds the rover via `core._depth_stale` when depth is the ONLY range sensor (LiDAR feature off) and older than `depth.stale_s`); the depth mount (`depth.x_m/z_m/pitch_deg`) must equal the camera mount for a RealSense (depth is aligned to colour); no YOLO model exists yet.
* **Tag positions** in `config/arena.yaml` are placeholders; the rulebook gives zones, not tag poses.
* The sand-collection index is a heuristic until calibrated with weighed passes.
* Encoders on hardware need an `ENC,ts,fl,fr,rl,rr` feed (counts) and `encoders.counts_per_rev`.
* Loop closure searches only the last 6 candidate keyframes near the new one; fine for this arena size.
* SLAM keeps every keyframe's points in memory (about 140 points each); a very long run (> 2000 keyframes) would want pruning.
* Webots craters are visual only (no physical holes); the kinematic simulator counts "crater falls" instead.
* Authentication is ONE optional shared token (`autonomy/auth.py`, env var named by `security.token_env`, default `CATERPILLAR_TOKEN`; value never in yaml / logs / git) for the dashboard, the telemetry stream and the VLM server; unset = no authentication, so keep `dashboard.host` / `telemetry.host` at 127.0.0.1 unless the token is set (a WARN is printed otherwise). Loopback HTTP clients are always allowed; telemetry needs `{cmd: auth, token}` as the first frame. Tests: `tests/test_auth.py`. See SECURITY in `GUI_SPLIT.md`.

* **v8 GUI split** (`autonomy/telemetry.py`, `ground_station/`, `GUI_SPLIT.md`, `TELEMETRY.md`): the rover can stream its data over TCP (`telemetry.enabled`, `--telemetry`) and run with no local web rendering (`--no-dashboard`); `python ground_station.py --rover host:8770` serves the SAME web UI from a mirror, drawing map / lidar / camera / depth locally with the dashboard's own `render_*` / `api_get`. `dashboard.api_get` / `api_post` are the single implementation of every /api/* answer (HTTP and the stream's `rpc`); `App.app_snapshot()` + `calib_narrative()` are the parts of `snapshot()`. Invariants for this: the control loop never calls the telemetry server and never waits for it (the streamer thread reads live objects; no hook in `App.tick`); `estop` from a client is handled on its reader thread; any change to a field that `render_*` reads from `core` must also be streamed (`telemetry._viz` / `_grid` ...) and rebuilt in `ground_station/mirror.py`. Tests: `tests/test_telemetry.py`. Benchmark: `tools/gui_bench.py`.
* **v9 GUI split, second step** (`GUI_SPLIT.md` "After the second split step", `autonomy/worldview.py`, `ground_station/advisor.py`): the streamer encodes a channel only while a connected, authenticated client subscribed to it (`TelemetryServer.wanted`); `world` channel + `world_extras` / `world_view` (one function builds `/api/world` on the rover and on the ground station); `core.last_frame_ref` = ONE (capture time, image) tuple, camera `img_t`, tags / boxes `t_img`, the ground station's frame ring; `dashboard.render: lazy|off` (`render_refused`, HTTP and rpc) and `render_cache_hz`; `main_*.py --headless-rover` = `headless_rover:` of robot.yaml under the flags (`config.headless_overrides`); `log.series_on_rover`; `ai.backend: ground_station` + `hint` command (`core.ai_inject`: authenticated client only, backend must be ground_station, age judged with `img_t` in rover time, advisory only). Never take `app.lock` in the streamer. Tests: `tests/test_gui_split.py`. Benchmark: `tools/bench_gui_split.py`.

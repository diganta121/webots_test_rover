# v5 plan: observability, editable behaviour, 30 fps camera, faster loop, verified calibration

Status: plan written 2026-11-29. Execute in the order below. Read CLAUDE.md first: its invariants (safety last,
core exception stops the rover, motor protocol unchanged, tests never touch `config/user_overrides.yaml` / `data/`,
no magnetometer, 720 deg spin cap) apply to everything here.

Baseline before v5 (`python -m unittest discover -s tests`, 135 tests, about 20 min): 4 failures, all known:
`test_slam_crosses_the_arena_and_back_with_known_obstacles` (pre-existing), `test_imu_mount_calibration_on_a_rotated_imu`
(flaky on HEAD too), `test_does_not_give_up_and_sit_when_the_tag_is_hidden_then_visible_again` (0.35 vs < 0.35),
`test_without_depth_or_yolo_unknown_craters_are_hit` (control test, route now misses the craters).
v5 must not add failures.

---

## A1. Dashboard: see what the rover is doing and sending

### Requirements
1. **ESP traffic panel** (new card on the main tab, plus full view in the Connections tab):
   * The last 200 lines sent to and received from the motor ESP32 (`HELLO`, `DRIVE,seq,l,r`, `STOP`, `PING`,
     `ACK/ERR`, `RC,ch5,l,r`, `ENC`), each with host time and direction (TX / RX).
   * Repeated identical lines are collapsed (`DRIVE,..,0,0 x 37`), so the view stays readable at 20-50 Hz.
   * Line rates (TX/s, RX/s), last ACK age, last seq sent and acknowledged, CH5 value.
   * Sensor board: counters only for data lines (LiDAR, IMU), plus every non-data line (status, errors, replies to
     `sensor_cmd`) in full.
   * Pause / freeze button, copy-to-clipboard.
   * In Webots / simulator: the same panel shows the *equivalent* lines (what would be sent), marked "simulated".
2. **Command chain** (one row, updated every dashboard poll):
   navigator wants (v, w, mode) -> after safety (v, w, limit reason) -> after ramps -> mixer (left, right PWM,
   pivot PWM override yes/no) -> last line sent. Every stage shows its value, so it is obvious where a command got
   changed or zeroed.
3. **"What it is doing" text** (`status.narrative`, shown big at the top of the main tab), plain language, built
   from mission + navigator + search + safety state. Examples:
   * "Mission step 2/4: go to tag 1 (excavation zone). Tag in view at 2.3 m, 12 deg left; driving to the stand-off."
   * "Searching for tag 1: sweeping CCW, 410 of 720 deg used at this spot. Next if not found: vantage point at
     (3.1, 2.0), 1.8 m away (tag remembered from 4 sightings)."
   * "Stopped by safety: obstacle ahead at 0.35 m (LiDAR)."  "Manual (CH5 = 1720)."  "Not found after 6 recoveries."
   * Plus a short history (last 20 narrative changes with times) under it.
4. Everything logged with `core.log(...)` / `_event_once`; no per-cycle log spam.

### How
* `adapters/hardware.py`: a small `LineTap` ring buffer (deque, maxlen 200, collapsing repeats, counters) in
  `SerialLink.write_line` / reader; motor link and sensor link each get one. `HardwareIO.traffic()` returns it.
  Webots / SimIO: build the equivalent DRIVE line from the mixer output (`pwm_to_slots` / mix) and tap it.
  It must be O(1) per line (the sensor reader handles ~3000 lines/s).
* `core.py`: keep `self.chain` (dict filled at each stage of `_step`: nav out, safety out, ramps out) and
  `status["narrative"]` from a new `autonomy/narrate.py` (pure function of status pieces, unit tested).
* `app.py`: `/api/traffic?since=` endpoint (dashboard.py), narrative history deque.
* `web/`: cards for traffic, chain, narrative. No external JS libraries (the rover may be offline).

## A2. Timing in the graphs

### Requirements
* Every major section's time per tick as a graph signal: `time.<section>_ms` for each `core._tic/_toc` section
  (imu, odometry, filter, vision_poll, tags, lidar, slam, map, depth, yolo, nav, safety, total), plus
  `time.tick_ms` (whole `App.tick`, including read_frame/apply), `time.loop_hz`, `time.overruns`,
  `vision.worker_ms`, `vision.worker_hz`, `vision.dropped`, `camera.fps_actual`, `camera.age_ms`
  (now - capture time), `imu.rate_hz`, `lidar.scan_hz`.
* A "Timing" preset in the graph signal picker that selects these in one click.
* A timing table card: median / p95 / max over the last 10 s per section, red when p95 > budget
  (budget = share of the control period).

### How
`core._tic/_toc` already exists -> add a per-section rolling window (deque of the last 500 values) for p50/p95.
`app.flatten_status` adds the signals. `App.tick` times itself. Presets live in `web/app.js`.

## A3. Editable state-machine map

### Requirements
* New dashboard tab **Behaviour** with two diagrams drawn as SVG (no external libs):
  1. **Mission**: the plan as a chain of step nodes (goto tag / goto point / excavate / dump / pause / settle)
     plus the fixed side states (STOPPED, MANUAL, RECOVER_ARM, FAULT, DONE). The current state is highlighted live,
     visited steps are dimmed, the edge being taken flashes.
  2. **Navigator**: approach states (VISUAL, MAP, BLIND, ALIGN, AVOID, ARRIVED, NO_PATH) and search states
     (RETRACE, AIM, DWELL, SWEEP, TURN, GOTO_SPOT / RECOVER_MOVE, NOT_FOUND), with edges labelled by their condition
     and the threshold value ("abs(beta) > 35 deg", "age < 3.0 s"). Live highlight of the current state; the spin
     budget bar for the current spot.
* **Editing ("proper editing", but safe)**:
  * Mission: add / delete / reorder (drag or up/down buttons) / duplicate steps; edit each step's fields in a side
    panel (target tag id or task point, stand-off distance and lateral offset, pause time, excavate advance,
    retreat yes/no, timeouts, cycles). Validation on the server (unknown tag, point without pose filter, empty plan)
    with the error shown next to the node. Undo / redo (in the page), "Revert to robot.yaml", Save (writes
    `mission.plan` into `user_overrides.yaml` for the profile via the existing override writer) and
    "Apply now" (rebuilds the mission when it is not running; refused while running unless stopped).
  * Navigator: click an edge or node to edit the thresholds that drive it (they are existing config keys:
    `approach.turn_only_deg`, `turn_exit_frac`, `max_blind_s`, `max_blind_dist_m`, `hold_s`, `lidar.avoid_trigger_s`,
    `avoid_timeout_s`, `search.look_s`, `max_sweep_deg`, `spin_cap_deg` (clamped to <= 720), `spot_reset_m`,
    `max_recoveries`, `retrace`, ...). Edits are live like sliders; Save persists them.
  * Search strategy order is editable: `search.recovery_order: [vantage, open_space, explore, step_move]` as a
    reorderable list with enable switches (at least one must stay on).
  * New transitions / arbitrary code are NOT editable: the transitions are code and safety-relevant. The page
    says so.
* `mission.plan` replaces the implicit plan from `_build_plan` when set. When absent, behaviour is exactly as today
  (tour / cycle from `mission.tour`, `mission.roles`, `cycles_total`), and the editor shows that generated plan
  so the user can start editing from it.

### How
* `mission.py`: `_build_plan()` returns `cfg.mission.plan` when present (list of dicts
  `{kind: goto|excavate|dump|pause, target: 1 | "p:dump", distance_m, lateral_m, pause_s, ...}`), with a
  `validate_plan(cfg, plan)` function (unit tested). Keep the tuple form internally if that is less churn.
* `navigator.py`: `_plan_spot` follows `search.recovery_order`.
* `autonomy/fsm_spec.py`: static description of both diagrams (nodes, edges, condition text, config paths, node
  positions) so the web page draws from data; `/api/fsm` returns spec + live state + current values.
* `/api/fsm/plan` (GET/POST validate/save/apply) in dashboard.py / app.py.

## A4. Camera at 30 fps, vision at 30 Hz

### Requirements
* On the rover the webcam delivers 1280x720 at 30 fps (MJPG) and the vision worker processes every frame
  (tags + VO + camera gyro) at >= 28 Hz on the 10-core laptop, measured, with `camera.fps_actual`, `vision.worker_hz`
  in the graphs.
* If the camera cannot do 30 fps at 720p (driver), the health panel says what it delivers and which backend /
  format was used, and `camera.width/height` can be dropped to 960x540 or 640x480 from the dashboard.

### How
1. **Measure first**: `tools/bench_vision.py`: synthetic 1280x720 frames with 1-3 AprilTags (render with
   cv2.warpPerspective from the tag images in `aprilTags/`) at several ranges and some blur; time each part of the
   vision job (gray conversion, full-frame detect, ROI detect, fallback passes, VO, camera gyro) for 300 frames;
   print p50/p95. Also try opening the real webcam if one is present (`cv2.VideoCapture(i, cv2.CAP_DSHOW)` and
   `CAP_MSMF`), set MJPG + 1280x720 + 30 fps, measure delivered fps for 10 s.
2. **Capture**: DirectShow backend first on Windows (MSMF often caps at 15 fps or opens slowly), FOURCC set before
   width/height, `CAP_PROP_BUFFERSIZE = 1`, auto exposure off with a short manual exposure (motion blur), report
   the backend. Decode in the capture thread (MJPG decode ~5 ms at 720p).
3. **Vision budget 33 ms**, in order of payoff:
   * gray conversion once per frame, shared by detector / VO / gyro (no repeated cvtColor, no copies);
   * tracking: when a tag was found last frame, detect only in the ROI (full resolution); full-frame
     (`quad_decimate` 2) every Nth frame (`vision.full_every_n`, default 5) or when the ROI misses;
   * fallback passes (CLAHE / sharpen) only when stopped or on a full-frame miss, never every frame of a turn;
   * VO and camera gyro on a downscaled image (already `vo.downscale`), gyro only while pivoting, VO only every
     2nd frame when the budget is exceeded (`vision.budget_ms`, adaptive skip, logged);
   * `nthreads` = 4 for the detector (leave cores for the rest).
4. Verify with the bench before/after; record the numbers in `USAGE.md`.

## A5. Faster control loop ("master" at a higher rate)

### Requirements
* `runtime.control_hz` selectable on the dashboard (20 / 50 / 100 / 200) and with `--hz`, applied without restart
  (the loop reads the period each cycle).
* At 100 Hz on the rover: tick p95 < 6 ms, no growing overruns. On Windows the loop actually achieves the rate
  (timer resolution).
* Motor sender rate `hardware.cmd_hz` selectable 20 / 50 (same `DRIVE,seq,l,r` protocol; 50 Hz is ~1 kB/s at 115200).

### How
* Windows: `ctypes.windll.winmm.timeBeginPeriod(1)` at start (`timeEndPeriod` at exit), process priority
  HIGH (psutil if installed, else ctypes `SetPriorityClass`); final < 2 ms of each wait spins on
  `time.perf_counter`. All guarded: never fail start-up if it does not work.
* Heavy work must not run every tick at high rates: SLAM / scan matching / map only when a new scan has arrived
  (already the case? verify), planner (A*, `SearchPlanner`) at most 5 Hz (cache the clearance map, recompute on
  grid change or every 0.5 s), dashboard status building at 10 Hz not every tick, series sampling unchanged at 10 Hz.
* Filters / ramps / PID that use `dt` must stay correct at any rate (check `safety` slew, navigator integrators,
  ImuMotion persistence counters that count *cycles* instead of seconds -> convert to seconds).
* Test: run the kinematic simulator App at 20, 50, 100 Hz on the same mission and compare result and timing
  (`tests/test_rates.py`).

## A6. Camera field of view / focal length calibration without a chessboard (the zoomed webcam)

### Problem
The real webcam has a narrower FOV than `camera.hfov_rad` (1.05). Tag ranges come out wrong, and ground VO
(which projects pixels to the floor with the same focal length, camera height and pitch) has the wrong scale.
The existing "Camera and tag scale" step corrects the range by changing `vision.tag_size_m`, which hides the FOV
error at one distance but leaves VO and bearings wrong. The current hardware override `vision.tag_size_m: 0.2683`
may be such a compensation: the user should measure the printed tag (black square edge) and enter that.

### Requirements
1. New self-test step **"Camera focal length (tag at known distances)"** (`cam_focal`): needs no chessboard.
   * Asks for the measured tag size (pre-filled from config, "measure the black square edge").
   * Tag straight ahead at 3 tape-measured distances (e.g. 1.0, 2.0, 3.0 m; the user types each). At each, it
     collects ~30 detections of the tag's pixel size (mean side length from the corners) and its pixel position.
   * Fits the focal length fx (px) from `side_px = fx * size / Z` (least squares over all distances, plus a
     range offset term to catch a wrong mount position), reports residuals, then derives `camera.hfov_rad`
     (= 2 atan(W / 2fx)) and, when no calibration file is used, writes `camera.hfov_rad`. With a calibration file,
     it reports the disagreement instead.
   * Optional 4th point: tag placed off to the side at a measured lateral offset -> checks bearing (fx and cx).
   * Pass if residuals < 3 %; warns if the tag size seems wrong (fit wants a range offset > 10 cm).
2. Change "Camera and tag scale" (`camera` step): it no longer changes `tag_size_m` silently. It reports the range
   error and offers a choice: "fix the focal length (recommended if the tag size is measured)" or "fix the tag size".
3. **Live check overlay** on the camera image (toggle): detected tag outline, its range and bearing, and a ground
   grid (0.5 m lines) projected with the current camera model, so a wrong FOV / pitch / height is visible at once
   (lines do not match tape marks on the floor).
4. A manual **camera hfov slider** in `app.PARAMS` (for quick tries; rebuilds the camera model live).
5. **VO scale check / calibration** (`vo_scale` step): drive straight ~1.5 m toward a tag; compare the VO distance
   with the tag-range change; if the camera model is right they agree within 5 %. If not, the step tells which
   value is suspect (hfov, camera z_m, pitch) and can fit `camera.pitch_deg` from the ground-plane vanishing
   geometry (VO ratio vs. range ratio), or set `vo.scale` as a last resort.
6. Make sure **every** consumer uses the same camera model (tags, VO, camera gyro, depth projections, YOLO range,
   the overlay): `CameraModel` from the calibration file when present, else from `hfov_rad` + image size. Find and
   remove any place that recomputes focal length from a hard-coded FOV.

## A7. Calibration verified in Webots

### Requirements
* Each calibration (self-test steps and tuner experiments) runs in Webots without hardware-only assumptions, or
  says clearly why it is skipped there.
* Measured accuracy: for each calibration, a known error is injected in the Webots world / config, the
  calibration is run, and the recovered value is compared with the truth. Results go in a table in CALIBRATION.md.

### How
* `tools/webots_calib_check.py`: generates a temporary copy of `worlds/lunar_arena.wbt` (never edits the user's
  worlds) with a deliberate error, starts Webots headless
  (`"C:/Program Files/Webots/msys64/mingw64/bin/webots.exe" --batch --mode=fast --no-rendering --stdout --stderr
  <world>`), with env `CATERPILLAR_AUTOSTART=0`, a test port for the dashboard, and `CATERPILLAR_CONFIG_DIR` /
  `CATERPILLAR_DATA_DIR` pointing at a temp dir (never the user's overrides). It drives the self-test / tuner through
  the dashboard HTTP API (`/api/selftest`, `/api/tune`, answering prompts), reads the proposed fixes and writes a
  report (JSON + markdown table).
* Injected errors (world vs config), one at a time:
  | Calibration | Injected error | Truth to recover |
  |---|---|---|
  | cam_focal (new) | Webots camera `fieldOfView` 0.80, config hfov 1.05 | hfov 0.80 within 2 % |
  | camera (tag scale) | same | reports the range error, proposes the focal fix |
  | cam_intrinsics | chessboard solid in the world, moved by the supervisor through ~20 poses | fx within 2 % |
  | cam_yaw | camera rotated 4 deg in the world | camera.yaw_deg 4 +- 0.7 |
  | cam_lidar | LiDAR rotated 5 deg | lidar.yaw_deg 5 +- 1 |
  | imu_mount / imu_axes / gyro_scale / imu_drift | IMU rotated [90, 0, 180] | rotation error < 5 deg |
  | turn_cal, cmd_model | wheel gain changed (motor multiplier) | gains within 10 % |
  | straight (trim) | one side's motor 10 % weaker | trim within 3 % |
  | latency | add camera delay (frame queue) 100 ms | latency_s 0.10 +- 0.03 |
  | vo_scale (new) | camera height wrong in config (0.30 vs 0.35) | flags z_m |
  If Webots cannot do one (for example no serial link, no RC), the step must report SKIPPED with the reason, and
  the table says so.
* Fix every calibration that fails or is inaccurate, then rerun. If Webots is too slow to start headless here,
  run the same checks in the kinematic simulator (`SimApp`) and say clearly in the doc which ran where.

## A8. CALIBRATION.md (the "how to calibrate all of it" doc)

For each calibration, in the order to do them on the rover:
what it fixes, the symptom when it is wrong, what you need (tape, tag on a post, chessboard, space), the exact
dashboard clicks, how long it takes, how to check the result, which config key it writes, typical good values,
and the accuracy measured in Webots (from A7). Plus: a one-page quick order, "my distances are wrong" and
"VO drifts" troubleshooting sections, and how to undo (delete the line in user_overrides / Revert).
Link it from README.md and USAGE.md.

## A9. Turning accuracy and sane calibration motions (user report from the rover, HIGH priority)

### What the user saw on the real rover
* Asked to turn 90 deg, it turned about 180 deg.
* Elsewhere it turned a full 360 + 90 to reach a 90 deg heading change.
* The calibration motions (self-test / tuner) looked random: driving and spinning "like crazy".

### Likely causes to check (find the real one, with a test reproducing it)
* **Sign mismatch** between the commanded turn and the measured rotation: `hardware.invert_turn`,
  `swap_sides: true`, `invert_left/right`, `imu.yaw_sign`, `imu.mount_matrix` (the user's has about 16 deg of yaw).
  If measured dth has the opposite sign to the command, `remaining = goal - turned` GROWS, and the rover keeps
  turning until a time-out, or wraps around: that gives "360 + 90 for a 90".
* **Scale mismatch**:
  * `imu.gyro_scale` (0.017453 = deg/s -> rad/s); check what the firmware really sends.
  * The heading taken from the quaternion vs. from integrating the gyro.
  * The command-model `w_gain` used as the heading source when the IMU is off or stale.
  * The camera gyro over-reading.
  * Turn PWM (`search.turn_pwm` 80) with `turn_rate_rad_s` 0.424 used for timing instead of measuring.
* **Heading-source switching mid-turn** (IMU -> camera gyro -> command model), giving jumps.
* **Angle wrap / accumulation bugs** in `_turn_cmd`, `AIM`, `MOVE_TURN`, `ALIGN`, `turned += dth`, and the
  tuner / self-test turn loops (any open-loop "turn for N seconds").
* **Ramps and latency**: the rover keeps turning after the stop command (motor ramp + 300 ms firmware deadman +
  sand), and there is no braking lead.

### Requirements
1. New self-test step **"Turn direction and size"** (`turn_check`), early in the order (right after motors).
   * It commands a slow LEFT turn of 90 deg, measures with every available source (IMU quaternion yaw, gyro
     integral, camera gyro / tag bearing if a tag is in view), then does the same to the RIGHT.
   * It reports the sign agreement, the turned angle per source, the overshoot after the stop command, and the stop
     lag.
   * It proposes fixes: `invert_turn`, `imu.yaw_sign`, `gyro_scale`, `cmd_model.w_gain`, and a turn stop lead
     (`search.turn_lead_deg`, or a brake time).
   * Hard safety limits: it aborts if the measured rotation exceeds 1.5x the request, or turns the wrong way for more
     than 15 deg.
2. **Every closed-loop turn** (navigator search/aim/align, tuner, self-test) gets a guard:
   * If the measured rotation has the opposite sign to the command for more than 10 deg, it stops, logs
     "turn sign mismatch: check invert_turn / imu.yaw_sign / run Turn check", and faults (search) or fails (calibration).
   * Total rotation for one requested turn is capped at |goal| + 45 deg. It never wraps around for another lap.
   * Stop early by the measured stop lag (lead), so it does not overshoot.
3. **Calibration motions must be predictable and explained**:
   * Each tuner experiment and self-test step that moves first shows on the dashboard (prompt + narrative) exactly
     what it will do: "Next: turn LEFT 20 deg slowly, then RIGHT 20 deg. Space needed: 1 m around the rover." It
     waits for Ready unless auto-answer is on.
   * Moves are small, one at a time, at low speed, with a pause between them.
   * Per experiment there is a declared motion budget (max distance, max total rotation). It aborts with a message
     when the budget is exceeded.
   * No hidden open-loop "turn for N seconds" without a measured stop.
   * Review every experiment in `autotune.py` (`turn_sweep`, `heading_pid`, `ramps`, `cmd_model`, `straight`,
     `latency`, approach trials, ...) and every moving self-test step for this. Fix or remove motions that are not
     needed for the measurement.
   * Write down each experiment's motion in CALIBRATION.md.
4. **Tests**:
   * In SimApp with an inverted turn sign (sim flag or config), the guard trips instead of spinning.
   * With IMU yaw scale x0.5 / x2, `turn_check` proposes the right fix.
   * A 90 deg navigator AIM turn ends within +-10 deg of 90 with no extra lap.
   * Every tuner experiment's total rotation and distance stay within its declared budget.

## A10. Waypoints in Setup (user request)

### Requirements
* **Setup tab, Waypoints layer**:
  * Click on the map to add a waypoint, drag to move it, right-click or select + Delete to remove it.
  * Each waypoint has a name (auto `wp1`, `wp2`, ... and editable), an optional heading to face on arrival, a
    tolerance (default 0.25 m), and pass-through yes/no. Pass-through means "do not stop, blend into the next one".
  * Number entry fields for exact x / y (display frame, metres) next to the map.
  * Waypoints are drawn on every map view (main tab too), numbered, with the route lines between them.
* **Routes**: named ordered lists of waypoints (for example `to_dig: [wp1, wp2, wp3]`). They are made in Setup
  (select waypoints in order, or add the selected waypoint to the current route) and can be reordered.
* **Mission use**: new mission step kinds in the Behaviour editor (A3):
  * `goto_waypoint` (target `w:wp2`);
  * `follow_route` (target `r:to_dig`): drives the waypoints in order, stopping only at the last one and at
    non-pass-through ones.
  * Validation: an unknown name is rejected, and these steps need the pose filter (stage >= 4).
* **A one-click "Drive route now" button** in Setup (with a confirm; refused in manual / e-stop). Safety stays last.
* **Driving**:
  * A* between consecutive waypoints on the grid when LiDAR / obstacles exist, else a straight line.
  * Followed with the existing `PathFollower` and avoidance. Pass-through waypoints use a look-ahead switch (move
    on when within tolerance or past the waypoint's perpendicular).
  * Without a trusted pose it looks for any tag first (same as task points today).
  * The spin cap (720) applies.
* **Persistence**: saved with the other Setup edits (same file / mechanism as task points and the layout, under
  `data/`). Arena flips transform waypoints like everything else. Corrupt data is ignored (invariant 6).
* **Narrative / logging**: "Route to_dig: waypoint 2/3 (wp2), 1.4 m to go".
* **Tests**:
  * A SimApp mission with `follow_route` visits the waypoints in order within tolerance.
  * Pass-through does not stop.
  * Validation rejects unknown names.
  * Round-trip save / load, and a flip keeps the waypoints in the right place.

### How
* Look at how task points (`tasks`, `p:name`) are stored, edited in Setup (`app.world_edit`, `world_json`), injected
  (`inject_world`) and driven (`Mission._enter_step`, `Navigator.begin(point=...)`), and extend the same paths
  rather than building a parallel system.
* Keep display <-> internal frame conversions only in the files CLAUDE.md lists.

## B. Remaining reliability items (from the v2 plan), after A

B1 (do now, small and safety relevant):
* Worker heartbeat watchdog: the control loop checks the camera thread, vision worker, sensor reader and motor
  sender heartbeats; a critical one missing (IMU / LiDAR when required) -> safety zero + mission fault, logged with
  which worker. Vision stall -> no fault, but the navigator treats tags as missing and the dashboard shows it.
* Pivot slip / stall abort: while pivoting (search or approach), if `ImuMotion` reports stall / no rotation for
  `search.pivot_stall_s` with turn PWM applied, stop pivoting, count the spot's budget as used, and move on (arc /
  next spot). Do not turn harder.
* Total search time budget `search.max_time_s` (default 0 = off), then NOT_FOUND.
B2 (later, separate round, NOT in this execution): tag-following blend (steer at the tag far, stand-off within 2 m,
confirmed normal from marker memory), inner gyro yaw-rate loop, single ramp stage, doubtful marker state after 3 failed
vantage points, layout-vs-learned disagreement warning, PWM-to-speed tables per side, detection-rate-vs-range
calibration, calibration report page and Start blocking on placeholders, prediction-horizon self-check,
per-frame trace + replay tool, local/global map split.

---

## Execution order and checks

| # | Task | Check |
|---|---|---|
| 1 | A2 timing signals + table | unit test flatten_status has `time.*`; dashboard loads |
| 2 | A1 traffic tap, command chain, narrative | `tests/test_dashboard_v5.py`: tap collapses repeats, O(1); narrative strings for search / approach / safety / manual |
| 3 | A4 bench, then vision optimisations | `tools/bench_vision.py` numbers before / after in USAGE.md; perception tests pass |
| 4 | A5 rate option, Windows timer, rate-independent dt | `tests/test_rates.py` (20/50/100 Hz same outcome) |
| 5 | A6 cam_focal, scale step change, overlay, hfov slider, VO scale step, single camera model | `test_tools` new tests in SimApp with sim hfov != config hfov |
| 6 | A3 mission plan + validation + recovery_order, fsm spec + API + Behaviour tab | `tests/test_fsm.py`: default plan == old plan; edited plan runs; invalid plans rejected |
| 7 | B1 watchdog, pivot stall abort, search time budget | tests in test_speed_search / test_sim_missions |
| 8 | A7 Webots checks (+ fixes) | report table |
| 9 | A8 CALIBRATION.md, USAGE.md / CLAUDE.md / FLOW.md updates | read through |
| 10 | full suite | no new failures vs. the 4 known |

Conventions: config keys go in `config/robot.yaml` (commented); live ones in `app.PARAMS / TOGGLES`; frames per
CLAUDE.md; log with `core.log`; no new heavy dependencies (psutil optional). Do not commit; leave the work in the tree.

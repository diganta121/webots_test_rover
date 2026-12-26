# Usage guide

This is the long version: how to run every part, how to calibrate the rover, and what each module does and how to
change it. The README has the short version; CLAUDE.md is the developer handover.

Contents
1. Install
2. Running (real rover, simulator, Webots, one part at a time)
3. The arena, coordinates and the Setup tab
4. Dashboard tour
5. First bring-up on the real rover (checklist)
6. Self-test and calibration steps
7. Pattern test and auto-tuner
8. Module reference
9. Training a YOLO model for rocks and craters
10. Depth camera (RealSense)
11. Persistent memory
12. Webots and the kinematic simulator
13. Tests
14. Troubleshooting
15. What is new in v5 (observability, speed, camera model, turn guards)
16. What is new after v5 (A11 - A13)
17. What is new in v6
18. 2026 rules: tags only in the start zone
19. 2026 arena edge: acrylic walls
20. What is new in v8 (competition mode, perfboard v2, garage map, arm, new self-test, telemetry, ground station, ROS 2)

---------------------------------------------------------------------------------------------------------------------

## 1. Install

Windows PowerShell (Python 3.10-3.12 recommended):

```powershell
cd path\to\caterpillar_autonomy
py -3.11 -m venv .venv
.\.venv\Scripts\Activate.ps1
python -m pip install --upgrade pip
pip install -r requirements.txt
```

Linux / macOS: the same with `python3 -m venv .venv` and `source .venv/bin/activate`.

Optional packages (everything works without them; the matching feature reports why it is off):

| Package | For |
|---|---|
| `pupil-apriltags` | faster and more accurate tag decoding (otherwise OpenCV's AprilTag detector is used) |
| `ultralytics` (+ `torch`) | YOLO: pothole -> crater, COCO objects (weights supplied in `models/`), your own rock / crater model (section 9); `pip install torch --index-url https://download.pytorch.org/whl/cu130` for the NVIDIA GPU (section 9a) |
| `pyrealsense2` | Intel RealSense colour + depth |

For Webots, install the same packages into the Python that Webots uses (Webots > Preferences > Python command).

## 2. Running

### Real rover

```bash
python main_real.py                       # stage 1 (camera)
python main_real.py --stage 5             # + IMU, encoders, pose filter, LiDAR + SLAM
python main_real.py --motor-port COM7 --lidar COM8                       # explicit serial ports
python main_real.py --lidar tcp://192.168.4.1:8888                       # sensor board over Wi-Fi
python main_real.py --camera 1                                           # webcam index
python main_real.py --camera-source realsense --depth                    # RealSense colour + depth
python main_real.py --yolo --vo                                          # YOLO and visual odometry on
python main_real.py --host 0.0.0.0                                       # dashboard reachable from a phone (trusted Wi-Fi only)
python main_real.py --autostart                                          # start the mission immediately
python main_real.py --record                                             # record every control tick to recordings/ (replay: main_replay.py)
python main_real.py --hz 20                                              # control loop rate (default runtime.control_hz, 50 on the rover)
python main_real.py --telemetry --telemetry-host 0.0.0.0 --no-dashboard  # v8: stream to a ground station, no local web page (section 20)
```

`--telemetry` switches the stream on (default 127.0.0.1:8770); `--telemetry-host` and `--telemetry-port` set where it listens
(giving either also switches it on); `--no-dashboard` skips the local web dashboard. `main_sim.py` has the same four
telemetry flags. The first rover runs of the v8 code follow `ROVER_DAY.md` (section 20).

Then open **http://127.0.0.1:8765**. Every port, the camera index and the camera type can also be chosen later in the
**Connections** tab; choices are saved to `config/user_overrides.yaml`.

### Simulator (no hardware, no Webots)

```bash
python main_sim.py                        # stage 6, rulebook arena with rocks and craters, starts the mission
python main_sim.py --clean --stage 4      # empty arena
python main_sim.py --depth --yolo --vo    # with the depth camera, the simulated YOLO and visual odometry
python main_sim.py --speed 3              # three times faster than real time
python main_sim.py --imu-mount 90 0 180   # IMU mounted rotated: try the IMU mount calibration on it
python main_sim.py --no-autostart --port 8770
python main_sim.py --telemetry --no-dashboard   # v8: stream only, view it with ground_station.py (section 20)
python main_sim.py --record --seed 3            # record the run; --seed changes the random world
```

Edits in the Setup tab change the simulated world immediately (add a rock and it is there).

### Webots

See section 12. In short: `python tools/make_world.py`, copy `protos/` and `aprilTags/` from your original Webots
project next to `worlds/`, open `worlds/lunar_arena.wbt`, press play, open http://127.0.0.1:8765.

### One part at a time: `tools/run_part.py`

```bash
python tools/run_part.py lidar              # sensor board only: LiDAR view, rate, link load        -> Dashboard tab
python tools/run_part.py imu                # sensor board only: 3D attitude, graphs, calibration     -> Sensors tab
python tools/run_part.py camera [--yolo]    # camera + tags (+ YOLO boxes)                            -> Vision tab
python tools/run_part.py depth --camera-source realsense                                           # -> Vision tab
python tools/run_part.py map                # LiDAR + IMU + SLAM; drive with the pad; map saved      -> Setup tab
python tools/run_part.py motors             # motor board only: drive pad, inversion switches, ramps
python tools/run_part.py calibrate          # everything; opens and runs the Self-test
python tools/run_part.py pattern square     # drive a pattern, compare odometry sources              -> Tools tab
python tools/run_part.py tune               # auto-tuner (prompts also answerable in the console)    -> Tools tab
```

Add `--sim` to any of them to try it on the simulator first. The console prints a one-line status every second and
shows prompts from the self-test and the tuner (type the option or press Enter for the first one).

## 3. The arena, coordinates and the Setup tab

### Frames

| Frame | Origin | Axes | Headings | Used by |
|---|---|---|---|---|
| layout | top-left of the drawing | x right, y **down**, metres | degrees, 0 = right, 90 = down | `config/arena.yaml`, `data/layout.json` |
| display | top-left of the **real** arena | as layout, after the flips | as layout | the Setup map and every map in the dashboard |
| internal | bottom-left | x right, y **up** | radians, counter-clockwise | everything in the code, Webots |

`autonomy/world.py` converts between them. If the real arena is the drawing mirrored left-right (the start zone is
top-right when you look at it from your usual side), switch **Flip horizontal**; mirrored top-bottom, **Flip vertical**.
Flips are applied to everything at once and the controller is rebuilt. A saved LiDAR map is only reloaded when the
flips (and arena size) are the same as when it was saved.

### The layout file

`config/arena.yaml` is the factory layout from the rulebook drawing: zones, berm, start pose, three tags (placeholder
positions), task points and obstacles. Do not edit it for day-to-day changes; use the Setup tab, which writes
`data/layout.json` (the factory file stays as a reference; **Reset layout** goes back to it).

### Setup tab

* **Select / drag**: drag a tag's square to move it, its arrow tip to turn it (the arrow is the direction the tag
  faces). Same for the start pose (green) and task points (purple). Drag rocks (grey) and craters (brown, dashed).
* **Selected panel**: type exact values. For tags: `sigma` = how far the real tag may be from this position (it widens
  the tag measurement noise so a slightly misplaced tag does not drag the pose estimate around), `z` = height of the
  tag centre (simulator only), `size` = black square size.
* **+ Rock / + Crater / + Tag / Delete** tools; the Delete key removes the selected item.
* **Start pose**: the pose filter starts here with the given uncertainty (`sigma` m and degrees). Put the rover there
  before pressing Start. "Reset the pose estimate to the start pose" re-initialises the filter at any time.
* **Capture a tag position**: put the rover on the start pose, turn it so the tag is in view, choose the tag id and
  press Capture. The tag's position and facing are measured by the camera and stored. With "use the current
  estimate" you can capture from anywhere once the rover is localised.
* **Task points**: named map positions with a heading, used as `p:name` in the tour or the roles (for example
  `excavate` inside the excavation zone, `dump` facing the berm). They need stage 4+ (a pose filter).
* Layers: LiDAR map, current scan, trail, SLAM keyframes, breadcrumbs (used for retracing), learned obstacles, uncertainty circles.

Known rocks and craters in the layout are used three ways: the planner avoids them (craters through the "blind"
layer the LiDAR cannot fill in), SLAM uses the rocks as part of its prior map and as landmarks, and the simulator
places them. Switch that off with `yolo.use_layout_prior: false` and `slam.use_prior_map: false` if the layout is
not reliable (for example when the organisers randomise rocks).

## 4. Dashboard tour

* **Header**: mission and navigator state, motor link, manual (RC) indicator, stage selector, Start / Stop / Retry /
  E-STOP / Clear, Self-test.
* **Dashboard**: camera with tag overlays (and YOLO boxes), LiDAR in the robot frame, world map, status table,
  hold-to-drive pad, **inversion switches** (swap left/right, invert left / right / steering / forward-backward,
  camera rotate 180 / mirror left-right / flip top-bottom, LiDAR clockwise), mission mode / tour / roles,
  **sensor on/off switches** (camera, IMU, encoders, pose filter, LiDAR, mechanism, SLAM, depth, YOLO, VO), the tuning
  sliders (saved automatically) and the latest events.
* **Narrative and command chain** at the top of the Dashboard tab and the **Behaviour** tab (state machines, thresholds, mission plan, search order): section 15.
* **Setup**: section 3 (also waypoints and routes, section 15).
* **Sensors & graphs**: 3D attitude (drag to rotate the view; red face = front), BNO055 calibration bars with buttons
  to query / save calibration / re-detect the IMU, per-wheel slip from four encoders (skid front-vs-rear, encoder yaw
  rate vs gyro), odometry sources compared over the last 10 s in %, the sand-collection index, and **live graphs**:
  presets (Motion, IMU, Wheels, Odometry %, Pose, SLAM, Perception, Hardware) or any of about 70 signals, 30 s to 10 min,
  CSV export.
* **Vision / SLAM**: camera, colourised depth image with floor residual, YOLO status / model path / confidence,
  SLAM match score and loop closures, visual odometry status, learned obstacles.
* **Tools**: pattern test, auto-tuner, persistent memory (save / load / clear / resume pose).
* **Connections**: motor board, sensor board (serial port or TCP, baud), camera (webcam index or RealSense, "Find
  cameras" probes indices 0-5), mechanism board, problems list.
* **Log**: up to 5000 events in memory (DEBUG to ERROR), category filters, text search, follow, download as JSON
  lines. Everything except DEBUG is also written to `logs/<date>_stage<N>_<profile>.jsonl` together with a status
  sample every 0.2 s.
* Deep links: `http://127.0.0.1:8765/#sens` opens a tab directly (`#setup`, `#vis`, `#tools`, `#conn`, `#log`, `#selftest`).

## 5. First bring-up on the real rover (checklist)

The v8 code (perfboard v2, encoders, new self-test, competition mode) has its own day plan: **`ROVER_DAY.md`**. Follow that one
for the first run of v8 and use the list below as the background. Set `autonomy.mode: debug` for the first runs (section 20.1).

1. Flash `firmware/lidar_imu_esp32` to the sensor board (libraries: Adafruit BNO055, Adafruit Unified Sensor). Wire
   the BNO055 to SDA 21 / SCL 22 / 3.3 V / GND. Keep your motor sketch as it is.
2. `python tools/serial_budget.py`: about 60 % at 921600 baud. If you use the original LiDAR-only sketch it is 94 %; prefer TCP.
3. `python main_real.py --stage 0`, open Connections, pick the ports (or leave "auto"), check the problems list is empty.
4. Wheels off the ground. Self-test: Connections, Receiver/CH5, LiDAR bandwidth and rate, LiDAR axes, BNO055 on the
   board, BNO055 calibration (then it is stored on the board), IMU mounting orientation, IMU turn direction, gyro units,
   IMU drift, camera and tag scale, motor mapping, watchdog. **Save fixes**.
5. Wheels on the floor: Search-turn PWM calibration, camera / LiDAR alignment (tag on a post in view), depth floor
   calibration if you have the RealSense. Camera intrinsics (chessboard) and camera yaw offset (tag on the centre line).
   Save fixes.
6. Setup tab: flips, tag positions (capture them from the start pose), start pose, task points, known rocks/craters.
7. Tools > Auto-tuner: Minimum drive PWM, Drive straight (trim), Command model (tag in front), Latencies (tag in
   front, IMU on), Search sweep speed (marker 0 in view), Turn PID, Acceleration limit. Apply, test, Save.
   Do Command model before trusting stage-1 driving: the search counts its turns with it when there is no IMU.
8. Tools > Pattern test: square and out_and_back; tape-measure the real end offset and enter it. This tells you which
   odometry source to trust on your sand (and whether visual odometry is worth turning on for driving).
9. Stage 1 tour, then 2, 4, 5 and finally 6. Keep a log of each stage (logs/ is written automatically).

## 6. Self-test and calibration steps

Every step: **Run** (on its own), **Skip**, **Disable** (turns that sensor off). Fixes apply live and are written to
`config/user_overrides.yaml` only when you press **Save fixes**.

Since v8 the page also has **Run all** (guided order), **Quick check**, **Discard** per proposal and a printable **Report**, and the
list has three new steps (Encoders, Self-detection mask, Depth marker and field of view) that the table below does not show.
**Standing-still test (all at once)** (2026-12-26) runs IMU drift, tag scatter, IMU stream, camera, depth floor, depth marker, body mask and LiDAR rate at
the same time: about 25 s instead of 64 s. It starts at once, without a Ready button, and so does every single step that only needs a rover standing still. If no tag is in view the rover turns slowly on the spot, one lap at most, until it sees one 0.7-4 m away (3 s after
saying so; Cancel stops it, the tick box forbids it); it stops at once when it drives instead of turning. It cannot drive nearer to a tag. **Run all** uses the same single stop.
See section 20.7 and `CALIBRATION.md` (v8 part). Open the page directly with `http://127.0.0.1:8765/#selftest`.

| Step | What you do | What it sets |
|---|---|---|
| Connections | nothing | reports missing boards / streams |
| Receiver / CH5 | flip CH5 to manual and back | checks CH5 > 1500 = manual |
| LiDAR link bandwidth | nothing | warns above 75 % of the serial link |
| LiDAR rate and coverage | nothing | scans/s, points, sector coverage |
| LiDAR axes | object in front, then on the left | `lidar.yaw_deg`, `lidar.mirror` |
| IMU stream | keep still | rate, noise, calibration flags |
| BNO055 on the sensor board | nothing | presence, IMUPLUS mode (magnetometer off), stored calibration |
| BNO055 calibration | keep still, then tilt gently in several directions | stores offsets on the board (`IMU_SAVE`) |
| IMU mounting orientation | keep still on level ground, then let it drive (or push it) forward, then a left turn | `imu.mount_matrix` |
| IMU turn direction | turn by hand counter-clockwise | `imu.yaw_sign` |
| Gyro units | it turns (or you turn it) about 90 degrees | `imu.gyro_scale` (rad/s vs deg/s) |
| IMU heading drift | keep still 20 s | `imu.yaw_drift_deg_per_min` |
| Camera focal length (v5) | tag at 3 tape-measured distances (you measure the printed tag first) | `camera.hfov_rad` (the field of view; this is what is wrong when tag distances are wrong) |
| Camera and tag scale | tag at a tape-measured range | reports the range error and asks: fix the focal length (recommended) or the tag size |
| Camera intrinsics | hold a printed chessboard at ~20 positions (it captures automatically) | `config/camera_calibration_WxH.yaml`, `camera.calibration_file`, `camera.hfov_rad` |
| Camera yaw offset | tag straight ahead on the rover's centre line, 1.5-3 m | `camera.yaw_deg` (a skewed camera makes the rover drive off to one side) |
| Camera / LiDAR alignment | tag on a post 1-3 m away | `lidar.yaw_deg` fine offset; warns if ranges disagree |
| Depth floor calibration | clear floor ahead | `depth.z_m`, `depth.pitch_deg` |
| YOLO ground projection | one rock at a tape-measured distance | `camera.pitch_deg` |
| Visual odometry scale | it drives 0.6 m | suggests `camera.z_m` |
| Visual odometry vs tag range (v5) | it drives 1.5 m toward a tag | names the suspect (height / pitch / tag size), `camera.z_m` or `vo.scale` |
| Turn direction and size (v5) | it turns LEFT 90 deg, then RIGHT 90 deg, slowly | `hardware.invert_turn`, `imu.yaw_sign`, `imu.yaw_scale`, `imu.gyro_scale`, `search.turn_stop_lag_s`, `cmd_model.w_gain` |
| Motor mapping | tell it which wheels moved | `hardware.swap_sides`, `invert_left`, `invert_right` |
| Rear camera (2026-12-26) | it turns laps in front of a tag and drives nearer, see 6.1 | `camera_rear.x_m`, `y_m`, `z_m`, `pitch_deg`, `yaw_deg`, `hfov_rad`, `verified` |
| Search-turn PWM | nothing (floor) | `search.turn_pwm`, turn rate; fixes swapped steering |
| Command watchdog | nothing | motors stop when commands stop |
| Mechanism board | nothing | handshake |

### 6.1 Rear camera (`rear_cal`)

Measures the small camera that looks backwards against the front camera. **Tried in the kinematic simulator only, UNVERIFIED on the rover.**

1. Before: front camera measured (`Depth camera floor calibration`, saved; `realsense_mount.x_m` and `y_m` by tape and `x_verified: true`; the CAD model says 0.16 m left, the setting says 0, and that error would go into the rear camera's values), otherwise the step refuses. `Turn direction and size` passed.
2. In `config/user_overrides.yaml`: `camera_rear: {enabled: true}`, leave `verified: false`, start the rover programs again. An unmeasured rear camera is used only while it agrees with the front one.
3. Rover 2.5-4 m in front of an upright tag of the size in `vision.tag_size_m`, floor free to the tag and 1 m all round, E-stop in the hand. Tick `may turn by itself`.
4. Run **Rear camera**. There is no Ready button: it looks for a tag, says that it will turn, waits 3 s and turns one slow lap with stops. It asks once before it drives nearer, and repeats the lap at
   up to two more distances (about 2.5 minutes in all). Cancel and E-STOP end it at any time; it never turns more than `search.spin_cap_deg` at one spot.
5. Read the result: every value with its uncertainty (95 %), and how far front and rear camera disagreed before and disagree now. **Save fixes** keeps it. Then start the rover programs again: the
   camera reads its position only at the start, and until then its sightings are not used.

* **What cannot be told apart:** at one distance, lens height and tilt look the same, and so do forward offset and field of view (distance scale). That is why it needs 2-3 distances. What stays unclear is asked
  from you as a tape value; without one it says so and proposes nothing. Forward and sideways offset are the weakest values (about 4-6 cm) because the rover does not turn exactly about its own centre: a tape is better there.
* **Nothing is changed or saved** when there is no tag, only one distance, a blocked turn, pictures that contradict each other, or when front and rear still differ by more than `calibration.rear.agree_deg` / `agree_range`.
* **Afterwards:** the rover goes on comparing the two cameras while it drives and warns in the event log and beside the rear picture when they do not agree any more (4 deg or 10 %).
* It does not see a wrong tag size (both cameras look at the same tag); the front camera's own errors go into the rear one's values and are part of the stated uncertainty as far as they are normal (1 cm, 0.4 deg).

## 7. Pattern test and auto-tuner

### Pattern test (Tools tab, or `tools/run_part.py pattern square`)

Drives `square`, `out_and_back`, `figure8`, `spin` or `straight` (size, speed and turn rate adjustable) and
records, from the same start, the dead-reckoned path of every source: **cmd** (command model), **enc** (encoders),
**imu** (IMU velocity + yaw), **vo** (visual odometry), **ekf** (fused filter), **slam** (scan matches) and **truth**
(simulator / Webots supervisor). The table shows each source's closure error (a returning pattern should end where it
started), end pose, path length and, with truth, error vs truth and path-length error in %. On the real rover enter
the tape-measured end offset (forward, left, degrees) to get real errors. Results are also saved to `logs/pattern_*.json`.

The drive is **closed loop** (v8; section 20.2): a turn ends when the measured yaw change (IMU, else filter / encoders / command model) reaches
the target, a straight leg when the measured distance does; each segment has a time-out of 3x its nominal time, and the coast
after a stop is made up by the next segment of the same kind (`pattern.settle_s`). It **refuses to start** under E-STOP, RC manual
(CH5), a safety hold, a down motor link, a critical watchdog or a running mission (the state line says why). If the safety
supervisor holds the motors (LiDAR watchdog, manual...) the segment clock **pauses** ("held by safety: <reason>") and the run aborts
after `pattern.hold_abort_s` (10 s) with the reason; a pivot is never skipped silently. On hardware pivots use the raw
`search.turn_pwm`. The result (and the Tools panel) lists per segment: requested vs measured yaw / distance, held time, result.

### Auto-tuner (Tools tab, or `tools/run_part.py tune`)

| Experiment | How | Result (pending until Apply / Save) |
|---|---|---|
| Search sweep speed | (v5) LEFT 45 deg and back RIGHT 45 deg per setting in front of marker N at rising rates (or PWMs on the rover), closed loop; a setting counts as reliable if the marker is seen in at least `search.min_frames_in_view` frames every pass | `search.sweep_rate_rad_s`, `turn_rate_rad_s` (90 % of the fastest reliable), `search.turn_pwm` on hardware |
| Minimum drive PWM | rising forward PWM until the IMU feels motion (vibration or acceleration) | `hardware.pwm_min` |
| Turn PID | 30-degree step turns over a (kp, kd) grid, guarded; cost = settling time + overshoot | `approach.k_w`, `approach.kd_w` |
| Acceleration limit | forward pulses at rising acceleration, measuring the IMU slip ratio; it backs up after each | `safety.accel_mps2`, `decel_ramp_mps2` |
| Approach trials | drives to marker N for each (v_max, k_w); returns to the start by itself at stage 4+ | `approach.v_max_mps`, `approach.k_w` |
| Command model | drives toward / back from a tag and turns 20 degrees each way; the tag range (camera) and the IMU (or the tag bearing) measure the real motion | `cmd_model.v_gain`, `cmd_model.w_gain` |
| Drive straight | drives straight forward and back, corrects after each run (rover only) | `hardware.trim_right` |
| Latencies | wiggles with a tag in view (camera bearing vs IMU heading), one turn step (gyro response), IMU line gaps | `camera.latency_s`, `cmd_model.lag_s`, `safety.cmd_delay_s` (only ever raised), `imu.predict_max_s` |

Edit the value lists in each experiment's row to change what is tried. Every trial is logged (category `tune`). (v5) Every experiment announces its motion before it moves, turns closed loop, and has a declared motion budget (see CALIBRATION.md); the budget is shown in its row and enforced.

## 8. Module reference

### core.py (the loop) and the threads around it
Per step: IMU attitude/heading (every 100 Hz sample of the batch) -> odometry source (healthy encoders > IMU velocity >
command model; heading: IMU > camera gyro > command model) -> filter predict (UKF) + IMU yaw update (yaw noise grows
with time since the last tag, because there is no magnetometer) -> the camera frame goes to the vision worker;
finished results (tags, VO, camera gyro) are moved from their capture time to now with the odometry history, then tag
fixes, IMU re-zero, keyframe priors, marker memory, camera coverage -> LiDAR (deskew, latency, landmarks, scan
matching, keyframes, loop closure, map only with a good pose and slow turning) -> depth -> YOLO results -> navigator /
mission -> safety + ramps -> telemetry. Any exception stops the rover and faults the mission with the trace in the log.

Rates on the rover (each part runs as fast as it can, data passes with time stamps):

| Thread | Rate | Notes |
|---|---|---|
| camera (`Webcam`) | camera rate (30 fps at 720p MJPG) | stamps each frame at grab time minus `camera.latency_s` |
| vision worker | as fast as detection allows (~20-30 Hz at 720p with `quad_decimate: 2`) | always takes the newest frame, never queues; AprilTag C code and OpenCV release the GIL |
| sensor serial reader | every line (~3000/s) | O(1) per line; every IMU sample queued with a host time (board clock offset tracked) |
| control loop (`App.run_forever`) | `runtime.control_hz` (50) | deadline scheduled; `status.timing` has the ms per section |
| motor sender | `hardware.cmd_hz` (20) | unchanged protocol |
| dashboard | on request | the camera image is shrunk before drawing / JPEG encoding |

Gap filling (`autonomy/channels.py`): readers ask a channel for a value at a time and get it measured, held or
predicted (lower priority), or stale. Used only where a value is needed every cycle: the camera-gyro rate between
frames (held `vo.visual_gyro_hold_s`), the IMU velocity between samples (carried forward), the tag target between
detections (dead-reckoned by the navigator, as before). The auto-tuner's Latencies run sets the horizons.

### imu.py, imu_motion.py
* Parses the 19-field `IMU` line (quaternion, gyro, linear and total acceleration, calibration) and the old 10-field line.
* `ImuMount` maps sensor to robot axes (`imu.mount_matrix`), giving robot roll / pitch / yaw.
* `ImuMotion` integrates forward acceleration into velocity, pulled toward a reference (encoders when healthy,
  otherwise the command model with a long time constant, or visual odometry when on) and zeroed when standing still,
  with accelerometer bias tracking. It detects: **slip** (speed gain much smaller than expected for several checks
  in a row), **turn drag** (gyro rate much smaller than commanded), **stall** (driving, but no vibration and no
  acceleration), **tilt** (warn / stop), **impact**. While slipping, `speed_scale` drops by
  `imu.slip_slowdown_per_s` per second down to `imu.min_speed_scale` and recovers slowly; the safety supervisor
  applies it. Tilt beyond `tilt_stop_deg` stops the rover.

### ukf.py / ekf.py (pose filter)
3 states [x, y, yaw]. `ekf.kind: ukf` (default) is an unscented filter: 7 sigma points through the real motion and
landmark functions, so the reported uncertainty stays honest after long turns with a poor heading; `ekf` is the old
extended filter (same interface, switch back any time). Tag fixes are gated (Mahalanobis); each tag's `sigma` adds to its noise. If three consistent
fixes from **close** tags (< `ekf.reinit_max_range_m`) are all rejected, the start pose was wrong or the rover was
moved: the filter re-initialises from them (logged as a warning). Also: absolute pose updates (scan matching), landmark
updates (rocks / poles), loop-closure corrections.

### slam.py and lidar_proc.py
* Occupancy grid (log-odds) plus two extra layers: the **prior** (arena walls, layout rocks, tag poles) used by scan
  matching and the planner, and the **blind** layer (craters from the layout, YOLO and the depth camera) used only by
  the planner. Far hits add less occupancy, so the map gets sharper as the rover gets closer.
* Scan matcher: coarse-to-fine correlative search against a likelihood field, window sized from the filter's
  uncertainty; far points weigh less (`slam.range_w0_m`); the per-axis sigma grows where the optimum is flat (for
  example along a straight wall). Matches below `slam.min_score`, or ones that jump to the window edge, are refused.
* Landmarks: arcs in the scan (rocks, tag poles) are fitted with circles and matched to known positions.
* Pose graph: keyframes every 0.5 m / 20 degrees with odometry edges, tag and scan-match priors, and loop-closure edges
  found by matching the new keyframe against old ones nearby. Gauss-Newton optimisation; after a loop closure the
  map is rebuilt in the background from the corrected keyframes.
* Planner: A* on the inflated grid, line-of-sight pruning, pure pursuit that never cuts a corner through an obstacle;
  when the safety corridor blocks it for 1.5 s it backs off 0.25 m, inflates a little more and replans.

### navigator.py (approach, search, avoidance)
* Approach: steer to the stand-off point S in front of the tag (P + D on the measured yaw rate + optional I), turn on
  the spot above `turn_only_deg`, trapezoidal braking into S, align with the tag at the end.
* Search, in order: **retrace** (tag seen on this leg and then lost: drive back along the breadcrumbs to where it was
  seen) -> **aim** (the map / memory says where the tag is: turn so that sector is swept first) -> **continuous sweep**
  in one direction at `search.sweep_rate_rad_s`, capped so the tag stays in view for `min_frames_in_view` frames ->
  after 360 degrees, **recover**: move toward the expected stand-off (backing off along the tag normal if already there)
  or zig-zag outward, then look again; `max_recoveries` (0 = never give up). `search.mode: stepped` turns in
  steps with short pauses instead (still one direction).
* Sand-safe search (v4): at most `search.spin_cap_deg` (720, hard limit) of pivoting on one spot; above it turns
  become arcs at least `arc_min_radius_m` wide and the search moves on. The spot only counts as left after
  `spot_reset_m` (0.8 m) of commanded driving. After a failed look-around the next spot is, in order: a **vantage
  point** of the tag if it is remembered (`data/markers.json`, from real sightings; layout positions only if
  `search.vantage_from_layout`), then **open space** (away from walls / rocks), then **explore** (the free spot that
  shows the most floor the camera has not seen yet). Every spot is at least 0.8 m from the earlier ones.
* Marker memory: every sighting with a good pose (std < 0.3 m) refines where the tag really is and remembers good
  viewpoints; confirmed after 3 consistent sightings; relearned if the tag was moved. It is used by the search only
  (feeding it into the filter would let pose and tags drift together); "Use them in the layout" (Tools > Memory)
  copies confirmed ones into the layout after you have checked them.
* Approach: the tag normal is smoothed (more at range) and a single flipped normal is ignored, so the stand-off point
  does not jump sideways; turn-on-the-spot has hysteresis (`approach.turn_exit_frac`).
* Task points (`p:name`): drive by the pose estimate; with no trusted pose it first looks around for any tag.

### mission.py
`tour` visits tags / task points in `mission.tour`; `cycle` repeats goto excavation -> excavate (arm down, advance,
arm up, retreat) -> goto dump -> dump. Roles can be tags or task points (`p:excavate`). Manual takeover resumes
safely; mechanism errors fault the mission.

### safety.py
Outranks everything: e-stop, manual, dead link, stale LiDAR, tilt -> stop. The forward corridor (from the body's
leading edge) is checked against the LiDAR scan **and** fresh depth / YOLO / crater points; speed is reduced to what
can stop within the measured clearance. Then the IMU slip scale and the trapezoidal ramps.

### depth.py, yolo.py, vo.py, zones.py, filters.py, potential.py
Sections 10, 9 and below. `yolo.py`: several models, one thread each (section 9a). `zones.py`: zone readout + pose plausibility (9a). `filters.py`: particle filter, filter bank, tag calibration (9b). `potential.py`: the potential-field map for planning (9c). Visual odometry tracks floor features (Lucas-Kanade, forward-backward check), projects them
onto the floor using the camera height and pitch (that is where its scale comes from) and fits the planar motion with
RANSAC. It refuses a featureless floor. It always measures (for the pattern test and graphs); it drives the filter only
with `vo.use_for_odometry` (dashboard switch).

### metrics.py
* Wheel metrics: rim speed per wheel, slip per wheel vs the IMU-derived chassis motion, front-rear skid per side,
  encoder yaw rate vs gyro.
* Odometry comparison: distance per source over 10 s and its % difference to the best available source.
* Sand-collection index: speed deficit under load during the excavation advance + pitch change after lifting + vibration.
  Enter a weighed mass after a pass ("Calibrate last pass") to turn the index into kg.

### app.py, dashboard.py, web/
`App` owns everything; `command()` handles dashboard actions, `set_param()` changes and saves settings,
`rebuild()` re-creates the core (stage / feature / flip changes) while keeping connections and saving memory first.
The dashboard is a standard-library HTTP server; the page is plain HTML + JavaScript (`web/index.html`, `web/app.js`).

## 9. Training a YOLO model for rocks and craters

No model is supplied. A small one trained on your own arena photos works far better than a generic one.

1. Collect 300-1000 images with **your camera at its mounting height and pitch**: rocks and craters at 0.5-4 m, varied
   lighting, partly visible ones, and empty sand (negatives). `tools/run_part.py camera` shows the feed; save frames
   with any capture tool.
2. Label with two classes, `rock` and `crater` (Roboflow, CVAT or Label Studio; YOLO format).
3. Train (ultralytics): `yolo detect train data=rocks.yaml model=yolov8n.pt imgsz=640 epochs=100` (a laptop GPU helps; the
   "n" size runs at a few frames per second on a CPU, which is enough: `yolo.every_s` is 0.35 s).
4. Copy `runs/detect/train/weights/best.pt` to `models/rocks_craters.pt` (or set the path in the Vision tab). Other
   class names can be mapped with `yolo.class_map`.
5. Turn YOLO on, run the self-test **YOLO ground projection** step with one rock at a measured distance.
6. Check the Vision tab: detections, rate, learned landmarks; `yolo.conf` slider; `yolo.min_hits` sightings are needed
   before a landmark is trusted, landmarks that should be visible but are not seen are forgotten.

Detections are projected to the floor from the camera height and pitch (rocks from the bottom edge of the box,
craters from the lower part); boxes whose floor point is too close to the horizon are ignored (`yolo.min_depression_deg`).

## 9a. Vision models, multi-pass tags and the zone readout

### YOLO models (three, each on its own thread)

| Name | What | Weights | Becomes |
|---|---|---|---|
| `rocks` (`yolo.model`) | your own rock / crater model | `models/rocks_craters.pt` (not supplied, section 9) | rock, crater |
| `pothole` (`yolo.models.pothole`) | YOLOv8s pothole detector (Apache-2.0, trained on road photos) | `models/pothole_yolov8s.pt` (supplied) | its class `0` -> **crater** |
| `objects` (`yolo.models.objects`) | COCO YOLOv8n, 80 classes (AGPL-3.0) | `models/yolov8n.pt` (supplied) | **person -> obstacle**; any other class -> obstacle only when it is **in the path** (ahead, within half the rover width + `yolo.path_margin_m`, closer than `yolo.path_max_m`), else just a label |

Sources, licences, checksums and the AGPL note: `models/README.md`. Install: `pip install ultralytics` (already installed on this laptop; its torch is the
**CPU** build). To use the RTX 4050: `pip uninstall -y torch torchvision` then
`pip install torch torchvision --index-url https://download.pytorch.org/whl/cu130` (about 2.5 GB; `cu126` also works), check with
`python -c "import torch; print(torch.cuda.is_available())"`. Without CUDA the CPU path is used automatically with the smaller input size.

* Turn YOLO on in Sensors on / off (`yolo.enabled`); every model also has its own switch in the Live tab (`yolo.rocks_enabled`,
  `yolo.models.pothole.enabled`, `yolo.models.objects.enabled`), a confidence slider and a rate limit slider ("Vision models" group). A model is loaded
  the first time it is switched on (in its own thread: switching on never stalls the control loop).
* `device: ""` = CUDA when torch sees one, else CPU; `imgsz` (640) is used on a GPU, `imgsz_cpu` (416) on the CPU; FP16 on the GPU.
* **Results are moved to now**: a detection carries the capture time of its frame; the odometry history (`core.hist`) tells how far the rover moved since,
  and the object is placed on the map from where the camera WAS (exactly like a tag sighting). People are `dyn` landmarks: they leave the obstacle map
  `yolo.dynamic_ttl_s` (6 s) after the last sighting and are never saved. Each model has its own safety-corridor source (`yolo:<name>`).
* **Where to see it**: camera view (box + class + confidence, colours: rock grey-blue, crater orange, obstacle / unknown red, label green; a crater
  from the pothole model says `crater (pothole)`), the narrative ("Camera sees: person 1.5 m ahead, ..."), Vision tab > "YOLO models" table (state,
  device, input size, ms per image, images per second, detections now, error text), Connections > problems (missing package / weights are listed
  there for the models that are switched on), graph signals `yolo.<name>_ms`.
* **Nothing installed / no weights**: the table says "ultralytics is not installed. Install: pip install ultralytics" or "weights not found: ..." and that
  model is skipped; the others, the tag detector and the whole core keep running (tests: `tests/test_vision_models.py`). Your own rock model
  missing is not reported as a problem.
* **Honest limits**: the pothole weights were trained on asphalt road photos; lunar-sand craters look different, expect misses and some false alarms until
  you fine-tune on your own arena photos (section 9 applies, start from `models/pothole_yolov8s.pt`). COCO has no "rock" or "crater" class; a rock
  may be called "sports ball" or "cake" and, if it is in the path, becomes an obstacle (that is the intent). The simulator and Webots run only the simulated
  detector (the shipped models never run there: their camera images have no real rocks).

### Multi-pass AprilTag detection

`vision.pass_mode: fallback` (default) = the v5 behaviour: one tuned pass, the extra passes only after a miss. `vision.pass_mode: all` (Live tab switch
"Tag detector: ALL preprocessing passes ...") = every pass of `vision.passes` (default `gray, clahe, sharpen, morph, gamma`; also available: `bright`,
`dark` for over-exposed images, `adaptive`) on every search, concurrently in a thread pool. Each pass has its own detector object
(`vision.pass_nthreads` threads inside each). The detections are **merged by tag id**: the highest decision margin wins, but within 10 % of it the lowest
pose error; the number of passes that found the tag at about the same place is its confidence (`x3` on the camera view, `agree` in the status). ROI tracking
works as before (the passes run on the crops; full-resolution ROI re-checks use the tag-size decimation so five passes stay cheap). The Vision tab shows
per pass: hits / searches, how often it gave the winning measurement and its ms.

**Measured** on this 16-thread laptop (`python tools/bench_vision.py --pass-mode all [--yolo]`, 300 synthetic 1280x720 frames, hardware profile: 4 threads, decimate 2,
VO and camera gyro on; the machine was shared with other work, so repeat runs moved by 30 %: ranges are given):

| vision job per frame (all of `_vision_job`) | `fallback` (default) | `all` (5 passes, threads) | `all` + the two YOLO models on the CPU |
|---|---|---|---|
| median | 19-21 ms (48-52 Hz) | 19-35 ms (28-52 Hz) | 35-44 ms (23-28 Hz) |
| p95 | 46-126 ms (the 126 is the 100 ms fallback passes after a miss) | 48-76 ms | 86-90 ms |
| tag found in the frames where it was in view | 216 / 276 | 216 / 276 | 216 / 276 |

* **Verdict: `fallback` stays the default, `all` is opt-in** (the plan said: `all` by default only if 30 fps is kept; the median fits, the p95 does not,
  and next to CPU YOLO it does not). The vision worker drops frames instead of queueing, so a slow job costs vision rate, never control latency.
* **Why threads scale badly**: the pupil_apriltags detector holds the GIL for part of each call: 5 detectors in 5 threads finish in 52 ms where one takes
  23 ms (2.2x throughput on 16 threads), whereas 5 PROCESSES take 26 ms each (linear). A process pool for the passes would make `all` cheap enough for
  30 fps next to YOLO; it is not built (the plan asked for threads).
* Median cost per search at decimation 2: whole frame 14-16 ms single pass, 29-55 ms `all`; a tracked tag (crop only) 6-8 ms single, 10-18 ms `all`; the ROI re-check
  uses the tag-size decimation in `all` mode (5 passes at full resolution cost 130 ms).
* **Real webcam, end to end** (`--webcam-run`, index 0, DirectShow, 1280x720 MJPG asked): the camera delivered 19.4 fps in this room (automatic exposure,
  dim light: see the exposure slider, 30 fps needs a short fixed exposure), job median 19.1 ms / p95 26.9 ms in `fallback`, 28.1 / 40.5 ms in `all`
  (no tag in view, so every frame is a whole-frame search): both keep up with 19 fps; at 30 fps (33 ms per frame) `all` fits the median only.
* **YOLO cost** (`--yolo`, CPU, input 416): YOLOv8n alone 14 ms, the pothole YOLOv8s alone 30 ms; with both running on their own threads next to the tag
  detector 100-170 ms per image each (the CPU is shared; `torch_threads` 4). Each model takes at most one image per `every_s` (0.3 s), so this is still
  about 3 images per second per model. With a CUDA torch the models drop to a few ms (not measured here: this laptop's torch is the CPU build).
* `agree` (passes that found the tag) is on every tag in the status and `xN` on the camera view.

### Where am I: the zone readout and "pose doubtful"

Vision tab > "Where am I", and one sentence in the narrative ("Position: Obstacle zone (87 % sure)."): the zone of the pose estimate (start /
construction / obstacle / excavation, "between the zones", "outside the arena"; the layout and its flips from the Setup tab), and the confidence = the
share of the pose uncertainty (position std) that lies inside that zone. It is advisory, it never drives anything. **Pose doubtful** appears when the
sensors disagree with the pose although the filter is confident: a seen tag is further than its gate (`plausibility.tag_gate_m`, 3 x pose std,
12 % of the range) from where the pose says it is (checked BEFORE the tag corrects the filter); a tag that should be in view (close, near the camera axis, facing it) was not seen for
`plausibility.missing_s`; LiDAR beams pass through the arena walls (measured beyond the wall the pose predicts) in more than half of the beams for
`plausibility.lidar_hold_s`. Switch the wall check off (`plausibility.lidar_walls`) when the real room is not the layout size / has no walls.

## 9b. Pose filters: EKF, UKF and particle filter, swap or chain, calibrate with the tags

`ekf.kind` is the filter that drives the rover: `ukf` (default), `ekf` or `pf` (particle filter, 300 particles). All three have the same API and
the same motion model and measurement sigmas (`ekf.q_*`, `ekf.tag_sigma_*`, the IMU yaw sigma): the comparison is fair. `ekf.mode`:

| mode | what runs | output |
|---|---|---|
| `single` (default) | only `ekf.kind`; the plain filter object, zero overhead | that filter |
| `shadow` | `ekf.kind` plus `ekf.bank` on the same inputs | `ekf.kind` (the others only for comparison: error, NIS, distance to the output) |
| `fuse` | every filter in `ekf.bank` (ukf, ekf, pf when empty) | covariance intersection, weights 1 / trace(P): never more certain than the best member (they share their inputs, so a plain product of Gaussians would be over-confident) |
| `chain` | every filter in `ekf.chain` (default `[ukf, pf]`) | the first healthy one; LOST = its tag gate rejected the last `ekf.chain_lost_rejects` (2) close-range fixes in a row, or its position std is above `ekf.chain_lost_std_m` (1.5): the next healthy one takes over and the lost ones are re-seeded from it |

Change it live (nothing is rebuilt, the estimate is kept): Vision tab > **Pose filters** (mode, driver, which filters also run, chain order, noise scales
in the Live tab "Pose filter" group), or `GET / POST /api/filters` (`{action: set, mode, kind, bank, chain, noise_scale, pf_particles}`,
`apply_calibration`, `reset_calibration`), or `ekf.*` in `config/robot.yaml`. The Behaviour tab can use the same API.

**Particle filter**: systematic resampling when N_eff < `ekf.pf_resample_frac` x N, kernel roughening (Silverman bandwidth), a tag fix is accepted when ANY
particle supports it, and a rejected close-range fix injects `ekf.pf_inject_frac` of the particles around it: a wrong start pose or a lifted rover is
recovered by two consistent tag fixes (the Kalman re-initialisation rule needs three). `tools/bench_filters.py`: all three are below 0.2 ms per tick
(300 particles), the bank modes 0.3-1 ms; on the synthetic run (5 % odometry bias, a tag fix every 8th tick) the position error is 0.077 m EKF / UKF,
0.063 m PF, and the wrong-start recovery takes 3 / 3 / 2 fixes.

**Calibration with the markers** (what to do on the rover):
1. Drive normally (or just stand in view of a tag). The bank compares EVERY tag fix with each filter's pose before the update: RMS error in position and
   yaw against the tags and the mean NIS (normalised innovation squared; 3 = consistent). Vision tab > Pose filters shows the table and the verdict:
   mean NIS above 4.5 = too confident (the filter trusts its odometry too much), below 1.5 = too cautious; **Suggested scale** is the multiplier
   of that filter's process noise (`ekf.noise_scale.<name>`) that would bring the NIS to 3. At least 8 fixes within 3.5 m are needed for a verdict.
   **Apply suggested noise scales** writes them (live, saved) and starts a fresh window; repeat once.
2. Self-test **Pose filter calibration (tag scatter)** (`filter_cal`): rover standing still 1.5-3 m from a tag, 10 s: the scatter of the tag fixes is the
   tag measurement noise; it is compared with `ekf.tag_sigma_pos0 + tag_sigma_pos_k * range` (same for yaw) and, when it is more than a factor 2 off,
   sets `ekf.tag_sigma_pos0` / `tag_sigma_yaw0`. The scatter contains no bias: a bias (all fixes off in the same direction) is the tag size / FOV
   calibration (CALIBRATION.md) or the tag position in Setup.
3. The tag fixes are only a reference near the tag (`ekf.calibration_max_range_m`, 3.5 m): far fixes are noisy.

## 9c. The potential-field map (replaces the binary map for planning)

Inspired by the potential-field map construction of ShisatoYano's AutonomousVehicleControlBeginnersGuide (attractive potential to a goal, repulsive
potential around obstacles, gains `zeta`, `eta`, influence distance `rho`); written from the textbook method, no code copied (that file only wires a
mapper class from another module together, and the repository states no licence).

The LiDAR occupancy grid (log-odds hits, arena prior, craters) stays the sensor model: scan matching, SLAM and the saved map use it unchanged.
`lidar.map_mode: potential` (default; Live tab switch "Map for planning") changes what the planner sees:

* **lethal** cells: closer to an obstacle than the body radius + margin (+ the avoidance extra): exactly the cells the old binary inflation blocked (within one
  cell), so the rover is never allowed closer than before;
* outside them a **repulsive potential** `0.5 eta (1/c - 1/rho0)^2` over the clearance `c` up to the influence distance `lidar.field.rho0_m` (0.6 m);
* **A\*** (the global route; never gradient descent) uses `1 + cost_gain * U_rep / U_rep(rho_min)` as the step cost: in a corridor the route runs in the
  middle, through a gap it still squeezes; the line-of-sight pruning refuses shortcuts that cost more than the route they replace;
* the **path follower** can add a repulsive steering vector (away from the nearest obstacle, weighted by the potential, `lidar.field.apf_gain`) to the pure-pursuit
  heading, limited to `lidar.field.apf_max_deg` (35 deg). It is OFF by default (`apf_gain` 0): with it on (1.0) the cluttered-arena mission took 150-200 s of simulated time instead of
  100 s, because the rover keeps turning away from rocks it has to pass; the A* clearance cost alone keeps routes off the obstacles (105 s). Try 0.3-1 in tight, winding gaps;
* the dashboard map card shows the field as a heat map (blue low, red high, white = forbidden) with the planned path; goal fields: `PotentialField.image(goal)`.

Sliders (Live tab, group "Planner"): `cost_gain` (0 = shortest path), `rho0_m`, `eta`, `apf_gain`, `apf_max_deg`. `lidar.map_mode: binary` is the old behaviour.
The safety supervisor does not use the field: it reads the LiDAR corridor directly, as before.

## 10. Depth camera (RealSense)

`pip install pyrealsense2`, then Connections > Camera > Intel RealSense (or `--camera-source realsense --depth`).
The colour stream feeds the tag detector, the aligned depth stream feeds `depth.py`:
* raised points between `obstacle_min_h` and `obstacle_max_h` become a pseudo-scan (safety corridor and the map);
* floor points lower than `crater_min_depth` below the expected floor, within `crater_max_range_m`, become crater cells
  (merged into crater landmarks and the planner's blind layer).
Crater detection depends on knowing the floor: run **Depth floor calibration** on flat floor and keep `depth.x_m/y_m`
right. The "floor residual" in the Vision tab should stay near 0. In Webots the world's `camera depth` RangeFinder
is used; in the simulator a rendered depth image.

## 11. Persistent memory (`data/`)

| File | Content | Loaded when |
|---|---|---|
| `layout.json` | Setup-tab edits | always (unless `memory.use_saved_layout: false`) |
| `grid.npz` | LiDAR occupancy map + crater layer | `memory.load_map` and same arena size, flips and grid |
| `obstacles.json` | rocks / craters learned by YOLO and depth | as above |
| `last_pose.json` | last pose estimate | only with `memory.resume_pose` (or the "Resume last pose" button), within `resume_max_age_s` |
| `markers.json` | remembered tags (real positions, facing, good viewpoints) | with the map; used by the search |
| `meta.json` | the arena signature | - |

Saved every `memory.autosave_s` (15 s), on exit and before a rebuild. Tools tab: save / load / resume pose / clear map
/ clear obstacles / clear all. Clear the map when the arena changed (rocks moved).

## 12. Webots and the kinematic simulator

### Webots
1. `python tools/make_world.py` writes `worlds/lunar_arena.wbt` from your original world: 9 x 5 m arena with its
   corner at (0, 0) (so Webots coordinates are the internal frame), robot at the layout start pose with
   `supervisor TRUE` (ground truth for the pattern test, logs and simulated YOLO), tags at the layout poses, rocks as
   real cylinders, craters as dark discs (visual only: Webots craters are not holes), translucent zones.
   Re-run it after Setup edits.
2. Copy `protos/` and `aprilTags/` from your original Webots project next to `worlds/`.
3. Open the world, press play. The controller starts stage 6, autostarts and serves the dashboard. Keys in the 3D
   view: S start, X e-stop, C clear, R retry. Environment: `CATERPILLAR_STAGE`, `CATERPILLAR_AUTOSTART`, `CATERPILLAR_DASHBOARD`.

The adapter uses your world's devices: four wheel motors and sensors, `camera rgb`, `camera depth`, `imu inertial_unit`,
`imu accelerometer`, `imu gyro`, `laser`. The IMU heading gets an arbitrary offset (`webots.imu_yaw_offset_deg`) like a real BNO055.

### Kinematic simulator (`autonomy/sim/kinsim.py`)
Skid-steer kinematics with per-run wheel gain errors, turn slip, motor lag, per-wheel traction (`traction`) and global
slip (`slip_factor`) for slip tests, rendered camera (tags only; rocks are not drawn), optional textured floor for VO,
2D LiDAR ray casting (rocks, poles, walls; craters invisible), a BNO055-like IMU (any mounting rotation, vibration,
drift), four encoders, a depth image with real pits for craters, and a simulated YOLO from ground truth. True tag
positions differ from the map by `sim.marker_noise_m` / `marker_noise_deg`, like a real setup.

## 13. Tests

```bash
python -m unittest discover -s tests            # all 319 tests (about 20-25 minutes on a laptop)
python -m unittest tests.test_imu -v            # one file
python -m unittest tests.test_search.SweepTests -v                      # one class
python -m unittest tests.test_slam.LoopClosureTests.test_slam_finds_loop_and_corrects_drift   # one test
```

| File | Covers | Time |
|---|---|---|
| test_units | config, vision pose and bearing sign, parsers, EKF gate, encoders, safety, A*, search PWM | 1 s |
| test_hardware | motor protocol vs a fake of your firmware, mixer and all inversion switches, ramps | 7 s |
| test_world | layout, flips, frames, edits, persistence | <1 s |
| test_imu | IMU parsing, sensor-board protocol, LiDAR-only fallback, mount calibration, slip / stall / tilt / turn drag, drift | 4 s |
| test_perception | depth obstacles / craters / floor fit, YOLO projection and calibration, obstacle map, VO | 1 s |
| test_slam | scan matching, range weighting, landmarks, pose graph, loop closure, map rebuild | 2 s |
| test_memory | map / obstacles / pose persistence, setup edits, tag capture, task points | 6 s |
| test_search | one-direction sweeps, hinted aiming, frame-rate cap, retrace, recovery, wrong start pose, task point | 20 s |
| test_tools | pattern test, auto-tuner, self-test IMU / depth / LiDAR steps, dashboard HTTP API | 60 s |
| test_sim_missions | stage 1-6 missions in the simulator, manual takeover, stalled wheel, obstacle avoidance | 60 s |
| test_webots_mock | the Webots controller script against a mocked `controller` module | 40 s |
| test_arena | SLOW: full missions across the cluttered arena (SLAM, depth + YOLO vs no perception, full cycle) | 3-4 min |
| test_speed_search | UKF, channels / latency, IMU batch and scan timing, deskew, marker memory, planner, 720-degree spin limit, vantage search, new calibrations | 3 min |
| test_dashboard_v5 | LineTap (collapse, O(1), data lines), traffic on a fake motor link, narrative strings, command chain, timing signals, HTTP endpoints | 15 s |
| test_rates | same mission at 20 / 50 / 100 Hz, tick cost, `run_forever` reaches its rate, filter noise per second | 15 s |
| test_fsm | default plan == v4 plan, invalid plans rejected, edited plan runs, recovery order, Behaviour tab API, spin cap <= 720; **spec completeness** (every state constant / string state / assigned state of navigator.py and mission.py is a node with an edge into it), a hidden-tag search records a timeline in which every pair is an edge, the cursor API | 40 s |
| test_turns | turn guards (sign / cap / lead), inverted turn faults instead of spinning, AIM ends within 10 deg of its goal, `turn_check` (direction, x0.5 / x2 heading), tuner motion budgets | 60 s |
| test_camera_model | `cam_focal` recovers a rendered FOV that differs from the config, one model for every consumer, overlay, `vo_scale` | 20 s |
| test_waypoints | waypoint / route validation, save / load, flips, `follow_route` order and tolerance, pass-through, narrative, Drive route now | 25 s |
| test_potential | A12: distance transform, repulsive / attractive potential, lethal mask == old inflation, A* clearance and gap, binary mode unchanged, repulsive steering, map picture | 3 s |
| test_filters | A13: particle filter convergence / consistency / wrong-start recovery, bank API parity, single / shadow / fuse / chain, live reconfigure, calibration verdicts, `/api/filters`, chain mission, tag-scatter self-test | 20 s |
| test_vision_models | A11: multi-model YOLO (mocked: class map, projection to the obstacle map, moved to now, per-model switch / rate / confidence, threads, degradation without ultralytics / weights, device choice), zone readout, pose plausibility, tag multi-pass merge and detector | 15 s |
| test_watchdog | heartbeat watchdog (critical / soft), pivot stall, search time budget | 20 s |
| test_review_fixes | regressions from the v5 review: turn check on a stuck rover, retry time-outs, waypoint retry, yaw-scale jump, IMU heartbeat, ArUco distortion | 15 s |

Tests never touch your `config/user_overrides.yaml` or `data/` (they use temporary folders).

## 14. Troubleshooting

| Symptom | Look at |
|---|---|
| Rover turns away from the tag | Dashboard switches: Swap left/right (most likely), Invert steering; or run Motor mapping / Search-turn PWM |
| Drives backwards | Invert forward/backward |
| Will not turn while searching | `search.turn_pwm` slider, or auto-tuner "Search sweep speed" |
| Never sees a tag that is in the picture | camera mirror/rotate switches (a mirrored tag cannot decode), tag family/size, lighting; Vision tab |
| Sees the tag but the pose jumps | tag `sigma` in Setup, tag positions (capture them), `vision.tag_size_m`, camera calibration |
| "pose re-initialised from tag" in the log | the start pose (Setup) is wrong, or the rover was moved by hand |
| LiDAR shapes mirrored / rotated | self-test LiDAR axes, then Camera / LiDAR alignment |
| Scan match score low | LiDAR axes, `slam.max_match_range_m`, a lot of moving people around the arena |
| SLIP flagged on firm ground | raise `imu.slip_persist_evals` or lower `imu.slip_ratio_low`; check the IMU mount calibration |
| No IMU (CAPS imu=0) | BNO055 wiring / address; the board keeps looking for it every 5 s; "Re-detect IMU" button |
| LiDAR link over 75 % | use TCP, or check you flashed the compact-point firmware |
| Craters not seen | depth on and floor-calibrated? YOLO model loaded? A 2D LiDAR cannot see them |
| Saved map not loaded | arena flips or grid size changed since it was saved (by design) |
| Dashboard empty | another program owns port 8765, or the browser cached the old page (reload) |
| Turns 180 for a 90, or keeps spinning | Self-test "Turn direction and size"; the log says "turn sign mismatch" / "pivot stalled" |
| Tag distances wrong, VO scale wrong | "Camera focal length" self-test, camera overlay, hfov slider; measure the printed tag (CALIBRATION.md) |
| Webcam delivers 8-15 fps | Connections: camera setup / health text; `camera.exposure` slider (-6), another backend, a smaller size |

## 15. What is new in v5

All of it is also in CALIBRATION.md (calibration) and FLOW.md (flow); this is the operating summary.

**Dashboard**
* **What it is doing**: a sentence at the top of the Dashboard tab ("Mission step 2/4: go to tag 1 (dump zone). Tag in view at 2.3 m, 12 deg left; ..."), and the last 20 changes of situation underneath. Calibration prompts show up there too.
* **Command chain**: navigator wants -> after safety (with the limit reason) -> after the ramps -> mixer PWM (pivot override yes/no) -> the last serial line. Boxes turn orange where a command was changed and red where it was zeroed.
* **Motor ESP32 traffic** (Dashboard card, full view in Connections): the last 200 lines TX / RX with time, repeats collapsed (`DRIVE,..,0,0 x37`), TX/s, RX/s, last ACK age, seq sent / acknowledged, CH5; Pause and Copy. The sensor board shows its non-data lines in full and only counts LiDAR / IMU lines. In Webots / the simulator the panel shows the lines the hardware adapter WOULD send, marked "simulated".
* **Timing**: every section of a control tick is a graph signal `time.<section>_ms` (plus `time.tick_ms`, `time.loop_hz`, `time.overruns`, `vision.worker_ms / hz / dropped`, `camera.fps_actual`, `camera.age_ms`, `imu.rate_hz`, `lidar.scan_hz`); the **Timing** preset and a table (median / p95 / max of the last 10 s, red above its budget) are in Sensors & graphs.
* **Behaviour tab** (every state of the code is drawn; the page is made from `autonomy/fsm_spec.py`, which a test compares with `navigator.py` / `mission.py`):
  * *Mission*: the plan as a chain of steps (live highlight, done steps dimmed) and, below it, the **mission states** (STOPPED, GOTO, PAUSE, EXC_ARM_DOWN ... DUMP, SETTLE, MANUAL, RECOVER_ARM, FAULT, DONE) with the arrows between them.
  * *Navigator: overview*: the approach states (START, VISUAL, MAP, BLIND, ALIGN, AVOID), the end states (ARRIVED, NO_PATH, TURN_FAULT, NOT_FOUND) and one box SEARCH holding the eight search states as chips (RETRACE, AIM, DWELL, SWEEP, TURN, MOVE_TURN, RECOVER_MOVE, GOTO_SPOT). The lit state is the real one (the same name the log and the narrative use). **Click a state**: one line of what the rover does there, when it is entered and left, and the thresholds behind it. Numbered arrows: click one for its condition and its thresholds (live like a slider, **Save** to keep, **Revert** for the robot.yaml value). The list under the diagram has every arrow with the live values in its text.
  * *Timeline*: every change of the mission state and of the navigator state, with the time and the reason ("SWEEP -> GOTO_SPOT: 360 deg looked at (search.max_sweep_deg 360), no tag: recovery 1: driving to vantage point ..."). It is recorded where the change happens, so changes between two screen updates are there too (200 entries). **The diagrams replay the new entries one after the other** (switch off with the check box), so the highlight never skips a state; **Live** goes back to the current state. Click a line: its arrow lights up in the diagrams and its thresholds show on the right. A red mark means "not an edge of the diagram" (a bug).
  * *Search* diagram with live values: degrees looked at of `max_sweep_deg`, turning used at this spot of the 720 cap, recoveries n of `max_recoveries`, search time left of `max_time_s`, the aim turn, the dwell, the step of a step recovery, the chosen spot with its kind (vantage / open_space / explore / step_move) and the reason, the recovery order with the used ones struck out.
  * *Approach and align*: the decision of every control cycle in order (where is the target: VISUAL / MAP / BLIND / search; blocked: AVOID; close enough: ALIGN / ARRIVED; pivot or drive; turn guard) with the live values: target age against `hold_s` / `max_blind_s`, distance against the arrival tolerance, heading error against its tolerance, |bearing| against the pivot start / stop marks, blocked time, turn-guard rotation. The branch the rover is in is lit.
  * VISUAL means "the tag was seen in this frame or within `approach.hold_s`": the camera is slower than the control loop, so before this the mode flickered VISUAL / BLIND / MAP every other cycle.
  * The transitions are code and cannot be edited. The mission plan is editable (add, delete, reorder, duplicate steps; edit target, stand-off distance and lateral offset, pause, excavation advance / retreat, time-out; undo / redo; server-side validation with the error shown next to the step); **Apply now** (only while stopped), **Save** (`mission.plan` in user_overrides.yaml), **Revert to robot.yaml**. The search order after a failed look-around (`search.recovery_order`: vantage, open_space, explore, step_move) is reorderable with switches (at least one stays on).
  * Open the tab directly with `http://127.0.0.1:<port>/#beh`. API: `GET /api/fsm?since=<seq>&epoch=<epoch>` returns the timeline entries after the cursor.
* **Waypoints and routes** (Setup tab): the + Waypoint tool adds one, drag moves it, right-click or Delete removes it; name, optional heading, tolerance (0.25 m) and pass-through in the selection box; routes are ordered lists of waypoints. Mission steps `goto_waypoint` (`w:wp2`) and `follow_route` (`r:to_dig`) in the Behaviour tab; **Drive route now** in Setup (refused in manual / e-stop; needs stage 4+). Saved in `data/layout.json` with the other Setup edits; flips transform them. A pass-through waypoint is not stopped at: the rover switches to the next one within its tolerance or when it has passed it.
* **Camera check overlay** (checkbox on the camera card): detected tag outline with range and bearing, and a ground grid (0.5 m lines) projected with THE camera model. Put tape on the floor at known distances: the lines must sit on the tape.
* **Loop rate** selector (20 / 50 / 100 / 200 Hz, live) and motor command rate (20 / 50 Hz), camera exposure slider, hfov / height / pitch / tag size sliders, camera size / backend / fps in Connections.

**Speed (measured on this 16-core Windows laptop, `tools/bench_vision.py`, 300 synthetic 1280x720 frames with 1-3 tags, blur bursts, a tag-less stretch, moving textured floor, hardware profile: 4 threads, decimate 2, VO downscale 2, camera gyro on)**

| vision job (what `_vision_job` does per frame) | v4 (HEAD) | v5 |
|---|---|---|
| median | 17.5 ms (57 Hz) | 12.0 ms (83 Hz) |
| p95 | 38.9 ms (26 Hz) | 23.4 ms (43 Hz) |
| max | 75.4 ms | 44.7 ms |
| mean | 23.1 ms | 14.5 ms |

What changed: one gray conversion shared by detector / VO / camera gyro; a tag seen in the previous frame is searched only in a crop around it (4.1 ms median instead of the 8.3 ms whole-frame pass) and the whole frame every `vision.full_every_n` (5) frames; extra detector passes (CLAHE / sharpen / bright) only when the rover is not turning and one whole-frame pass per frame instead of three (they cost 7-24 ms each); the camera gyro only while turning; visual odometry on every 2nd frame when the job time stays over `vision.budget_ms` (hardware: 30). JPEG decode of a 720p frame takes 3.1 ms (done in the camera thread). `python tools/bench_vision.py --label after` repeats it; `--webcam` also measures a real camera.

Real webcam on this PC (index 0, 1280x720, 30 fps requested, MJPG asked, `tools/bench_vision.py --webcam`, 8-10 s each): DirectShow with automatic exposure in the dim room delivered **8-10 fps** (the driver reports YUY2, the image is dark: automatic exposure lengthens the exposure); DirectShow with a fixed exposure of -6 delivered **29.9 fps**; Media Foundation (MSMF) delivered **30 fps** with automatic or fixed exposure (JPEG decode 10 ms instead of 33 ms in the capture thread). Vision at the delivered rate: 28.6 Hz of 29.9 fps (every frame processed, job 2-3 ms on the dark, tag-less image). So 30 fps vision is reachable on this laptop; the camera driver / exposure is the limit, and the health panel now says what the camera delivers, with which backend and format, and why it is slow.

Control loop (`tools/bench_rates.py`, simulator, same mission): 20 / 50 / 100 Hz end the same way (arrival error 0.110 / 0.118 / 0.121 m at the same time); `core.step` p95 with the vision worker threaded: 1.5 / 1.1 / 0.9 ms; with inline vision (the camera frame processed inside the tick, worst case) 25.9 / 5.3 / 4.9 ms. `App.run_forever` against the wall clock (`--realtime`) reached 20.0 / 50.0 / 99.9 / 196.5 Hz with 0 / 0 / 0 / 67 overruns; the tick including the simulator's own rendering had p95 7.4 / 6.8 / 6.4 / 6.1 ms (the core itself 1.1-1.4 ms). Windows: 1 ms timer resolution and HIGH priority are requested (guarded), the last 2 ms of each wait is a yield-spin. Filter noise, the IMU yaw update, ramps and integrators are per second, not per cycle.

**Safety / reliability**
* **Heartbeat watchdog** (`watchdog.*`): a critical worker (motor sender, sensor-board reader, IMU stream, LiDAR stream) silent for 1 s holds the rover at zero and faults the mission with the worker's name; the camera / vision worker only empty the tag list (the navigator treats the tag as missing; the dashboard says "vision stalled").
* **Turn guards** (`autonomy/turnguard.py`): see CALIBRATION.md. Search / aim / approach turns stop and fault with "turn sign mismatch ..." when the measured rotation has the wrong sign, never exceed |goal| + 45 degrees, and stop early by the stop lag. `search.spin_cap_deg` is clamped to 720 everywhere (config, slider, live).
* **Pivot stall** (`search.pivot_stall_s`, 2.5 s): a pivot that produces no rotation counts the spot's turning budget as used and the rover moves on instead of turning harder. **Search time budget** (`search.max_time_s`, 0 = off).

## 16. What is new after v5 (A11 - A13)

* **Vision models** (section 9a): pothole -> crater and COCO objects (people / unknown things in the path -> obstacles, labels everywhere) next to your own rock model,
  one thread each, per-model switch / confidence / rate sliders, CUDA when available (else CPU at a smaller input), results moved to now, health table, graceful
  without ultralytics / weights. Weights and licences: `models/README.md`. `pip install ultralytics`; GPU: the torch command in section 9a.
* **Where am I**: arena zone with confidence in the Vision tab and the narrative; "pose doubtful" when tags or LiDAR walls disagree with the pose.
* **Tag multi-pass** (`vision.pass_mode: all`, opt-in): raw / CLAHE / sharpen / morph / gamma in parallel threads, merged by tag id, per-pass hit counts; numbers in 9a.
* **Pose filters** (section 9b): EKF, UKF and particle filter behind one API; single / shadow / fuse / chain, live; calibrated with the tag fixes (error, NIS,
  suggested noise scale) and a tag-scatter self-test; `GET/POST /api/filters`; `tools/bench_filters.py`.
* **Potential-field map** (section 9c): the planner, the path follower and the dashboard map use a potential field built from the LiDAR evidence; the forbidden
  zone is the same as before; `lidar.map_mode: binary` is the old behaviour.
* Dashboard: camera view drawn at 6 Hz in the HTTP threads only (`dashboard.overlay_hz`); Live tab groups "Vision models", "Pose filter", "Planner".
* `tools/bench_vision.py --pass-mode all --yolo --webcam-run`, `tools/bench_filters.py`; new tests `test_vision_models`, `test_potential`, `test_filters`.
* `tools/vision_accuracy.py`: tag range / detection rate and YOLO object distance on rendered images with known distances; `--photo pic.jpg --dist 2.5` calibrates `camera.pitch_deg` from one real photo (CALIBRATION.md). Boxes cut off by the image bottom (`yolo.cut_frac`) are placed by their width, never at the cut edge.

## 17. What is new in v6 (docs/archive/PLAN_v6.md)

* **Record and replay.** Dashboard header `REC` button, or `python main_real.py --record` / `main_sim.py --record`: every control tick (sensor frame,
  JPEG image when new, command, pose, node) goes to `recordings/<time>_<profile>_stage<N>/` on a background thread (`record.*` in robot.yaml; full
  queue = ticks dropped and counted, never a slower loop). Replay:
  * `python tools/replay.py recordings/<name> [--set approach.v_max_mps=0.2] [--plot]`: a fresh core on the recorded frames (same or changed
    settings), prints how far the commands / poses diverge and where they first do, writes a run log (`--plot`: the path picture).
  * `python main_replay.py recordings/<name>`: the dashboard on a recording, as if it were the rover.
* **What it tried to do, and where it drove.** The run log (`logs/*.jsonl`) now starts with the arena (markers, rocks, craters, tasks) and every
  status sample has `trace` (navigator node, goal point, planned route). `python tools/plot_run.py logs/<run>.jsonl` draws the arena, the
  estimated path coloured by activity (approach / search / avoid / manual ...), the true path (simulators), plan snapshots, tag sightings, events,
  and time plots (commands, tag range, pose error); `--summary` prints a text timeline; `--from / --to` cut a time window. Works on old logs.
  Dashboard **Runs** tab: pick a log, scrub the time slider, "Full plot (PNG)".
* **Pose filter presets** (Vision tab): UKF (default), EKF, UKF + EKF shadow, fuse UKF + EKF, chain UKF > EKF; `POST /api/filters {action: preset, name}`.
  The particle filter was dropped from the choices (`tools/filter_eval.py`: never better than the UKF / EKF, sometimes worse; numbers in docs/archive/PLAN_v6.md).
* **Jetson Orin Nano** (JETSON.md, `requirements-jetson.txt`): Python 3.10 compatible (tested), `platforms.jetson` settings applied automatically on the
  hardware profile (YOLO 416 px + TensorRT engine + fp16, 3 detector threads, V4L2 camera, 50 Hz), `camera.backend: v4l2 | gstreamer`
  (`camera.gstreamer`: CSI camera pipeline), the computer is named in the first log line and in `status.host`. Try the Jetson settings on the
  laptop with `platform: {force: jetson}`.
* **GPU on the laptop**: with the CUDA build of torch YOLO runs at 6-12 ms per image on the RTX 4050 (CPU: 0.5-0.7 s). `yolo.half` (fp16 on the GPU).
* **Webots tags**: `python tools/make_world.py` now draws flat printed tags (white quiet zone, tag plane exactly at the layout position) instead of
  the AdvertisingBoard, whose frame hid part of the tag off-axis and put it 0.24 m in front of the pole (`--markers board` = the old ones).
  Your `worlds/lunar_arena.wbt` was NOT regenerated; do it when you want it.
* No password on the dashboard (owner's decision): keep `dashboard.host` at 127.0.0.1 or on a trusted network.
* New tests: `test_hostinfo` (3.10 syntax, platform overlay), `test_record_replay`, `test_runlog`, presets in `test_filters`.

## 18. 2026 rules: tags only in the start zone (excavation / dump by waypoints)

The new rules take the markers out of the excavation and dump zones and allow several in the start zone. The rover localises
from the start-zone tags and drives to the zones as map points (with LiDAR + SLAM + IMU + encoders holding the pose between).

**Switch**: Setup tab -> "Arena file" -> `config/arena_2026.yaml` (stop the rover first; the core is rebuilt), or in config
`world: {arena_file: config/arena_2026.yaml}`. That one setting is enough:
* the arena file carries its own `mission:` defaults (roles excavation = `p:excavate`, dump = `p:dump`, relocalize = `p:reloc`, and the
  tour). They replace robot.yaml's; mission settings you made yourself (user_overrides.yaml, dashboard) still win;
* each arena file keeps its own saved layout, learned tags and map: `data/arena_arena_2026/` (`memory.per_arena`). Your old
  `data/layout.json` (tag 2 at the excavation wall) stays with the old arena and is NOT loaded over the 2026 tags. Setup edits made
  on the 2026 arena go to its folder; "Reset layout" resets to the selected file;
* roles that end in the wrong zone (excavation outside the excavation zone, dump in the start zone, e.g. the old excavation = tag 2)
  are listed on the health panel and logged at the start of every run.

* `config/arena_2026.yaml`: three PLACEHOLDER tags in the start zone, all facing into the arena (corner 45 deg, west wall facing
  east, north wall facing south); task points `excavate` (8.25, 2.0, digging SOUTH along the strip: digging toward the east wall
  leaves ~5 cm after the 0.3 m advance, and a wall bump is -50 points), `dump`, and `reloc` (2.6, 1.9, facing 214 deg) = a spot
  that sees all three tags from 2-3 m. Measure your real tag positions and put them in Setup.
* `mission.roles.relocalize` (new, optional): the cycle (stage 6) goes there first and after every dump.
* `ekf.pair_fix` (new, default on): two map tags in one frame give the heading from their positions (range + bearing), not from a
  single tag's orientation estimate (5-6 deg off seen head-on at 1 m, up to 17 deg, in the simulator).
* `safety.camera_stall_s` (new, 3 s): driving while every tag in view keeps its range = stuck (pushing a rock / wall): the mission
  faults (Retry continues). Found in Webots: the camera-only stage pushed a rock for 2 minutes; now it stops after 3 s.

Measured (`tools/rules2026_check.py` = kinematic simulator with rocks + craters, 3 seeds; `tools/rules2026_webots.py` = headless Webots):

| where it re-localises | simulator: error at excavate | Webots: error at excavate / dump | wall clearance (min) |
|---|---|---|---|
| `p:reloc` (3 tags at 2-3 m) | 0.035-0.05 m | 0.065 / 0.089 m (estimate vs truth <= 0.04 m) | 0.60 m (Webots), 0.62 m (sim) |
| 1 m stand-off of one tag, head-on | 0.56-1.77 m (heading 14-17 deg off) | 0.032 / 0.091 m | 0.64 m |

The simulator's tag rendering makes head-on single-tag headings much worse than Webots does; `p:reloc` is good in both, so use a
re-localisation spot that sees 2+ tags from 2-3 m. Stage 4 (no LiDAR) reaches the points too but hits rocks; use stage 5+.

## 19. 2026 arena edge: acrylic walls, raised platform, spectators (`arena_edge.*`)

The competition arena has clear **acrylic** walls on a **raised platform**, with people standing outside. A 2D LiDAR mostly sees
*through* clear acrylic (it reflects only near grazing angles), so it may not see the wall and it does see the people behind it.
**Set `arena_edge.walls: acrylic` for the competition** (Setup / `config/robot.yaml`). What the rover then does:

| Protection | What it does | Switch |
|---|---|---|
| Virtual walls | The layout walls, placed from the pose estimate, are obstacles for the stop corridor (a safety extra like the depth camera). Moved inward by the pose std (capped at 0.15 m); none with a pose std over 0.6 m, and none below stage 4 (no trusted pose filter: at stage 1 the drifting pose put the wall in front of a rover 0.8 m from it). A wall already at or behind the bumper still stops the rover (the corridor ignores points inside the footprint, so they are put just beyond it). Reversing away is allowed. | `arena_edge.virtual_walls` (on in every mode) |
| Depth drop-off | The depth camera sees the floor fall away beyond the platform edge; the obstacle point is where the camera ray crosses the floor height, so the edge is never placed farther than it is. Works even when the pose is wrong, which the virtual walls cannot. | `depth.edge_detect`, `edge_min_drop_m` |
| LiDAR outside filter | LiDAR points more than 0.3 m (+ 2 pose std) beyond the walls are not mapped, scan-matched or used as landmarks; the safety corridor keeps the raw scan. The "LiDAR sees the walls" plausibility check is off. | `walls: acrylic`, `outside_margin_m` |
| Camera: people outside | Detections beyond the walls are ignored (the camera sees over any wall). A `person` within 1.0 m INSIDE the walls is treated as outside too: on a raised platform a spectator's feet are hidden by the rim, so the floor projection puts them at the wall line. People really inside are still seen by the raw LiDAR / depth. | `people_labels`, `people_band_m` |

The simulator models all of it (`sim.walls: acrylic`, `sim.acrylic_reflect`, `sim.platform_h_m`, `sim.spectators`), and
`tools/fuzz_core.py --gen 2` draws random arenas of both kinds (sometimes with the core configured wrong about the walls).
Tests: `tests/test_arena_edge.py`. Findings: FINDINGS_FUZZ.md.

On the rover, before the competition: drive slowly at a wall with the dashboard's map open. You should see LiDAR points beyond the
wall (people) being dropped, the virtual wall in the stop reason ("obstacle ahead" with no LiDAR point there), and with a depth
camera the drop-off ("depth camera: floor drop-off ... (platform edge)" in the log).


## 20. What is new in v8 (docs/archive/PLAN_v8.md, 2026-12-06)

Everything in this section was tested on the simulators and with fake boards only. Nothing was run on the real rover yet. Each item
says what is untested. The first hardware day is `ROVER_DAY.md`: do its steps in order and stop at the first one that fails.

### 20.1 Competition mode and debug mode (`RECOVERY.md`)

Key `autonomy.mode: competition | debug`, default `competition`. Dashboard: the toggle "COMPETITION mode" (off = debug). In competition
mode a fault in the mission is corrected by a short ladder of steps (stop and re-measure, reverse, try another stand-off point around
the tag, turn away, then skip the target and come back to it later). Every step is logged (WARN, category `recovery`) and counted;
after `autonomy.max_recoveries` (20 per run) the mission faults as in debug mode. In debug mode a fault stops the rover and waits for you
(Retry). Use **debug for the first rover runs**: you want to see where it goes wrong.

The safety supervisor is still the last step. E-STOP never clears by itself. RC manual (CH5 > 1500) is resumed only when you put CH5 back
to auto. A lost motor link resumes after the link has been stable for 2 s (at most `autonomy.max_link_resumes` = 5 times). A silent LiDAR
or IMU (`autonomy.sensor_dead_s` = 3 s) is dropped for the run instead of holding the rover (LiDAR only if the depth camera can guard).
Core exceptions, mechanism failures and bad plans are never recovered. A stand-off blocked by an obstacle: the rover stops short at
`approach.blocked_arrive_m` (0.6 m) when it is that close, else tries other stand-off points.

What to check: provoke a blocked stand-off and a short link loss and read the `recovery` events in the Log tab. Untested on the rover:
real LiDAR dropouts, recovery turns under load, reversing without a rear LiDAR.

### 20.2 The pattern test is closed loop now (section 7)

The old pattern test ran on a clock, so when safety held the pivots (manual, silent LiDAR) it skipped them and the "square" went
straight. Now every turn and leg ends on the measured yaw / distance, the test refuses to start under E-STOP, manual, a safety hold, a
down motor link or a running mission, and it pauses while safety holds the motors (abort after `pattern.hold_abort_s`, 10 s). Start it
from Tools > Pattern test, or `python tools/run_part.py pattern square`. Read the per-segment table (requested vs measured). Settings: `pattern.settle_s`
(0.6), `pattern.timeout_factor` (3.0), `pattern.early_deg` (3.0). Untested on the rover: the pivots with the raw `search.turn_pwm`.

### 20.3 Perfboard v2: motor board, encoders, RPLidar, BNO085 (`HARDWARE_V2.md`)

New wiring: motor ESP32 with two Cytron MDD10A drivers and four quadrature encoders, an RPLidar, and a BNO085 on the Jetson I2C. The v1
firmware and its protocol are unchanged.

* **Motor board:** flash `firmware/motor_esp32_v2` (arduino-esp32 core 3.x only). New lines: `ENC,ts_ms,fl,fr,rl,rr` (counts), `ENCRATE,hz`,
  `CAPS?`. GPIO12 (RL direction) is a boot strapping pin: if the board does not boot, move it. Encoders must be 3.3 V logic.
* **Encoders:** `encoders.counts_per_rev` (null = unknown, no wheel angles), `encoders.invert` (four flags, order FL FR RL RR),
  `encoders.rate_hz` (50), `encoders.max_age_s` (0.3), `encoders.source` (auto). The host sends `ENCRATE` at stage 3 and up. A dead wheel or one with a wrong
  sign is left out and the state becomes DEGRADED.
* **Self-test "Encoders"** (wheels raised): fixes `encoders.invert`, names dead or cross-wired wheels, and can measure `counts_per_rev` from five
  hand turns of the front-left wheel.
* **RPLidar:** `lidar.kind: rplidar` (default `delta2c`), `rplidar.baud` (115200 for an A1), `rplidar.motor` (`dtr` | `cmd` | `none`), `lidar.mirror: true`
  (its angles run clockwise), `hardware.lidar_port` (auto probes). Set `lidar.max_range_m` and `slam.max_match_range_m` for the model. `mode: express` is unverified.
* **BNO085 on the Jetson:** `pip install adafruit-circuitpython-bno08x adafruit-blinka`, I2C on the header, `imu.source: bno085`, address `bno085.i2c_address` (74 = 0x4A).
  No magnetometer. Redo the IMU mount calibration. The BNO055 calibration steps do not apply.
* The hardware profile now has `robot.wheel_radius_m: 0.08` (it was a 0.80 typo until 2026-12-06). Check it against your wheels.

Untested: all of it. The v2 sketch compiled with arduino-cli but was never flashed. Nothing has run with the real MDD10A, encoders, RPLidar or BNO085.

### 20.4 IMU fusion (`IMU_FUSION.md`)

`imu.source` picks the IMU: `bno055` (default), `bno085`, `realsense` (D435i gyro + accel only), `auto` (RealSense while it streams, else BNO055),
or `fused` (the yaw rate of both, inverse-variance weighted, bias learned while the rover is still). No magnetometer anywhere. Use the self-test
step **IMU comparison** (20 s still, then turn the rover by hand about 90 degrees): it reports noise, bias and a recommendation, and proposes
`imu.fusion.noise_prior.*`. Then run **IMU heading drift** for the source you chose. `imu.fusion.primary` keeps `imu.mount_matrix` valid.
Set `fused` only when both IMUs stream; the problems list names a missing one. In the simulator `fused` gave 2.3 deg RMS heading error against 7.9 deg
(BNO055) and 13.0 deg (D435i) over 300 s; these are simulator numbers with made-up noise. Untested on the rover, including the time stamps of the RealSense IMU.
`vio.use_for_odometry` stays false (measured only).

### 20.5 Garage map, STVL, 3D mesh (`MAPPING.md`)

For an unknown room (the garage) without a layout.

* **Learned map:** `world.kind: learned` (default `arena`), `world.arena_file: config/arena_garage.yaml` (copy it and edit the room size and start pose),
  `world.learned.box: [x0, y0, w, h]` (m; null = the saved map or the grid size). The layout's walls, rocks and tag poles are then not in the map.
  The map is learned from LiDAR and depth, saved every `memory.autosave_s` (15 s) and loaded at the next start (`memory.load_map`; `memory.map_load_scale` 0.5
  makes a loaded map half as confident). `world.learned.map_safety` (on) turns mapped obstacles within 1.2 m into stop points. Use stage 5 or 6, depth on.
  Run 1 maps, run 2 starts from the same spot and heading and uses the map. The start pose is trusted: a wrong start spot gives a wrong map.
* **STVL** (spatio-temporal voxel layer): `stvl.enabled: true` (default off). Marks depth and LiDAR points in voxels, clears them by ray casting, and forgets
  voxels after a time. The planner and the safety supervisor see it. It is not saved between runs. Status: `status.stvl`.
* **3D mesh:** open `http://127.0.0.1:8765/mesh` (choose learned map, voxel layer or elevation). Files: `python tools/export_mesh.py --grid data/<arena folder> --out garage`
  (PLY and OBJ; `--elevation` and `--sim-garage` are the other sources). The elevation mesh needs `terrain.enabled: true` (Setup tab or `user_overrides.yaml`; the
  `terrain:` block in `robot.yaml`, default off) and depth on.
* **`slam.loop_max_sigma_m`** (0.5): a loop closure whose scan match is flat along one axis (one wall fragment) is skipped. This fixed a depth-only run whose false loop
  closures smeared the map. Skipped ones are counted in `slam` stats `loop_degenerate`; look at it in the log.

Untested: any real garage or RealSense. The `/mesh` page was never opened in a browser, only its HTTP endpoints; open it once and check. Narrow passages
(under about 1.0 m) are not planned through with the hardware robot size.

### 20.6 The 4-DOF arm (`ARM.md`)

Off by default. `arm.enabled: true` (and stage 6): the excavate step runs a scoop, the dump step a dump, "back from manual" a stow. Off: the old
ARM_DOWN / ARM_UP / DUMP actions as before. Everything is set in the **Arm** tab: link lengths, mount, joint axes, signs, zero and limits per servo,
jog sliders, click-to-IK, a side and top drawing, and a plot of the three motor currents. The same values live in `arm:` in `robot.yaml`; all are CALIBRATE placeholders.

Current sensing: left drivers, right drivers and total, on the mechanism board v2 (`firmware/mechanism_esp32_v2`, ADC1 pins 34, 35, 36, voltage 39). The arm current is
total minus left minus right. An overload (level, fast rise = rock hit, brown-out, stalled joint) in competition mode: hold, wait `arm.overload.settle_s` (0.4 s), back off, replan
with a shallower, slower scoop, at most `arm.overload.max_retries` (3) times, then skip the scoop and carry on. In debug mode: hold and fault.

The board stays locked until you set `LIMITS_CONFIRMED = true` in the sketch (it is false) after measuring every servo angle, then reflash. Until then every joint command is refused with
`LIMITS_NOT_CONFIRMED`. Steps: measure links and servo limits, zero the current sensors with the motors off, set mV per A, check the plot, jog slowly, then `arm.enabled: true`.
Untested: no real servo has moved; the soil model of the simulator is made up; the sketch compiled but was never flashed.

### 20.7 The reworked self-test (`CALIB_REVIEW.md`, `CALIBRATION.md`)

Open it with the Self-test button (or `#selftest` in the address).

* **Run all** goes in the listed order. A step whose dependency failed shows `blocked` with the reason. Passive steps (rover still) share one capture window.
* **Proposals:** every fix is applied live but stays a proposal: the detail shows before -> after. **Discard** takes it back. **Save fixes** keeps it (and logs when in `calibration_log.json`).
* **Quick check:** under 2 minutes, asks nothing, moves nothing, changes nothing. It says which stored setting no longer matches ("would change: depth.z_m 0.199 -> 0.35"). Tolerance `calibration.quick_tol_rel` (0.03).
* **Report:** printable; every step, and every `CALIBRATE` placeholder as "placeholder" or "measured <when> by <step>".
* **Self-detection mask** (`selfmask`): rover still, nothing else within 1.2 m. Returns of its own arm, mast and cables are stored for LiDAR and depth and never become obstacles.
  A mask that would hide more than `calibration.mask_max_deg` (90) or `calibration.mask_max_depth_frac` (0.3) is refused. File `self_mask.npz` in the memory folder.
* **Depth marker and field of view** (`depth_tag`): a tag at up to 3 distances; tag range from the picture against the depth inside the tag. The ratio must be 1 plus or minus
  `tagdepth.warn_ratio` (0.06). The live version (`tagdepth.live_check`, on) reports in the problems list. Measure the printed tag first.
* `IMU heading drift` now waits until the rover is still; `Depth floor calibration` refuses an implausible fit (a wall in view).

Untested: the mask and the depth marker never saw a real arm or RealSense; the thresholds in `calibration:` are first guesses. `autotune.py` was not reviewed.

### 20.8 Telemetry and the ground station (`TELEMETRY.md`, `GUI_SPLIT.md`)

The rover can stream its data and a second program shows it. Rover: `python main_real.py --telemetry --telemetry-host 0.0.0.0 --no-dashboard`
(simulator: `python main_sim.py --telemetry --no-dashboard`). Keys `telemetry.*` (default off, `host` 127.0.0.1, `port` 8770, `state_hz` 20).
Any other computer: `python ground_station.py --rover <rover-ip>:8770` then open `http://127.0.0.1:8780` (`--port`, `--host`, `--sse-hz` 10 are the other flags).
It reconnects by itself and shows the same pages as the dashboard; commands (Start, Stop, E-STOP, settings, self-test) are forwarded to the rover. Without `--no-dashboard`
the old dashboard on 8765 and the stream run together. `/api/run*` (Runs tab plots) is not forwarded yet. In the simulator the split showed no measurable cost or saving
for the control tick; it was not tried on a Jetson or over Wi-Fi. Allow TCP 8770 in the firewall for the private network only.

### 20.9 Shared token (`GUI_SPLIT.md`, SECURITY)

Set the same environment variable on every machine that talks to the rover: `CATERPILLAR_TOKEN` (name in `security.token_env`). Not set = no authentication, and binding a
non-loopback host prints one WARN. With a token: HTTP needs `Authorization: Bearer <token>` or `?token=<token>` (127.0.0.1 is always allowed); in a browser open
`http://<rover>:8765/?token=<token>` once, the page keeps it for that tab. The telemetry stream wants an `auth` frame first (the ground station and the ROS bridge send it
by themselves; the wait limit is `security.auth_timeout_s`, 5 s). PowerShell: `$env:CATERPILLAR_TOKEN = "..."`. The token is never in yaml. It is a shared secret over plain HTTP: it keeps casual
clients out and does not encrypt. Tried on loopback and a faked LAN peer only.

### 20.10 VLM server on the LAN (`AI_LAN.md`)

The vision-language model runs on the laptop GPU and the rover (or later the Jetson) asks it for hints. Laptop: Ollama with `qwen2.5vl:3b`, then `python tools/vlm_server.py` (port 8771,
`--host 0.0.0.0` for the LAN, set the token first; `--backend`, `--port`, `--no-warmup`). Check `http://<laptop>:8771/health` (`warm: true`). Rover: `ai.enabled: true`, `ai.backend: remote`,
`ai.server.url: "http://<laptop-ip>:8771"` (defaults: `ai.enabled` false, url `http://127.0.0.1:8771`). The control loop never waits for it; if the server is down the advisor shows `online: false` and retries.
Use the marker hint only: on synthetic scenes the marker answer was right 17 of 24, the hazard answer 17 of 48 (worse than chance). Latency about 1.5 s per question on loopback.
Untested: Jetson, real Wi-Fi, real arena images.

### 20.11 ROS 2 bridge (`ROS_BRIDGE.md`)

`ros_bridge/` turns the telemetry stream into ROS 2 topics (`/caterpillar/odom`, `/tf`, `/caterpillar/imu`, `/caterpillar/scan`, `/caterpillar/map`, camera, depth) and an
`/caterpillar/estop` service. There is no `cmd_vel`; manual driving stays on the RC. It needs ROS 2 Humble on Ubuntu 22.04 in WSL2, which is an **owner admin step** (admin PowerShell: enable
Virtual Machine Platform and Windows Subsystem for Linux, CPU virtualization on in the BIOS, reboot, `wsl --install -d Ubuntu-22.04`; it did not start on this laptop yet). Then, in Ubuntu, with the rover running
`--telemetry --telemetry-host 0.0.0.0`: `python3 -m ros_bridge.node --ros-args -p host:=<rover host> -p port:=8770`, or `ros2 launch ros_bridge/launch/bridge.launch.py host:=<rover host> rviz:=true`.
Settings: `ros_bridge:` in `robot.yaml`. Export `CATERPILLAR_TOKEN` there too if the rover has one. The `odom` frame is the arena frame (tags and SLAM can make it jump). Tested without ROS
(`python -m unittest tests.test_ros_bridge`); the rclpy node, QoS, launch file, RViz config and WSL networking are untested.

## AI tab (vision-language model: see it and point it at a server)
Dashboard tab **AI**: the last questions (picture sent, prompt, raw answer, what happened, latency), counters, and the settings: backend,
server address, model, timeout, on/off. **Apply** is live; **Test connection** asks the server once without changing anything. The
two-computer setup step by step is in `AI_LAN.md` ("The AI tab and the server address"). With `ai.enabled: false` nothing is sent anywhere.

# Caterpillar rover autonomy

One shared autonomy core with three front ends: the **real rover** (default), **Webots**, and a fast **kinematic simulator**.
It is built around your `motor_esp32.ino` protocol, your Delta2C-PRO LiDAR sketch (now extended with a BNO055 IMU),
the `catterpillar-rover.wbt` device names and the rulebook arena (9 x 5 m: start zone, obstacle zone, excavation zone,
construction zone with the berm).

* **CONTEXT.md**: START HERE. (V7 work in progress: PLAN_v7.md = the plan, V7_PROGRESS.md = what happened, V7_RESULTS.md = numbers + decisions for the owner.) Which folder / branch has what, everything done so far, test status, open items, next steps.
* **USAGE.md**: how to use every part, step by step, with the reasoning behind each module.
* **CALIB_REVIEW.md**: every self-test step (what it measures, accuracy, self-check, time, gaps); self-detection masks and the depth marker check.
* **ROS_BRIDGE.md**: the ROS 2 bridge (`ros_bridge/`): telemetry stream to odom / scan / map / camera / TF topics, frame mapping, WSL2 setup.
* **CALIBRATION.md**: how to calibrate all of it, in order, with the measured accuracy of every calibration.
* **FLOW.md**: program flow, threads, one control tick, and the mission / navigator / search / safety decision diagrams.
* **CALIBRATION.md**: every calibration in order, what it needs, how to check it, measured accuracy.
* **GUI_SPLIT.md** / **TELEMETRY.md**: run the rover with `--telemetry --no-dashboard` and `python ground_station.py --rover host:8770` on the laptop; protocol, channels, measurements.
* **IMU_FUSION.md**: two IMUs (D435i + BNO055 / BNO085): `imu.source fused`, how to choose, simulator numbers, the VIO measurement.
* **PLAN_v5.md**: the v5 plan, what is done, and how the older reliability plan maps onto it.
* **CLAUDE.md**: the handover for whoever (person or AI) works on the code next: architecture, conventions, invariants, open issues.

```
autonomy/            the core (pure Python + NumPy + OpenCV)
  core.py              one step(): sensors -> odometry -> pose filter -> SLAM -> perception -> mission -> safety
  world.py             arena layout, flips, the three coordinate frames          memory.py   data/ persistence
  imu.py imu_motion.py BNO055 parsing, mount calibration, attitude, velocity, slip/stall/tilt
  ukf.py ekf.py slam.py  3-state pose filter (UKF default, EKF fallback); scan matching, landmarks, pose graph, loop closure
  channels.py workers.py  time-stamped samples, pose history (latency compensation), vision worker thread
  marker_memory.py explore.py  remembered tag positions; camera coverage map and search-spot planner
  lidar_proc.py        occupancy grid (+ prior and crater layers), A*, path follower
  depth.py yolo.py vo.py   depth camera, YOLO (several models, one thread each: rocks, potholes -> craters, COCO objects), visual odometry
  zones.py             arena zone readout with confidence, pose plausibility check (tags / LiDAR walls)
  filters.py           particle filter + filter bank (EKF / UKF / PF: single, shadow, fuse, chain) + calibration against the tag fixes
  potential.py         potential-field map for planning (repulsive / attractive field built from the occupancy grid)
  navigator.py mission.py safety.py    search / approach / avoidance, the mission, the safety supervisor
  metrics.py pattern.py autotune.py selftest.py   wheel slip & odometry %, pattern test, auto-tuner, self-test
  app.py dashboard.py web/   the orchestrator and the browser dashboard
  sim/                 kinematic simulator (camera, LiDAR, IMU, 4 encoders, depth, simulated YOLO)
adapters/            hardware.py (motor, sensor board, mechanism, webcam / RealSense)   webots_io.py   realsense.py
firmware/            motor_esp32 (yours, unchanged) · lidar_imu_esp32 (LiDAR + BNO055, NEW) · mechanism_esp32
config/robot.yaml    every setting, commented     config/arena.yaml   the arena drawing (factory layout)
data/                persistent memory: setup edits, LiDAR map, learned obstacles, last pose (created at run time)
tools/               run_part.py, make_world.py, calibrate_camera.py, serial_budget.py, capture_serial.py, world_to_markers.py
tests/               282 automated tests, each file runnable on its own
main_real.py  main_sim.py  controllers/caterpillar_controller/ (Webots)
```

## Quick start

```bash
pip install -r requirements.txt                      # numpy, opencv, pyyaml, pyserial (+ optional extras, see the file)

python main_sim.py                                   # simulator: rulebook arena with rocks/craters, stage 6, dashboard
python main_real.py                                  # REAL rover, stage 1 (camera); open http://127.0.0.1:8765
python main_real.py --stage 5 --lidar tcp://192.168.4.1:8888 --motor-port COM7
python tools/run_part.py imu                         # one part on its own (lidar, imu, camera, depth, map, motors, calibrate, pattern, tune)
python -m unittest discover -s tests                 # all 283 tests (about 20 minutes; 1-2 known failures, see CLAUDE.md)
```

The rover never moves until you press **Start** (or pass `--autostart`). CH5 > 1500 (manual, as in your firmware) and
**E-STOP** always win. On a new rover: lift the wheels and run the **Self-test** top to bottom before anything else.
Ports and the camera can be picked in the dashboard **Connections** tab and are remembered.

## What is new in this version

| Area | What changed |
|---|---|
| Arena | Rulebook layout (`config/arena.yaml`) with 13 rocks and 6 craters (extra ones added for testing). **Setup tab**: drag tags, start pose, task points, rocks, craters; give each tag a position uncertainty; **flip horizontal / vertical** to match the real room; capture a tag's position with the camera. Saved in `data/layout.json`. |
| Search | Continuous **one-direction** sweep (no more +x / -x oscillation), speed capped by the camera frame rate so a tag is never skipped. Uses the map to **aim at the expected tag first**. If the tag was seen and lost, it first **retraces its own path** to where it was seen. Then it recovers by moving and looking again instead of giving up. About 2-3x faster in the simulator. |
| Recovery | **`autonomy.mode: competition`** (default; dashboard toggle) corrects faults itself with bounded, logged ladders (smaller guarded turns / arcs, another stand-off, reverse, re-scan, wait for workers, drop a dead LiDAR / IMU, resume after link loss / tilt / manual handover) and only faults when the budget is used up; **`debug`** keeps the old fault-and-wait. See `RECOVERY.md`. |
| Pattern test | Closed loop on measured yaw / distance, refuses to start when unsafe, pauses while safety holds the motors, per-segment requested vs measured. |
| Memory | The LiDAR map, YOLO/depth-learned rocks and craters, the last pose and setup edits persist across restarts (`data/`), only for the same arena and flips. |
| IMU | New sensor firmware: Delta2C LiDAR + **BNO055 in IMUPLUS mode (magnetometer off)** with HELLO/CAPS handshake, ACK/NACK replies, hot-plug detection and **LiDAR-only fallback** if the IMU is missing. Mount-orientation calibration, BNO055 calibration stored on the board, gyro units check, drift measurement. Attitude, acceleration, velocity, distance, **slip / stall / tilt / impact** detection, and a small automatic slow-down while slipping. |
| SLAM | Scan-to-map matching against the learned map **plus a prior map** (walls, known rocks, tag poles), rocks and poles as **landmarks**, keyframe **pose graph with loop closure** and map rebuild. Far LiDAR returns count less and the map sharpens as the rover gets closer. |
| Perception | **YOLO** on up to three models, each on its own thread with its own switch, confidence and rate: your rock / crater weights, a **pothole** model (potholes become craters) and a general **COCO** model (people and unknown things in the path become obstacles; every object is labelled on the camera view and in the narrative); GPU when torch sees one, else CPU at a smaller input size; a simulated detector for testing; projected onto the floor (a box cut off by the image bottom is placed by its width, never at the cut edge; `tools/vision_accuracy.py` measures object / tag distance on rendered images and calibrates the camera pitch from one photo); **RealSense depth** (and the Webots depth camera) for obstacles and **craters the 2D LiDAR cannot see**; optional **visual odometry**. All switchable in the dashboard. |
| Tag detector | Optional **multi-pass** AprilTag search: raw, CLAHE, sharpened, morphologically cleaned and gamma passes run in parallel threads every frame and are merged by tag id (best margin, passes agreeing = confidence); per-pass hit counts on the dashboard. Numbers in USAGE.md. |
| Pose filters | **EKF, UKF and a particle filter** behind one API: swap the driver live, run the others in shadow for comparison, fuse them (covariance intersection) or **chain** them (the first healthy one drives; a lost one hands over and is re-seeded; the PF recovers from a wrong start pose in two tag fixes). **Calibrated with the markers**: every tag fix is compared with each filter's pose before the update (error, NIS, verdict, suggested noise scale), plus a tag-scatter self-test. Vision tab card and `/api/filters`. |
| Planning map | A **potential field** (repulsive around obstacles, attractive to a goal) built from the LiDAR occupancy evidence replaces the binary inflated map for the A* clearance cost, the dashboard map and (optional, off by default) path steering; the forbidden zone is unchanged and the old binary mode is one switch away (`lidar.map_mode`). |
| Where am I | The arena **zone** (start / obstacle / excavation / construction) from the pose and the layout with its confidence, on the dashboard and in the narrative, plus a **"pose doubtful"** warning when tags or LiDAR walls disagree with the pose. |
| Tools | **Pattern test** (square, figure 8 ...) comparing command model, encoders, IMU, VO, filter, SLAM and truth. **Auto-tuner** that finds the search sweep speed, minimum PWM, turn PID, acceleration limit and approach gains on the real rover. New self-test steps for IMU, camera/LiDAR alignment, depth floor, YOLO projection and VO scale. |
| Dashboard | Tabs: Dashboard · Setup · Sensors & graphs (3D attitude, 4-wheel slip, odometry % error, sand-collection index, live graphs of ~70 signals with CSV export) · Vision/SLAM · Tools · Connections (ports, camera index, RealSense) · Log (5000 events, filters, search, download). Camera and motion inversion switches. |
| v4 | Multi-rate threads with time-stamped data, UKF pose filter, faster tag detection and scan matching, LiDAR deskew, every 100 Hz IMU sample, camera gyro, sand-safe search (720 deg cap per spot, vantage point / open space / explore), marker memory. |
| v5 | Dashboard: what-it-is-doing text, command chain, ESP serial traffic, timing graphs. Behaviour tab (editable mission plan, thresholds, search order). Waypoints and routes. 30 fps vision, 20-200 Hz control loop. Camera focal-length calibration without a chessboard, turn check and turn guards, budgeted calibration motions, worker watchdog. |
| v6 | **Record and replay** real runs (REC button / `--record`, `tools/replay.py`, `main_replay.py`). **Path drawing** of what the rover did and tried to do (`tools/plot_run.py`, dashboard Runs tab). **Jetson Orin Nano** ready (Python 3.10, platform settings, TensorRT, V4L2 / GStreamer camera; JETSON.md). YOLO on the laptop GPU. Pose-filter presets; particle filter dropped. Flat tags in Webots. See USAGE.md section 17 and PLAN_v6.md. |
| v7 (in progress, branch `v7-realsense-3d`) | **RealSense D435i as the range sensor** (LiDAR optional): depth SLAM with the LiDAR off (`slam.range_source`), a gravity-aligned **2.5D elevation map**, **traversability** with hard limits + a risk slider (slope, side slope, step, roughness, drop, hidden holes), **safe-ground memory**, terrain-aware planning, D435i IMU + RGB-D **VIO** odometry, terrain worlds in kinsim / Webots. Everything behind switches (`terrain.enabled`). See PLAN_v7.md, V7_PROGRESS.md, V7_RESULTS.md. |
| Webots | `tools/make_world.py` builds `worlds/lunar_arena.wbt` from the layout (rocks, craters, zones, tags, supervisor truth). The adapter now reads the accelerometer, gyro and the `camera depth` RangeFinder of your world. |

## The arena and coordinates (short version)

The Setup map is the arena seen from above, like the rulebook drawing: origin top-left, **x right, y down, metres**,
headings 0 = right, 90 = down. If your real arena is mirrored compared to the drawing, use the two flip switches;
everything (tags, start, tasks, obstacles, saved map) follows. Internally the code uses x right, **y up** (the same as
Webots). Details in USAGE.md section 3.

**The tag positions in `config/arena.yaml` are placeholders.** Set yours in the Setup tab (drag, type, or capture
with the camera from the start pose) and set each tag's `sigma` to how far the real tag may be from that spot.

## Stages

| Stage | Adds | Notes |
|---|---|---|
| 0 | nothing moves | bench tests, part tools |
| 1 | camera | tag approach; the pose filter runs only as a search hint |
| 2 | + IMU | heading hold, slip/stall/tilt, attitude |
| 3 | + encoders | 4-wheel slip, health checks (hardware needs an encoder feed first) |
| 4 | + pose filter | drives to tags and task points by map |
| 5 | + LiDAR + SLAM | obstacle avoidance, scan matching, loop closure, persistent map |
| 6 | + mechanism | excavate / dump cycles |

Depth, YOLO and visual odometry are switches on top of any stage (Dashboard > Sensors on / off).

## Hardware notes

* **Motor ESP32**: your protocol (`HELLO,1` / `DRIVE,seq,l,r` / `STOP,seq` / `RC,ch5,l,r`), 20 Hz resend, 0.25 s host
  deadman on top of the firmware's 300 ms timeout. CH5 > 1500 = manual (per the firmware). Pins per the sketch:
  FR is PWM 16 / DIR 4 (the old README table had them swapped). GPIO12 (rear-left DIR) is a boot strapping pin.
* **Sensor ESP32** (`firmware/lidar_imu_esp32`): your Delta2C Stage 1 code plus a BNO055 on I2C (SDA 21, SCL 22).
  Compact point lines (about 21 bytes) + 50 Hz IMU need about 60 % of a 921600 serial link (`python tools/serial_budget.py`);
  your original sketch needed 94 % without an IMU. TCP port 8888 still works. **Not compiled here**: build it first.
* **IMU**: magnetometer off as the rulebook requires, so yaw drifts slowly; the filter re-zeroes it on every tag and
  is told how stale that is. Mount it anyhow: the mount calibration finds its orientation.
* **RealSense**: `pip install pyrealsense2`, pick "Intel RealSense" in Connections (or `--camera-source realsense --depth`).
* **YOLO**: `pip install ultralytics`. The pothole (Apache-2.0) and COCO YOLOv8n (AGPL-3.0) weights are in `models/` (sources, licences and
  checksums in `models/README.md`); your own rock / crater weights go to `models/rocks_craters.pt` (not supplied, USAGE.md section 9).
  For the NVIDIA GPU install a CUDA build of torch (command in `models/README.md`); without it the CPU is used.
* **Encoders**: your firmware has `USE_ENCODERS=false`; the code accepts `ENC,ts,fl,fr,rl,rr` lines when you add them.
* **Mechanism**: `firmware/mechanism_esp32` NACKs every action until you set real servo angles and `LIMITS_CONFIRMED = true`.

## What was and was not verified

**Verified here** (283 tests in `tests/`; 1-2 known failures listed in CLAUDE.md). v5 calibration steps were also checked in headless Webots (CALIBRATION.md has the accuracy table). Earlier list: unit tests of every module; the motor protocol against a fake of
your firmware; the sensor-board protocol parser; IMU mount calibration on simulated IMUs mounted at several
orientations; slip, stall and tilt detection; depth obstacle/crater/floor processing; the YOLO ground projection and
pitch calibration with a simulated detector; visual odometry on a textured floor (and refusing a featureless one); SLAM
scan matching, landmarks, pose graph and loop closure; persistence and setup edits; search speed and the absence of
direction reversals; retracing; recovery; wrong-start-pose recovery; task points; the pattern test, auto-tuner and
self-test steps running on the simulator; the dashboard HTTP API and every tab rendering in a headless browser without
script errors; full missions across the cluttered arena (no collisions, SLAM pose error under 0.2 m, and with depth +
YOLO no crater falls versus two without them); and the real Webots controller script against a mocked `controller` module.

**Not verified**: v4 / v5 on the real rover, both new ESP32 sketches (not compiled), the BNO055, RealSense, any YOLO model on the rover (the pothole model was trained on road photos), your
camera and LiDAR, and sand. The simulator's sand, vibration and camera are simplified (rocks are not drawn in the
simulated camera image; the simulated YOLO uses ground truth). Tune speeds, `pwm_min`, slip thresholds and stopping
distances on the real floor, ideally with the auto-tuner and the pattern test.

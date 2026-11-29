# Caterpillar rover autonomy

One shared autonomy core with three front ends: the **real rover** (default), **Webots**, and a fast **kinematic simulator**.
It is built around your `motor_esp32.ino` protocol, your Delta2C-PRO LiDAR sketch (now extended with a BNO055 IMU),
the `catterpillar-rover.wbt` device names and the rulebook arena (9 x 5 m: start zone, obstacle zone, excavation zone,
construction zone with the berm).

* **USAGE.md**: how to use every part, step by step, with the reasoning behind each module.
* **CALIBRATION.md**: how to calibrate all of it, in order, with the measured accuracy of every calibration.
* **FLOW.md**: program flow, threads, one control tick, and the mission / navigator / search / safety decision diagrams.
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
  depth.py yolo.py vo.py   depth camera, YOLO rocks/craters, visual odometry
  navigator.py mission.py safety.py    search / approach / avoidance, the mission, the safety supervisor
  metrics.py pattern.py autotune.py selftest.py   wheel slip & odometry %, pattern test, auto-tuner, self-test
  app.py dashboard.py web/   the orchestrator and the browser dashboard
  sim/                 kinematic simulator (camera, LiDAR, IMU, 4 encoders, depth, simulated YOLO)
adapters/            hardware.py (motor, sensor board, mechanism, webcam / RealSense)   webots_io.py   realsense.py
firmware/            motor_esp32 (yours, unchanged) · lidar_imu_esp32 (LiDAR + BNO055, NEW) · mechanism_esp32
config/robot.yaml    every setting, commented     config/arena.yaml   the arena drawing (factory layout)
data/                persistent memory: setup edits, LiDAR map, learned obstacles, last pose (created at run time)
tools/               run_part.py, make_world.py, calibrate_camera.py, serial_budget.py, capture_serial.py, world_to_markers.py
tests/               135 automated tests, each file runnable on its own
main_real.py  main_sim.py  controllers/caterpillar_controller/ (Webots)
```

## Quick start

```bash
pip install -r requirements.txt                      # numpy, opencv, pyyaml, pyserial (+ optional extras, see the file)

python main_sim.py                                   # simulator: rulebook arena with rocks/craters, stage 6, dashboard
python main_real.py                                  # REAL rover, stage 1 (camera); open http://127.0.0.1:8765
python main_real.py --stage 5 --lidar tcp://192.168.4.1:8888 --motor-port COM7
python tools/run_part.py imu                         # one part on its own (lidar, imu, camera, depth, map, motors, calibrate, pattern, tune)
python -m unittest discover -s tests                 # all 113 tests (about 7 minutes; tests/test_arena.py alone is 3-4)
```

The rover never moves until you press **Start** (or pass `--autostart`). CH5 > 1500 (manual, as in your firmware) and
**E-STOP** always win. On a new rover: lift the wheels and run the **Self-test** top to bottom before anything else.
Ports and the camera can be picked in the dashboard **Connections** tab and are remembered.

## What is new in this version

| Area | What changed |
|---|---|
| Arena | Rulebook layout (`config/arena.yaml`) with 13 rocks and 6 craters (extra ones added for testing). **Setup tab**: drag tags, start pose, task points, rocks, craters; give each tag a position uncertainty; **flip horizontal / vertical** to match the real room; capture a tag's position with the camera. Saved in `data/layout.json`. |
| Search | Continuous **one-direction** sweep (no more +x / -x oscillation), speed capped by the camera frame rate so a tag is never skipped. Uses the map to **aim at the expected tag first**. If the tag was seen and lost, it first **retraces its own path** to where it was seen. Then it recovers by moving and looking again instead of giving up. About 2-3x faster in the simulator. |
| Memory | The LiDAR map, YOLO/depth-learned rocks and craters, the last pose and setup edits persist across restarts (`data/`), only for the same arena and flips. |
| IMU | New sensor firmware: Delta2C LiDAR + **BNO055 in IMUPLUS mode (magnetometer off)** with HELLO/CAPS handshake, ACK/NACK replies, hot-plug detection and **LiDAR-only fallback** if the IMU is missing. Mount-orientation calibration, BNO055 calibration stored on the board, gyro units check, drift measurement. Attitude, acceleration, velocity, distance, **slip / stall / tilt / impact** detection, and a small automatic slow-down while slipping. |
| SLAM | Scan-to-map matching against the learned map **plus a prior map** (walls, known rocks, tag poles), rocks and poles as **landmarks**, keyframe **pose graph with loop closure** and map rebuild. Far LiDAR returns count less and the map sharpens as the rover gets closer. |
| Perception | **YOLO** rocks/craters (ultralytics, your model; a simulated detector for testing) projected onto the floor; **RealSense depth** (and the Webots depth camera) for obstacles and **craters the 2D LiDAR cannot see**; optional **visual odometry**. All switchable in the dashboard. |
| Tools | **Pattern test** (square, figure 8 ...) comparing command model, encoders, IMU, VO, filter, SLAM and truth. **Auto-tuner** that finds the search sweep speed, minimum PWM, turn PID, acceleration limit and approach gains on the real rover. New self-test steps for IMU, camera/LiDAR alignment, depth floor, YOLO projection and VO scale. |
| Dashboard | Tabs: Dashboard · Setup · Sensors & graphs (3D attitude, 4-wheel slip, odometry % error, sand-collection index, live graphs of ~70 signals with CSV export) · Vision/SLAM · Tools · Connections (ports, camera index, RealSense) · Log (5000 events, filters, search, download). Camera and motion inversion switches. |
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
* **YOLO**: `pip install ultralytics` and put your trained weights at `models/rocks_craters.pt` (or set the path in the
  Vision tab). No model is supplied; how to train one is in USAGE.md section 9.
* **Encoders**: your firmware has `USE_ENCODERS=false`; the code accepts `ENC,ts,fl,fr,rl,rr` lines when you add them.
* **Mechanism**: `firmware/mechanism_esp32` NACKs every action until you set real servo angles and `LIMITS_CONFIRMED = true`.

## What was and was not verified

**Verified here** (113 tests in `tests/`, all passing): unit tests of every module; the motor protocol against a fake of
your firmware; the sensor-board protocol parser; IMU mount calibration on simulated IMUs mounted at several
orientations; slip, stall and tilt detection; depth obstacle/crater/floor processing; the YOLO ground projection and
pitch calibration with a simulated detector; visual odometry on a textured floor (and refusing a featureless one); SLAM
scan matching, landmarks, pose graph and loop closure; persistence and setup edits; search speed and the absence of
direction reversals; retracing; recovery; wrong-start-pose recovery; task points; the pattern test, auto-tuner and
self-test steps running on the simulator; the dashboard HTTP API and every tab rendering in a headless browser without
script errors; full missions across the cluttered arena (no collisions, SLAM pose error under 0.2 m, and with depth +
YOLO no crater falls versus two without them); and the real Webots controller script against a mocked `controller` module.

**Not verified**: real Webots, both new ESP32 sketches (not compiled), the BNO055, RealSense, any YOLO model, your
camera and LiDAR, and sand. The simulator's sand, vibration and camera are simplified (rocks are not drawn in the
simulated camera image; the simulated YOLO uses ground truth). Tune speeds, `pwm_min`, slip thresholds and stopping
distances on the real floor, ideally with the auto-tuner and the pattern test.

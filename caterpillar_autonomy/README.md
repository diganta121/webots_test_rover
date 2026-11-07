# Caterpillar Challenge Autonomy — starter environment

This package adapts the supplied working Webots AprilTag controller into a reusable Python autonomy stack. It keeps the sample's `pupil_apriltags` pose estimation and camera-relative target transform, but separates vision/navigation from the Webots and physical-hardware interfaces.

## Important scope / assumptions

- AprilTag family defaults to `tag36h11` (not ArUco), because the supplied working code uses `pupil_apriltags`.
- Default mission IDs follow the supplied code: **0=start, 2=excavation, 1=dump**. Edit `config/robot.yaml` if your printed/simulated IDs differ.
- Marker size defaults to 0.40 m as an estimate from your current world. Measure the black tag square itself and update `mission.tag_size_m`.
- The 1.0 m offset is the desired target point measured along the tag's local normal from its centre. The controller drives until that target point is within `arrival_tolerance_m` of the camera reference point. Set camera offsets / robot front offset after measurement.
- The supplied `worlds/catterpillar-rover.wbt` is included, with the robot controller field changed to `caterpillar_controller`. The world still expects its sibling `../aprilTags` and `../protos` folders from your original Webots project. The controller uses the device names in your sample; verify them against the robot's device tree.
- The mechanism sketch supports one arm servo and one dump servo. Its GPIO25/GPIO26 assignments and servo angles are provisional because your servo pinout and mechanical endpoints are not yet supplied; confirm them before powering actuators.
- Phase-2 obstacle avoidance is deliberately disabled. Marker navigation is the first validation target.

## Install laptop environment (Windows PowerShell)

```powershell
cd path\to\caterpillar_autonomy
py -3.11 -m venv .venv
.\.venv\Scripts\Activate.ps1
python -m pip install --upgrade pip
pip install -r requirements.txt
```

For Webots, install the Python packages into the Python interpreter configured for Webots. `pupil_apriltags`, `numpy`, and `opencv-python` must be importable by the Webots controller interpreter. If Webots uses its bundled Python, install into that interpreter or configure Webots to use your venv.

## Run in Webots

1. Open `worlds/catterpillar-rover.wbt` from this project.
2. The robot controller field in this copy is already set to `caterpillar_controller`.
3. The supplied world refers to sibling `../aprilTags` and `../protos` folders. Copy those two folders from your original Webots project into this project's root if they are not already present.
3. Ensure the controller folder is `controllers/caterpillar_controller/` and contains `caterpillar_controller.py`.
4. Check `config/robot.yaml` device names. Defaults are taken from the sample:
   - camera: `camera rgb`
   - motors: `fl_wheel_joint`, `fr_wheel_joint`, `rl_wheel_joint`, `rr_wheel_joint`
   - encoders: `front left wheel motor sensor`, `front right wheel motor sensor`
   - IMU: `imu compass`
5. Start the world. The controller prints tag/state diagnostics to the Webots console.

The supplied world has camera `camera rgb`, four wheel motors `fl_wheel_joint`, `fr_wheel_joint`, `rl_wheel_joint`, `rr_wheel_joint`, left/right position sensors, and IMU devices. The controller tolerates missing encoders/IMU but requires the camera and all four drive motors. Its simulation wheel radius is 0.04 m (80 mm diameter), not the physical robot's 0.08 m radius.

## Run with laptop USB webcam + ESP32

```powershell
python main_real.py --camera 0
```

- `ESC` closes the program and sends STOP.
- `--headless` disables the OpenCV display.
- The laptop scans serial ports and sends `HELLO,1` to identify roles. It only accepts `HELLO_ACK,1,ESP32_ROVER,1` as the motor controller and `HELLO_ACK,1,ESP32_MECHANISM,1` as the mechanism controller.
- No motor ESP32 means motor output is inhibited; vision and diagnostics can still run.
- The motor firmware sends `RC,ch5,left,right`. Fresh `CH5 > 1500` means manual. Fresh `CH5 <= 1500` means autonomy. `RC,0,0,0` means no valid receiver, so host autonomy is permitted by the motor firmware.
- When CH5 is manual, the laptop stops issuing drive commands and the ESP32 applies RC locally.
- This code does not yet implement a complete mission-level mechanism transaction (arm down → 0.30 m chassis motion → arm up). The second ESP32's hardware hooks are disabled pending actuator details; see `firmware/mechanism_esp32`.

## Calibration

### Camera intrinsics

Print a 9x6 inner-corner chessboard with known square spacing. Run:

```powershell
python tools/calibrate_camera.py --camera 0 --cols 9 --rows 6 --square-m 0.025
```

Capture at least 12 varied views (different distances and angles). The output is `config/camera_calibration.yaml`.

### Marker size and range

Measure the outside width of the black AprilTag square, not the paper border. Run:

```powershell
python tools/calibrate_marker.py --camera 0 --tag-id 0 --size-m 0.40
```

Compare the displayed range against a tape-measured camera-to-tag range. Adjust `mission.tag_size_m` if the estimate is consistently scaled. The same size must be used in Webots and on the physical marker.

### Marker offsets

`mission.marker_offsets` configures a target point in each marker's coordinate frame:

```yaml
marker_offsets:
  0: {distance_m: 1.0, angle_deg: 0.0}
  2: {distance_m: 1.0, angle_deg: 0.0}
```

Angle is an in-plane offset from the tag's local +Z normal, using the same transform convention as the supplied sample. The marker's printed orientation therefore defines the approach direction. Validate sign/orientation in Webots before using real motors.

## Coordinate-frame calibration

`config/coordinates.yaml` is the single place to set competition-to-Webots axis swap, signs, origin and rotation. The uploaded world is Z-up and its floor is the X/Y plane (not X/Z). The initial transform uses the RectangleArena bounds derived from its centre `(4.29, 2.22)` and size `(9, 5)`; verify the corner orientation against your field before relying on global coordinates. It is currently a reference/configuration file; the marker-relative navigation controller does not need global field coordinates. To calibrate the world map, identify at least two known non-collinear field points in both the competition drawing and Webots world, then set the axis mapping. Do not guess the signs from the screenshot alone.

## Protocol

Motor ESP32:

```text
Laptop -> HELLO,1\n
ESP32  -> HELLO_ACK,1,ESP32_ROVER,1\n
Laptop -> DRIVE,sequence,left_pwm,right_pwm\n   # each side -255..255
Laptop -> STOP,sequence\nESP32  -> RC,ch5,left_pwm,right_pwm\n```

Mechanism ESP32 identity:

```text
HELLO_ACK,1,ESP32_MECHANISM,1
```

Mechanism action protocol shell accepts `ACTION,seq,ARM_DOWN`, `ACTION,seq,ARM_UP`, and `ACTION,seq,DUMP` only after actuator hooks are implemented. At present it returns `ACTUATOR_NOT_CONFIGURED` safely.

## Hardware pin mapping in included motor sketch

This matches the supplied ESP32 firmware pin map:

| Motor | PWM | DIR |
|---|---:|---:|
| Front left | GPIO 5 | GPIO 17 |
| Front right | GPIO 16 | GPIO 4 |
| Rear left | GPIO 18 | GPIO 12 |
| Rear right | GPIO 21 | GPIO 22 |
| FlySky iBUS RX | GPIO 13 | — |

The sketch uses ESP32 Arduino core 3.x LEDC APIs when available and the legacy API for core 2.x.

## Safety notes

- First run with the wheels lifted and a low speed limit.
- Check wheel direction and camera/tag coordinate sign before floor testing.
- Keep a physical emergency stop available. Software STOP is not a substitute.
- Monocular camera range is sensitive to tag-size and calibration errors. Use a measured tag size and camera calibration; do not use the placeholder intrinsics for final stopping accuracy.
- No obstacle avoidance is included in this first marker-navigation build.


## ESP32 hardware details

See [ESP32_INTEGRATION.md](ESP32_INTEGRATION.md). The physical drivetrain is configured for 160 mm wheels and 50 RPM maximum. Encoders are disabled by default; the 0.30 m excavation advance is estimated from wheel geometry and timed open-loop motion. The ROSbot Webots model uses its own 40 mm wheel radius and simulated encoders.

### Physical ESP32 configuration

- ESP32 #1 is the motor/encoder/IBUS board. Its PWM/DIR pins match your supplied mapping. `USE_ENCODERS = false` is a compile-time switch until encoder wiring and counts-per-revolution are supplied.
- ESP32 #2 is the mechanism board with one arm servo and one dump servo. Install the `ESP32Servo` Arduino library. Its provisional pins/angles are in the firmware, but `MECHANISM_ENABLED = false` until you confirm wiring and calibrate the mechanical endpoints.
- Physical wheels are configured as 160 mm diameter, 50 RPM maximum. The 30 cm excavation chassis advance is open-loop timed because encoders are disabled. It is not precision odometry.
- `ESP32_INTEGRATION.md` documents protocol, wiring and the estimated travel-time calculation.


**Transport scope:** this package currently implements USB serial auto-discovery and role handshake. The protocol is line-oriented and Wi-Fi/TCP can use the same messages, but Wi-Fi client/server firmware and network credentials are not enabled in this build.


## A4 AprilTag printing

The included `calibration/AprilTags_A4_ID0_ID2_ID1.pdf` contains IDs 0, 2 and 1, one per A4 page. Each black tag square is 190 mm. Print using **Actual Size / 100%**, not Fit to Page. Measure the printed black square; set `mission.tag_size_m: 0.190` in `config/robot.yaml` (the tag size means the outer black square).

Regenerate with `python tools/generate_a4_apriltags.py --ids 0 2 1 --size-mm 190`.

## Camera calibration target

The included `calibration/Camera_Chessboard_A4.pdf` is a 9x6-inner-corner OpenCV chessboard with 18 mm squares. Print at 100%. Run `python tools/calibrate_camera.py --camera 0 --cols 9 --rows 6 --square-m 0.018`. Capture 15-25 varied views.

## Detection flicker

Five passes run on every frame: grayscale, CLAHE, adaptive threshold, sharpen and brightness adjusted. A detection from **any one pass** is accepted. Same-frame pose estimates and the last five detected frames are averaged. The previous pose is held for two missed frames to bridge brief flicker. Set `dropout_hold_frames: 0` to disable this hold. This is intentionally permissive; test for false positives.

## Browser dashboard

Run `python main_real.py --camera 0`, then open `http://127.0.0.1:8765`. The dashboard displays camera feed, mission state, marker ID/range/bearing, detection votes, motor/mechanism ESP32 presence, FlySky, encoder/IMU capability flags and motor/mechanism status. Disable with `dashboard.enabled: false`.

## November 2026: Webots search / moving-camera fix

The earlier controller averaged camera-relative XYZ poses across five different frames. That is invalid while the robot moves: each frame has a different camera origin. The updated detector now selects the highest-decision-margin pose among same-frame filter passes and does not average pose across moving frames. It still tests grayscale, CLAHE, sharpened, brightened and adaptive-threshold images.

The previous SEARCH output was `(+0.22, -0.22)` normalized wheel commands, which is an aggressive continuous spin. Search is now a slow bounded sweep (`search_turn_fraction: 0.045`, `search_sweep_seconds: 14`). If the requested ID is not acquired during one sweep, it stops in `TARGET_NOT_FOUND` rather than rotating forever. Driving is reduced to 0.20 maximum normalized speed to reduce motion blur and overshoot.

The controller prints `[VISION] visible_ids=[...] active_id=...`. Interpret it as follows:
- `visible_ids=[]`: the camera image/detector cannot decode any tag. Check family, tag size, lighting, camera focus, resolution and whether the marker is actually in frame.
- `visible_ids=[0]` but `active_id=2`: camera sees the start marker, not the excavation marker; the next marker is not in view yet.
- `visible_ids=[0, 2]` but active ID is not accepted: inspect pose estimation / tag-size configuration.
- `visible_ids=[2]` and `active_id=2` but state does not become DRIVE: inspect detection pose validity and the controller log.

Set `mission.tag_size_m` to the measured black-square edge length in metres. In the supplied Webots world it was estimated as 0.40 m, but verify the actual rendered marker outer black square. The detector family must match the actual marker family (`tag36h11`).

After a full sweep without a match, fix the ID/view and call `nav.retry_search()` from a future dashboard control or temporarily add a key binding. Do not automatically keep spinning: a robot that cannot see its required waypoint should stop safely.

---

# Test build: SmartElex 10D + ESP32 + marker map

This test build runs the laptop webcam/autonomy process against one of three drive backends:

- `esp32`: existing ESP32 motor controller (`HELLO,1` / `DRIVE,...` protocol), auto-discovered by role.
- `smartelex10d`: SmartElex 10D connected directly to the laptop USB serial port.
- `none`: vision/navigation-only test; no drive commands are sent.

## Mission order and marker standoff

The configured test sequence is **AprilTag ID 0 → ID 1 → ID 2**. Each marker has a waypoint offset configured under `mission.marker_offsets`. `distance_m` is the distance along the marker's local +Z normal to the robot's target point. For the requested X-distance from marker 0, change:

```yaml
mission:
  marker_offsets:
    0: {distance_m: 1.00, angle_deg: 0.0}
```

For example, set `distance_m: 1.25` to target a point 1.25 m from marker 0. The same independent setting exists for IDs 1 and 2. `arrival_tolerance_m` controls how close the robot must get to that offset waypoint.

## SmartElex 10D serial mode

The supplied SmartElex serial instructions describe a character protocol, not the ESP32 newline protocol. The adapter sends one complete update frame:

```text
* <M1 direction> <M1 speed digit> <M2 direction> <M2 speed digit> #
```

There are no spaces in the actual byte stream. Example `*150150#` means motor 1 forward at digit 5 and motor 2 forward at digit 5. Direction `1` means forward, `0` reverse; speed is a single digit 0–9. Every frame starts with `*` and ends with `#`.

**SmartElex cannot be safely auto-identified using the supplied protocol.** Its port is explicitly configured and is never probed with an ESP32 handshake. Set `hardware.motor_backend: smartelex10d`, `hardware.smartelex_port: COM7` (replace COM7), and baud 9600 or 115200. Or use CLI overrides:

```powershell
python main_real.py --camera 0 --motor-backend smartelex10d --motor-port COM7
```

For the normal ESP32 motor controller:

```powershell
python main_real.py --camera 0 --motor-backend esp32
```

For camera-only testing:

```powershell
python main_real.py --camera 0 --motor-backend none
```

SmartElex speed digits are mapped from the normalized motor command (0.0–1.0 to 0–9); the configured 0.45 command cap therefore limits the test build to about 4/9 of the board's digit range. The SmartElex manual supplied here documents no identity handshake, telemetry, RC channel reporting, or command watchdog. Consequently SmartElex mode assumes no FlySky receiver telemetry and selects autonomy. CH5 manual override remains available through the normal ESP32 motor-controller backend. A physical motor power cut-off is required during SmartElex testing; do not rely on USB disconnection as an emergency stop.

## Safe SmartElex bench test

Raise the wheels clear of the ground, keep a physical power cut-off reachable, then:

```powershell
python tools/test_smartelex10d.py --port COM7 --baud 115200
```

The test sends zero speed on opening and requires typing `RUN` before a low-speed forward pulse. It then sends zero speed. An optional low-speed reverse pulse requires typing `REVERSE`.

## Navigation and temporary map

- Fresh detections steer toward the target point and proportionally centre the marker in the camera.
- Search rotates slowly. If a marker drifts out of frame to one side, the last bearing biases the search back toward that side rather than choosing an unrelated direction.
- If the marker was getting closer and disappears at very short range, the rover briefly reverses before searching again.
- A local temporary map stores each seen marker's estimated world X/Z position and waypoint position, including markers that are visible before they become the active target. It is updated using camera pose plus dead reckoning. Webots wheel encoders are used when available; the laptop/physical test falls back to command-based dead reckoning.
- Without physical encoders/IMU this map is only a short-term estimate: wheel slip, motor deadband, floor friction and SmartElex speed quantization cause drift. A fresh AprilTag observation re-anchors the map.
- The robot does not blindly drive toward a stale mapped marker when it is not visible; it uses the map to bias search direction and stops if a complete slow search sweep fails.

The dashboard shows the current target, commands, detections and temporary landmark map at `http://127.0.0.1:8765`.

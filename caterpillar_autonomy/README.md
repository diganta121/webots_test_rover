# Caterpillar Challenge Autonomy — starter environment

This package adapts the supplied working Webots AprilTag controller into a reusable Python autonomy stack. It keeps the sample's `pupil_apriltags` pose estimation and camera-relative target transform, but separates vision/navigation from the Webots and physical-hardware interfaces.

## Important scope / assumptions

- AprilTag family defaults to `tag36h11` (not ArUco), because the supplied working code uses `pupil_apriltags`.
- Default mission IDs follow the supplied code: **0=start, 2=excavation, 1=dump**. Edit `config/robot.yaml` if your printed/simulated IDs differ.
- Marker size defaults to 0.40 m as an estimate from your current world. Measure the black tag square itself and update `mission.tag_size_m`.
- The 1.0 m offset is the desired target point measured along the tag's local normal from its centre. The controller drives until that target point is within `arrival_tolerance_m` of the camera reference point. Set camera offsets / robot front offset after measurement.
- This archive does not contain your actual `.wbt` or ROSbot PROTO because only screenshots were supplied. The controller uses the device names in your sample; verify them against the robot's device tree.
- The mechanism sketch is intentionally SAFE/DISABLED because actuator type, pinout, limit switches and driver wiring have not been specified. Do not enable actuator outputs until these are defined and tested.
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

1. Copy this project folder (or at least its `controllers`, `core`, `vision`, and `config` folders) into the Webots project directory.
2. Set the ROSbot robot's controller field to `caterpillar_controller`.
3. Ensure the controller folder is `controllers/caterpillar_controller/` and contains `caterpillar_controller.py`.
4. Check `config/robot.yaml` device names. Defaults are taken from the sample:
   - camera: `camera rgb`
   - motors: `fl_wheel_joint`, `fr_wheel_joint`, `rl_wheel_joint`, `rr_wheel_joint`
   - encoders: `front left wheel motor sensor`, `front right wheel motor sensor`
   - IMU: `imu compass`
5. Start the world. The controller prints tag/state diagnostics to the Webots console.

The Webots controller tolerates missing encoders and IMU. Camera and all four drive motors are required for actual simulated navigation; if a motor name is wrong it stops with a clear error rather than driving a partial drivetrain.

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

`config/coordinates.yaml` is the single place to set competition-to-Webots axis swap, signs, origin and rotation. It is currently a reference/configuration file; the marker-relative navigation controller does not need global field coordinates. To calibrate the world map, identify at least two known non-collinear field points in both the competition drawing and Webots world, then set the axis mapping. Do not guess the signs from the screenshot alone.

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

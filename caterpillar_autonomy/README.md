# Caterpillar GPS-denied rover — Autonomy v2 code package

This ZIP is a code integration based on the available November 2026 project snapshot, plus the review-led v2 modules. It is a staged engineering build, **not a field-certified robot controller**. The hardware has not been connected or physically tested in this environment.

## Quick status

| Capability | Included code | Default | What remains before live use |
|---|---|---:|---|
| USB camera + AprilTag `tag36h11` | Existing detector, revised single-pass/fallback flow | ON | Measure tag square and calibrate camera |
| Marker navigation | Shared navigator used by real and Webots entry points | ON in mission config | Verify marker IDs, standoff and approach trials |
| Three-state RC safety | New motor firmware + Python parser | Requires v2 firmware | Measure CH5 switch bands; bench test STOP/MANUAL/AUTO |
| Host watchdog | Motor firmware | ON | Unplug-host test, confirm latency |
| 3-state EKF / UKF | Implemented in `estimation/pose_filter.py`; runtime prediction uses commanded wheel speeds and optional IMU yaw | OFF | Set measured track width; validate IMU frame/yaw; known-tag pose/map update still to integrate |
| Sand command model | `dynamics.py` | Filter use OFF | Measure speed/deadband/response on sand; physical encoder input is not yet wired to this runtime |
| IMU record parser | Exact `IMU,...` format parser | OFF | Verify BNO055 mode, axes and clock source |
| LiDAR serial transport | Explicit-port reader; preserves unknown point lines | OFF | Provide original point-record grammar and check bandwidth |
| Binary occupancy grid, A*, NDT, potential field, spline | Optional algorithm modules | OFF | Wire the validated scan decoder and perform collision tests |
| Loop closure | Conservative known-fiducial revisit detector | OFF | Only enable with mapped fixed tags and repeatability evidence |
| Configurable arm/dump script | Python sequencer + separate/integrated firmware options | OFF | Confirm servo wiring, angles, power and safe motion timings |
| Webots | Same navigator and mission manager, adapter class | Available | Restore referenced `aprilTags/` and `protos/` assets if missing |
| Dashboard | Local camera/status/log monitor and STOP/retry controls | ON | Keep localhost unless secured; network access is unauthenticated |

**Important LiDAR limitation:** the user's `IMU,timestamp_us,qw,qx,qy,qz,sys,gyro,accel,mag` record grammar is implemented exactly. The original LiDAR point-record grammar was not supplied. The reader preserves raw non-IMU lines but does not guess how to decode them. Therefore real LiDAR mapping/obstacle avoidance is not enabled or claimed to work yet.

## Install (Windows PowerShell)

```powershell
cd path\to\caterpillar_autonomy_v2
py -3.11 -m venv .venv
.\.venv\Scripts\Activate.ps1
python -m pip install --upgrade pip
pip install -r requirements.txt
python tools\check_config.py
python -m pytest -q
```

For Webots, use a Python interpreter that can import `numpy`, `opencv`, `pupil_apriltags` and `PyYAML`. Install dependencies into the interpreter Webots uses.

## Start with camera-only / no drive

```powershell
python main_real.py --camera 0 --no-drive
```

Open `http://127.0.0.1:8765`. Press ESC to exit. The dashboard STOP request is a host-side stop; it cannot replace a physical E-stop or guarantee control of a transmitter in local MANUAL mode.

## Physical motion arming

Physical drive is deliberately double-locked. First bench-validate Stage 0 in `AUTONOMY_V2_HANDOVER.md`. Then set `safety.allow_physical_motion: true` in `config/robot.yaml`, and launch with:

```powershell
python main_real.py --camera 0 --arm
```

The motor ESP32 must report fresh `AUTO` telemetry. The CH5 switch must be in the configured AUTO band. Old firmware v1 telemetry is explicitly treated as unsafe by the Python manager. A physical motor power cutoff must be reachable. Do not use `--arm` before completing the wheel-raised safety checks.

## Mission profile and tag IDs

The default profile matches the archived starter README and A4 print asset: **ID 0 start → ID 2 excavation → ID 0 return → ID 1 dump**, repeated 3 cycles. This is a configurable default, not proof that the competition arena uses those IDs. Confirm the IDs/roles before motion. Physical tag size is configured as 190 mm; measure the black square after printing at 100%. Webots currently has a separate estimate of 0.40 m (`webots.tag_size_m`) which must be measured in the world.

Each cycle waypoint is declared in `mission.cycle_waypoints`. `standoff_m` and `offset_deg` are waypoint-local settings. Only the active marker triggers arrival. A stale held detection is never accepted as a new arrival.

## Mechanism profiles

`mechanism.sequences.EXCAVATE` and `mechanism.sequences.DUMP` are arrays of bounded `servo`, `drive`, and `wait` steps. The example is disabled. Change angles and timings only after measuring unloaded and loaded mechanical limits. Reverse movement is blocked unless `safety.allow_reverse_without_rear_sensor` is explicitly enabled. Do not enable reverse without verified rear clearance.

Two controller arrangements are supported:

- **Separate:** flash `firmware/motor_esp32/motor_esp32.ino` to the drive board and `firmware/mechanism_esp32/mechanism_esp32.ino` to the mechanism board. Set `mechanism.transport: separate`.
- **Integrated:** set `INTEGRATED_MECHANISM 1` and `MECH_ENABLED true` in the motor sketch after pin/power/endstop calibration. The one board then advertises both ESP32 roles. Set `mechanism.transport: integrated`.

Servo pins GPIO25/26 and angles are provisional examples, not approved wiring values. Provide a separate regulated servo supply with common ground.

## ESP32 channel policy (v2 firmware)

- CH5 low `<=1300`: STOP.
- CH5 middle `1301..1699`: MANUAL, CH1/CH2 local steering/throttle.
- CH5 high `>=1700`: AUTO, host command allowed while host watchdog is fresh.
- Invalid/lost iBUS: FAILSAFE_STOP.
- CH6 is exposed as AUX telemetry only; its arm semantics are not guessed.
- CH7 rising edge while CH5 is STOP runs FR → RR → FL → RL for 2 seconds each at configured low PWM. Wheels must be raised.

Measure the actual RC channel pulse values and adjust `hardware.ch5` and firmware constants to match. Do not rely on nominal values without testing.

## Webots

Open `worlds/catterpillar-rover.wbt`. Its current project references sibling `../aprilTags` and `../protos` directories from the original Webots project; copy them into the expected locations if absent. Controller: `controllers/caterpillar_controller/caterpillar_controller.py`. It uses the same `MarkerNavigator` and `MissionManager`. The mechanism is represented by a configurable simulation dwell, not physical servo modeling. Webots ground friction is not a validated sand model.

## Optional modules and bring-up order

The new estimator, map and planner modules are deliberately not required for Stage 1. Enable one stage at a time following `AUTONOMY_V2_HANDOVER.md`:

1. `python tools/check_config.py` and wheels-raised firmware safety.
2. Camera and tags only.
3. IMU quaternion yaw only (`sensors.imu.enabled: true`).
4. Encoders only if installed and calibrated.
5. `estimation.enabled: true` after setting measured `physical_drive.track_width_m`; select `ekf` or `ukf`.
6. LiDAR only after capturing raw serial records, matching the point decoder, and measuring UART utilization.
7. Occupancy grid and obstacle stop; then A*.
8. Mechanism/cycles.
9. Only then experiment with NDT, potential field, loop closure, and spline smoothing.

`tools/estimate_serial_bandwidth.py --sample logs/lidar_capture.txt --baud 115200` measures average captured line sizes. `tools/imu_serial_monitor.py --port COMx` shows quaternion yaw and BNO055 calibration statuses. `python -m pytest -q` runs the offline unit tests.

## Main code layout

```text
main_real.py                 real-hardware runtime
core/                        config, navigator, safety and common interfaces
vision/                      AprilTag detector
hardware/                    ESP32 serial manager and optional LiDAR serial reader
estimation/                  3-state EKF and UKF
sensors/                     IMU parser, timestamp extender and raw LiDAR plugin boundary
perception/                  scan filtering, clustering, wall fitting and simple tracker
mapping/                      persistent log-odds grid, NDT and tag-revisit detector
planning/                     A*, potential field, cubic spline validation, route recorder
dynamics.py                   sand-aware command response prior
mission/                      repeating mission manager and configurable servo/motion sequencer
dashboard/                    local mobile layout, status and stop/retry endpoints
adapters/                     normalized real/Webots I/O adapters
controllers/                  Webots controller
firmware/                     motor, mechanism and IMU-record helper sketches
config/                        robot configuration
calibration/                   tag/chessboard assets
maps/ logs/ tests/ tools/       runtime outputs, tests and utilities
AUTONOMY_V2_HANDOVER.md         full engineering handover
```

## Validation status

Python syntax checks and offline unit tests are part of this package. They do not prove serial protocol, Arduino compilation, camera calibration, Webots runtime, servo movement, LiDAR decoding, or safe motion on sand. Those require your actual boards, arena, raw sensor log and physical E-stop. Read `IMPLEMENTATION_STATUS.md` before enabling features.

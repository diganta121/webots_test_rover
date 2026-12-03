# AUTONOMY_V2_HANDOVER.md

# Caterpillar GPS-Denied Rover — Full Engineering Handover

**Revision:** 3.0 — critical-review implementation package  
**Date:** 14 November 2026  
**Project root previously used:** `C:\Users\dutta\projects\webots_test\caterpillar_autonomy`  
**Platform:** four-wheel skid-steer / differential-drive rover  
**High-level compute:** Windows laptop / companion computer running Python  
**Low-level controllers:** ESP32 motor controller; separate LiDAR/IMU ESP32; optional separate mechanism ESP32  
**Simulation:** Webots  
**Mission intent:** navigate between AprilTag work areas, excavate, travel to dump, dump, and repeat a configurable number of cycles.

> **Status and evidence boundary:** This revision accompanies a generated code package based on the latest available November 2, 2026 source archive. The delivered v2 package contains new working Python modules and revised firmware source, but has not been tested on the physical rover or compiled in the user’s Arduino toolchain. The original archive inventory below describes the baseline before the new package; Section 28 records exactly what was added and what remains blocked. Do not assume this archive matches a newer local working tree without a diff.

---

## 0. Executive direction after the critical review

The critical review is accepted as engineering feedback. The revised strategy is **competition-first, incremental and evidence-driven**:

1. Make the existing camera + AprilTag navigation reliable before adding more sensors.
2. Add IMU yaw and validate it independently.
3. Add encoders only if they are physically fitted; do not make them a dependency.
4. Add a small pose estimator only after tag and IMU measurements are calibrated. Use a three-state `[x, y, yaw]` EKF as the default. Keep a three-state UKF as an optional comparison, not as a prerequisite.
5. Add LiDAR only after measuring the serial bandwidth and validating the unchanged point-record format. First use it for emergency obstacle stop and a persistent occupancy grid with a simple collision-checked A* route.
6. Add parameterized excavation/dump actions and a cycle supervisor after navigation and stop behavior work.
7. Keep NDT, pose-graph SLAM, loop closure, potential fields, spline optimization, dynamic-obstacle prediction and advanced dashboard functions as optional later work. Do not make them prerequisites for a first successful competition run.

The aim is not to delete the requested capabilities. It is to keep them behind explicit flags and clear dependency checks so that experiments can be enabled one at a time without destabilizing the working mission.

### Key review decisions incorporated

| Topic | Revised decision |
|---|---|
| Localization | Three-state pose filter `[x, y, yaw]`; EKF default. UKF remains selectable for a replay-based comparison. No unobservable slip/bias states in the first filter. |
| SLAM / loop closure | Not required when all AprilTag anchors are fixed and surveyed. Keep a future pose-graph/loop-closure path for unknown tag poses, long routes or demonstrated accumulated drift. |
| IMU fields | Treat `sys,gyro,accel,mag` as likely BNO055 calibration-status values, not raw sensor vectors, until the actual sketch proves otherwise. |
| Magnetometer | Do not depend on magnetic heading near motor currents and steel. Prefer gyro/accelerometer attitude without magnetometer fusion where supported; re-anchor yaw at trusted tag observations. |
| UART bandwidth | Calculate bytes/s from actual LiDAR records plus the 50 Hz IMU line before selecting baud or adding data. |
| Marker search | Do not stop every 5 degrees by default. Use expected marker bearing first; when lost, search in measured camera-FOV-sized sectors (initial estimate 30–40 degrees), stop and capture after each sector. |
| Sand turning | Do not assume pivots or arcs are always superior. Measure pivot scrub, arc scrub, turning radius and recovery on the actual sand. Choose the lowest-risk feasible maneuver. |
| Reverse | Timed reverse is allowed only with a known-clear rear sector or a dedicated rear sensor / explicit supervised test. Unknown rear space is not clear space. |
| Vision | One tuned detection pass by default; run additional preprocessing passes only after a miss or when diagnostic mode is enabled. Never average camera-relative poses across different robot poses. |
| Motor RC policy | Resolve CH5 into explicit STOP / MANUAL / AUTO positions. See Section 5. The current archived firmware does not implement this revised policy. |
| Mechanism | A simple parameterized timeline with ACK/DONE/error is enough initially. Avoid a large transaction framework. |
| Dashboard | First ship compact status, stop/pause, cycle controls and fault log. Rich map editing and panel subscriptions are later opt-in features. |
| Webots | Use it for logic, geometry and sensor-interface regression. It cannot validate real sand traction, so physical sand tests remain mandatory. |

---

## 1. Project evidence and current baseline

### 1.1 Files reviewed

The handover is based on these materials available in the conversation:

- `Pasted markdown.md`: prior starter README describing the AprilTag/Webots starter build, hardware interface, calibration documents and a SmartElex test build.
- Earlier `AUTONOMY_V2_HANDOVER.md`: the initial expanded v2 architecture and requirements.
- `Autonomy v2 Handover Critical Review.md`: the review that motivates this revision.
- `caterpillar_autonomy_smartelex_serial_timeout_fix.zip`: the latest project source archive available for inspection in this workspace, timestamped November 2, 2026.
- `AUTONOMY_V2_STARTER.zip`: a separate previously generated starter bundle containing a sample v2 handover, example config and Webots/hardware bridge scaffold. It is not the live project source tree.
- A standalone uploaded `serial_devices.py` was also available separately from the ZIP. It is not automatically the same revision as `hardware/serial_devices.py` inside the archive; compare them before choosing which one is authoritative.

**Do not assume the November 2 archive is the current working copy.** Before editing, compare it with the user's current project directory and preserve the current files.

### 1.2 Existing source tree in the inspected November 2 archive

```text
caterpillar_autonomy/
├── main_real.py
├── README.md
├── ESP32_INTEGRATION.md
├── TEST_BUILD_NOTES.md
├── requirements.txt
├── config/
│   ├── robot.yaml
│   ├── coordinates.yaml
│   └── camera_calibration.yaml
├── core/
│   ├── __init__.py
│   ├── config.py
│   ├── coordinates.py
│   └── navigation.py
├── vision/
│   ├── __init__.py
│   └── apriltag_vision.py
├── hardware/
│   ├── __init__.py
│   ├── base.py
│   └── serial_devices.py
├── mechanisms/
│   ├── __init__.py
│   └── excavation_sequence.py
├── dashboard/
│   ├── __init__.py
│   └── server.py
├── controllers/
│   └── caterpillar_controller/
│       └── caterpillar_controller.py
├── worlds/
│   └── catterpillar-rover.wbt
├── firmware/
│   ├── motor_esp32/motor_esp32.ino
│   └── mechanism_esp32/mechanism_esp32.ino
├── tools/
│   ├── calibrate_camera.py
│   ├── calibrate_marker.py
│   ├── check_coordinates.py
│   ├── generate_a4_apriltags.py
│   ├── generate_calibration_board.py
│   └── test_smartelex10d.py
└── calibration/
    ├── AprilTags_A4_ID0_ID2_ID1.pdf
    ├── Camera_Chessboard_A4.pdf
    ├── chessboard_9x6_18mm.png
    └── tags_png/
```

The archive also contains Python bytecode caches; do not treat `.pyc` files as authoritative source. The separately uploaded `serial_devices.py` has a different SmartElex implementation/default baud path from the archive copy; treat it as an unmerged variant until a source diff against the user's working tree establishes which one should be retained.

### 1.3 Existing module responsibilities and major functions

This inventory is based on the source files in that archive, not on assumptions about a newer working tree.

| File | Existing classes/functions | Current responsibility / limitation |
|---|---|---|
| `main_real.py` | `camera_params(cfg, width, height)`, `main()` | Opens USB camera, reads YAML config, creates AprilTag detector and `MarkerNavigator`, starts `DeviceManager`, optional dashboard and excavation/dump sequencers. It falls back to approximate camera intrinsics if calibration loading fails; that fallback is not suitable for final metric stopping accuracy. |
| `core/config.py` | `load_config(path=None)` | Loads YAML configuration. Validation is minimal; future work should validate required keys, units, ranges and feature dependencies at startup. |
| `core/coordinates.py` | `CoordinateTransform`, `from_yaml`, `competition_to_webots`, `webots_to_competition` | Converts between competition and Webots map frames. Axis/sign/origin settings must be checked against measured world landmarks. |
| `core/navigation.py` | `MarkerNavigator`; `active_id`, `_integrate_odometry`, `_robot_to_world`, `_world_to_robot`, `_target_from_detection`, `_remember_marker`, `_mapped_target_relative`, `_start_search`, `_advance_waypoint`, `update`, `retry_search`, `release_excavation_waypoint`, `release_dump_waypoint`, `status` | Marker-relative waypoint navigation, command-model or supplied wheel-delta pose integration, temporary marker memory, bounded search/backoff states and status output. It is not a global EKF/UKF, not LiDAR SLAM and not a persistent occupancy mapper. Command integration is only a weak motion estimate on sand. |
| `vision/apriltag_vision.py` | `AprilTagVision`, `variants`, `detect` | Uses `pupil_apriltags`, tag family/size and camera parameters; creates grayscale/CLAHE/sharpen/brightness/adaptive variants; groups detections by ID and selects the best same-frame candidate by decision margin. Short dropout holds are marked stale. The current five-pass-per-frame approach is more expensive than the review recommends for the default competition mode. |
| `hardware/base.py` | `RobotBackend` | Abstract-ish interface: `set_wheel_speeds`, `emergency_stop`, optional `get_odometry`, `get_imu`, `capabilities`, `close`. It is a useful starting point but is not yet a fully normalized timestamped `SensorFrame` interface. |
| `hardware/serial_devices.py` | `SerialDevice`, `Smartelex10D`, `DeviceManager`; device `send`, `read_lines`, `close`; SmartElex `_open`, `_reconnect_if_due`, `_motor_fields`, `drive`, `stop`; manager `start_discovery`, `scan`, `poll`, `rc_state`, `drive`, `stop`, `action`, `cancel_action`, `pop_action_event` | ESP32 role discovery and newline serial messages; SmartElex character protocol adapter; FlySky telemetry; simple mechanism event queue. Serial discovery is not the same as a successful actuator test. SmartElex has no documented ACK/telemetry/watchdog, so an OS write cannot prove wheel movement. |
| `mechanisms/excavation_sequence.py` | `ExcavationSequence`, `_next`, `start`, `_start_drive`, `update`; `DumpSequence`, `start`, `update` | Laptop-side timed excavation sequence: arm down → open-loop 0.30 m estimate → arm up; dump servo action; both wait for mechanism events and time out. The current excavation move uses wheel diameter/RPM/command fraction calibration, not ground-truth distance. It does not yet implement arbitrary arm positions, slew profiles, mid-stops, configurable reverse pulses or user-editable step lists. |
| `dashboard/server.py` | `Dashboard`, `start`, `update` | Flask status endpoint and camera stream, basic HTML/JS display. It is local status UI, not an authenticated remote control system, full map editor or per-panel subscription service. |
| `controllers/caterpillar_controller/caterpillar_controller.py` | `optional_device`, `main`, nested `drive` | Webots controller using the shared marker navigator and vision module. Reads Webots camera, four motors and optional encoders/IMU. The adapter is currently embedded in the controller rather than separated as a reusable `WebotsRobotIO`. |
| `firmware/motor_esp32/motor_esp32.ino` | `pwmBegin`, `pwmWriteMotor`, `oneMotor`, `stopAll`, `drive`, `channelCmd`, `validFrame`, `acceptFrame`, `readIBUS`, `parseLine`, `readUSB`, `setup`, `loop` | Four PWM/DIR wheel outputs, iBUS parsing, USB serial HELLO/PING/DRIVE/STOP and 50 ms RC telemetry. Critical: archived firmware treats CH5 high as **manual**, allows host control when receiver data is missing, and uses a 300 ms host watchdog. This does not match the newer desired STOP/MANUAL/AUTO policy in Section 5 and must be reconciled before field use. |
| `firmware/mechanism_esp32/mechanism_esp32.ino` | `attachServos`, `finishAction`, `stopAction`, `startAction`, `handleLine`, `setup`, `loop` | Two-servo arm/dump controller shell with HELLO, ACTION, CANCEL and ACK/DONE/NACK. `MECHANISM_ENABLED` is false; pin and servo angles are provisional. Actions are simple fixed poses, not the full configurable sequence. |
| `tools/calibrate_camera.py` | `main()` | OpenCV chessboard camera calibration; output to camera calibration YAML. |
| `tools/calibrate_marker.py` | `main()` | Displays AprilTag detections/range for physical marker size verification. |
| `tools/check_coordinates.py` | `main()` | Prints/checks configured coordinate transform. |
| `tools/generate_a4_apriltags.py` | `main()` | Generates printable AprilTag assets. |
| `tools/generate_calibration_board.py` | `main()` | Generates a chessboard target. |
| `tools/test_smartelex10d.py` | `main()` | Manual low-speed serial test for SmartElex; wheels lifted and physical cutoff required. |

### 1.4 What the baseline actually does and does not prove

**Interpretation update:** this section records the November 2 source archive only. The delivered Autonomy v2 code package adds the modules listed in Section 28; a baseline limitation below may therefore have a corresponding v2 module, but it still may not be integrated into the physical runtime.

**Previously documented / present in the inspected snapshot:**

- AprilTag family configured as `tag36h11`.
- A4 tag PDF contains IDs 0, 1 and 2 with a stated 190 mm black square; actual printed size still needs physical measurement.
- Webots world/controller and USB webcam + ESP32 runtime entry points exist.
- Marker navigator stores a temporary local map of seen tags and marker-relative approach points.
- Five image variants are tried per frame; the highest-margin candidate is chosen within a frame rather than averaging poses across robot motion.
- Motor ESP32 protocol shell and a mechanism ESP32 protocol shell exist.
- Mechanism code has `MECHANISM_ENABLED = false` in the archived sketch.
- The saved configuration disables physical encoders and LiDAR obstacle avoidance.
- A basic Flask dashboard exists at port 8765.

**Not implemented or not verified in the supplied source snapshot:**

- GPS-denied EKF or UKF fusion.
- LiDAR ESP32 parser for the user's original point-record format.
- BNO055 quaternion calibration/frame handling.
- Persistent occupancy grid.
- NDT map/scan matcher.
- Potential-field planner.
- Wall segmentation or dynamic obstacle tracker/prediction.
- Pose graph, loop closure or global SLAM.
- Tire-slip estimator or calibrated sand dynamics.
- Cubic spline route learning/optimization.
- A configurable multi-step excavate-and-dump script with live parameters.
- Mechanism controller selection between integrated motor ESP32 and separate mechanism ESP32.
- A reusable shared RobotIO runtime for real hardware and Webots.
- Full mobile dashboard, authenticated remote control or editable map.

A previous `AUTONOMY_V2_STARTER.zip` includes a **bridge scaffold** and example configuration. It is not integrated into the November 2 project archive and is not verified against the current world, LiDAR protocol or actual motor calibration.

---

## 2. Mission definition and configuration conflicts

### 2.1 Mission behavior

The high-level mission should be data-driven, not hard-coded into a single long function. A mission profile defines:

1. Start/home marker.
2. Excavation marker or approach point.
3. Excavation action script.
4. Dump marker or approach point.
5. Dump action script.
6. Number of complete cycles.
7. Whether the next cycle reuses a validated route or navigates by tag/map again.

The expected overall loop is:

```text
SAFE BOOT
  -> establish home/start reference
  -> navigate to excavation approach
  -> stop and verify target / clearance
  -> run excavation script and wait for DONE
  -> navigate to dump approach
  -> stop and verify target / clearance
  -> run dump script and wait for DONE
  -> increment completed cycle
  -> repeat until requested cycle count
  -> stop and hold safe
```

Only a fresh observation of the active target marker can satisfy tag-based arrival. A nearby non-target tag can improve localization but must not advance the mission.

### 2.2 Marker ID/order conflict — use one config profile

The historical documents disagree:

- An early README states `0=start, 2=excavation, 1=dump`.
- The later November 2 test build and inspected `config/robot.yaml` use `0=start, 1=excavation, 2=dump`.
- An earlier handover contained a different `1 -> 2 -> 3` sequence.

For the inspected November 2 source snapshot, the configured profile is **0 → 1 → 2**. Use that as the provisional software profile, but physically verify the printed marker IDs and their field placement before any autonomous movement. Do not blend these profiles. The mission must be disarmed if the configured ID is missing, duplicated unexpectedly, or not confirmed by the operator.

Recommended config keys:

```yaml
mission:
  start_tag_id: 0
  excavation_tag_id: 1
  dump_tag_id: 2
  cycles: 3
```

The final field values are an operator decision and may differ from this archive default.

### 2.3 Tag-size conflict — separate physical and Webots values

The physical A4 PDF and PNGs in the November 2 archive are documented as **190 mm black-square width** when printed at 100%. Use `0.190 m` only after measuring the actual printed black border-to-border square. Do not use the paper edge.

The Webots README previously estimated the rendered tag at about `0.40 m`; that is a separate simulation value. Do not reuse the Webots estimate for physical tags. Define:

```yaml
vision:
  physical_tag_size_m: 0.190   # provisional; measure the print
  webots_tag_size_m: 0.400     # provisional; measure rendered black square
```

Each runtime selects the correct value. Camera intrinsics and tag size jointly affect metric range, so validate distance with a tape measure at several ranges.

### 2.4 Chessboard square-size conflict

The supplied `Camera_Chessboard_A4.pdf` and `chessboard_9x6_18mm.png` are documented as **18 mm** squares. For that target, run calibration with `--square-m 0.018`. An older example command used 25 mm; use `0.025` only if you deliberately print and measure a 25 mm board. The calibration square size must match the physical board, not a previous command example.

### 2.5 Standoff definition

The configured 1.0 m standoff should be measured from a clearly named reference point. The old controller uses a marker-local target offset and camera-relative pose. For the final robot, calibrate camera position relative to chassis center and define whether the required 1.0 m is:

- tag plane to camera optical center;
- tag plane to chassis center; or
- tag plane to the closest point on the rover body.

The competition requirement should be expressed in the same reference frame. Keep `marker_offsets[tag_id]` configurable per tag. Verify tag orientation and offset sign in Webots and with a stationary real camera before driving.

---

## 3. Confirmed and unconfirmed hardware facts

### 3.1 Motor/controller hardware

- Main motor controller: ESP32 DevKit V1 / ESP32-WROOM-32.
- Drivetrain: four driven wheels, left pair and right pair commanded as skid-steer/differential drive.
- Motor interface: PWM + DIR outputs, as used by the archived firmware.
- Physical wheel diameter: **160 mm** (radius 0.080 m), user-confirmed.
- Maximum wheel speed: **50 RPM**, user-confirmed nominal figure.
- Theoretical unloaded tire surface speed at 50 RPM:
  - circumference = `pi * 0.160 = 0.503 m`;
  - linear speed = `0.503 * 50 / 60 = 0.419 m/s`.
  This is a geometry-based upper estimate, not a measured loaded speed on sand.
- Encoders are currently disabled/not installed in the prior configuration. Their future use is optional.
- GPS is not part of the system.

### 3.2 Preserved motor pin map

| Wheel | PWM GPIO | DIR GPIO |
|---|---:|---:|
| Front left | 5 | 17 |
| Front right | 16 | 4 |
| Rear left | 18 | 12 |
| Rear right | 21 | 22 |
| FlySky iBUS RX | — | 13 |

This is the latest user-confirmed map in the supplied project context. Do not silently reorder the wheel arrays.

**ESP32 boot-strapping caution:** GPIO12 is a critical strapping pin on the classic ESP32 and can affect flash-voltage configuration at reset if externally pulled to the wrong level. GPIO5 is also a strapping pin with a less severe boot-configuration role. GPIO4 is not the same strapping concern. Before field deployment, inspect the motor driver input bias and reset levels. Prefer relocating rear-left DIR away from GPIO12 if an unused safe GPIO is available and wiring can be changed. If it cannot be moved, verify cold boot and warm reset repeatedly with the driver connected and add suitable external bias/isolation as required by the board design. Do not treat this as a firmware-only issue.

### 3.3 Physical geometry that is still unknown

The following must be measured; do not use a plausible-looking placeholder:

- Effective left-right track width between wheel contact centerlines.
- Chassis width, length and complete swept footprint.
- Loaded effective wheel radius under the actual tire load.
- Wheel/tire width, tread and stiffness.
- LiDAR position and yaw/pitch/roll relative to chassis center.
- Camera position and orientation relative to chassis center.
- Rear sensor coverage for reverse maneuvers.
- Servo horn lengths, arm geometry, endpoints and load.

The archived `robot.yaml` contains a physical track-width/axle value around 0.22 m, while earlier navigation code defaults differed. Treat that value as a placeholder until measured. A wrong track width corrupts yaw prediction and turning behavior.

### 3.4 LiDAR/IMU ESP32

User-provided behavior:

- LiDAR original point records remain unchanged.
- A separate IMU line is added at 50 Hz:

```text
IMU,timestamp_us,qw,qx,qy,qz,sys,gyro,accel,mag
```

Example:

```text
IMU,1250000,0.998000,0.010000,0.020000,0.030000,3,3,3,3
```

- The LiDAR point records and IMU line use the same ESP32 `micros()` clock according to the user description.
- LiDAR scan rate is approximately 6–7.4 Hz.

The original point-record grammar is not available in the inspected Python source archive. Do not invent a parser or alter that record format. The actual ESP32 LiDAR sketch and a raw serial capture are still required.

### 3.5 BNO055 interpretation

The fields named `sys`, `gyro`, `accel`, and `mag` with example values `3,3,3,3` are consistent with BNO055 calibration-status levels (commonly 0–3), but this must be confirmed against the exact firmware/library calls. Until confirmed:

- parse them as status integers only;
- do not treat them as angular velocity or acceleration values;
- do not feed them into the filter as gyro-z or acceleration vectors;
- derive yaw from the quaternion only after axis/frame calibration.

The record as shown contains quaternion plus status, not raw gyro/accelerometer vectors. If raw angular rate is needed later, add a separate compatible record or a versioned extension without changing the existing LiDAR records.

### 3.6 Magnetometer / heading policy

A magnetometer near motor current, steel structure, wiring and battery can have heading errors. The base system must not trust magnetometer heading automatically. Preferred initial approach:

1. Test the BNO055 fusion mode and determine whether magnetometer correction is active.
2. If supported and stable, use an IMU mode that fuses gyro + accelerometer without magnetometer for yaw propagation.
3. Zero/re-anchor heading when a trusted known AprilTag observation is available.
4. Log yaw drift while motors are both off and running.
5. Keep magnetometer data diagnostic-only until a motor-on calibration shows it is usable.

Do not call this "IMU-only" without stating the actual BNO055 operating mode.

---

## 4. Control architecture: one core, separate I/O adapters

### 4.1 High-level computer vs ESP32 roles

Run AprilTag pose processing, state estimation, map building, route planning, mission state and dashboard on the laptop/companion computer. The ESP32 is responsible for real-time local I/O:

- PWM/DIR timing and motor output;
- iBUS frame parsing and RC safety mode;
- motor watchdog and immediate STOP;
- servo positioning and non-blocking action timing;
- serial acquisition/forwarding from LiDAR/IMU hardware;
- local fault reporting.

Do not attempt to run Python UKF, NDT or global path planning on the ESP32-WROOM-32.

### 4.2 Shared `RobotIO` contract

The autonomy core should not import Webots or pySerial directly. Both hardware and simulation convert their data to the same normalized types.

Suggested interface:

```python
class RobotIO:
    def start(self): ...
    def read_sensors(self) -> SensorFrame: ...
    def write_drive(self, command: DriveCommand): ...
    def request_mechanism(self, action): ...
    def emergency_stop(self, reason: str): ...
    def capabilities(self) -> dict: ...
    def health(self) -> dict: ...
    def close(self): ...
```

`SensorFrame` should contain:

- host monotonic timestamp;
- source timestamp and source name for every sensor;
- fresh camera frame or AprilTag observations;
- IMU quaternion, derived yaw and health/status;
- optional wheel increments/velocity and encoder health;
- optional LiDAR points/scan metadata and scan age;
- current RC mode and safety state;
- sensor health flags.

`DriveCommand` should contain:

- body forward speed `v_mps` and yaw rate `w_rad_s`, or normalized left/right wheel speeds;
- source state / command ID;
- command expiry time;
- safety limit and intended motion direction.

Use one conversion layer from body velocities to differential wheel speeds:

`v_left = v - (track_width / 2) * w`  
`v_right = v + (track_width / 2) * w`

Then convert to motor normalized command/PWM using measured calibration. Do not confuse PWM percentage with measured velocity.

### 4.3 Runtime modes

Explicit runtime selection:

- `hardware`: USB camera + physical ESP32 devices; physical drive remains disarmed until hardware checks and CH5 AUTO selection pass.
- `webots`: only Webots devices receive motion commands.
- `replay`: recorded sensor data, no motor output.
- `dry_run`: live perception/status, no motor output.

Never allow a `hardware` session to send a command to Webots or vice versa. A command-mirror window may display the same command in Webots, but that is only visualization—not pose parity or hardware-in-the-loop validation.

---

## 5. RC modes, motor protocol and immediate safety

### 5.1 Recommended CH5 three-position policy

The earlier docs and archived motor firmware disagree. The archive implements CH5 high = manual and CH5 low = host/autonomy; the latest desired safety behavior states CH5 low must stop autonomous movement. The review correctly notes that manual driving must also be defined.

Recommended final policy is a **three-position CH5 mode switch**:

| CH5 position/value band | Mode | Behavior |
|---|---|---|
| Low, below configurable `ch5_stop_max` | `STOP` | Motor outputs zero. Host autonomy inhibited. |
| Middle, configurable manual band | `MANUAL` | CH1 steering + CH2 throttle control the rover locally on the motor ESP32. Host drive commands ignored. |
| High, above configurable `ch5_auto_min` | `AUTO` | Host autonomy accepted only while heartbeat/command watchdog is healthy. |
| Receiver invalid/lost or CH5 in dead zone | `FAILSAFE_STOP` | Stop motors. Do not assume autonomy is permitted. |

Calibrate the actual transmitter pulse widths and set thresholds with a serial monitor before using this table. Example values may be 1300 / 1700 microseconds, but do not hard-code these without measuring the user's FlySky transmitter. Provide hysteresis/debounce so noise does not switch modes rapidly.

This policy preserves a deliberate STOP position, gives the operator a recovery MANUAL position, and keeps AUTO distinct. It is a **recommended revision**, not what the archived firmware currently does.

### 5.2 CH6 and CH7

- **CH6:** reserved as arm/manual mechanism input. The exact mapping is not confirmed. Do not map it to an automatic excavation sequence until the user decides whether it is a hold-to-jog, arm enable, or mode selector. It should never accidentally start a whole mission sequence.
- **CH7:** maintenance motor-layout test request. Prior user definition: FR → BR → FL → BL, 2 seconds each when CH7 is high. Run only in a dedicated maintenance state, with wheels raised, low configurable PWM, CH5 at STOP, and a fresh receiver signal. Require a low-to-high edge to start, abort if CH7 falls low or receiver becomes invalid, stop between wheels, and require CH7 low before re-arming. Never expose this as a normal competition-mode control.

### 5.3 Existing motor protocol in the archived firmware

```text
Laptop -> HELLO,1\n
ESP32  -> HELLO_ACK,1,ESP32_ROVER,1\n
Laptop -> PING,seq\n
ESP32  -> PONG,seq\n
Laptop -> DRIVE,seq,left_pwm,right_pwm\n   # signed -255..255
Laptop -> STOP,seq\n
ESP32  -> RC,ch5,left_pwm,right_pwm\n```

The archive's `DRIVE` parser stores the last command and the `loop()` applies it while the host watchdog is fresh. The archived watchdog values are 300 ms for iBUS and host drive. Confirm the watchdog behavior with the actual flashed firmware; do not infer it from Python port-open status.

Protocol changes should remain line-oriented and bounded. Add a firmware version/capability line before depending on CH6/CH7 telemetry or mechanism features. A future protocol can use explicit `MODE,STOP|MANUAL|AUTO`, but the motor ESP32—not laptop UI—must enforce mode priority.

### 5.4 Critical archived firmware mismatch

The inspected motor sketch currently:

- defines CH1 steering, CH2 throttle, CH5 override;
- sets `manual = rcValid && rc5 > 1500`;
- applies RC drive in that case;
- otherwise applies host commands if the host watchdog is fresh;
- if no valid receiver exists, host autonomy is still permitted;
- does not implement the recommended three-position STOP/MANUAL/AUTO policy;
- does not use CH6/CH7 for the new behavior.

This is a **Stage 0 blocker**. Update and bench-test firmware before any autonomous wheel test. The host parser/dashboard must use the same definitions as firmware.

### 5.5 Fail-safe requirements

- Physical E-stop / motor power cutoff is mandatory.
- Motor ESP32 watchdog must stop outputs if host heartbeat expires.
- Receiver loss or invalid CH5 must stop, not silently switch to autonomy.
- STOP must override navigation, mechanism and remote commands.
- Commands must expire; a stale last command must never remain latched indefinitely.
- Serial disconnect, parse error storm, brownout/reset or firmware fault must lead to stop.
- After reboot, default motor state is STOP; never auto-resume a mission.
- A stop reason is latched and visible until acknowledged; new motion requires an explicit re-arm sequence.

---

## 6. Staged implementation plan — required build order

Do one stage at a time. Each stage is expected to produce a raw log and a short result note. Do not enable multiple new subsystems in one test and then guess which one failed.

### Stage 0 — stationary safety and configuration cleanup

**Enabled:** nothing moves.  
**Build/check:**

- Compare current working tree with the November 2 source archive.
- Confirm tag IDs/roles, physical tag size, chessboard square size, camera index, camera calibration file and standoff reference.
- Measure CH5 switch pulse widths; define STOP/MANUAL/AUTO thresholds.
- Update motor ESP32 receiver-loss policy, host watchdog and boot state.
- Verify GPIO12 reset behavior and consider pin relocation.
- Confirm motor direction/pin order with wheels raised.
- Confirm serial ports are not opened by Arduino Serial Monitor and Python simultaneously.
- Verify STOP works from laptop and receiver STOP position.

**Exit test:** wheels raised; STOP position, RC-loss, host unplug, malformed serial input and firmware reset all lead to zero motor output. Host unplug stop target: within the chosen watchdog limit (initial target 0.3–0.5 s; measure actual response).

### Stage 1 — camera only, no IMU/encoders/LiDAR

**Enabled:** USB camera, AprilTag detector, tag-relative navigation; motor output initially disabled, then low-speed only after camera checks.  
**Build/check:**

- Calibrate camera intrinsics using the supplied 9×6 / 18 mm board (or measured alternate board).
- Measure the physical 190 mm tag square after printing at 100%.
- Use a single tuned grayscale detection pass as default.
- On a miss, optionally run CLAHE/sharpen/brightness fallback passes; record which pass found the tag.
- Reject poor decision margin, bad pose, non-finite values and implausible jumps.
- Do not average poses across different frames. A short held pose may be shown for continuity but must be marked stale and must not trigger arrival.
- Approach the active tag using fresh bearing/range; stop at configured standoff. Keep all other markers as non-target observations only.
- Start with low speed, wide arrival tolerance and conservative turn rate.

**Exit test:** at least 10 consecutive approach trials to the active tag reach the required standoff safely on the test surface, with no false waypoint advance, hard stop from the wrong marker, or stale-pose motion. The review suggests 10/10; record actual failures rather than resetting the count silently.

### Stage 2 — IMU yaw only

**Enabled:** camera + IMU quaternion; encoders and LiDAR still off.  
**Build/check:**

- Confirm BNO055 mode and calibration-status semantics.
- Verify quaternion order `w,x,y,z`, coordinate axes, sensor-to-world/world-to-sensor convention and mount rotation.
- Derive yaw with a tested quaternion-to-Euler implementation.
- Establish yaw zero when a trusted tag reference is seen.
- Compare stationary yaw drift and commanded turns with measured IMU yaw.
- Test motor-on magnetic disturbance; do not rely on magnetometer heading until passed.

**Exit test:** repeated commanded headings/turns complete within a measured tolerance (initial target a few degrees, subject to hardware calibration), and yaw does not jump when motor PWM changes.

### Stage 3 — optional encoders

**Enabled:** camera + IMU + encoders only if installed.  
**Build/check:**

- Confirm channel wiring, counts per revolution, quadrature/edge mode, direction and wheel assignment.
- Compare encoder travel against measured straight displacement and encoder yaw against IMU yaw.
- Detect disconnected, reversed, frozen, implausible or asymmetric counts.
- Down-weight or disable encoders when residuals exceed limits.

**Exit test:** deliberately stall or unload one wheel and show that the health monitor flags the discrepancy; disabling encoders must not crash or block the system.

### Stage 4 — small pose estimator (EKF default, UKF optional)

**Enabled:** camera + IMU, optional healthy encoders. No LiDAR yet.  
**Build/check:**

- Implement planar pose state `[x, y, yaw]` and covariance.
- Prediction from differential wheel model when encoders are healthy; otherwise a calibrated command-response model with large process noise.
- IMU yaw update; known AprilTag anchor update when tag map coordinates are available.
- Wrap yaw residuals correctly and gate outliers.
- Track covariance and innovation statistics.
- Add UKF option with the same three-state model only for A/B replay comparison.

**Exit test:** pose error remains bounded over a complete navigation loop within a measured limit; when sensors are disabled or inconsistent, covariance grows and speed is reduced or the rover stops to reacquire a tag.

### Stage 5 — LiDAR obstacle stop and simple occupancy mapping

**Enabled:** camera + IMU + pose filter + LiDAR.  
**Build/check:**

- Capture and inspect the raw LiDAR protocol before parsing.
- Measure serial bandwidth using actual bytes and ensure no dropped/truncated records.
- Parse original LiDAR lines unchanged; parse the separate IMU record by its prefix.
- Validate angle/range/scan metadata, timestamp rollover, source clock reset and freshness.
- Add immediate obstacle stop in front/known scan sector.
- Add persistent binary occupancy grid with free/occupied/unknown states.
- Inflate obstacles by robot footprint and braking margin.
- Add simple A* only after grid validation; keep localization and collision checking separate.

**Exit test:** on measured sand/ground, the rover stops before a static obstacle with margin at the maximum permitted speed; a route around a static obstacle is collision-checked and succeeds in a controlled test. Stale LiDAR must not be treated as a clear path.

### Stage 6 — mechanism and repeated cycles

**Enabled:** stable marker navigation, safety supervisor, parameterized mechanism. LiDAR remains optional according to competition/environment risk.  
**Build/check:**

- Calibrate arm and dump servo pulse endpoints mechanically.
- Implement editable step list with target pulse/angle, travel time/slew, dwell, chassis forward/reverse pulses and repeat counts.
- Keep chassis drive under the motor controller watchdog.
- Mechanism controller supports integrated motor ESP32 or separate ESP32 by configuration.
- Use simple request → ACK → DONE/error, with timeout and safe abort.
- Require safe rear clearance for every reverse step.
- Add cycle count and pause/continue/stop behavior.

**Exit test:** first one complete cycle, then three complete cycles, with no uncommanded motion and every action completion logged.

### Later-only experiments — enable only if evidence justifies them

- Cubic spline smoothing/optimization after a first full work-area loop is logged.
- Potential-field local planner (after occupancy/A* baseline is stable).
- NDT scan matcher / NDT map backend (only with sufficient scan quality and a demonstrated need).
- Dynamic obstacle velocity prediction (only if moving obstacles exist in the competition field and scan rate is adequate).
- Pose graph and loop closure (only if known tags are not sufficient or accumulated drift is observed).
- MPPI/MPC (only if the simpler controller fails measurable performance tests).
- Advanced mobile dashboard panels and editable map.

---

## 7. Camera and AprilTag perception

### 7.1 Detection policy

Default pipeline:

1. Capture frame and timestamp it.
2. Convert to grayscale.
3. Run `pupil_apriltags` once with measured intrinsics and measured tag size.
4. Validate ID, corners, decision margin, pose finite-ness, range bounds and reprojection/geometry quality.
5. If no valid active tag is found, run optional fallback passes (CLAHE, mild sharpen, brightness adjustment). Do not run all fallback variants every frame by default.
6. Select one best candidate for an ID within the same frame. Do not average poses from different preprocessing passes unless a calibrated fusion method is proven to help.
7. Emit fresh observation with timestamp and covariance/quality fields.

### 7.2 Temporal stability

Do not take raw camera-relative positions from multiple moving frames and average them. The camera origin changes as the robot moves. Instead:

- filter detector confidence / corner coordinates only within a frame or a stationary burst;
- transform each observation into the world frame using the estimated robot pose at that observation timestamp;
- then fuse world-frame landmark measurements using the estimator;
- hold the last observation for display only, with `fresh=false` and increasing age.

### 7.3 Vision quality and debugging

Log for every accepted/rejected observation:

- tag ID;
- frame timestamp and age;
- decision margin;
- detector pass name;
- estimated translation/rotation;
- tag-size config and camera calibration version;
- reprojection/pose quality if available;
- reject reason.

Dashboard should distinguish `VISIBLE_FRESH`, `HELD_STALE`, `REJECTED`, `NOT_VISIBLE`, `CAMERA_ERROR`.

### 7.4 Camera calibration commands

For the supplied 18 mm chessboard:

```powershell
python tools/calibrate_camera.py --camera 0 --cols 9 --rows 6 --square-m 0.018
```

Capture 15–25 varied board views for the supplied target. Verify the exact number of inner corners used by the generator and calibration tool. Output goes to `config/camera_calibration.yaml` in the prior README.

For tag-size/range check, after physically measuring the black square:

```powershell
python tools/calibrate_marker.py --camera 0 --tag-id 0 --size-m 0.190
```

Change `0.190` to the actual measurement. Use correct camera index; archived examples have used both 0 and 1. Never assume the webcam index is stable.

---

## 8. Differential-drive pose estimation, EKF/UKF and sand slip

### 8.1 Start with an observable state

Default state:

`state = [x, y, yaw]`

with covariance `P`.

Do **not** initially include separate left/right slip states, velocity bias or gyro bias unless the corresponding sensors and measurement geometry make those terms observable. The critical review is correct: a filter cannot estimate a hidden quantity just because it is included in the state vector.

### 8.2 Differential-drive motion model

For measured or predicted left/right wheel travel `dL`, `dR`, and track width `b`:

`ds = (dL + dR) / 2`  
`d_yaw = (dR - dL) / b`

For a small motion step:

`x += ds * cos(yaw + d_yaw/2)`  
`y += ds * sin(yaw + d_yaw/2)`  
`yaw = wrap(yaw + d_yaw)`

Use exact arc integration when convenient; midpoint integration is suitable for small time steps. The sign convention must be tested in Webots and on raised wheels before field use.

### 8.3 EKF vs UKF

**Default:** three-state EKF. For this small state and relatively simple motion/measurement model, a UKF is not automatically more accurate. Fewer moving parts make the first filter easier to test.

**Optional:** `estimator.kind: ukf` runs a three-state UKF for benchmark/replay comparison. Use identical sensor data and compare pose error, consistency and compute cost. Keep UKF off until it demonstrates a measurable benefit. No slip states are added just to justify UKF.

Suggested config:

```yaml
estimator:
  enabled: false
  kind: ekf                 # ekf | ukf
  state: [x, y, yaw]
  use_imu_yaw: false
  use_encoders: false
  use_tag_anchors: false
  use_lidar_pose: false
  max_position_sigma_m: 0.50
  max_yaw_sigma_deg: 20.0
```

All `use_*` features remain false until their sensor path has passed its stage gate.

### 8.4 Prediction sources

In priority order:

1. Healthy, calibrated wheel encoder increments.
2. Calibrated motor-response model (PWM/command → estimated wheel speed), with large process noise.
3. No valid motion estimate: hold state, increase uncertainty and stop/reacquire rather than pretending motion is known.

IMU yaw updates heading but does not independently provide global position. Known surveyed AprilTags can correct position and heading when camera extrinsics and tag poses are known.

### 8.5 Sand slip handling without unobservable slip states

Do not insert guessed slip ratios as hidden EKF states. Use observable residuals to adapt process noise and speed:

- encoder yaw change vs IMU yaw change;
- encoder-predicted translation vs tag-derived translation;
- command-model translation vs tag-derived translation;
- scan-matcher displacement vs motion prediction once LiDAR is enabled.

If residual is high:

- mark `SLIP_SUSPECTED`;
- reduce trust in encoder/command motion;
- increase process covariance `Q`;
- reduce speed and turn rate;
- stop and reacquire tag/scan localization if uncertainty exceeds limit.

If encoders are off, prediction-only mode uses measured motor-command calibration and motor lag/deadband. Label it `COMMAND_MODEL`, not odometry. It is not suitable for long uncorrected open-loop travel on loose sand. Use tag observations to re-anchor, and LiDAR scan matching later if validated.

### 8.6 Motor-response calibration

Measure on the actual robot:

- deadband for each side;
- PWM-to-speed curve at several PWM commands;
- left/right asymmetry;
- acceleration/deceleration lag;
- speed under representative battery voltage and load;
- stopping distance from each test speed on the test sand.

A single constant `0.75` calibration factor in the archived YAML is only an initial tuning placeholder. Do not extrapolate a linear PWM-to-speed relation outside measured points. Interpolate a lookup table and use conservative uncertainty.

---

## 9. IMU timestamping, parsing and sensor alignment

### 9.1 IMU record parser

Expected exact record:

`IMU,timestamp_us,qw,qx,qy,qz,sys,gyro,accel,mag`

Validation:

- exactly ten comma-separated fields including `IMU`;
- timestamp parses as integer;
- quaternion values are finite and norm is nonzero;
- normalize quaternion only when norm error is within a configurable tolerance; otherwise reject/log;
- status fields parse as integers and are range-checked only after their meaning is confirmed;
- retain raw line alongside parsed values for replay/debugging.

Quaternion order is explicitly `w,x,y,z` in the record. Convert to library order once at the parser boundary. Determine sensor-to-world/world-to-sensor convention and mounting rotation experimentally.

### 9.2 Shared ESP32 clock

The user states LiDAR and IMU share the same `micros()` clock. Before relying on that:

- confirm both line types originate from the same ESP32 clock instance;
- extend the 32-bit microsecond counter through rollover (about 71.6 minutes);
- detect MCU reset/reboot and start a new time epoch;
- store laptop monotonic receive timestamp separately;
- reject or quarantine out-of-order records;
- do not compare camera host time directly to ESP32 source time without an estimated clock offset/latency model.

### 9.3 LiDAR bandwidth budget

This is a required Stage 5 measurement, not an optional optimization.

UART 115200 baud, 8-N-1 supports at most approximately `115200 / 10 = 11,520` payload bytes/s before software and scheduling overhead. The sample IMU line shown in the request is 56 bytes including newline, so at 50 Hz it consumes approximately:

`56 * 50 = 2,800 bytes/s`

That is about 24% of the theoretical UART byte budget before any LiDAR records are sent. A practical target is to keep sustained use below roughly 60–70% of theoretical capacity, leaving margin for bursts, parser delays and other messages. At 60% utilization, budget is approximately 6,912 bytes/s; after the example IMU traffic, around 4,112 bytes/s remains for LiDAR and protocol overhead. The actual LiDAR record format may exceed this. Measure, do not assume.

Measure over at least 60 seconds:

- total bytes received;
- number of complete IMU lines;
- number of complete LiDAR records/scans;
- mean/max bytes per scan;
- expected vs actual scan frequency;
- malformed/truncated lines;
- serial buffer overruns or missing scans.

If bandwidth is too high, prefer a baud rate supported by both ESP32 and USB-UART adapter, or adjust the LiDAR output rate/encoding without changing the required point-record grammar. Do not silently drop IMU or LiDAR data.

### 9.4 Serial parser design

- Read bytes into a bounded buffer; process only complete newline-terminated records.
- Preserve unrecognized lines in a raw diagnostic stream.
- Dispatch `IMU,` lines to the IMU parser; dispatch original LiDAR records to a parser based on the actual firmware grammar.
- Enforce maximum line length; count overflow and parser errors.
- A malformed line must not crash the runtime.
- Keep source timestamp, receive timestamp, line length and parse outcome.

---

## 10. LiDAR filtering and obstacle/wall handling

### 10.1 Rate-aware operation

At 6–7.4 Hz the scan interval is approximately 135–167 ms. The rover moves between scans. This is suitable for slow mapping/avoidance only when speed, stopping distance and sensor coverage are constrained.

Do not use LiDAR as a high-rate last-millisecond collision sensor. For every scan, calculate scan age and expected travel until the next usable scan. Reduce max speed when scan age grows. If LiDAR is required and stale, stop.

### 10.2 Processing order

1. Preserve raw scan.
2. Validate scan header/sequence/timestamp/angle/range.
3. Remove non-finite, zero, out-of-range and low-quality points.
4. Apply light spatial filtering (median/neighbor consistency) without deleting thin obstacles.
5. Optional temporal filtering only after motion compensation; do not blend old points in robot-relative coordinates while the robot moves.
6. Transform points into robot frame using measured LiDAR extrinsics.
7. Transform into map frame using pose at scan timestamp.
8. Detect connected obstacle clusters / wall segments.
9. Update occupancy grid and dynamic obstacle tracks separately.
10. Publish point count, rejected count, scan age, field of view and health.

Deskew only if per-point timestamps exist and a valid motion estimate is available. One timestamp per scan does not permit per-point deskew.

### 10.3 Collision envelope and braking

The immediate safety layer uses:

- measured robot footprint;
- sensor field of view and blind zones;
- current speed;
- measured braking distance on sand;
- control/serial latency;
- scan age and expected next-scan time;
- extra uncertainty margin.

At minimum, inflate obstacles by half the robot width/length as appropriate plus a safety margin. A path is safe only if the full rover footprint fits, not merely the center point.

The stopping-distance model must be measured. A simple constant-deceleration estimate is:

`d_stop = v^2 / (2 * a_brake) + v * latency`

where `a_brake` is the conservative measured deceleration on sand and `latency` includes sensing, planning, serial and motor response. Use the worst credible value, not a clean-floor lab value.

### 10.4 Wall handling

Initial grid mode does not need advanced wall segmentation. Use LiDAR occupancy and robot footprint inflation. Later, if corridors/walls make it useful:

- cluster points into line segments;
- estimate corridor width and centerline;
- keep wall map as static geometry;
- do not classify persistent wall returns as dynamic obstacles;
- enforce minimum side clearance.

### 10.5 Dynamic obstacles

Start with conservative stop-on-detection. Add velocity tracking only if the competition includes moving objects and logs demonstrate that prediction is useful. At 6–7.4 Hz, tracks should include age and uncertainty and should not be extrapolated far into the future.

---

## 11. Mapping and planning options

These choices are intentionally separated: mapping stores environment structure; scan matching estimates pose; path planning chooses a route; local control tracks it.

### 11.1 First LiDAR map: persistent binary occupancy grid

This is the recommended first map backend.

- Store per-cell log-odds internally; expose occupied/free/unknown classes.
- Preserve unknown as unknown. Do not equate “not observed” with free.
- Use ray tracing for free cells and occupied endpoint updates.
- Keep static occupancy and transient/dynamic obstacles in separate layers.
- Persist resolution, origin, dimensions, map frame, robot footprint, LiDAR extrinsics, timestamp and format version.
- Save atomically (temporary file then rename) and verify reload/checksum.
- Provide `clear_map` only when disarmed or paused and require confirmation.

The binary occupancy grid should be the first collision-checking map because it is simple to inspect and can be validated against physical tape measurements.

### 11.2 A* as the first global route planner

Use grid A* after occupancy and footprint collision checking work. It is easier to debug than Hybrid A* and is sufficient for a bounded low-speed skid-steer competition route if the local tracker can execute the path. Smooth turns only after collision validation. Do not add multiple global planners simultaneously.

### 11.3 NDT option

Keep NDT as a later scan-matching / map representation experiment:

- group scan points into cells/voxels;
- estimate per-cell mean/covariance only with enough points;
- regularize covariance;
- align scans with bounded iterations/time;
- reject poor score, low overlap or ambiguous geometry;
- return pose correction and quality/covariance estimate.

NDT does not replace the occupancy collision map. NDT is disabled by default and requires valid LiDAR data and repeatable scan geometry.

### 11.4 Potential-field option

Potential field is a **local planner**, not a replacement for the map or global route planner. It may be tested after the A* baseline:

- attract toward current local goal;
- repel occupied/inflated cells and obstacle tracks;
- bound angular velocity and curvature;
- avoid wall oscillation with corridor centering or hysteresis;
- add local-minimum escape / route fallback;
- keep an independent collision stop.

Potential field is disabled by default.

### 11.5 SLAM and loop closure

If AprilTags have known, fixed, surveyed poses in a bounded competition arena, tag corrections plus IMU yaw and short-range odometry may be enough. In that case a pose graph and loop closure add complexity without improving the mission.

Keep a future SLAM mode only for these cases:

- tag poses are not known in advance;
- the robot must build its own map;
- multiple loops/revisits accumulate meaningful drift;
- a measured test shows tag+EKF+grid cannot maintain localization.

If needed, implement keyframes, scan/landmark descriptors, candidate revisit detection, geometric verification and robust pose-graph optimization. Never snap the current pose to an unverified loop candidate. Persist graph/keyframes and update the map after graph correction.

### 11.6 Config options

```yaml
mapping:
  enabled: false
  backend: binary_grid          # binary_grid | ndt | none
  binary_grid:
    enabled: false
    resolution_m: 0.05
    persistence: true
    file: maps/arena_grid.npz
  ndt:
    enabled: false
    min_points_per_cell: 5
  loop_closure:
    enabled: false

planning:
  global_planner: astar          # astar | none; expand only after baseline works
  local_planner: none            # none | potential_field
  potential_field:
    enabled: false
  spline_optimization:
    enabled: false
  dynamic_obstacles:
    enabled: false
```

Capability checks must reject invalid combinations. For example, NDT requires valid LiDAR scans; binary occupancy requires a range source; loop closure requires keyframes and a verified matcher; spline optimization requires a collision map and footprint model.

---

## 12. Search, marker reacquisition and sand maneuver choice

### 12.1 Search priority

When target tag is not visible:

1. Stop forward motion immediately; never continue blindly toward a stale bearing.
2. If a known tag map pose exists and pose confidence is adequate, point toward the expected tag bearing using IMU yaw/pose estimate.
3. Capture a stationary camera frame after a short settle delay.
4. If not acquired, move to the next search sector using a slow measured-safe maneuver.
5. Search a full 360-degree field if needed; tags can be behind the rover.
6. If no marker is found after one bounded sweep, stop in `TARGET_NOT_FOUND` and report the last known bearing and sensor health. Dashboard/operator may request a retry.

### 12.2 Angular increments and camera settling

The former 5-degree idea is not the default. With a typical 60–70 degree horizontal camera FOV, 30–40 degree sector steps provide useful overlap and reduce dozens of unnecessary stops. These are starting values only; measure the real camera FOV and tag detection range. Use:

- sector step = configurable and smaller than measured horizontal FOV;
- slow yaw/rolling adjustment;
- full stop before image capture;
- settle delay and one or more fresh frames;
- stop if IMU yaw or camera frame is stale.

Do not rotate continuously while expecting a sharp tag frame.

### 12.3 Pivot vs rolling arc on sand

A four-wheel skid-steer robot scrubs tire contact patches during both pivots and arcs. Do not assume one is always better. On representative sand, measure:

- pivot energy/time and digging-in;
- slow arc scrub and lateral drift;
- minimum turning radius;
- ability to recover from a stuck wheel;
- heading repeatability under each maneuver.

Use the maneuver with the better measured traction and arena clearance. If a pivot is too damaging, prefer a broad arc; if an arc cannot fit, use a bounded pivot only when measured safe.

### 12.4 Explore toward open space

Exploration is a last-resort reacquisition mode, not an unbounded random walk. If target bearing is unknown:

- score candidate sectors by free-space clearance, map uncertainty and turning cost;
- choose an open sector and move a short bounded distance;
- stop, capture and update map;
- do not enter unknown cells at high speed;
- cap exploration distance/time and stop at the limit.

### 12.5 Reverse policy

The previous code has a short backoff behavior after a tag disappears at close range. This must be gated by rear clearance. The excavation script may also include reverse pulses. If the LiDAR only looks forward and no rear sensor exists, unknown rear space is not clear. Options:

- reserved and prevalidated work lane with known free rear region;
- rear sensor / rear-facing range coverage;
- human-supervised reverse at low speed during development;
- disable reverse step and report it unavailable.

Do not automatically execute a reverse pulse merely because a duration is configured.

---

## 13. Route recording, spline optimization and reuse

This is a later optimization, not a Stage 1 dependency.

### 13.1 First loop data capture

Record the path between excavation and dump during the first successful traversal:

- time-stamped pose estimate and covariance;
- commanded v/w or left/right speed;
- tag observations;
- LiDAR scan/map references when available;
- obstacle clearance along path;
- slip indicators and safety events.

With encoders disabled, trajectory accuracy depends on tag/IMU updates. Do not fit a high-confidence spline to a poor command-model trajectory.

### 13.2 Spline generation

Once a valid map and waypoints exist:

1. Extract a collision-free waypoint path (A* or verified manual waypoints).
2. Fit a cubic spline through selected waypoints.
3. Add smoothness/curvature objective and optional clearance objective.
4. Sample spline densely at a spacing smaller than map resolution / footprint scale.
5. Check full robot footprint along every sample and connecting segment.
6. Reject spline if any point is in occupied/unknown-ineligible cells or curvature exceeds measured steering/yaw-rate capability.
7. Compare path length, curvature, clearance and estimated time against the original path.
8. Store the optimized path with map version and calibration metadata.

### 13.3 Sand-aware objective

Optimization objective may later include:

- path length;
- obstacle clearance;
- curvature and curvature-rate;
- measured traction/slip risk;
- turning-in-place penalty only if sand tests show it is harmful;
- acceleration and yaw-rate limits;
- uncertainty / unmapped-area penalty.

Never assume random movement is an optimized route. Never use a spline if it cuts corners through an obstacle. If spline validation fails, fall back to the collision-checked discrete path.

### 13.4 Reuse rules

Reuse the learned route only if:

- map version is compatible;
- route remains collision-free after map updates;
- localization confidence is sufficient;
- dynamic obstacles do not block it;
- the current robot pose is within a validated entry corridor.

Replan or revert to tag navigation when any condition fails.

---

## 14. Configurable excavation and dumping

### 14.1 Hardware placement options

Support both configurations through the same Python mechanism API:

**Option A — separate mechanism ESP32 (recommended first):**
- motor ESP32 remains responsible for four drive motors and CH1/CH2/CH5/CH7;
- mechanism ESP32 controls the arm and dump servos;
- Python coordinates timed chassis drive and servo actions across both devices.

**Option B — mechanism servos on the motor ESP32:**
- one ESP32 controls drive and servos;
- use separate logic modules and separate watchdog conditions inside firmware;
- validate PWM timer/channel resource conflicts and electrical supply;
- keep servo power on a suitable external supply with common ground.

Config chooses `mechanism.controller: separate_esp32 | motor_esp32`. Only one controller is active for a given servo set; never command both boards to the same servo.

### 14.2 Servo configuration

For each servo configure:

- safe/neutral pulse width in microseconds (preferred) or calibrated angle;
- minimum and maximum mechanically safe pulses;
- movement/slew duration;
- optional intermediate position;
- dwell/settle time;
- timeout;
- whether servo should hold position after completion.

A hobby positional servo generally does not expose a true speed command. “Slower speed” means firmware interpolates pulse targets over time (or the actuator itself is speed-controllable), not that a standard servo angle command accepts an arbitrary speed. Verify actual movement under load.

### 14.3 Excavation step list

The Python config should describe actions rather than hard-code one 0.30 m movement. Example structure (values are illustrative placeholders only):

```yaml
mechanism:
  enabled: false
  controller: separate_esp32
  excavation:
    repeat_count: 1
    steps:
      - type: servo
        servo: arm
        target_us: null          # fill after calibration
        slew_ms: 1200
        dwell_ms: 500
      - type: drive
        direction: forward
        speed_fraction: 0.12
        duration_ms: 900
      - type: drive
        direction: reverse
        speed_fraction: 0.08
        duration_ms: 500
        require_rear_clearance: true
      - type: servo
        servo: arm
        target_us: null          # intermediate or raised pose
        slew_ms: 2200
        dwell_ms: 1000
      - type: wait
        duration_ms: 500
  dump:
    repeat_count: 1
    steps:
      - type: servo
        servo: dump
        target_us: null
        slew_ms: 1000
        dwell_ms: 800
      - type: drive
        direction: forward
        speed_fraction: 0.08
        duration_ms: 300
      - type: drive
        direction: reverse
        speed_fraction: 0.08
        duration_ms: 300
        require_rear_clearance: true
```

The example does not specify safe pulse widths, distances or times. Measure them; do not copy placeholders directly to a loaded rover.

### 14.4 Runtime parameter updates

The Python script can send updated parameters over serial while the robot is stopped/paused. Recommended rules:

- allow parameter edits only in `IDLE`, `PAUSED` or maintenance mode;
- validate min/max pulse, duration, speed and repetition bounds;
- transmit a complete validated action definition before starting it;
- return ACK only after the ESP accepts the parameters;
- return DONE after the sequence completes;
- report an error and stop the relevant movement on timeout, invalid parameter, serial loss or abort;
- do not change the active sequence mid-step; request stop, wait for safe state, then apply new config.

Keep initial protocol simple. Example logical messages:

```text
HELLO,1
HELLO_ACK,1,ESP32_MECHANISM,1
SERVO,seq,ARM,target_us,slew_ms,dwell_ms
ACTION,seq,ARM_DOWN
ACTION,seq,ARM_UP
ACTION,seq,DUMP
ACK,seq
DONE,seq
ERR,seq,code
CANCEL,seq
```

If full step-list upload is required later, add a bounded, versioned `SCRIPT` message or send individual commands from Python. Keep line length capped and avoid blocking delays in ESP firmware.

### 14.5 Chassis motion during mechanism actions

For a separate mechanism ESP32, it cannot physically command the drive motors unless an additional link is implemented. Python's sequencer must coordinate:

- servo command to mechanism ESP;
- timed drive command to motor ESP;
- STOP before waiting for arm movement completion;
- exact dwell and completion state;
- safe reverse clearance;
- cycle-state update only after all actions complete.

For integrated ESP32 mode, the firmware may execute an uploaded bounded script locally, but still must enforce the motor watchdog, STOP mode and hard speed/time caps.

### 14.6 Sequence state handling

Use a small state machine, not a huge state explosion:

`IDLE → VALIDATE → ARM_POSITION_1 → DRIVE_FORWARD → DRIVE_REVERSE (optional) → ARM_INTERMEDIATE (optional) → ARM_UP → DONE`

Dump:

`IDLE → VALIDATE → DUMP_OPEN → DUMP_DWELL → DUMP_CLOSE → CLEARANCE_MOVE (optional bounded pulses) → DONE`

Any state may transition to `ABORTED`, `TIMEOUT` or `FAULT`. A failed mechanism action must not increment the mission cycle. On reconnect, never replay a partially completed script automatically; require operator inspection and explicit resume/restart.

---

## 15. Mission state machine

Use explicit states with well-defined entry/exit conditions. Do not create dozens of nearly identical states.

### 15.1 Core states

- `BOOT`
- `SELF_CHECK`
- `DISARMED`
- `IDLE_READY`
- `WAIT_AUTO_ENABLE`
- `ACQUIRE_START_TAG`
- `NAVIGATE_TO_EXCAVATION`
- `APPROACH_EXCAVATION`
- `VERIFY_EXCAVATION_STOP`
- `EXCAVATION_SEQUENCE`
- `WAIT_EXCAVATION_DONE`
- `NAVIGATE_TO_DUMP`
- `APPROACH_DUMP`
- `VERIFY_DUMP_STOP`
- `DUMP_SEQUENCE`
- `WAIT_DUMP_DONE`
- `CYCLE_COMPLETE`
- `PAUSED`
- `TARGET_NOT_FOUND`
- `LOCALIZATION_DEGRADED`
- `OBSTACLE_STOP`
- `SENSOR_STOP`
- `HARDWARE_FAULT`
- `FINISHED`

Substeps belong in the excavation/dump sequence runner; do not add every servo phase to the global mission machine.

### 15.2 Transition rules

- Mission starts only after boot health passes, operator arms it and CH5 is AUTO.
- CH5 STOP / receiver loss / E-stop immediately interrupts autonomous drive.
- CH5 MANUAL transfers wheel control to the ESP32 and pauses the mission state; it does not advance any waypoint.
- Tag arrival requires current active ID, fresh pose, standoff tolerance and low enough speed.
- Obstacle stop can interrupt any navigation state.
- A mechanism action starts only when chassis command is zero and required clearance checks pass.
- Mechanism ACK means accepted; DONE means completed. Missing DONE means timeout/fault, not success.
- Increment cycle only after both excavation and dump sequences report DONE.
- Continue for configured cycle count or dashboard-approved additional cycles.
- `STOP` always takes precedence over `CONTINUE` or remote navigation.
- After process restart, resume in `DISARMED`, never automatically restart a motor or mechanism step.

### 15.3 Cycle controls

Dashboard/operator controls may:

- pause at a safe state;
- continue a paused mission after health re-check;
- add N cycles while paused or at cycle boundary;
- request end-after-current-cycle;
- stop immediately;
- request new run (requires explicit reset of mission state and map policy).

Do not allow `new run` to clear map/logs implicitly. Keep separate `reset mission`, `clear local map` and `clear logs` actions.

---

## 16. Safety supervisor, health checks and recovery

### 16.1 Health states

Every optional component reports one of:

- `DISABLED`
- `MISSING`
- `CONNECTING`
- `STALE`
- `INVALID`
- `DEGRADED`
- `OK`
- `FAULT`

A serial port opening only proves a port opened. A sensor is `OK` only after valid, fresh data passes plausibility checks.

### 16.2 Mandatory health checks

**Camera:** open, frame rate, frame age, dimensions, calibration loaded, image not blank/frozen.  
**AprilTag:** family, tag size, valid detections, decision margin, pose range and stale detection status.  
**IMU:** serial freshness, quaternion norm, orientation plausibility, calibration status semantics and heading drift.  
**Encoders:** present, counts changing when wheels rotate, correct sign, plausible speed, consistency with IMU/tag.  
**LiDAR:** serial freshness, scan rate, valid point count, range plausibility, scan coverage and timestamp continuity.  
**Motor ESP:** correct role/version, heartbeat, STOP test, watchdog, current RC mode.  
**Mechanism ESP:** correct role/version, servo enable state, endpoint calibration flag, action ACK/DONE timing.  
**Dashboard:** server alive, current status timestamp, STOP endpoint responsive if remote commands enabled.

### 16.3 Safety supervisor outputs

Minimum statuses:

- `NORMAL`
- `SLOW`
- `STOP_USER`
- `STOP_RC_FAILSAFE`
- `STOP_LOCALIZATION_UNCERTAIN`
- `STOP_OBSTACLE`
- `STOP_SENSOR_STALE`
- `STOP_HARDWARE_TIMEOUT`
- `STOP_MECHANISM_FAULT`
- `STOP_ESTOP`

The safety supervisor has priority over the planner and mechanism sequence. A planner may request motion; the safety supervisor may clamp or deny it.

### 16.4 Recovery and retries

- Retry serial discovery at a bounded interval; never spin in a tight reconnect loop.
- Retry a sensor read/parse on the next packet; do not block the main control loop.
- After repeated parser faults, mark the sensor degraded and stop if that sensor is required for safe motion.
- On motor-controller disconnect, issue STOP locally if possible; the ESP32 watchdog must stop independently.
- On camera loss, stop marker approach and attempt bounded reacquisition; do not continue from a stale pose.
- On LiDAR stale data, reduce speed then stop when the configured stale threshold is reached.
- On mechanism timeout, stop chassis and hold safe servo position; require operator inspection.
- On localization covariance above threshold, stop and reacquire tag/scan rather than continuing blind.
- Never auto-resume after an exception, reboot or serial reconnect.

---

## 17. Dashboard and base-station interface

### 17.1 Competition MVP dashboard

First version should be simple and readable on laptop/mobile:

- mode: STOP / MANUAL / AUTO;
- runtime: hardware / Webots / replay;
- mission state and active tag;
- cycle number / target cycles;
- camera status and visible tag IDs;
- motor ESP status and heartbeat age;
- mechanism status/action;
- IMU status and yaw if enabled;
- LiDAR status/scan age if enabled;
- localization confidence/status;
- current safety stop reason;
- compact recent fault/event log;
- STOP, pause, continue and add-cycles controls where authorized.

Camera stream should be optional because it is bandwidth-heavy. The current Flask dashboard is local status display and has no demonstrated authentication or secure remote control.

### 17.2 Later optional panels

Keep individual panels feature-flagged:

- IMU orientation/calibration;
- encoder/motor speed;
- LiDAR scan;
- map and robot pose;
- path/waypoints;
- obstacle tracks;
- localization covariance and innovation graphs;
- slip indicators;
- excavation arm/dump position and sequence;
- battery/current/temperature if hardware supplies it;
- logs and error history.

Disabling a panel should stop unnecessary serialization and network transmission for that panel. It must **not** disable sensor acquisition needed by safety or localization. Separate `sensor.enabled` from `dashboard.panels.*`.

### 17.3 Remote control and security

- Default dashboard host should be loopback (`127.0.0.1`).
- LAN access requires explicit enable, access token or authenticated session, and a firewall rule.
- Do not expose an unauthenticated Flask server directly to the public internet.
- Every remote command has an expiry and is logged with source/time.
- STOP is always available and highest priority.
- Start, continue, reset, map edit and parameter change require current safety state and authorization.

### 17.4 Map editing — later stage

Start with map visualization only. Add interactive marker placement, waypoint editing and obstacle painting only after binary grid and coordinate frames are validated.

- Editing is locked while motors are armed, except emergency STOP.
- Mark user-painted obstacles distinctly from sensor obstacles.
- Clearing a sensor obstacle requires explicit confirmation and a fresh sensor view.
- Any map edit increments map version and triggers route revalidation/replan.
- Unknown cells remain unknown; UI paint must not turn a large region into free space accidentally.

---

## 18. Webots parity and hardware bridge

### 18.1 Existing Webots baseline

The November 2 project snapshot contains:

- `worlds/catterpillar-rover.wbt`;
- `controllers/caterpillar_controller/caterpillar_controller.py`;
- camera `camera rgb`;
- four wheel motors `fl_wheel_joint`, `fr_wheel_joint`, `rl_wheel_joint`, `rr_wheel_joint`;
- previously named left/right wheel position sensors;
- IMU/compass device `imu compass`.

The README describes Webots wheel radius 0.04 m and axle spacing around 0.22 m for the simulated ROSbot model. The physical wheel radius is 0.08 m. Keep separate `config/webots.yaml` and `config/hardware.yaml` or equivalent nested configs; do not copy physical constants into simulation.

### 18.2 Adapter architecture

```text
                 shared Python autonomy core
      perception -> estimator -> map/planner -> mission/safety
                         |             |
                   SensorFrame     DriveCommand
                         |             |
             +-----------+-------------+
             |                         |
        RealRobotIO                WebotsRobotIO
      USB camera/serial            Webots devices
      motor ESP32                  motors/encoders
      LiDAR-IMU ESP32               simulated IMU/LiDAR
      mechanism ESP32               simulated mechanism
```

The autonomy algorithms should not need to know whether a packet came from Webots or hardware.

### 18.3 Bridge scaffold from the prior starter bundle

The separately supplied `AUTONOMY_V2_STARTER.zip` contains:

- `bridge/webots_hardware_bridge.py`;
- `config/autonomy_v2.example.yaml`;
- an earlier generated handover.

That bridge is a starter adapter, not a drop-in integration. It needs validation against:

- exact Webots device types and axes;
- actual world/controller structure;
- LiDAR record grammar;
- motor PWM calibration and command scale;
- measured wheel radius/track width;
- camera and LiDAR extrinsics;
- mechanism-controller mode.

It must not be merged blindly into the live tree.

### 18.4 Parity rules

- Shared estimator, planner, mission and safety code runs in both modes.
- Only IO adapters differ.
- Webots truth pose is available only to evaluation/logging, never as estimator input in realistic mode.
- Webots sensors should be degraded/disabled independently to test optional-sensor fallback.
- Simulate packet loss, stale data, motor delay and wheel slip perturbations where practical.
- Webots is useful for logic and collision testing, but not a substitute for sand testing. Real sand slip, sinking, wheel scrub and braking must be measured physically.

---

## 19. Configuration layout and default policy

### 19.1 Feature flag policy

All new experimental features default off. Core safety and basic camera navigation are not optional once the system is armed. A disabled sensor should be explicitly `DISABLED`; a requested but unavailable sensor should be `MISSING` or `DEGRADED`, not silently substituted.

Recommended separation:

- `sensors.*`: physical acquisition switches;
- `vision.*`: detector and calibration options;
- `estimator.*`: EKF/UKF and measurement sources;
- `mapping.*`: occupancy/NDT/loop closure;
- `planning.*`: A*, potential field, spline and dynamic obstacles;
- `dynamics.*`: command model and slip monitor;
- `mechanism.*`: controller and action scripts;
- `dashboard.*`: panels and remote-control access;
- `runtime.*`: hardware/Webots/replay/dry-run;
- `safety.*`: always-on limits and stop thresholds.

### 19.2 Example top-level config

This is a schema example, not a field-ready tuning file:

```yaml
runtime:
  mode: dry_run              # dry_run | replay | webots | hardware
  allow_physical_drive: false

mission:
  enabled: false
  start_tag_id: 0
  excavation_tag_id: 1
  dump_tag_id: 2
  cycles: 3
  standoff_m: 1.0

sensors:
  camera:
    enabled: true
    source: usb
    index: 0
  imu:
    enabled: false
    source: lidar_esp32_serial
  encoders:
    enabled: false
  lidar:
    enabled: false
    source: lidar_esp32_serial
    expected_hz_min: 6.0
    expected_hz_max: 7.4

vision:
  enabled: true
  family: tag36h11
  physical_tag_size_m: 0.190
  webots_tag_size_m: 0.400
  primary_pass: grayscale
  fallback_passes_on_miss: [clahe, sharpen, brightness]
  allow_stale_pose_for_display: true
  stale_pose_can_drive: false

estimator:
  enabled: false
  kind: ekf                   # ekf | ukf
  state: [x, y, yaw]
  use_imu_yaw: false
  use_encoders: false
  use_tag_anchors: false
  use_lidar_pose: false

mapping:
  enabled: false
  backend: binary_grid
  binary_grid:
    enabled: false
    resolution_m: 0.05
    persistence: true
  ndt:
    enabled: false
  loop_closure:
    enabled: false

planning:
  global_planner: none        # none | astar
  local_planner: none         # none | potential_field
  potential_field:
    enabled: false
  spline_optimization:
    enabled: false
  dynamic_obstacles:
    enabled: false

dynamics:
  use_command_model_when_no_encoders: true
  enable_slip_monitor: false
  max_speed_mps: 0.10
  max_yaw_rate_rad_s: 0.25
  command_speed_table: []     # populate from measured calibration

mechanism:
  enabled: false
  controller: separate_esp32 # separate_esp32 | motor_esp32

safety:
  require_physical_estop: true
  require_rc_fresh: true
  host_watchdog_ms: 300
  stop_on_stale_camera: true
  stop_on_stale_lidar_when_required: true
  max_localization_sigma_m: 0.50
  max_reverse_speed_fraction: 0.08

dashboard:
  enabled: true
  host: 127.0.0.1
  port: 8765
  remote_control_enabled: false
  panels:
    camera: true
    mission: true
    hardware: true
    imu: false
    lidar: false
    map: false
    path: false
    graphs: false
    mechanism: true
```

Remove the accidental leading space before `dynamics:` if copying this block into a YAML file; the schema is illustrative. The actual config should be validated by `yaml.safe_load` and a schema/range validator before startup.

### 19.3 Startup capability report

Before arming, print and show a report such as:

```text
RUNTIME: DRY_RUN
CAMERA: OK (640x480, 29.8 Hz)
APRILTAG: OK (tag36h11; calibrated size selected)
MOTOR_ESP: DISABLED / MISSING / OK
RC: STOP / MANUAL / AUTO / FAILSAFE_STOP
IMU: DISABLED
ENCODERS: DISABLED
LIDAR: DISABLED
ESTIMATOR: DISABLED (camera-relative marker navigation)
MAPPING: DISABLED
PLANNER: TAG_RELATIVE
MECHANISM: DISABLED
SAFETY: DISARMED
```

A feature request with a missing dependency must fail closed or report `DEGRADED`. Never display `OK` merely because a config boolean is true.

---

## 20. Logging, debugging and replay

### 20.1 Structured event log

Every event should include:

- monotonic timestamp and wall-clock timestamp;
- severity (`DEBUG`, `INFO`, `WARN`, `ERROR`, `FATAL`);
- module and event code;
- current mission state / cycle / active tag;
- runtime mode and RC mode;
- safety state and stop reason;
- relevant sensor ages/health;
- command values and source;
- exception details/stack trace where applicable.

Keep rotating text/JSONL logs. Preserve raw serial logs separately. Avoid logging only free-form messages such as `Hard marker stop`; log tag ID, range, standoff, confidence, active state, threshold and exact action.

### 20.2 Required telemetry

**Camera/AprilTag:** frame age/rate, IDs, decision margins, per-pass hit, stale/held state, metric range/bearing.  
**Motor/RC:** motor ESP online, firmware version, heartbeat age, CH5 pulse/mode, CH1/CH2, command PWM, measured wheel speeds if available, host watchdog age.  
**IMU:** quaternion, derived yaw, status fields, quaternion norm, sample age, yaw drift.  
**LiDAR:** scan frequency, scan age, valid point count, rejected point count, bytes/s, dropped/malformed records, front/rear coverage.  
**Estimator:** x/y/yaw, covariance diagonal/trace, last update source, innovation/NIS if EKF/UKF active.  
**Slip:** residual values, slip-suspected flag, process-noise scale, speed reduction.  
**Map/planner:** map version, occupied cells, unknown ratio, planner, path length, minimum clearance, route validation result.  
**Mechanism:** selected controller, action, step index, servo target, dwell remaining, motor action, ACK/DONE/timeout.  
**Mission:** state, active marker, completed/target cycles, pause/stop reason.

### 20.3 Replay

Before tuning EKF/UKF, LiDAR filters, slip thresholds or NDT, add a replay tool that can read raw camera timestamps/observations, IMU lines, LiDAR records, encoder packets and motor commands. Replay must not energize motors. It should support deterministic configuration and output comparison plots/metrics.

### 20.4 Diagnostic meanings

- `visible_ids=[]`: camera frame has no decoded tags. Check lens/focus, lighting, tag family, print quality, size, detector settings and whether tag is in frame.
- expected tag visible but not active: check mission ID config and target order.
- correct ID active but no approach: inspect pose validity, `fresh` flag, camera frame age and target transform sign.
- command pose drifts while stationary: command-model integration or control-loop timing is wrong; command prediction is not measured odometry.
- yaw changes when motors run: suspect magnetometer disturbance, power noise, mounting or axis mapping.
- LiDAR scan rate lower than 6 Hz: check ESP32 serial baud, record byte count, blocking reads and sensor driver timing.
- motor ESP discovered but no movement: check CH5 mode, watchdog, serial protocol, motor output PWM/DIR, driver enable, power and ground.
- mechanism ESP detected but no servo movement: check `MECHANISM_ENABLED`, servo supply, common ground, pulse calibration, mechanical binding and ACK/NACK log.
- dashboard online but stale data: check update thread and last sensor timestamps; HTTP success does not prove sensor freshness.

---

## 21. Validation matrix and acceptance criteria

Do not claim completion without evidence. Store a log, config snapshot and test note for each criterion.

| Area | Required test | Pass condition |
|---|---|---|
| ESP boot | Power-cycle with drivers attached repeatedly | No boot failure; outputs remain stopped |
| CH5 STOP | Move switch to STOP | Motor ESP outputs zero immediately |
| RC loss | Turn transmitter off / disconnect receiver | Local failsafe STOP; never falls through to AUTO |
| Host loss | Unplug/kill laptop process | Watchdog stops within measured configured timeout |
| Manual mode | CH5 MANUAL, move CH1/CH2 | Local manual control; host commands ignored |
| Auto mode | CH5 AUTO with valid heartbeat | Host commands accepted only within limits |
| Motor direction | Wheels raised, test each side | Correct left/right forward and reverse mapping |
| Camera open | Start camera-only process | Frames fresh at expected rate; clean shutdown |
| Tag size | Compare estimated range vs tape measure | Error quantified and within chosen stopping tolerance |
| Marker mission | Complete 10 approach trials | No wrong-target advance; standoff pass rate 10/10 goal |
| Search | Target lost at multiple bearings | Bounded reacquisition includes behind; no blind forward motion |
| IMU yaw | Stationary/turn/motor-on test | Correct sign/axes; drift and disturbance measured |
| Encoder health | Optional encoder test | Direction/scale verified; stall/fault detected |
| EKF/UKF | Replay and controlled loop | Covariance/innovation sane; bounded measured error |
| LiDAR protocol | Long raw capture | No unacceptable drop/truncation; exact record format preserved |
| LiDAR safety | Static obstacle stop on sand | Stops before obstacle with margin at each permitted speed |
| Occupancy grid | Map known test layout | Walls/obstacles in correct location; unknown preserved |
| A* path | Plan around known obstacle | Full robot footprint collision-free |
| Mechanism | Arm/dump bench cycle | Safe endpoints; ACK then DONE; timeout stops safely |
| Excavation/dump | One mission cycle | Complete and logs exact step times/states |
| Repeated cycles | Three full cycles | No intervention; cycle increments only after both actions DONE |
| Webots parity | Same recorded input / matched scene | Shared core gives consistent decisions within tolerance |
| Failure injection | Disconnect sensors/serial at runtime | Safe fallback or stop; no silent degraded motion |

---

## 22. Known risks and mitigations

| Risk | Impact | Mitigation / gating decision |
|---|---|---|
| Unknown track width | Incorrect yaw / route tracking | Measure before pose filter or map use |
| Command-model drift on sand | Wrong waypoint/map pose | Use tag re-anchors; inflate covariance; cap open-loop distance |
| Encoder wheel slip | False odometry | Residual health monitor and adaptive down-weighting |
| Magnetometer interference | Heading jumps | IMU mode test; avoid magnetometer dependence until proven |
| LiDAR UART saturation | Lost scans / stale obstacles | Byte-rate measurement and serial buffer metrics before Stage 5 |
| LiDAR low scan rate | Robot moves between observations | Low speed; braking margin; age-dependent speed cap |
| No rear sensor | Unsafe reverse motion | Require clear reserved zone or disable reverse |
| Tag-size mismatch | Range error | Measure physical print and Webots tag separately |
| Five-pass vision latency | Motion blur / slower loop | One pass default; fallback on miss |
| GPIO12 strapping | ESP32 fails to boot | Relocate DIR or verify bias/reset repeatedly |
| CH5 firmware mismatch | Wrong control priority | Reconcile and test three-position policy before enabling motors |
| Servo power noise | MCU reset/IMU corruption | External servo supply, common ground, decoupling and separation |
| Webots sand mismatch | Overconfidence in simulated turning | Real sand tests remain mandatory |
| Remote dashboard exposure | Unauthorized motion | Loopback default, authentication for LAN, no public exposure |

---

## 23. Source files to add only as stages are approved

Do not create all modules at once. Add the smallest module that satisfies the current stage and keep interfaces stable.

```text
caterpillar_autonomy/
├── main_real.py                         # existing; later thin runtime entry point
├── main_webots.py                       # optional dedicated Webots entry point
├── config/
│   ├── robot.yaml                       # existing baseline; validate/migrate
│   ├── hardware.yaml                    # proposed physical-only settings
│   ├── webots.yaml                      # proposed simulation-only settings
│   └── mission.yaml                     # proposed marker/cycle/mechanism profile
├── core/
│   ├── config.py                        # existing; add schema/range validation
│   ├── coordinates.py                   # existing; preserve transform tests
│   ├── navigation.py                    # existing; retain simple marker navigation first
│   ├── interfaces.py                    # proposed SensorFrame/DriveCommand/RobotIO
│   ├── mission.py                       # proposed compact mission state machine
│   ├── safety.py                        # proposed independent safety supervisor
│   └── health.py                        # proposed capability and freshness monitor
├── vision/
│   └── apriltag_vision.py               # existing; single-pass default + fallback passes
├── estimation/                          # Stage 4
│   ├── motion_model.py
│   ├── ekf_pose.py
│   └── ukf_pose.py                      # optional benchmark, same 3-state model
├── perception/                          # Stage 5
│   ├── lidar_parser.py                  # only after actual grammar is available
│   ├── lidar_filter.py
│   └── obstacle_detector.py
├── mapping/                              # Stage 5+ optional
│   ├── binary_grid.py
│   ├── ndt_matcher.py                   # later optional
│   └── pose_graph.py                    # only if loop closure is justified
├── planning/
│   ├── collision_checker.py             # Stage 5
│   ├── astar.py                         # Stage 5
│   ├── path_tracker.py                  # simple differential-drive tracker
│   ├── potential_field.py               # later optional
│   └── cubic_spline.py                  # later optional
├── dynamics/
│   ├── motor_calibration.py
│   └── slip_monitor.py
├── hardware/
│   ├── base.py                          # existing interface seed
│   ├── serial_devices.py                # existing; update protocol/mode handling
│   ├── real_robot_io.py                 # proposed shared adapter
│   └── mechanism_client.py              # proposed configurable action client
├── bridge/
│   └── webots_hardware_bridge.py        # prior scaffold; validate before merging
├── mechanisms/
│   └── excavation_sequence.py           # existing; generalize step-list runner
├── dashboard/
│   └── server.py                        # existing minimal dashboard; expand by need
├── controllers/caterpillar_controller/
│   └── caterpillar_controller.py        # existing; refactor to WebotsRobotIO
├── firmware/
│   ├── motor_esp32/motor_esp32.ino       # existing; Stage 0 RC/watchdog update
│   ├── lidar_imu_esp32/                 # source needed from user; parser depends on it
│   └── mechanism_esp32/mechanism_esp32.ino
├── maps/
├── logs/
├── replay/
├── tests/
└── AUTONOMY_V2_HANDOVER.md
```

This is a target organization, not a statement that every file currently exists.

---

## 24. Competition-specific information still needed

The critical review correctly notes that the initial architecture did not include the actual competition constraints. Before retaining advanced features, obtain:

1. Arena dimensions and boundaries.
2. Competition time limit.
3. Scoring rules for excavation, dump, distance, precision, cycle count and penalties.
4. Whether all AprilTags are fixed, unique and at known surveyed positions.
5. Whether obstacles are static or moving, and whether obstacle contact is penalized.
6. Whether robot reverse travel is allowed and whether rear clearance sensing is required.
7. Any permitted human intervention/manual recovery rules.
8. Required standoff from tag/work area and acceptable tolerance.

These facts determine whether NDT, dynamic prediction, loop closure, spline optimization or full SLAM are worth implementing before competition.

---

## 25. Exact information needed for source-level implementation

Do not guess these values:

- Latest project ZIP or confirmation that the November 2 archive is still the working baseline.
- Actual motor ESP32 sketch now flashed, especially CH5/CH6/CH7 mode semantics and host watchdog.
- Actual LiDAR/IMU ESP32 sketch and 2–3 complete raw LiDAR scans with timestamps and delimiters.
- Confirm LiDAR and IMU share the same MCU clock.
- BNO055 operating mode, status field semantics, quaternion convention and board mounting direction.
- LiDAR model, angular resolution, scan direction, range limits and field of view.
- Physical track width, chassis footprint, camera offset and LiDAR extrinsics.
- Actual camera intrinsics and measured physical tag black-square width.
- Servo pins, safe pulse endpoints, mechanical travel, servo supply and mechanism mounting details.
- Desired CH6 manual behavior and actual transmitter CH5/CH6/CH7 switch positions.
- Whether mechanism actuators should be on motor ESP32, separate ESP32, or both as selectable builds.
- Whether the laptop will be onboard or tethered; if wireless, Wi-Fi latency/loss and stop behavior must be tested.
- Current Webots world, PROTO dependencies and Webots version.

---

## 26. Immediate next engineering actions after the delivered code package

The implementation package has now been generated. The next engineering session should not restart from design-only planning; it should use the actual delivered tree and validate it in a controlled order:

1. Extract `caterpillar_autonomy_v2.zip` into a new folder; do not overwrite the existing working project.
2. Run `python -m compileall .`, `python -m pytest -q`, and `python tools/check_config.py` from the extracted project root.
3. Compare the generated project with the user's current working directory before migrating any newer local fixes.
4. Confirm printed tag size and camera calibration; run `python main_real.py --no-drive`.
5. Compile both ESP32 sketches in Arduino IDE; resolve any toolchain/library version issues before flashing.
6. Test the motor ESP32 with wheels raised: CH5 STOP/MANUAL/AUTO, receiver loss, host loss, motor test and physical emergency stop.
7. Only then enable physical motion using both `safety.allow_physical_motion: true` and the CLI `--arm` flag.
8. Add IMU, encoder and LiDAR stages only in the sequence in Section 6. Do not invent the missing LiDAR point parser.

Do not start a live competition mission merely because unit tests pass. The acceptance matrix in Section 21 remains the authority for field readiness.

---

## 27. Handover prompt for the next engineering chat

Continue from the delivered `caterpillar_autonomy_v2` project ZIP and this `AUTONOMY_V2_HANDOVER.md`. First inspect the actual extracted directory and its test results; do not merge over a user's newer working tree without a diff.

Preserve the physical drivetrain mapping:

- FL PWM5 / DIR17
- FR PWM16 / DIR4
- RL PWM18 / DIR12
- RR PWM21 / DIR22
- iBUS RX GPIO13

The delivered v2 firmware uses the recommended CH5 three-position policy: STOP at/below configured lower threshold, MANUAL in the middle band using CH1/CH2, AUTO at/above upper threshold, and receiver loss as FAILSAFE_STOP. Confirm real FlySky pulse values before using it. GPIO12 remains a hardware boot-strapping risk and may need relocation.

The delivered Python runtime requires both config arming and `--arm` for physical drive. Physical encoders, IMU, LiDAR, estimation, mapping, planning and mechanisms are off by default. Mission defaults to the archived starter print order ID0 start → ID2 excavation → ID0 return → ID1 dump, for three cycles. Confirm the competition mapping before motion.

The IMU record parser handles exactly `IMU,timestamp_us,qw,qx,qy,qz,sys,gyro,accel,mag`; trailing values are treated as status/calibration. The original LiDAR point format is still missing, so only raw point lines are retained; do not claim live LiDAR mapping until the real grammar and extrinsics are available.

Run the staged validation sequence from Section 6. Keep the EKF default and UKF optional, both with only `[x,y,yaw]`. The optional grid/A*/NDT/potential-field/spline/loop-closure modules are experiments, not competition-required features. Do not use Webots for sand traction tuning.

---

## 28. Delivered Autonomy v2 code package — 14 November 2026

### 28.1 Source baseline used

The package was assembled from `/mnt/data/caterpillar_autonomy_smartelex_serial_timeout_fix.zip`, the newest available project archive in this workspace. Existing AprilTag tools, calibration assets, Webots world/controller and project structure were retained. SmartElex 10D support and its specific test tool were removed from the active delivered package because the current rover interface is ESP32 PWM/DIR.

This does not prove the user's local project has no newer changes. The extracted deliverable is a parallel v2 project, not an overwrite of the current working folder.

### 28.2 New and revised Python code

| Path | Delivered responsibility |
|---|---|
| `main_real.py` | Staged real-hardware runtime; camera, strict motor handshake, CH5 mode gating, mission/cycle state, optional LiDAR/IMU, estimator telemetry, dashboard and fail-safe close. Physical drive needs config arming plus `--arm`. |
| `core/config.py` | YAML loading and required/range validation. |
| `core/types.py` | `SensorFrame`, `IMUSample`, `LidarScan`, `DriveCommand`. |
| `core/interfaces.py` | Common `RobotIO` contract. |
| `core/safety.py` | High-level safety interlock and latched faults. ESP32 watchdog remains independent. |
| `core/navigation.py` | Fresh-pose-only tag approach, bounded sector search and stop-and-observe intervals. Search pivot/arc style is configurable; neither is assumed better on sand. |
| `mission/manager.py` | Compact repeating `[START, EXCAVATE, RETURN, DUMP]` state machine. |
| `mission/sequencer.py` | Configurable `servo`, `drive`, `wait` step list; reverse blocked unless rear-clearance policy is explicitly enabled. |
| `hardware/serial_devices.py` | ESP32 role discovery; v2 telemetry parser; old ambiguous v1 `RC` telemetry is marked unsafe; integrated motor/mechanism role sharing is supported. |
| `hardware/lidar_serial.py` | Explicit-port reader with bounded newline framing; parses IMU records and passes through non-IMU LiDAR lines unchanged. |
| `estimation/pose_filter.py` | 3-state EKF and optional 3-state UKF; quaternion-to-yaw utility; innovation gating and covariance checks. |
| `dynamics.py` | Command deadband/lag/acceleration model; slip is not treated as directly measured. |
| `sensors/lidar_imu.py` | Exact IMU parser, finite/quaternion checks, calibration status values, 32-bit `micros()` rollover extension and optional confirmed CSV point-line parser helper. |
| `mapping/occupancy_grid.py` | Persistent log-odds grid with unknown/free/occupied states and atomic save. |
| `mapping/ndt_map.py` | 2-D NDT cell statistics, score and bounded coordinate-search alignment. |
| `mapping/loop_closure.py` | Conservative repeat-observation check for known fiducial IDs; not a general pose-graph optimizer. |
| `planning/astar.py` | 8-connected A* and obstacle inflation. |
| `planning/potential_field.py` | Optional local force-based steering function. |
| `planning/route_smoother.py` | Cubic Hermite smoothing with dense collision callback; returns the original path on collision. |
| `planning/route_recorder.py` | CSV route recording and loading for first-loop experiments. |
| `perception/lidar_perception.py` | Range filtering, scan clustering, line-like wall fitting and a simple constant-velocity centroid tracker. |
| `adapters/real_robot_io.py`, `adapters/webots_io.py` | Platform I/O wrappers using the same `SensorFrame`/`DriveCommand` contract and camera-image field. |
| `dashboard/server.py` | Mobile-friendly local telemetry, camera stream, STOP request and bounded search retry. No authentication; localhost default. |
| `tools/estimate_serial_bandwidth.py` | Measured raw-log UART load estimator. |
| `tools/imu_serial_monitor.py` | Explicit-port IMU quaternion yaw/status monitor. |
| `tools/check_config.py` | Startup configuration blocker report. |

### 28.3 Firmware delivered

- `firmware/motor_esp32/motor_esp32.ino` retains the confirmed PWM/DIR map, adds CH5 STOP/MANUAL/AUTO, CH1/CH2 local manual control, receiver-loss STOP, a 350 ms host watchdog and CH7 sequential wheel test. Telemetry uses `RC,mode,ch5,steer,throttle,rc_left,rc_right,ch6,ch7` and handshake version 2.
- `firmware/mechanism_esp32/mechanism_esp32.ino` adds parameterized `SERVO` target/slew/dwell commands plus simple `ACTION` names and ACK/DONE/NACK responses. Mechanism remains disabled until hardware calibration.
- `firmware/lidar_imu_esp32/IMURecordEmitter.h` is an additive BNO055 helper to merge into the same existing LiDAR ESP32 sketch. It does not replace or rewrite the missing original LiDAR point sender. It uses BNO055 calibration status values for the final four fields.

Integrated mechanism mode is a compile-time option in the motor firmware. It requires enabling the macro and mechanism boolean only after confirming servo pins, power and endpoints. The separate mechanism sketch is the default recommended build.

### 28.4 Configuration defaults

- Physical motion: disarmed. Requires `safety.allow_physical_motion: true` and launch `--arm`.
- Runtime profile: camera marker mission; physical tags configured 0.190 m; Webots tag size has a separate 0.40 m estimate.
- Mission profile: ID0 START → ID2 EXCAVATE → ID0 RETURN → ID1 DUMP, 3 cycles. Confirm against the actual arena.
- CH5: STOP `<=1300`, MANUAL `1301..1699`, AUTO `>=1700`; calibrate transmitter pulse values and match firmware/config.
- Encoders, IMU, LiDAR, EKF/UKF, grid, NDT, loop closure, A*, potential field, spline and mechanism: disabled by default.
- Track width is null until physically measured. Estimator startup rejects an enabled estimator with no track width.
- LiDAR serial port is explicit and no auto-probing is used for that port. No point decoder is selected until the actual record grammar is confirmed.

### 28.5 Automated verification performed

- Python `compileall` completed successfully for the package.
- AST parsing completed for the Python source files.
- `pytest`: 14 deterministic unit tests passed for 3-state EKF/UKF motion and quaternion conversion, IMU record parsing and timestamp wrap, map persistence, A* route, spline collision fallback and mission cycle transitions.
- `tools/check_config.py` reports the configuration parses and flags physical motion as disarmed.

### 28.6 Not yet verified

- Arduino compilation and flashing (Arduino CLI/toolchain and board libraries were not available here).
- Real serial handshake, mode telemetry, host timeout, receiver timeout, motor direction or GPIO12 boot behavior.
- Physical camera intrinsics/tag size and 10/10 approach acceptance.
- BNO055 quaternion frame, mounting, mode, motor interference and clock behavior.
- Original LiDAR record grammar, point decoder, extrinsics, scan timing, UART budget and live obstacle avoidance.
- Measured physical track width, motor command-to-speed calibration and sand slip behavior.
- Servo wiring, mechanical endpoints, power supply, integrated ESP32 mode and mechanism timing.
- Webots runtime against the user's full PROTO/aprilTags assets.
- NDT, potential field, loop closure, spline route optimization and full physical map/planner integration.

The package therefore provides a substantial implementation baseline and testable modules, but it must still pass the Stage 0–6 hardware gates before any competition use.

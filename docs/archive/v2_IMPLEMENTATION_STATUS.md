# Implementation status and known blockers

## Base code preserved

The code base was started from the available `caterpillar_autonomy_smartelex_serial_timeout_fix.zip` source snapshot. The following source assets were retained and/or revised: Webots world, Webots controller folder, camera calibration tools, marker-print assets, coordinate config, marker detector, dashboard shell, physical ESP32 interface and mechanism files.

## New code included

- Strict role-aware ESP32 serial discovery and parsing of v2 RC telemetry.
- Three-position STOP/MANUAL/AUTO receiver policy in the new motor sketch; receiver loss is STOP, not host autonomy.
- Host watchdog in motor firmware.
- Optional integrated mechanism build flag in the motor sketch and parameterized servo protocol in both firmware choices.
- Configurable Python mechanism sequencer for servo, chassis drive and wait steps.
- One mission manager with per-cycle route `[START, EXCAVATE, RETURN, DUMP]` and configurable cycle count.
- Camera-first AprilTag detection: grayscale pass first, fallbacks only on a miss; no cross-frame pose averaging.
- Bounded stop-and-observe search in camera-FOV-sized increments; `pivot` and `arc` are configurable, not assumed to have different sand performance.
- Three-state pose EKF and optional three-state UKF.
- Command-response sand model with response lag/deadband and conservative noise; it does not estimate unobservable slip without a measurement source.
- Physical encoder acquisition is not yet wired into the motor ESP telemetry or `main_real.py`; keep the physical encoder feature off. Webots encoder reads are supported by the simulation adapter.
- Exact IMU record parser, quaternion checks, calibration status parsing, and 32-bit `micros()` rollover extension.
- Explicit-port LiDAR reader that preserves raw legacy records.
- Persistent log-odds binary occupancy grid, A*, NDT cell stats/scan alignment, potential-field controller, tag revisit detector, wall fitting, simple obstacle tracker, cubic smoothing collision-check and route recorder.
- Webots adapter and shared navigator/mission controller.
- Unit tests, monitoring tools, and updated protocol/configuration docs.

## Not verified or still blocked

1. **Arduino compilation:** no Arduino CLI/toolchain or installed ESP32/ESP32Servo/IBus libraries were available in this environment. Compile both sketches in the user's Arduino IDE before flashing.
2. **Motor safety on hardware:** pin map retains GPIO12; test strapping levels and consider relocation. CH5 thresholds require transmitter measurement. Host and RC watchdogs require wheels-raised tests.
3. **Servo configuration:** GPIO25/26, angles and end points are placeholders. Firmware mechanism is disabled until calibrated.
4. **LiDAR point parser:** original point-record grammar was not included. Only the additive IMU line is decoded. The actual obstacle mapping pipeline cannot be connected or verified without raw sample records and sensor convention.
5. **IMU frame:** quaternion mounting/handedness and BNO055 status interpretation must be verified. The supplied status values are parsed as calibration values; no gyro-z or acceleration vector is assumed.
6. **Track width:** physical drive track width is unknown; estimator refuses to run until configured.
7. **Estimator/map integration:** filters and mapping/planning algorithms are available as modules, but the camera-only mission runtime does not automatically consume LiDAR point scans into the grid. This remains gated on the actual point decoder and extrinsics.
8. **SLAM/loop closure:** the included loop-closure helper only flags verified repeat observations of known fiducial IDs; it is not a general pose-graph optimizer. Enable only if fixed tag poses and revisit tests justify it.
9. **NDT/potential field/spline:** optional algorithm modules are prototype-level and unit-tested only for basic behavior; they have not been tuned on the robot. Do not enable them in competition mode without offline scan replay and collision testing.
10. **Sand model:** model coefficients are starting configuration values. Webots does not reproduce granular soil; tune using measured robot data on the competition surface.
11. **Webots world dependencies:** the world may reference `../aprilTags` and `../protos` from the original working Webots project. Those folders were not present in the project ZIP and must be restored if needed.
12. **Physical safety:** the dashboard is unauthenticated and local-only by default. The dashboard STOP cannot override receiver-local MANUAL mode; physical E-stop and CH5 STOP must remain available.

## What successful automated checks mean

`compileall` confirms Python syntax. `pytest` confirms limited deterministic unit tests. Neither proves serial timing, ESP32 build, camera/tag range, Webots startup, sensor calibration, motor direction, actual stopping distance, or safe operation on sand.

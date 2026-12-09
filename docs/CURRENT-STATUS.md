# Current Status

## Verified in this repository

- kinematic simulator and mission behavior
- unit tests for core modules
- motor protocol against fake firmware
- sensor-board protocol parsing
- fake and simulated hardware adapters
- SLAM and filter logic in simulator runs
- dashboard APIs and browser rendering
- record/replay and run-log PNG generation
- run-log and replay tools
- tagged and untagged navigation scenarios in tests
- selected Webots and calibration checks

The exact test state changes as code and dependencies change. Run the suite again after any core or perception edit.

## Not verified on hardware

- both ESP32 motor/sensor/mechanism sketches require compilation and device testing
- BNO055 mount, gyro units and calibration on the real rover
- RealSense while moving, in sunlight or on sand
- Jetson TensorRT, V4L2/GStreamer and camera pipeline
- YOLO pothole model on sand or lunar terrain
- encoder feed and counts-per-revolution value
- mechanism angles and `LIMITS_CONFIRMED`
- real tag positions and uncertainty
- real camera pitch and height
- physical LiDAR/camera alignment
- acrylic-wall behavior for the 2026 arena

## Known risks

- `camera.pitch_deg` and `camera.z_m` are provisional until measured.
- `vision.tag_size_m` is provisional and may compensate for an incorrect camera model.
- Arena tag positions are placeholders.
- The pothole YOLO model was trained on road imagery.
- The real arena may have random rocks that invalidate a layout-prior map.
- Stage 1 is not wall-safe until the back-off livelock is resolved.
- `NO_PATH` currently does not reliably reach a mission fault in the known open path.
- Potential-field planning is more expensive than binary A* and is not used by all safety systems.
- The PF filter has no separate scan-likelihood model.
- Old or missing branches may contain newer rules and calibration fixes.

## Missing branches

`rules-2026` and `calib-lab` exist only on the friend's laptop and are not present in this repository. Do not assume they are merged into `main`.

The friend recommends `calib-lab` for real-rover work. Merge or import those branches only after the owner obtains them and reviews conflicts.

## Duplicate and superseded code

Do not edit:

- `webots-sim1/` through `webots-sim4/`
- `components/`
- `simulations/`

These are historical copies or reference material not imported by the stack.

`rover-waypoints-code/` and `esp-ARM-dump-automation/` are superseded or experimental. Keep changes out of them unless explicitly requested.

## Personal state

The following runtime or personal files should not be reset or committed:

- `caterpillar_autonomy/config/user_overrides.yaml`
- `caterpillar_autonomy/data/`
- new runtime logs and recordings

Tests must redirect config and data state to temporary directories.

## Known test debt

The latest merged-branch full run included 319 tests with failures and environment/logic issues. Recent work resolved the Matplotlib dependency and run-log PNG issue. Remaining work includes:

- retrying and triaging the flaky IMU mount test
- investigating camera-height and stage-1 heading thresholds
- testing with Python 3.10
- resolving or documenting the arena SLAM and search timing flakes

Use focused tests while triaging. The full suite is slow and contains known edge cases.

## Rover readiness checklist

1. Import missing branches and confirm the intended branch.
2. Lift wheels and confirm the power cut-off.
3. Compile both ESP32 sketches.
4. Confirm CH5/manual and dashboard E-STOP.
5. Verify motor and sensor connections.
6. Run IMU, turn, camera and LiDAR calibration.
7. Set real tag positions and mechanism limits.
8. Run low-speed pattern tests.
9. Record the first staged mission.
10. Compare simulator and real results before staging.

The detailed task list is in `TODO.md`. The detailed known limits are in `caterpillar_autonomy/CONTEXT.md` and `caterpillar_autonomy/CLAUDE.md`.

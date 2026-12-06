# Configuration

## Source of truth

The main settings file is `caterpillar_autonomy/config/robot.yaml`. The arena factory layout is in `caterpillar_autonomy/config/arena.yaml`.

Daily setup changes should go through the dashboard Setup tab or configuration API. They are stored in runtime layout/memory files, not by editing unrelated source modules.

## Precedence

Configuration is merged in this order:

1. `config/robot.yaml`
2. selected profile (`hardware` or `webots`)
3. stage-derived features
4. `config/user_overrides.yaml` for the selected profile
5. entry-point or code overrides
6. injected world data

Live sliders and switches update the active configuration. Stage, feature or flip changes rebuild the core and reload the configuration with the same saved overrides.

## Major sections

| Section | Purpose |
|---|---|
| `mission` | tour/cycle, excavation and dump behavior |
| `camera` | mount, intrinsics, latency and AprilTag behavior |
| `vision` | detector passes, confidence and tag search |
| `search` | sweep, recover, retrace and spin limits |
| `approach` | stand-off, steering and speed control |
| `imu` | mount, sign, units and motion state |
| `encoders` | counts and odometry behavior |
| `ekf` | pose filter kind, mode and noise |
| `lidar` | transform, map mode, obstacle and planning behavior |
| `slam` | landmarks, matching, keyframes and prior map |
| `depth` | mount, thresholds and stale-depth behavior |
| `yolo` | model list, class map, confidence and model rates |
| `vo` | visual odometry switches and scale |
| `mechanism` | servo and excavation/dump limits |
| `dashboard` | host, port and display behavior |
| `runtime` | control and I/O rates |

## Arena setup

The Setup tab can change:

- tag positions and facing normals
- tag position uncertainty
- start pose
- named task points
- rocks and craters
- route/waypoint data
- horizontal or vertical flips

Tag positions in `arena.yaml` are placeholders until measured. A tag arrow represents the direction the tag faces, not a rover heading.

## Frames and units

- internal core: metres, x right, y up, yaw counter-clockwise in radians
- robot frame: x forward, y left
- layout/display: metres, x right, y down, heading degrees
- camera/depth pitch: positive down
- hardware time: `time.monotonic()`

Layout y-down is converted to internal y-up only at world/UI boundaries. Do not add ad hoc frame conversions inside a processing module.

## Dashboard values

The dashboard `PARAMS` and `TOGGLES` registries expose approved live settings. A new live slider or switch should be registered there or in the existing configuration API rather than by hiding a hard-coded constant.

## Runtime state

Runtime state lives under `caterpillar_autonomy/data/` and includes setup edits, layout, memory, saved map and last pose. It must not be reset or committed as rover-specific personal state.

Tests isolate config and data directories so a test cannot change the user's live files.

## Feature checks

Application code should check `core.f[...]` for enabled features. It should not infer a feature from the stage number.

Examples of feature keys include camera, IMU, encoders, pose filter, LiDAR, mechanism, SLAM, depth, YOLO and visual odometry.

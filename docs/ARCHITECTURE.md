# Architecture

## One core, three front ends

All motion decisions converge on `AutonomyCore`. An adapter supplies sensor samples and receives drive commands.

```mermaid
flowchart TD
    Hardware[HardwareIO] --> Frame[SensorFrame]
    Webots[WebotsIO] --> Frame
    Sim[SimIO] --> Frame
    Frame --> App[App.tick]
    App --> Core[AutonomyCore.step]
    Core --> Mission[Mission]
    Mission --> Navigator[Navigator]
    Navigator --> Safety[SafetySupervisor]
    Safety --> Apply[DriveCommand]
    Apply --> Hardware
    Apply --> Webots
    Apply --> Sim
```

## Central modules

| Module | Responsibility |
|---|---|
| `autonomy/app.py` | Fixed-rate tick loop, dashboard, recording, memory, self-test and orchestration |
| `autonomy/core.py` | Sensor processing, odometry, pose estimation, SLAM, perception and command assembly |
| `autonomy/mission.py` | Tour/cycle plan and mechanism sequence |
| `autonomy/navigator.py` | Target selection, search, approach, avoidance and recovery |
| `autonomy/safety.py` | Final E-STOP, link, stale-sensor, clearance and ramp checks |
| `autonomy/world.py` | Arena layout and frame conversions |
| `autonomy/filters.py`, `ekf.py`, `ukf.py` | Pose filter implementations and filter bank |
| `autonomy/slam.py` | Scan matching, landmarks, keyframes and loop closure |
| `autonomy/lidar_proc.py` | Occupancy evidence, mapping and A* planning |
| `autonomy/vision.py` | AprilTag detection and camera model |
| `autonomy/depth.py`, `yolo.py`, `vo.py` | Depth, object perception and visual odometry |
| `autonomy/dashboard.py`, `web/` | Dashboard HTTP API and browser UI |

## SensorFrame

Each tick receives a `SensorFrame` containing the latest available image, IMU samples, wheel states, LiDAR points, depth frame, mechanism state, manual command state, link state and adapter auxiliary values.

Every hardware datum carries a monotonic timestamp. Delayed vision results are moved from capture time to the current odometry frame through `PoseHistory` before use.

## Control data flow

```mermaid
flowchart TD
    S[SensorFrame] --> I[IMU heading and motion]
    I --> O[Odometry choice]
    O --> P[Pose estimate predict/update]
    P --> V[Vision results]
    V --> L[LiDAR/SLAM/map]
    L --> D[Depth/YOLO/obstacle map]
    D --> M[Mission and navigator]
    M --> F[Safety filter]
    F --> C[DriveCommand]
```

## Multi-rate behavior

Hardware processing is split across rates:

- camera grab: approximately 30 fps
- vision worker: as fast as the configured budget permits
- IMU/LiDAR serial readers: independent sensor rates
- control loop: 20-200 Hz, with 50 Hz as a normal default
- motor resend: approximately 20 Hz

The kinematic simulator and tests run the vision logic inline for deterministic behavior.

## Adapter boundary

Adapters implement sensor reading and command application. They should expose the same `SensorFrame` shape and avoid making planning or safety decisions themselves.

The real-hardware adapter owns serial/TCP connections, camera backends, RealSense and motor output. The Webots adapter translates controller devices into the shared frame. The simulator adapter generates timestamped synthetic sensor samples.

## Persistence

Runtime setup, layout, memory, pose and maps are stored under `caterpillar_autonomy/data/`. Bad or corrupt files are ignored by the core rather than stopping startup.

Logs and recordings are separate runtime outputs under `caterpillar_autonomy/logs/` and `caterpillar_autonomy/recordings/`.

## Safety invariants

- Safety filtering is the last operation before the adapter receives a command.
- Any core exception faults the mission and produces a zero command.
- Motor firmware protocol remains under the owner's control.
- Closed-loop turns use sign and rotation guards.
- Marker memory may guide search but must not directly re-seed the pose filter.
- Search spin is clamped to 720 degrees per spot.

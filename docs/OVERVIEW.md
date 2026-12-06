# Project Overview

## What this repository contains

This repository contains an autonomy stack for a 1.5 x 0.75 m class Caterpillar/Lunabotics-style rover. It combines skid-steer driving, AprilTag following, LiDAR sensing, pose estimation, obstacle avoidance, SLAM, optional depth/YOLO/visual odometry, mission sequencing, mechanism control, and a browser dashboard.

The stack is Python-based and has one shared autonomy core with three front ends:

- the real rover through `adapters/hardware.py`
- the kinematic simulator through `autonomy/sim/kinsim.py`
- Webots through `controllers/caterpillar_controller/`

## Repository areas

| Area | Responsibility |
|---|---|
| `caterpillar_autonomy/autonomy/` | Core control, estimation, planning, perception, safety, dashboard and simulator logic |
| `caterpillar_autonomy/adapters/` | Hardware, Webots, RealSense and replay interfaces |
| `caterpillar_autonomy/firmware/` | Motor, LiDAR/IMU and mechanism ESP32 sketches |
| `caterpillar_autonomy/config/` | Robot and arena configuration |
| `caterpillar_autonomy/tools/` | Calibration, replay, world generation and bench utilities |
| `caterpillar_autonomy/tests/` | Unit and end-to-end simulator tests |
| `caterpillar_autonomy/worlds/` | Webots arena worlds |
| `components/`, `simulations/` | Reference libraries and demos; not imported by the stack |
| `webots-sim1/` through `webots-sim4/` | Read-only historical Webots snapshots |

## Entry points

- `caterpillar_autonomy/main_real.py`: real rover
- `caterpillar_autonomy/main_sim.py`: kinematic simulator
- `caterpillar_autonomy/main_replay.py`: recorded-run replay
- `caterpillar_autonomy/controllers/caterpillar_controller/`: Webots controller

## Capability stages

| Stage | Added capability |
|---|---|
| 0 | Bench operation; no motion |
| 1 | Camera and AprilTag following |
| 2 | IMU heading and motion state |
| 3 | Encoder odometry |
| 4 | Pose estimation and task points |
| 5 | LiDAR, obstacle avoidance and SLAM |
| 6 | Mechanism actions |

Depth, YOLO and visual odometry are separate switches that can be enabled on top of the stage features.

## Primary control chain

```mermaid
flowchart LR
    IO[Adapter reads SensorFrame] --> Core[AutonomyCore.step]
    Core --> Mission[Mission]
    Mission --> Navigator[Navigator]
    Navigator --> Safety[SafetySupervisor]
    Safety --> IO2[Adapter applies DriveCommand]
```

Safety filtering is always the final step before motor output.

## Safety status

The real rover does not move until Start or `--autostart` is used. CH5 manual mode and the dashboard E-STOP override autonomy. Lift the wheels and run the dashboard self-test before real-rover motion.

The real ESP32 sketches are documented as uncompiled or unverified in this repository snapshot. Development and test work should use the simulator or fake hardware until the hardware-specific bring-up gates pass.

## Reading path

1. [Quickstart](QUICKSTART.md)
2. [Architecture](ARCHITECTURE.md)
3. [Runtime flow](RUNTIME-FLOW.md)
4. [Hardware](HARDWARE.md)
5. [Configuration](CONFIGURATION.md)
6. [Calibration](CALIBRATION.md)
7. [Development](DEVELOPMENT.md)

For the existing detailed stack handover, use `caterpillar_autonomy/README.md`, `USAGE.md`, `FLOW.md`, `CALIBRATION.md` and `CLAUDE.md`.

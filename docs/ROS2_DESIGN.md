# ROS 2 design (2026-12-11, Jazzy first)

Run instructions: `caterpillar_autonomy/ROS_HOWTO.md`. This file records why it is built this way.

## Shape
```
 Windows (or the Jetson itself)                     ROS 2 Jazzy (WSL; later the Jetson)
 io_server.py / Webots controller                   base_node   /rover/state /rover/gate /joint_states /clock
  one adapter: SimIO | HardwareIO | WebotsIO  ───►  lidar_node  /scan /scan_points
  + motor gate (last check before the motors)       imu_node    /imu/data /imu/raw
                                              ◄───  camera_node /camera/image_raw/compressed /camera/depth/*
        /drive_cmd (via base_node)                  brain_node  App + adapters/ros_io.py -> /drive_cmd, TF, /odom /map /hazards, GUI topics
                                                    depth_cloud_node -> /depth/points -> STVL
                                                    Nav2 mode: costmaps(STVL) planner controller collision_monitor mission_node
```

## Decisions
1. **The core stays in one node (`brain_node`).** Pose filter, tag vision, SLAM, navigator and mission share `core.hist` (capture-time
   re-timing) and the safety invariants. Splitting them was not done.
2. **Device side is one node per device** (base, lidar, imu, camera). Each talks to the hardware host over its own TCP port.
3. **The ROS node listens, the hardware host connects.** WSL2 forwards Windows `127.0.0.1:port` to a listener in WSL, so no firewall
   rule and nothing exposed on the network.
4. **Safety twice.** The core's `SafetySupervisor` is unchanged. The hardware host runs a second gate next to the motors
   (`autonomy/linkgate.py`): command timeout, link loss, e-stop, manual, LiDAR clearance, speed / PWM caps.
5. **Nav2 never drives the motors directly.** Its velocity goes into the brain as the drive override, so the core's supervisor stays last.
6. **One clock: the source's.** Simulators publish `/clock`; hardware stamps are mapped to system time.
7. **TF:** `odom -> base_link` is the odometry (never jumps), `map -> odom` carries tag / SLAM corrections.
8. **Rover model:** CAD export from `MOVIS-VITC/caterpillar_2027` @ `1dbcdd9` (branch `navigation_simulation`), display and TF only.
   `base_link` is moved to ground level to match the stack's robot frame; sensor mounts come from `config/robot.yaml`.
9. **No `cv_bridge`:** the stack needs a newer OpenCV than ROS ships; images are converted with numpy.

## Not done (milestones)
- ROS 2 Humble / Jetson Orin Nano (Ubuntu 22.04). STVL may need a source build there.
- Splitting the brain into separate perception / planning nodes.

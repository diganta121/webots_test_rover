# ROS 2 bridge (v8)

`ros_bridge/` turns the rover's telemetry stream (TELEMETRY.md) into ROS 2 topics and TF. It is a separate process: a telemetry client
like the ground station. The rover never imports it, costs nothing when no client is connected, and **there is no `cmd_vel`**
(manual driving stays on the RC transmitter; the only command the bridge can send is the e-stop).

```
rover / simulator --telemetry  --TCP 8770-->  ros_bridge.client  -->  ros_bridge.bridge (pure Python conversion)  -->  ros_bridge.node (rclpy)
```

Files: `ros_bridge/convert.py` (pure functions, dict in / dict out, no rclpy), `bridge.py` (router: message -> list of topic outputs),
`client.py` (reconnecting client built on `autonomy.telemetry.read_frame`), `node.py` (the only file that imports rclpy, inside `main()`),
`launch/bridge.launch.py`, `rviz/caterpillar.rviz`. Settings: the `ros_bridge:` section of `config/robot.yaml` (every key commented).

## Topics

| Topic | Type | From | Notes |
|---|---|---|---|
| `/caterpillar/odom` | nav_msgs/Odometry | `state.pose` (EKF) | frame `odom` -> child `base_link`; twist = IMU speed (else commanded v, w) |
| `/tf` | tf2_msgs/TFMessage | same pose | `odom` -> `base_link`, same stamp |
| `/caterpillar/imu` | sensor_msgs/Imu | `state.imu` | only while the rover runs with IMU |
| `/caterpillar/scan` | sensor_msgs/LaserScan | `scan` | 360 beams over -pi..pi, nearest return per beam, `inf` = none |
| `/caterpillar/map` | nav_msgs/OccupancyGrid | `grid` | latched (transient local), frame `odom` |
| `/caterpillar/camera/image/compressed`, `.../camera_info` | CompressedImage (jpeg), CameraInfo | `camera` | frame `camera_optical` |
| `/caterpillar/depth/image`, `.../depth/camera_info` | Image `16UC1` (mm), CameraInfo | `depth` | frame `depth_optical`, `depth_stride` already applied |
| `/tf_static` | TFMessage | `hello` / `cfg` | `map->odom` (identity, switchable), `base_link->laser`, `->camera_link->camera_optical`, `->depth_link->depth_optical` |
| `/caterpillar/estop` | std_srvs/Trigger (service) | -- | sends `{"cmd": "estop"}`; the rover always honours it |

## Frame mapping (read this before trusting any TF)

CLAUDE.md "Frames and units": internal world x right / y up / yaw CCW rad; robot frame x forward / y left; layout and display y down.

| Rover | ROS | Conversion |
|---|---|---|
| internal world (arena) x right, y up, yaw CCW | REP-103 ENU-style world frame, here named `odom` (`map` = identity parent) | **identity**: x, y, yaw pass through; `z = 0` |
| robot frame x forward, y left | `base_link` (x forward, y left, z up) | **identity** |
| yaw (CCW rad from +x) | quaternion about +z | `(0, 0, sin(yaw/2), cos(yaw/2))` |
| `scan` xy (robot frame, metres) | LaserScan in `base_link` | angle `atan2(y, x)` (CCW positive, 0 = ahead, +90 deg = left), range `hypot` |
| grid row j, column i (origin ox, oy, y up) | OccupancyGrid `data[j*width + i]`, origin `(ox, oy)` | **identity, no flip** |
| camera pitch, positive DOWN | rotation about +y, positive = nose down | `quat_from_rpy(0, pitch, yaw)` |
| camera pixels | `camera_optical` (z forward, x right, y down), child of `camera_link` | fixed rotation rpy(-90 deg, 0, -90 deg), quaternion (-0.5, 0.5, -0.5, 0.5) |
| layout / display y down | never on the stream | -- |

`odom` is the arena frame: the EKF pose is corrected by tags and SLAM, so it can jump. It is not a drift-free odometry frame. If you run
Nav2 or robot_localization on top, treat it as the `map` frame (set `world_frame: map` and `publish_map_to_odom: false`).

`scan_frame: laser` re-expresses the points in a `laser` frame at `lidar.x_m / y_m / yaw_deg` (static TF `base_link -> laser`, height
`ros_bridge.lidar_z_m`). The `lidar.mirror` flag is already applied before the points reach the stream, so `laser` is right-handed.

IMU: orientation = roll / pitch from the rover (degrees) + the world yaw; gyro z, forward / left acceleration only. The unknown axes get
covariance `imu_var_unknown` and value 0. The roll / pitch **sign convention was not checked against ROS** (see below).

## Run it

Rover or simulator side (Windows):

```powershell
python main_sim.py --telemetry --telemetry-host 0.0.0.0           # or main_real.py (wheels raised first, see CLAUDE.md gates)
```

`0.0.0.0` listens on the LAN: with no token set there is **no authentication** (set `CATERPILLAR_TOKEN` on the rover and in the bridge's environment: see SECURITY below). Allow inbound TCP 8770 for the Python process in Windows
Defender Firewall (private networks only). The WSL network sees Windows as a different host: with default NAT use the host IP from
`ip route show default | awk '{print $3}'` inside WSL; with mirrored networking (`.wslconfig`: `[wsl2]` / `networkingMode=mirrored`) use
`127.0.0.1`.

Windows-native ROS 2 (no admin, works today): see ROS_SETUP.md (`. .\scripts\ros2.ps1`, `python -m ros_bridge.node`, `rviz2 -d ros_bridge\rviz\caterpillar.rviz`).

WSL2 setup (owner admin action, once; WSL2 did not start on this laptop when this was written because Virtual Machine Platform was off; the exact steps are in ROS_SETUP.md):

1. Admin PowerShell: `dism /online /enable-feature /featurename:VirtualMachinePlatform /all /norestart`, same for
   `Microsoft-Windows-Subsystem-Linux`, reboot, `wsl --install -d Ubuntu-22.04`.
2. In Ubuntu 22.04: follow the ROS 2 Humble apt install (`ros-humble-desktop`, plus `ros-humble-tf2-ros`; `python3-yaml numpy opencv-python` come with
   it or `pip install numpy pyyaml opencv-python-headless`). The bridge needs the repo (it imports `autonomy.telemetry`): `git clone` or
   use `/mnt/c/...`.
3. Run:

```bash
source /opt/ros/humble/setup.bash
cd caterpillar_autonomy
python3 -m ros_bridge.node --ros-args -p host:=<rover host> -p port:=8770
# or with RViz
ros2 launch ros_bridge/launch/bridge.launch.py host:=<rover host> rviz:=true
rviz2 -d ros_bridge/rviz/caterpillar.rviz          # fixed frame odom
ros2 service call /caterpillar/estop std_srvs/srv/Trigger
```

The node reconnects by itself if the rover restarts. `python3 -m ros_bridge.node` imports numpy and OpenCV through `autonomy.telemetry`.

## What was tested

Tested on Windows without ROS (`python -m unittest tests.test_ros_bridge`): every conversion with known inputs (pose facing +x and +y, scan
points ahead / left / behind, laser-frame mount, camera pitch and optical axes, grid cell order and thresholds, JPEG size / CameraInfo
scaling, 16UC1 depth, IMU, time stamps), the router, and an end-to-end run against a live `TelemetryServer` on the headless simulator
(odom, tf, scan, map with prior walls, camera, static TF, and an e-stop that reaches the core).

**Tested on real ROS 2 Humble (2026-12-07, Windows, RoboStack + pixi, see ROS_SETUP.md; the simulator `main_sim.py --telemetry --no-dashboard --depth` as source):**
rclpy node start-up and the dict -> message copy (it found two bugs, fixed: ints in float fields made the first IMU message raise inside the client thread,
and the IMU pitch had the wrong sign), all topics present (`odom`, `tf`, `tf_static`, `imu`, `scan`, `map`, camera + depth image and info), rates (odom / tf / imu
19.8 Hz, scan 4.3, map 2.0, camera 8.4, depth 4.9), QoS (`ros2 topic info -v`: map RELIABLE + TRANSIENT_LOCAL, scan BEST_EFFORT, and RViz received both), the
Trigger service (`ros2 service call /caterpillar/estop std_srvs/srv/Trigger` returned success), `ros2 launch ros_bridge/launch/bridge.launch.py rviz:=true`
(needed a fix: it started `python3`), and RViz with `rviz/caterpillar.rviz` (map, scan, odometry trail, TF, camera and depth images render; two config bugs
fixed: a display class that does not exist in Humble, and the odometry covariance ellipsoid covering the view). Screenshot: `docs/img/rviz_bridge.png`.
Roll / pitch sign: the rover's pitch is nose UP positive and ROS rotation about +y is nose DOWN positive, so the bridge now negates the pitch (roll
already matched); covered by a unit test on the rotated body axes, **not** compared against a physical IMU or a tilted terrain run.
Depth image: 16UC1 in millimetres, size and encoding verified on the topic.

**Still not tested:** WSL2 and the WSL <-> Windows networking / firewall (ROS_SETUP.md has the owner steps and `scripts/setup_ros_wsl.sh`, which was
not run); any consumer other than RViz (Nav2, robot_localization, rosbag2); a tilted start in the simulator against the IMU topic. **Known limitation,
depth CameraInfo:** the telemetry `depth` header carries only `w`, `h` and `scale` (TELEMETRY.md lists fx..cy but `autonomy/telemetry.py` does not send
them), so the bridge scales the colour camera model to the depth size. That is only right when depth is registered to the colour image with the same
aspect (RealSense align). In the simulator the depth image is 80 x 60 and the colour image 520 x 292, so the simulated depth CameraInfo is wrong; the
depth intrinsics need adding to the `depth` header before a point cloud (`depth_image_proc`) is built from it. Nothing here was run against the real rover.

## SECURITY

When the rover has a token (`CATERPILLAR_TOKEN`, or the name in `security.token_env`), export the same variable where the bridge runs
(`export CATERPILLAR_TOKEN=...` in WSL / Linux before `ros2 run` / `python3 -m ros_bridge.node`). `TelemetryClient` sends
`{"cmd": "auth", "token": ...}` as its first frame; a wrong or missing token makes the rover close the connection and the bridge keeps
retrying with no data published. Details: SECURITY in `GUI_SPLIT.md`.

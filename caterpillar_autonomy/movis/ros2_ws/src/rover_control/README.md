# rover_control

ROS 2 (Jazzy, `ament_python`) control layer for the rover. Standard message types only.
It speaks the protocol of the two firmware sketches in `Rover_Esp32/` (drive board `ESP32_ROVER`, arm/sensor board `ESP32_MECHANISM`).

## Nodes

| Node | Role |
|---|---|
| `drive_bridge` | ESP32 #1. `/cmd_vel` -> `DRIVE`; publishes `/odom` (+TF), `/drive/encoders` [FL,FR,RL,RR], `/drive/rc`, `/drive/status`; service `/drive/zero_encoders` (host side: the board cannot be zeroed) |
| `mechanism_bridge` | ESP32 #2. See the table below |
| `cmd_vel_mux` | Priority E-stop > `/cmd_vel_teleop` > `/cmd_vel_nav` > idle, output `/cmd_vel` and `/cmd_vel_source` |
| `hardware_monitor` | Watches the two ESP32 status topics and sensor topics (RealSense, LiDAR, IMU); publishes `/hardware/status` (DiagnosticArray) and `/hardware/ready` |
| `rover_gui` | Tkinter GUI (pure ROS client): connection dots, drive pad (WASD/arrows, Space stop, Esc E-STOP), arm sliders, power, IMU, LiDAR, camera thumbnails |

### `mechanism_bridge` interface

| Topic / service | Type | Meaning |
|---|---|---|
| `/mech/servo_cmd` (in) | `Float32MultiArray` x5 | Target angles in **degrees**; `NaN` = keep that servo. Clamped to `servo_min_deg`/`servo_max_deg`. Ignored until the servos are enabled |
| `/mech/servo_state` | `Float32MultiArray` x5 | Angles the board is sending, degrees |
| `/mech/arm_state` | `String` | `LOCKED IDLE MOVING HOLD RELAXED` |
| `/mech/servos_enabled` | `Bool`, latched | Enabled here and driven by the board |
| `/mech/current_a` | `Float32MultiArray` x4 | Left drive, right drive, total, arm (A) |
| `/mech/battery` | `BatteryState` | Supply voltage |
| `/mech/status` | `DiagnosticStatus` | Connection, arm state, refusals, over-current stops |
| `/mech/servo_enable` | `SetBool` | `true` arms the servos, `false` releases them (the arm goes limp) |
| `/mech/servo_neutral` | `Trigger` | Go to `home_deg` |
| `/mech/servo_stop` | `Trigger` | Freeze where they are |

`/estop` (Bool, latched) stops the wheels (`STOP`) and freezes the arm (`HOLD`). Serial ports are found by asking each port which board it is (`HELLO,1`), so port names do not matter; a udev example is in `udev/`.

## Run

```bash
cd ros2_ws && colcon build --packages-select rover_control && source install/setup.bash
ros2 launch rover_control rover.launch.py gui:=true      # drive_port:=/dev/rover_drive mech_port:=/dev/rover_mech
ros2 run rover_control rover_gui --demo                  # GUI without ROS or hardware
```

Sensor drivers (RealSense, RPLIDAR, IMU) are not launched here; start them separately and the monitor will show them as connected. Parameters: `config/rover.yaml`.

## Using the arm

1. The firmware keeps the arm locked until `LIMITS_CONFIRMED = true` is set in `ESP32_2_Sensors_Servos.ino` and the board is flashed. Until then **Enable servos** is refused and the GUI/status says `LIMITS_NOT_CONFIRMED`.
2. Put the arm at the firmware `HOME_DEG` pose (the folded pose: yaw 154.2, shoulder 21.5, elbow 260, scoop 211.1) before the first enable after the board powers up: the servos are written to that pose the moment they attach. Every enable then moves the arm to `home_deg` at the speed limit.
3. Enable, then drag a slider (the move is sent when you let go). `servo_min_deg`, `servo_max_deg` and `home_deg` in `rover.yaml` must match the sketch tables (`test_config.py` checks this). Use the same numbers for `--servo-min/--servo-max/--servo-home` of `rover_gui`.

## Verification status

- 47 pure-logic unit tests pass (`python -m pytest test`).
- Each node was run against stand-in `rclpy` classes, and the real `SerialLink` plus both bridges were run in real time against a Python model of the two boards' wire protocol (auto-detect of the ports, encoders and odometry, arm refusal and enable, clamping, E-stop). The GUI was checked in `--demo` mode.
- **Not yet run:** `colcon build`, the launch file, real ROS 2, or the actual ESP32 boards. The board model was written from the sketches, not captured from hardware.

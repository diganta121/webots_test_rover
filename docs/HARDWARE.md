# Hardware

## Deployment order

1. Develop and test on the laptop or kinematic simulator.
2. Review hardware impact: serial ports, frame units, PWM, I2C and calibration values.
3. Deploy to the rover with wheels raised and a physical power cut-off reachable.
4. Verify the dashboard, CH5, E-STOP and subsystem self-tests.
5. Move to low-speed floor tests and record runs.

Do not patch hardware discrepancies directly on the rover. Correct the laptop/simulator behavior, verify it, then redeploy.

## Data flow

```mermaid
flowchart LR
    MotorESP[Motor ESP32] --> HardwareIO
    SensorESP[LiDAR + IMU ESP32] --> HardwareIO
    Camera[Camera or RealSense] --> HardwareIO
    HardwareIO --> Core[AutonomyCore]
    Core --> HardwareIO
    HardwareIO --> MotorESP
    HardwareIO --> MechanismESP[Mechanism ESP32]
```

## Motor ESP32

The motor board protocol belongs to the existing firmware and must not be changed casually:

- `HELLO,1`
- `PING,<seq>`
- `DRIVE,<seq>,<left>,<right>`
- `STOP,<seq>`
- replies: `HELLO_ACK`, `PONG`, `ACK`, `ERR`
- manual: periodic `RC,ch5,left,right`

CH5 is manual above 1500 according to the current firmware. The host has a deadman timeout and the firmware also has its own motor timeout.

Motor and mechanism output remain subject to the core safety supervisor. Manual or E-STOP state overrides the dashboard and the command chain.

## Sensor ESP32

The sensor board combines the Delta2C LiDAR and BNO055 IMU.

- serial baud: 921600
- TCP: port 8888
- LiDAR UART: 115200
- IMU: I2C at SDA 21 and SCL 22
- magnetometer: off for rulebook compliance

Expected lines include status, network, LiDAR scan, point, IMU and IMU calibration records. The protocol parser in `autonomy/delta2c.py` must stay synchronized with the sketch and `tests/test_imu.py::ParseTests` if the protocol changes.

## RealSense

The RealSense adapter provides aligned colour/depth and factory intrinsics. Its depth mount must match the camera mount:

- `depth.x_m`
- `depth.z_m`
- `depth.pitch_deg`

The depth stream follows the live switch. Stale depth can hold the rover when depth is the only required range sensor.

## Mechanism ESP32

The mechanism board is disabled from movement until the configured servo angles are real and `LIMITS_CONFIRMED` is true. Every unsafe or unconfigured action must be rejected by the firmware and/or the core.

## Hardware bring-up

1. Flash and compile the sensor board firmware.
2. Confirm the motor sketch remains compatible with the host protocol.
3. Lift the wheels and establish a physical power cut-off.
4. Confirm receiver/CH5 and dashboard E-STOP behavior.
5. Measure LiDAR bandwidth and link health.
6. Check LiDAR axes.
7. Calibrate the BNO055 and mount orientation.
8. Check gyro units and heading drift.
9. Calibrate camera focal length, yaw and tag scale.
10. Check camera/LiDAR alignment.
11. Calibrate motor mapping and turn direction/size.
12. Test low-speed straight motion, then staged autonomy.

## RealSense and camera dependencies

- webcam/V4L2/GStreamer: `camera.backend`
- RealSense: `pyrealsense2`
- AprilTag pupil detector: `pupil-apriltags`
- YOLO: `ultralytics` and `torch`

Features report missing dependencies and remain off rather than stopping the core.

## Hardware status

At this repository snapshot:

- both ESP32 sketches are uncompiled
- encoders are disabled and require an `ENC,ts,fl,fr,rl,rr` feed
- camera pitch remains measured only provisionally
- printed-tag dimensions remain provisional
- tag positions are placeholders
- RealSense is tested on a desk, not on the rover in sand or sunlight
- Jetson TensorRT/V4L2/GStreamer paths are untested

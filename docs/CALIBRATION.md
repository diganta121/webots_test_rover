# Calibration

## Safety first

Lift the wheels, keep a physical power cut-off within reach, lower the speed and confirm dashboard E-STOP and CH5 manual behavior before calibration motion.

Calibration motions are small, declared in the calibration budget and should stop at timeout or fault.

## Measurement order

1. Measure the printed AprilTag square, set `vision.tag_size_m`, and record the measurement uncertainty.
2. Check motor left/right mapping and forward/back direction.
3. Run turn direction and size on a clear marked surface.
4. Check receiver/CH5 manual mode and E-STOP.
5. Check LiDAR bandwidth and sample rate.
6. Check LiDAR axes against the rover robot frame.
7. Calibrate the BNO055 and store calibration on the board.
8. Calibrate IMU mounting orientation.
9. Check IMU gyro units and turn direction.
10. Measure IMU drift and heading behavior.
11. Calibrate camera focal length and tag scale.
12. Check camera yaw and camera/LiDAR alignment.
13. Calibrate depth mount and depth floor residual if depth is used.
14. Calibrate visual-odometry scale if enabled.
15. Calibrate straight-line command model and PWM deadband.
16. Run pose-filter calibration against tag fixes.
17. Finish with pattern and search tests.

## Camera

The camera model is shared by the core. Do not replace focal length by hard-coding the field of view.

Provisional or unmeasured values should remain clearly marked:

- `camera.pitch_deg`
- `camera.z_m`
- `camera.yaw_deg`
- `vision.tag_size_m`
- focal-length result

Use measured tape distances and the camera calibration tool instead of making the tag appear larger by changing `tag_size_m` to hide an incorrect camera model.

## IMU

The IMU mount calibration maps sensor coordinates to the robot frame. The sign and gyro scale must also be tested by commanded turns.

Magnetometer use is prohibited by the rulebook. Heading can drift and is re-zeroed from close tag fixes.

## LiDAR

LiDAR mirror, yaw and mount offsets transform sensor angles into the robot frame. Test:

- range rate and bandwidth
- point-to-left/right symmetry
- forward/reference alignment
- scan latency and deskew behavior

## Depth

Depth and camera mounts must agree. RealSense colour and depth are aligned, so `depth.x_m`, `depth.z_m` and `depth.pitch_deg` must match the colour camera mount.

Use a flat floor and the depth floor calibration before enabling depth-based obstacle and crater decisions.

## Pose filter

Static and moving marker observations provide the primary tag-fix calibration. Compare the filter estimate before the update with measured tag error.

For filter banks, calibrate noise scale per member only after the bank fan-out is functioning.

## Pattern test

A pattern test compares commanded motion with encoder, IMU, visual odometry, pose filter and SLAM estimates. It can expose:

- wrong left/right mapping
- wrong heading sign
- wheel slip
- speed scale errors
- deadband
- encoder counts-per-revolution errors

## Measured status

- camera pitch is not reliably measured and remains provisional
- tag positions in the arena layout are placeholders
- mechanism servo angles are not set
- encoder feed is not enabled
- ESP32 sketches require compilation and hardware testing
- Jetson, RealSense moving-floor behavior and YOLO in sand remain unverified

The detailed accuracy table is in `caterpillar_autonomy/CALIBRATION.md`.

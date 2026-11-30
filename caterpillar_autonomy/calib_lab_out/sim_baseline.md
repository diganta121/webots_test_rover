| calibration | injected error | truth | recovered | tolerance | result | ran in |
|---|---|---|---|---|---|---|
| cam_focal | rendered hfov 0.8, config 1.04 | 0.8 | 0.8001 | 2 % | PASS | simulator |
| cam_focal | rendered hfov 1.3, config 1.04 | 1.3 | 1.2892 | 2 % | PASS | simulator |
| camera (tag scale) | rendered hfov 0.80, config 1.04 | 0.8 | 0.8015 | proposes the focal fix (5 %) | PASS | simulator |
| cam_yaw | camera rotated 4 deg | 4.0 | 4.01 | +-0.7 deg | PASS | simulator |
| cam_lidar | lidar.yaw_deg 5 deg off | -5.0 | -4.95 | +-1 deg | PASS | simulator |
| imu_mount / imu_axes / gyro axes | IMU rotated [90, 0, 180] deg | R_true | error 10.1 deg | < 5 deg (known flaky 8-10 deg) | FAIL | simulator |
| gyro_scale | firmware sends deg/s | 0.017453 | 0.017453 | 2 % | PASS | simulator |
| imu_drift | gyro drift 3.0 deg/min | 3.0 | 3.0 | +-0.5 deg/min | PASS | simulator |
| turn_check (direction) | sides wired the other way (turn_sign -1) | invert_turn | hardware.invert_turn | proposes invert_turn, stops < 40 deg | PASS | simulator |
| turn_check (size) | IMU heading reads x0.5 | 2.0 | 1.9924 | 25 % | PASS | simulator |
| turn_check (size) | IMU heading reads x2.0 | 0.5 | 0.4994 | 25 % | PASS | simulator |
| vo_scale | camera height 0.30 m, config 0.35 | 0.3 | 0.332 | flags camera.z_m, moves toward 0.30 | PASS | simulator |
| cmd_model v_gain | wheel gains / slip of the simulated rover | 1.0 | 0.941 | 10 % | PASS | simulator |
| cmd_model w_gain | turn slip 0.88 | 0.88 | 0.88 | 10 % | PASS | simulator |
| latency (camera) | camera frames arrive 100 ms late | 0.1 | 0.1 | +-0.03 s | PASS | simulator |

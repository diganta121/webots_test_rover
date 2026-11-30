# V7 progress log

Start: 2026-12-01 02:08 (lead session; owner allows 12+ h). Plan: PLAN_v7.md. Tasks: TASKS_v7.json.

| time | task | result | evidence |
|---|---|---|---|
| 02:04 | HW-01 (start) | device probe: D435I fw 5.17.0.10 USB 3.2; depth 848x480@30 + colour 1280x720@30 + accel 100 + gyro 200 in ONE pipeline -> only 19 Hz each (pipeline syncs IMU into framesets); separate IMU pipeline: depth 29.3 Hz. Accel 63 Hz not offered. Depth intr fx 427.3 cx 426.0 cy 238.6 (848x480). Valid 75 %, plane RMS 2.6 mm at 0.64 m. Gyro bias -0.10 deg/s x, std 0.11-0.17 deg/s. Host latency 78 ms median (global time). | tools/rs_probe.py, data_v7/hw/probe.json |
| 02:05 | HW-03 (axes) | gravity (accel) vs RANSAC plane normal in the depth frame: 1.9 deg apart -> IMU axes = depth optical axes, accel reads +g along up | tmp rs_axes.py |

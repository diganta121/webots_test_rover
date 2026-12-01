# V7 progress log

Start: 2026-12-01 02:08 (lead session; owner allows 12+ h). Plan: PLAN_v7.md. Tasks: TASKS_v7.json.

| time | task | result | evidence |
|---|---|---|---|
| 02:04 | HW-01 (start) | device probe: D435I fw 5.17.0.10 USB 3.2; depth 848x480@30 + colour 1280x720@30 + accel 100 + gyro 200 in ONE pipeline -> only 19 Hz each (pipeline syncs IMU into framesets); separate IMU pipeline: depth 29.3 Hz. Accel 63 Hz not offered. Depth intr fx 427.3 cx 426.0 cy 238.6 (848x480). Valid 75 %, plane RMS 2.6 mm at 0.64 m. Gyro bias -0.10 deg/s x, std 0.11-0.17 deg/s. Host latency 78 ms median (global time). | tools/rs_probe.py, data_v7/hw/probe.json |
| 02:05 | HW-03 (axes) | gravity (accel) vs RANSAC plane normal in the depth frame: 1.9 deg apart -> IMU axes = depth optical axes, accel reads +g along up | tmp rs_axes.py |
| 03:10 | V6-01 | done: livelock fix + progress reset; 21 tests OK (livelock 3, fsm, cluttered arena); commit 50c802d | calib_lab_out/livelock2.log |
| 03:15 | SLAM-D1 | depth as range source: grid + Slam + A* avoidance with LiDAR off; test_depth_slam 5 OK (37/37 matches accepted, rock mapped, went around) | tests/test_depth_slam.py |
| 03:20 | wave 1 | agents realsense, mapper, vio, trav, sim started in C:/Users/dutta/projects/v7wt/* | V7_AGENT_BRIEF.md |
| 05:40 | V6-01 | progress reset bug fixed (running min never fired); case 1 DONE 47 s; 21 OK; commit f0b3192. Case 3 still NO_PATH at 66 s (was DONE in fuzz3): OPEN, to classify | calib_lab_out/livelock3.log |
| 05:50 | SLAM-D1 | commit e69eeb2. Cluttered tour 3 seeds: depth SLAM (LiDAR off) 0/3 collisions, mean pose err 0.027-0.062 m; LiDAR 0.017-0.022 m; depth WITHOUT SLAM (old) 3/3 collided. Gate <=1.5x LiDAR missed on seeds 1, 3 | calib_lab_out/v7/dslam_eval.jsonl |
| 06:03 | all agents | stopped ~04:00 by the API usage limit (reset 06:00); resumed by message. mapper had committed 7037724; others uncommitted (now told to commit per step) | - |

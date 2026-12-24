# V7 progress log

Start: 2026-12-01 02:08 (lead session; owner allows 12+ h). Plan: docs/archive/PLAN_v7.md. Tasks: TASKS_v7.json.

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
| 06:20 | TRV-01..03 | merged v7/trav (c43988b): 31 OK on lead branch; lethal precision 1.0 / recall 0.951-1.0; 10-14 ms; occluded-hole PNG checked | C:/Users/dutta/projects/v7wt/trav_png |
| 06:28 | INT-01/02 | terrain runtime glue committed 741a603 (behind terrain.enabled; needs mapper merge to run) | autonomy/terrain/runtime.py |
| 06:30 | wave 2 | planner agent started (PLN-01..03) | - |

## Checkpoint 06:37 (3-hour review; session start 02:08; usage-limit stop 04:00-06:00)

* **Done / merged on v7-realsense-3d:** livelock fix (V6-01), depth SLAM with LiDAR off (SLAM-D1, measured), traversability +
  safe memory (TRV-01..03, merged and checked), terrain runtime glue (INT-01/02 first cut, inactive until the mapper merge).
* **In flight (agent branches, committing):** realsense (filters, native depth, IR1 VIO image, D435i IMU, imu.source), mapper (cloud,
  elevation, local map, scan, points_robot refactor), vio (KLT + PnP + gyro fusion, runner), sim (kinsim terrain; Webots easy world),
  planner (A* terrain hook; planner.py).
* **Blocked:** nothing. Owner decisions pending: V7_RESULTS.md (goal inside a rock margin; wheel_radius 0.80 typo).
* **Re-plan:** (1) merge mapper -> kinsim terrain tests of the runtime (stop before a drop, drive a 5 deg ramp) with the sim branch;
  (2) wire VIO + RS IMU into the core when vio / realsense report (VIO-03); (3) viz agent when a slot frees; (4) reviewer at the next
  merge batch (REV-01); (5) T-EVAL D0 / D3 / L in kinsim, Webots confirm; (6) docs + full suite + push.
| ~09:00 | INT-01/02 | mapper merged (dd056b3, partial); tests/test_terrain_runtime.py 4 OK: flat floor no phantom stop points, rock -> terrain stop points + lethal in grid, mission DONE no collision, off = no object | tests/test_terrain_runtime.py |
| ~09:00-19:40 | agents | all stopped by the usage limit (~09:00, reset 11:00); session idle until 19:40 (times in this log before 19:40 after 06:03 are approximate); resumed 19:45 | - |

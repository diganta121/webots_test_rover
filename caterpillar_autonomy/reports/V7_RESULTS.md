# V7 results (being filled during the session; final version at the end)

## Decisions for the owner

1. **Goals inside an obstacle's safety margin are now refused ("no path around obstacle" after 12 s), not squeezed into.**
   Evidence: fuzz case 3 (`python tools/fuzz_core.py --gen 2 --replay 3`): the stand-off of goal g0 lies at (4.5, 2.09), inside the
   inflated band of a clutter rock (every cell within 0.2 m inflated). Before the livelock fix the rover cycled MAP / AVOID and finally
   crept into the margin (DONE); now A* finds no path for 12 s and the mission faults (Retry continues). The rock body itself is not
   at the goal, so a planner that relaxes the goal to the nearest free cell (then lets the straight-line approach and the safety
   supervisor do the last 0.3 m) would reach it.
   * Option A (current, recommended for the 2026 arena: wall / rock bumps cost points): keep refusing; put task points >= 0.5 m from rocks.
   * Option B: relax the goal when it is inflated but not occupied (`astar` goal_tol up to the inflation radius); risk: the livelock
     can come back when the relaxed goal is still blocked in practice (needs the no-path clock to also count "blocked while following").
2. **`profiles.hardware.robot.wheel_radius_m: 0.80` looks like a typo for 0.08** (found by the trav agent). Its own comment says
   "160 mm wheels, 50 RPM => 0.419 m/s": 50 / 60 * 2 pi * 0.08 = 0.419. Used by encoder odometry (`encoders.py`) and wheel metrics:
   with encoders connected, distances would read 10x too long. Not changed (it changes rover odometry): set it to 0.08 if the wheels
   really are 160 mm.
3. **D435i IMU vs BNO055: not switched yet, measure first.** The owner called the RealSense IMU "better"; it delivers RAW accel / gyro
   (BMI055-class), while the BNO055 fuses on-chip. Desk numbers (02:04): D435i gyro bias -0.10 deg/s on x, noise 0.11-0.17 deg/s; an
   uncorrected bias of 0.1 deg/s is ~6 deg/min of heading drift (robot.yaml assumes 1.5 deg/min for the BNO055). The adapter removes
   the bias at rest (startup + ZUPT). `imu.source: auto | realsense | bno055` stays configurable; the default is chosen only after
   both are measured side by side (static drift over minutes, roll / pitch vs the floor plane). Until then: keep the BNO055 for yaw;
   the D435i accelerometer is still the best gravity reference for the depth cloud (it sits on the camera).

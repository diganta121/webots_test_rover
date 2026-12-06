# PLAN v8 (2026-12-06, owner KLM; 12-hour autonomous session, no physical rover today)

Base: branch `v7-realsense-3d` (contains calib-lab, rules-2026, V7 RealSense / terrain / VIO work). Code-writing agents run on Sonnet (owner: cost). Workstreams run on branches
`v8/<name>` in worktrees `C:/Users/dutta/projects/v7wt/<name>`; the lead reviews every diff, reruns the tests and merges.

## Owner's words (verbatim intent)
1. Bot gets stuck going front and back in place when an obstacle is in the way and the tag is visible (sim, repeatable). **DONE 89e69c9**.
2. Self-detection calibration for RealSense and LiDAR (do not detect itself).
3. RealSense depth-based marker and FOV calibration + checking.
4. Implement with STVL (spatio-temporal voxel layer).
5. Separate the GUI from the rover code, faster response: everything streamed, GUI = separate software doing all processing locally.
6. Prepare the system for ROS and hardware bridging with ROS on WSL; test the code.
7. 3D mesh generation.
8. RealSense IMU integration (magnetometer disabled) + BNO055 fusion if available.
9. VLM / local transformer on the same network (laptop now; final: Jetson streams to the laptop for VLM hints).
10. Calibration suite is not proper enough; its GUI is meh; improve its efficiency.
11. Path tracer (pattern test): "square" drove straight.
12. Learn the map: in the garage it must not drive into stuff, with LiDAR and RealSense.
13. 4-DOF arm on the mechanism ESP32 for excavation: inverse kinematics, config for link lengths / axes / offsets, GUI config tool.
14. Current sensors on the mechanism ESP32 (left drivers, right drivers, overall): detect and correct overloads during arm motion.
15. **Full autonomy with automatic self-correction; never just error out and give up** (autonomy points are lost for interventions).
    A debug mode keeps erroring out and falling back to humans. Reference case: the 'turn went too far' fault.
16. Encoder feedback from the motor ESP32.
17. New perfboard wiring (motor ESP32: 2x Cytron MDD10A, 4 quadrature encoders, iBUS GPIO19; mechanism ESP32: 3 current sensors +
    1 voltage sensor on ADC1, 5 servos). Jetson: BNO085 directly on the Jetson GPIO (I2C), RPLidar instead of the Delta2C.
18. Physical rover from tomorrow: hardware items are prepared and tested against fakes / simulators today.

## Decisions
* D1 (item 1, side note): a stand-off blocked by an obstacle -> competition mode: stop short when close (approach.blocked_arrive_m),
  else alternative stand-off points around the tag (angles, distances), else skip the target and come back later; debug mode: NO_PATH
  fault as before.
* D2 (item 15): `autonomy.mode: competition | debug` (default competition). Every fault the navigator / mission can raise gets an
  automatic recovery in competition mode (bounded retries, each logged with why), the existing fault in debug mode. Revised after
  review: E-STOP never clears by itself; RC manual resumes only when CH5 returns to auto (the operator hands control back); motor
  link loss resumes after the link is stable 2 s (bounded count); tilt resumes after level 3 s, backing out first; a dead sensor
  stream degrades the run (LiDAR off -> depth) instead of holding. Ladder per fault: V8_TASKS.md LEAD2-B / RECOVERY.md.
* D3 (item 16): adding `ENC,ts,fl,fr,rl,rr` to the motor firmware is the owner's request (the protocol rule protected the owner's
  firmware; the owner now asks for the change). The existing commands are unchanged.

## Workstreams
| id | owner | items | branch |
|---|---|---|---|
| L | lead | 1 (89e69c9), turn-fault root cause (27ff291), 8 + VIO, integration, review, docs | v7-realsense-3d |
| LEAD2 | agent | 11 (pattern), 15 (D1, D2 recovery ladder, autonomy.mode) | v8/lead |
| HW | agent | 16, 17: motor ESP32 v2 firmware (MDD10A, PCNT encoders, iBUS), ENC parsing + encoder odometry, RPLidar adapter, BNO085 (Jetson I2C) adapter, fake-firmware tests | v8/hw |
| ARM | agent | 13, 14: 4-DOF arm kinematics + IK, excavation sequence, current-based overload detection / correction, mechanism ESP32 v2 firmware (5 servos, ADC), Arm tab config tool, simulator | v8/arm |
| GUI | agent | 5: telemetry stream (TELEMETRY.md) + separate ground-station app; rover-side rendering removed from the control process | v8/gui |
| CAL | agent | 10, 2, 3: calibration suite review + GUI + speed; self-detection masks (autonomy/selfmask.py); depth-based marker / FOV calibration and check | v8/cal |
| MAP | agent | 12, 4, 7: persistent learned map (garage, no layout), STVL voxel layer, 3D mesh export + viewer | v8/map |
| AI | agent | 9: VLM server on the laptop (Ollama), remote backend for the rover / Jetson, latency numbers | v8/ai |
| later | lead / agent | 6 ROS bridge (after GUI: consumes the telemetry stream; WSL2 needs owner action), 8 IMU fusion (after HW: BNO085 source), VIO measurement, terrain planner -> navigator | - |

## Found on the way (added to the list)
* Turn fault on the rover (2026-12-02, 14 faults): IMU-only speed estimate reads 0.8-1.5 m/s during pivots (encoders off) -> phantom
  translation -> the bearing never closes -> guard trips. Fix in ImuMotion (pivot = no forward speed; clamp). **DONE 27ff291**.
* Depth-only: rover drove into rocks that left the depth view at close range. **DONE 89e69c9** (near_memory.py).
* Pattern test "square went straight" (rover log 2026-12-02 15:32): safety held the pivots (LiDAR stream silent, manual) and the
  clock-driven pattern skipped them silently. Fix: closed-loop segments + pause on hold [LEAD2-A].
* Same log: "LiDAR scan stream silent" for 20+ s held the rover; competition mode must degrade instead [LEAD2-B].
* WSL2 cannot start (HCS_E_HYPERV_NOT_INSTALLED): enable "Virtual Machine Platform" (admin) and CPU virtualization in BIOS, reboot.

## Integration order (lead)
1. Each workstream report -> review diff (invariants, config keys commented, no hardware access, tests) -> run its tests + neighbours in its
   worktree -> merge into `v7-realsense-3d` (no fast-forward, merge commit names the workstream).
2. Expected conflicts: core.py (CAL depth mask, MAP STVL / learned map, LEAD2 recovery hooks, HW encoders), robot.yaml (new sections:
   merge by hand), selftest.py (CAL + HW + ARM steps), web/app.js + index.html (CAL, ARM, MAP viewer, GUI). Merge order: HW, LEAD2, CAL,
   MAP, ARM, AI, GUI last (it mirrors whatever the others add to the status / API).
3. After all merges: full suite, kinsim mission sweep (tools: scratchpad sweep.py), then the second wave: IMU fusion (RealSense IMU +
   BNO055/BNO085), ROS 2 bridge on the telemetry stream, VIO measurement, terrain planner steering.
4. Rover day (2026-12-07): HARDWARE_V2.md first-power checklist, self-tests in the CAL guided order, garage mapping run (MAPPING.md),
   competition-mode run with --record; debug mode for the first runs.

## Status 2026-12-06 09:50 and what comes next
Merged: HW, MAP, ARM, LEAD2, AI, FUSE, GUI, ROS, AUTH, MAPFIX, CAL (+ lead fixes: stuck cycle, near memory, IMU pivot drift, wheel radius, port
clash, IMU mount save, dashboard tab-by-URL). Paused by the owner; REGR (3 recurring test failures) waits for the usage limit. WSL2 still blocked (owner admin action), so the ROS bridge is tested without rclpy.
Next, in order:
1. Merge CAL, GUI, FUSE as they report (review + tests per merge).
2. Full suite on the merged branch (~20 min); fix new failures; compare with the 2026-12-06 baseline (511 tests, 6 F / 2 E).
3. ROS 2 bridge (agent, after GUI): rclpy node consuming the telemetry stream (/scan, /odom, /tf, /imu, depth, /map), launch file,
   docs. Testable only after the owner enables WSL2 (admin PowerShell: `wsl --install --no-distribution`, or turn on "Virtual Machine
   Platform" in Windows features; CPU virtualization (SVM / VT-x) on in the BIOS; reboot); then ROS 2 Humble/Jazzy in Ubuntu.
4. Push `v7-realsense-3d`, open a PR to main with the merged-and-tested list.
5. Rover day: ROVER_DAY.md.
After rover day: terrain planner steering (behaviour change, needs real-terrain data), depth-only localisation on a reloaded map,
VLM hazard prompt.

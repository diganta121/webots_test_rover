# Rover day checklist (first run of the v8 code, 2026-12-07)

Branch `v7-realsense-3d`. Everything below was tested only in the simulators; this is the first contact with hardware. Order matters:
each step relies on the ones before. Stop at the first step that fails and fix it on the laptop, never on the rover.

## 0. Before power
- [ ] Wheels raised, power cut-off within reach, E-STOP on the dashboard tested, RC CH5 > 1500 = manual tested.
- [ ] `autonomy.mode: debug` for the whole day until step 7 (faults stop and wait for you; competition mode recovers by itself).
- [ ] `imu.vel_tau_s` back to the profile value (2.5) if you lowered it to 0.3 as a workaround: the pivot drift is fixed (27ff291).

## 1. Motor board (perfboard v2) — `HARDWARE_V2.md`
- [ ] Flash `firmware/motor_esp32_v2` (arduino-esp32 core 3.x). Boot with the MDD10A connected: GPIO12 is a strapping pin; if the board
      does not boot, move RL DIR to another GPIO and change `DIR_PIN` in the sketch.
- [ ] Each wheel alone at low duty: right direction (fix `INV` in the sketch or swap motor wires).
- [ ] Self-test **Encoders** (wheels raised): sets `encoders.invert`, then `counts_per_rev` from five hand turns.
- [ ] Self-test **Motor mapping**, **Command watchdog**.

## 2. Sensors
- [ ] Connections tab: motor, sensor board / RPLidar (`lidar.kind`, `lidar.mirror: true` for the RPLidar), RealSense; problems list empty.
- [ ] IMU self-tests in order: IMU stream, BNO055 / board, calibration, mounting, turn direction, gyro units, drift.
- [ ] Self-detection mask (rover still, nothing within 1.2 m): LiDAR + depth masks (self-test "Self-detection mask").
- [ ] Depth floor calibration on a flat floor; "Depth marker and field of view" with a tag in view (measure the printed tag first). "Quick check" re-verifies everything in seconds.
- [ ] Turn direction and size; camera focal length with the measured printed tag.

## 3. Pattern test (Tools tab)
- [ ] `square`, 1 m, slow. It now refuses to start under manual / hold and pauses while safety holds; read the per-segment table.

## 4. Garage map — `MAPPING.md`
- [ ] `world.kind: learned`, LiDAR + depth on. Drive slowly through the garage (Start with waypoints or RC in manual with mapping on), save.
- [ ] Restart, load the map, drive a route: nothing mapped may be touched. Then the same depth-only (the sim's "no path" fault is fixed by
      MAPFIX, `slam.loop_max_sigma_m`; check `slam` stats `loop_degenerate` in the log).

## 5. Mechanism / arm — `ARM.md`
- [ ] Mechanism ESP32 v2: flash, servo angles measured one by one, then `LIMITS_CONFIRMED = true` and reflash.
- [ ] Current sensors: zero offset with motors off, mV/A from the datasheet, GPIO39 divider; check the Arm tab plot.
- [ ] Arm tab: link lengths / offsets measured, FK drawing matches the real arm, jog slowly, then `arm.enabled: true`.

## 6. Missions in debug mode
- [ ] Stage by stage (1 → 6) with `--record`. Every fault: note it, fix on the laptop.

## 7. Competition mode
- [ ] `autonomy.mode: competition`: provoke a blocked stand-off and a short link loss; recoveries are logged (cat `recovery`), the
      budget is 20 per run (`RECOVERY.md`). E-STOP never clears by itself.

## Optional
- [ ] VLM hints from the laptop (`AI_LAN.md`, port 8771): marker task only.
- [ ] Ground station: rover `python main_real.py --telemetry --telemetry-host 0.0.0.0 --no-dashboard`, laptop `python ground_station.py --rover <rover-ip>:8770` (`GUI_SPLIT.md`). Set `CATERPILLAR_TOKEN` on both machines before binding 0.0.0.0 (AUTH; browser: open `/?token=...` once).

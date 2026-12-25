# Open items (2026-12-23)

The rover ran on 2026-12-22 (13:10-13:27). The fixes of 2026-12-23 have NOT run on it: they were tested on its recording, in unit tests, the fast simulator and Webots.
Status words: **fixed** (checked in a test or simulation) | **needs the rover** | **needs your answer** | **3 fixes failed** | **pending** (test running or not done).

## A. Faults in the rover logs of 2026-12-22
| # | Fault | Cause | Status |
|---|---|---|---|
| 1 | "pivot blocked" / "obstacle ahead" with 1.5 m free | The position estimate was inside a wall of the example arena file, so the virtual wall was 1 cm from the body (13:17 log: 311 + 49 stops). Also old remembered points, and floor seen as obstacle because of the camera angle | **fixed**. Replay of the recording, last minute: about 1090 of 1770 steps blocked before, 0 after. Real obstacles still stop it. Remaining in the replay: some stops at 84-90 s, needs 3 and 6 |
| 2 | Recovery repeated the same turn for minutes | A refused turn was counted as done | **fixed**: gives up a refused turn after 1 s, tries the other way, moves off the spot, then goes on or to the dump |
| 3 | Front encoders 0, state "OK" | The check waited for `counts_per_rev`, which was never set. Why the encoders read 0: wiring or power, not visible in the log | Report **fixed** (raw counts are checked), rear-only distance works in tests. Encoders and `counts_per_rev`: **needs the rover** |
| 4 | IMU never valid | No IMU data at all; the RealSense udev rule is missing on the laptop (likely cause) | Shown clearly, and a zone mission on the real rover refuses to start without a heading sensor: **fixed**. The IMU itself: **needs the rover** |
| 5 | Position jumped by metres while stopped | The rover was moved by hand: no drive command, no wheel counts, camera motion up to 4.2 m/s | **fixed**: position is held at standstill, and "moved by hand" is reported |
| 6 | Fitted camera angle between -14.6 and -7.4 deg | The setting (-14.27) is about 9 deg wrong; the fit could only move 8 deg and stuck at its limit. Real angle about 5.6 deg UP. It did create false obstacles | Ground is now followed on uneven sand: **fixed**. Camera angle: **needs the rover** |
| 7 | Nearly all tag sightings rejected | Tags 0 and 1 are about 1.10 m apart, the example arena file says 1.50 m | Warning now says so: **fixed**. Real measurements: **needs the rover** |

Also found: the rover drives about 2.3 x faster than commanded (`hardware.full_pwm_speed_mps`): **needs the rover** (2 m drive).

## B1. Before the real rover moves (needs the rover)
- [ ] RealSense udev rule on this laptop (`dialout` is done).
- [ ] `encoders.counts_per_rev`, front encoder wiring, camera angle, `depth.x_m` (0.0) against `camera.x_m` (0.2) for the same camera, speed, arena and tag positions: FIELD_TEST.md.
- [x] Left and right were mixed up on the real rover (reported by the owner). Measured on the recording of 2026-12-22, 3686 picture pairs: the command "turn right" turned it left in 96 % of 217 pairs, never right; "forward" drove forward. `hardware.invert_turn: true` is now set in `user_overrides.yaml` (backup: `user_overrides.backup_2026-12-23.yaml`) and in the field file, whose old setting would have driven backwards. **needs the rover**: confirm with wheels raised, then the turn check (90 deg left must be left). **Corrected the same day:** the bytes (left +, right -) were the command "turn LEFT", so in this recording left was left (88 picture pairs, +187 deg) and it does NOT explain faults 1 and 2. The setting stays right: `invert_forward` + `invert_turn` send exactly these bytes. The settings saved at 13:23:43 that day would have turned it the wrong way after a restart.
- [ ] Preflight has never given GO with the real boards and camera.
- [x] Rover width: the setting was 0.45 m, the CAD model (`BOT_URDF`, 2026-12-19) says 0.507 m over the wheels. Now 0.51 for the real rover. **fixed**; measure once with the tape: **needs the rover**.
- [ ] Wheel radius: CAD 0.0845 m, now the default and in the field settings. Your own `user_overrides.yaml` still says 0.08 (distances 5 % short) and wins; it was not changed. The 2 m drive decides: **needs the rover**.
- [ ] In the CAD model the arm base is at the front right corner. In the drawn pose it sticks out about 0.6 m to the right; its yaw joint can turn it to the front. The software does not know the arm: obstacles beside the rover are judged without it. How is the arm carried while driving (joint angles)? **needs your answer**. Until then drive with the arm removed or folded inside the outline.

## B2. Known faults in software
- [x] Stuck in front of bare slopes in Webots (easy3): coarse depth image. **fixed**, 2 of 2 cycles.
- [x] Crash when a dig was given up on a slope (medium). **fixed** in a test; Webots: pending.
- [x] Heading 11.4 deg off at the start: the rover looks at a start tag first. **fixed**; Webots: pending.
- [x] Pose filter self-test set the tag error to 1 cm: **fixed**, it can only raise it.
- [x] Motor mapping left `invert_forward` on, so the rover would have driven backwards: **fixed** in a test; **needs the rover** to confirm.
- [ ] Wheels spinning: noticed only with visual odometry on and when driving straight.
- [x] A drive command sent during the E-stop ran for its last 0.3 s after the release (Webots, 3 of 3 seeds, 3 cm): the E-stop now deletes it. **fixed** in a test; Webots: pending.
- [ ] Nav2 on rough ground: easy2 skipped 1 of 2 digs, easy3 2 of 2 (02b0581). Our safety held the rover for 25 s and the count restarted at every zero command. Changed in 06854ff; Webots: pending.
- [x] Drove off without knowing where it is; the start is random in the competition. It now turns on the spot until the tags give the position, else it does not drive. **fixed** (fast simulator 6 of 6 starts, within 4 cm and 2 deg); **needs the rover**: real tags and light. Off: `mission.zones.limits.find_start: false`.
- [ ] Random start: the dig and dump offsets are counted from `start_pose` in the arena file, a fixed point, NOT from where the rover stands. If the rules count from the actual start spot this is wrong. **needs your answer**.
- [x] A corner could swing into a rock when a blocked drive command kept its turn (Webots, 5 mm). **fixed** in a test; Webots: pending.
- [x] Start search found no tag at the start spot and drove into the corner (Webots flat seed 2: tags nearer than about 1.3 m are cut off at the top of the picture). It now looks again from the open side. **fixed**; Webots: pending.
- [x] Rocks touched: only their front was remembered, and rocks nearer than the camera can measure left just a part of the picture empty. **fixed** (fast simulator, 36 of 36 runs near rocks without contact); Webots: pending.
- [ ] Medium terrain, fast simulator: 7 of 12 runs drive onto a 31-33 deg edge (limit 28) at the rim of the flat circle that `tools/zone_eval.py` cuts into the hill around the dig point. Nothing recognises steep ground ahead: the 3D terrain map (`terrain.enabled`) is off and was never verified. Hard terrain: 0 of 12, the same: steep edges beside hills and steps. Tried in the fast simulator (seeds 1-8) with `terrain.enabled` and `terrain.steer` on: medium 7 instead of 5 of 8 without steep ground, but only 1 instead of 3 missions complete (it gives up the dig); hard 1 instead of 0 of 8. Left off. Does the real arena have slopes this steep? **needs your answer**. World not changed.
- [ ] Tilt stop, exception "one straight reverse is allowed to get off a slope" (EXPLORER.md, 2026-12-16): was marked as needing your approval before a merge. **needs your answer**.
- [ ] Reversing in recovery stops only for remembered rocks: there is no rear distance sensor (the rear webcam of 6b868fc only reads tags). **needs the rover** (a sensor).
- [ ] "Moved by hand" may trigger falsely when somebody walks past the parked rover. The position error then grows and the virtual walls are off until a tag is seen. Not tested with images.

## B2b. A sensor that lies or dies (tools/sensor_tamper.py, fast simulator)
21 kinds of fault, once during the start search and once on the way to the dig (rough ground `easy2`), 1 seed each. Before: 3 cases drove into a wall, a frozen or
covered depth camera was driven 16 m blind without a word. After: no contact in any case, at most 0.5 m blind. Not tested with real sensors: **needs the rover** (cover the lens, pull a plug).

| Fault | What the rover does now |
|---|---|
| Depth camera frozen, covered or silent | stands still, says why, goes on when it is good again |
| Half of the depth picture covered | does not drive forward ("blind in a part of the way ahead"): the mission is not finished |
| IMU silent, frozen or impossible values | stands still, goes on when it answers, fault after 90 s |
| All encoders dead | says so, finishes on the motor commands; the dig can be missed |
| Encoders reversed | fault with the reason |
| Colour camera frozen or covered | no effect on the way; during the start search it does not find the start and does not drive |
| Any of IMU, depth, encoders gone for 8 s (2 seeds) | 14 of 14 missions finished with right digs and dumps |

Still open, no contact but the mission fails:
- [ ] IMU drifting 3 deg/s: not recognised, up to 7.8 m off, reports DONE at the wrong place, touched a wall in 2 of 4 runs. Encoders cannot show it: a healthy simulated rover differs from its encoders by 2-4 deg/s as well. Only standing still shows it. Draft (stop 2 s when IMU and camera disagree) not finished, not in the code.
- [ ] Encoders x 2 (wrong `counts_per_rev`): 3.7 m off without visual odometry, all right with it (field setting). Without it, it looks like a rover that drives faster than commanded, as the real one does. Do the 2 m drive. **needs the rover**.
- [x] IMU knocked round by 60 deg: the jump is left out of the heading (faster than any turn). **fixed**, not tested on the way to the dig.
- [ ] Unit test `test_realsense` (test_depth_only_rover_holds_when_depth_stops) fails since the frozen-picture stop: it sends one identical picture for 3 s while the rover drives, which is what a frozen camera looks like. Give its pictures a little noise? **needs your answer**; neither the test nor the stop was changed.
- [ ] Depth values x 2 or 15 % noise: the dig is not reached, no contact. Noise is easy to tell apart (real camera 0.4-0.7 %, fault 23-28 %, bend between neighbouring pixels); draft not tested in a run, not in the code.
- [x] One side's encoders dead: named, its way is taken from the other side and the IMU. **fixed** (needs a working IMU). While it lasts, a blocked track on that side is not seen by the stall check.

## B2c. Position error and lost time in the simulation (2026-12-23, found while the user watched)
- [x] Corner tag inside the walls of the test arena: it could not be read, so the start search had two tags instead of three (used in 1 of 37 runs). Moved to 0.20 m from both walls. **fixed**; the walled Webots runs before b52cdfe had this handicap and are repeated.
- [x] 1-2 m position error in the first runs with 18 cm tags: a test mistake, the rover was still set to 40 cm tags and saw everything 2.2 x too far away. **fixed** in `tools/zone_eval.py` (`tag18`). The real rover's settings are right (18 cm in both files).
- [x] The software believed such a position ("the tags fit the arena file to 170 cm"). It now refuses above 35 cm and says to check the tags and the tag size. **fixed** in a test; Webots: pending.
- [ ] Lost time: the start search takes 70-105 s of a 160 s mission. The simulated tags are 40 cm and are cut off at the top of the picture nearer than 1.05-1.4 m, so the first full turn often sees none. The real tags are 18 cm. Being measured with 18 cm tags.
- [ ] Arenas without walls in view: 1 deg heading error at the start becomes 0.3-0.5 m at a dig 16 m away; nothing corrects it on the way. In 9x5 the walls do (1-4 cm at the dig).
- [ ] Two of eight runs did not start ("the brain did not answer" after 9-11 s, ROS stopped while starting). Cause open.

## B3. Calibration
- [x] Under ROS on the real rover every step that moves it is refused, on purpose. Use `bash scripts/rover.sh calibrate`. **needs the rover** to confirm; only a dry run was possible.
- [ ] Allow those steps under ROS: **needs your answer** (it removes a safety block).
- [x] Webots, through ROS: the failures of 2026-12-23 (floor plane, camera motion scale, and the focal length "pass" with +363 cm) had one cause: the test started the rover 0.4 m in front of a rock, so it could not move and saw no floor. New start on the free axis of tag 0; the focal length step now fails, and changes nothing, on such a result. Webots on 461f913: 12 pass, 3 warn, 0 fail, the rest needs real boards; depth floor 0.201 m (true 0.199), focal length 1.058 rad (true 1.04). Repeat: `bash tools/ros_calib_check.sh` (nothing else may run).
- [ ] Visual odometry reads 11 % short in that run (1.36 m against 1.52 m by the tag), a warning. In missions the wheels carry the distance. **needs the rover**: the 2 m drive compares both.
- [x] The tag size is no longer changed by the depth / tag step without a question. **fixed** in tests.
- The LiDAR warning (about 110 points per scan) is right for this world: it has no walls at LiDAR height, only rocks and tag boards return the beam. Limit not changed.
- Webots boards thinner than 0.1 m are drawn 0.6 m thick, so the tag face is 0.24 m in front of its position in `lunar_arena.wbt`. World not changed.

## B3b. TODO: automatic self-check of the whole rover (asked for by the owner 2026-12-23; first version built, simulator only)
**Built:** Self-test step "Automatic check" (`autonomy/autocheck.py`, `autocheck_run.py`): motor directions, encoders, IMU, camera angle, tag positions, plus warnings.
It proposes, you confirm, it runs again (at most 2 rounds) and takes back what did not help. Tests: `tests/test_autocheck.py`, `tools/autocheck_eval.py`. **Needs the rover and Webots: not run there.**
**Not built** from the table below: motor power, straight line, stopping, delays, LiDAR mirror and x / y, pose filter, settings files, receiver / watchdog, arm, short version before each mission.

Plan it came from. Why: left and right were reported as mixed up (later shown to be right, see B1), the IMU was silent and two encoders were dead, and no step said so. Today's steps ask a person what moved, or trust the IMU.
Idea: one button, about 20-30 s, 1 m of free floor and a tag 1.5-3 m ahead. Stand still 3 s, turn a little left, a little right, drive 0.3 m forward. Compare what was
commanded with what every sensor saw, print "right / WRONG / not known" with the numbers, correct what is proven, repeat to prove it, at most 4 rounds, else put the old
values back. The picture is the judge (turning left moves the scene right, driving forward makes it grow): it needs no setting that could itself be wrong.
The safety supervisor stays last; it runs under `rover.sh calibrate`, not under ROS. A draft of the decision part exists outside the project (`~/.cache/caterpillar-work/drafts/autocheck.py`, untested).

| Check | How it can tell by itself | It may correct |
|---|---|---|
| Connections | camera, depth, IMU, LiDAR, encoders, motor board: data arriving, rate, age, USB 2 instead of 3 | no, says which plug |
| Motor direction | all 8 ways to wire two sides (swapped, one or both reversed) from "turn left" and "forward" | `hardware.invert_*`, `swap_sides` |
| Motor power | commanded but nothing moved; wheels turn but the rover does not | `search.turn_pwm`, `pwm_min` in steps, with a limit |
| Speed | distance to the tag or LiDAR wall against the command (2.3 x too fast on 2026-12-22) | `full_pwm_speed_mps` |
| Straight line | heading change while driving forward | `hardware.trim_right` |
| Stopping | roll-on after stop, turn overshoot | `search.turn_stop_lag_s` |
| IMU | silent, frozen, wrong way round, wrong size, units, drift, tilt when level | `imu.yaw_sign`, `gyro_scale`, `yaw_scale`, `mount_matrix`, drift |
| Encoders | each wheel dead, backwards, on the wrong side | `encoders.invert` |
| Counts per turn | estimate from the tag distance, only shown | no: turn a wheel by hand |
| Depth camera | floor plane: height, angle, roll; frozen or covered picture | `depth.z_m`, `depth.pitch_deg` |
| Colour camera angle and height | same floor plane when both are one RealSense; `depth.x_m` against `camera.x_m` | `camera.pitch_deg`, `camera.z_m` |
| Camera turned sideways | direction in which the tag comes nearer while driving straight | `camera.yaw_deg` |
| Camera focal length | angle turned in the picture against the IMU | report only |
| Tag size | tag range against depth. The real tag is 180 mm, measured by the owner | never, report only |
| Visual odometry | direction, distance against tag / LiDAR, turn against the IMU, too few points | `camera.z_m` if the floor plane agrees |
| LiDAR | scan turns the wrong way (mirrored); direction of the shift while driving straight (angle offset); scan centre while turning (x / y offset); own parts in the scan | `lidar.mirror`, `lidar.yaw_deg`, `lidar.x_m`, `y_m`, mask |
| LiDAR against camera | bearing of the tag board in both | report only |
| Delays | picture, IMU and wheel motion start shifted in time | latency settings |
| Arena file | distance between tags, wall distances against the file | no: measure |
| Pose filter | position from the tags against the driven distance; size of the error ellipse | report only |
| Settings files | live and field file disagree on motor direction, tag size or arena | no, says so |
| Receiver, E-stop, watchdog | drive command stopped: wheels must stop | no |
| Arm | only that the board answers; the arm stays off | no |

Then: start each run with a 5 s version of it (one short turn during the start search) and refuse the mission if turning is mirrored. Test every fault in the fast simulator (all 8 wirings, dead IMU, LiDAR offsets), then on the rover with wheels raised.

## B3c. TODO: setup check in the 5 minutes before the start (asked for by the owner 2026-12-23, NOT BUILT YET)
The owner's wish: the first seconds are a self test of all subsystems, so that faults can be sorted out in the 5 minutes of setup time. It also notes how rough
the ground is (RMS) and maps the start area. **After it the rover is put down at a random place.**
- [ ] One button "Setup check", under 30 s, then a list right / WRONG / not known with what to do. Standing part first (needs no free floor): data and age of camera, depth, IMU,
  LiDAR, encoders, motor board, arm board, rear webcam, settings file, battery if known. Then the short moves of the automatic check (B3b), and one slow turn for the map.
- [ ] Ground: RMS roughness, largest step and slope of the floor in view, from the depth picture (`autonomy/depth.py` floor fit, `terrain/traversability.py`). Report it with the
  distance it was measured at, because the camera's own noise grows with distance. Used for: the noise the obstacle limit has to stay above, and a warning. It never raises a safety limit.
- [ ] Map of the start area, kept through the random placing. Today `take_start_fix` (core.py) wipes the map when the position is found. The map may only be kept if the
  position during the check came from the tags; it is put back after the rover has found its new position, and dropped if the new sightings do not agree with it.
- [ ] After the placing nothing of the old POSITION may be used: position unknown, error ellipse large, start search from the tags. Test: check, carry to 8 random poses, start.
- [ ] A standing check of about 3 s at Start itself (no moves): data still arriving, no plug lost since the setup. It names the fault and does not start on a missing must-have sensor.

## B4. Webots on the final code (06854ff; built-in planner runs without rocks on 02b0581, the change does not touch them)
Pending: the series is running. Results go to EXPLORER.md.

## B5. Unit tests
- 8 of 118 files fail. Also on the original code (cbd7839): test_arena_edge, test_camera_model, test_perception, test_recovery, test_sim_missions, test_telemetry.
- Not on the original: test_arena (seed 2: far-tag noise trips the "not moving" stop; 7 of 8 seeds pass, was 8 of 8), test_depth_slam (same stop; 6 of 8, was 7 of 8). The stop limit was not weakened.
- [ ] ROS package tests: pending.

## B6. Arm firmware (not changed, arm stays off)
Findings, host-side workarounds and questions: ARM_FIRMWARE_NOTES.md. Most serious: a blocked servo keeps pushing, and RELAX is not a safe way out. All of it **needs your answer**.

## Where the work stands (2026-12-23, evening) - replaces the older list; details in the commit messages
Done and merged: position jumps by a misread tag angle (d7d6256), start position in the real recording (2d7244f), CAD rover in Webots and RViz and the rear webcam (6b868fc), automatic self-check (f9b69b0), hills are no walls (b03c7c4), distance scale spoiled by one far tag (97cda87), self-check with one side reversed (this commit: 28 of 28, was 3 of 8), arm protections on the host.
- [ ] Automatic self-check: never run in Webots. In 1 of about 40 simulator runs, under full load, it proposed a camera height of 0.63 m instead of 0.60 m. Look at a proposed height before accepting it.
- [ ] Unit tests with the real rover size: see B5. Many test arenas have gaps of 0.36-0.5 m, the rover is 0.51 m wide.
- [ ] Sensor faults still open: IMU drift, encoders double without visual odometry, depth doubled, depth noisy.
- [ ] Random start: one run ended with the heading 97 deg off for a while (flat, native, seed 2).
- [ ] ROS calibration at the real size; speed; final 48-run series. The calibration tools now take the camera position from `config/robot.yaml`: **not yet run in Webots**.
- [x] One-page FIELD_TEST.md; the rest is in FIELD_TEST_DETAILS.md (ad43e8a).
- [ ] **needs the rover:** front encoders 0 all day, IMU (udev rule), speed 2.3 x the command, motor directions. The CAD model has the camera post 0.16 m left of the middle, `camera.y_m` says 0: measure it. Rear webcam: position, height, tilt and field of view.
- [ ] **needs your answer:** the arm cannot move with the shipped settings (`arm.joints` describes the old arm; see ARM_FIRMWARE_NOTES.md); name of the "excavate" command; how the arm is carried while driving; is a full stop at every arm overload what you want.

### Rough ground: is there a way at all? (2026-12-23, true terrain of the 9 x 5 m layouts, seeds 1-3)
Shortest route start -> dig / dig -> dump that stays off ground the rover cannot climb (tools/zone_eval.py, `shortest`):
| Ground | rover body (0.51 m wide) | body + safety margin (0.12 m) |
|---|---|---|
| easy, easy2, easy3 | yes, 3 of 3 | yes, 3 of 3 |
| medium | yes, 3 of 3 | seed 1: **none**; seeds 2, 3: yes |
| hard | **none**, 3 of 3 | **none**, 3 of 3 |
- [x] hard: no way for this rover; not a software fault. medium seed 1: only without the safety margin, which stays.
- [ ] medium seeds 2 and 3: a way exists (8.2 m), the rover still enters ground that is too steep, skips digs or runs out of time (0 of 4 runs pass). Turning on a slope makes it slide 0.1-0.2 m per radian; the position error estimate now contains that.

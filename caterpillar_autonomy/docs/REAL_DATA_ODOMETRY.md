# Odometry on the two real recordings (2026-12-25)

Tool: `tools/replay_odom.py` (`extract` once, about 15 min for the long one; `report` 1-2 min), test: `tests/test_replay_odom.py`. The recordings are read only and stay on this machine.
**Reference:** there is no ground truth. A fixed AprilTag gives true motion only for 10 pieces (2.8 m). No tape distance, no wheel counts.

## 1. What the recordings hold

| | A `20261212_114415` | B `20261216_175558` |
|---|---|---|
| Length, control steps | 409 s (90 s hole), 5001 | 1124 s, 15903 |
| What the rover did | stood, was moved a little by hand; motors never commanded | drove in a room (smooth tiles, chairs), 38 m by the camera, usually 0.02-0.23 m/s, many turns |
| Colour 1280x720 | 3043 | 11118 (about 10 per second) |
| Depth 160x120 | 3019 | 10463, 79 % of the pixels valid |
| IMU | RealSense only, nominally 200 Hz | the same; 115 per second arrived |
| Wheels | nothing | only "uncalibrated, 20 Hz": **no counts**, although the board sent them |
| Tags | none found | 621 sightings (tag 2 mostly, 517 of them under 1.5 m) |
| Rear camera, LiDAR, truth | none | none |

No hardware log in `logs/` has usable wheel counts either. `20261214_194039` has wheel angles, all zero.

## 2. Faults of the rover these data show

1. **It turned the wrong way on 2026-12-16.** All 8 long pivots went against the command, and so did the 90 longer slow turns (correlation -0.94). IMU and camera agree on the turn (x1.003), so it
   is the drive side, not the IMU sign. Over the run: turn = -1.28 x command, 0.35 s later. The settings were `swap_sides: true`, `invert_turn: false`; `config/user_overrides.yaml` still says the same.
   Forward and backward were right. This explains the `TURN_FAULT` / `RECOVER` states.
2. **2.3 x too fast:** speed = 2.32 x command, 0.40 s later (commanded 0.03 -> 0.10 m/s, -0.064 -> -0.19).
3. **The lens sits 0.24 m left of the centre of rotation** (+-0.01, 1041 pictures of pivots); `camera.y_m` says 0, the CAD model 0.16. `camera.x_m` 0.2 is right within 0.03.
   Uncorrected, a turn of 0.36 rad/s looks like 0.08 m/s of driving.
4. **Accelerometer reading a quarter of g:** in A the D435i gave 2.46 m/s2 at rest until it was reconnected (then 9.69). The gravity correction never accepted that, so roll drifted 6 deg per minute, 25 -> 42 deg
   on a rover that stood level. The log only shows "tilt 12 deg". Above 25 deg the rover would stop with "tilt too large"; whether older logs with that message have this cause is not known (they do not hold the acceleration).
5. **IMU data 0.34 s old** when used (median, 95 %: 0.46), pictures 0.10 s. The time stamps are right (offset -10 ms). Likely cause: the shared ROS executor that `brain_node.py` no longer uses for the IMU
   since 2026-12-25. UNVERIFIED on the rover.

## 3. Front camera odometry

| Recording B, 5970 pictures | depth mode | floor model, measured mount | floor model, mount as configured |
|---|---|---|---|
| Usable | **96.7 %** | 86.9 % | 73.5 % |
| - turning 0.3-0.6 rad/s | 90 % | 62 % | - |
| - turning over 0.6 rad/s (19 pictures) | 58 % | 11 % | - |
| Main reasons for failing | too few features with depth 106, no agreement 38 | too few floor points 462, no agreement 227 | the same + "too fast" 340 |
| Features (median, standing / turning 0.3-0.6) | 119 / 47 | 35 / 20 | |
| Camera way / tag way | **0.99 +- 0.05** (10 pieces, 2.8 m) | 1.06 +- 0.07 (4 pieces, 1.1 m) | no piece |
| Standing, sd per picture, forward / sideways | 2.3 / 3.5 mm | 0.3 / 1.0 mm | |
| Standing, drift per minute, forward / sideways | -15 / -28 mm | -68 / -131 mm | |

- Mount measured from the depth picture: 0.66 m high, pitch -1.0 deg (looks up slightly). Configured: 0.366 m, -10 deg.
- Turn: picture = 1.003 x IMU, scatter 0.12 deg per picture. No blur failure below 0.6 rad/s, though sharpness halves.
- Steps added up against one step over 1 s: +10 % at 0.01-0.05 m/s, +3.5 % at 0.05-0.15, +1 % above. Per second they differ by 12-19 mm (sd).
- Tag range against the depth picture: 1.01 below 1.5 m, 0.976 at 1.5-4 m. Tag position noise at 1.7 m, standing: 2-3 mm ahead, 1.4 mm sideways.
- Recording A: usable 95.6 %, but noise 14 mm per picture: only 19 features, and the false roll of fault 4 turns every 3D point.
- **On the rover the depth mode would mostly not have run:** 84 % of the pictures were more than 0.1 s newer than the newest IMU sample. The core then has no attitude and falls back to the floor model.
  19 % of the pictures also have no depth picture within 35 ms.

## 4. Fusion (`odomfuse.py`)

**Read this first:** the wheels here are SYNTHETIC (the smoothed camera way with an error put in). That tests how the fusion judges real camera answers, not how good the camera is. The core's separate wheel-spin
check (`_wheelspin`) is not part of this replay. Lens place corrected by 0.24 m; error of the way per 20 s, mean, m:

| Base | alone | + depth, IMU on time | + depth, IMU 0.34 s late (as recorded) | + floor model, IMU on time |
|---|---|---|---|---|
| commanded speed | 0.303 | **0.091** | 0.127 | 0.321 |
| wheels exact | 0 | 0.006 | 0.021 | 0.035 |
| wheels exact, `camera.y_m` = 0 | 0 | 0.048 | 0.041 | - |
| wheels +5 % | 0.022 | 0.024 | 0.030 | 0.042 |
| wheels x1.67, every other 20 s | 0.135 | 0.112 | 0.125 | 0.146 |
| wheels 0.10 m/s too fast, every other 20 s | 0.982 | 0.884 | 0.911 | 0.981 |

- **Helps** when there are no good wheels (a third of the error). **Harmless** beside good wheels, once lens and IMU timing are right.
- **Does almost nothing against slipping wheels.** Of 56 m of false way 50 m stay.
- **Late IMU = false sideways motion:** 0.26 m per 20 s with exact wheels, 0.03 m with the IMU on time.
- **Quality is too strict in turns:** at least 0.6 (needed to contradict wheels) in 88 % of the pictures when straight, 36 % at 0.05-0.15 rad/s, 7 % at 0.15-0.35, never above.
- **`creep_mps` 0.15 is the top speed:** 84 % of the driving was below it, so one camera saying "standing" is refused nearly always.

Changed settings, same data (depth, IMU on time):

| Setting | exact | x1.67 | 0.10 m/s too fast | dead wheels every other 20 s |
|---|---|---|---|---|
| today | 0.006 | 0.112 | 0.884 | 0.153 |
| `creep_mps` 0.05 | 0.006 | 0.104 | 0.346 | 0.153 |
| `creep_mps` 0.05, `quality_overrule` 0.4 | 0.016 | 0.056 | 0.177 | 0.070 |
| `creep_mps` 0.05, `quality_overrule` 0.3 | 0.021 | 0.051 | 0.109 | 0.063 |

These were tried on this one recording only, and it has no smooth-wall case like the one the strict values were made for.

## 5. IMU numbers for the simulator (D435i, robot frame, 200 Hz)

| | Value |
|---|---|
| Gyro noise per sample, x / y / z | 0.111 / 0.103 / 0.167 deg/s (0.0019 / 0.0018 / 0.0029 rad/s) |
| Gyro z, Allan deviation at 0.1 / 1 / 3 s | 0.060 / 0.015 / 0.007 deg/s |
| Gyro bias before it is learned | about 0.1 deg/s on x (roll 4.6-6.0 deg/min), 0.07 deg/s on z (4.2 deg/min); after learning under 0.01 deg/s |
| Yaw drift standing | mean 0.07 deg/min, worst 0.32 (9 spans of 7-16 s). Drift while driving: not measurable here |
| Accelerometer noise standing | 0.009 / 0.009 / 0.006 m/s2; size of g 9.68 |
| Roll / pitch standing, sd | 0.006-0.024 / 0.004-0.036 deg |
| Vibration driving, acceleration sd | 2.0 / 1.8 / 0.65 m/s2 |
| Vibration driving, gyro sd x / y | 4.7 / 6.5 deg/s |
| Shake of roll / pitch, driving (faster than 1 s) | sd 0.21 / 0.35 deg, 95 %: 0.41 / 0.71 |
| Gyro unit | rad/s (x1.001 against the yaw) |
| Gaps over 20 ms / over 0.1 s / longest | 4.7 % / 1169 / 1.74 s (link, not sensor) |

Timing, 5 / 50 / 95 %: control step 18 / 39 / 222 ms; age of picture 0 / 99 / 201 ms, depth 42 / 149 / 312 ms, IMU 98 / 338 / 460 ms.
Floor fit from one depth picture, standing: height 2 mm, pitch 0.08 deg; rms of the floor 7.7 mm.
**Not measurable:** BNO055 (no sample recorded), wheel sign, dead channels, counts per metre, wheel time offset.

## 6. Proposals (nothing changed in `autonomy/` or `config/`)

1. Rover, wheels raised: check the turn direction before anything else (self-test "Turn direction and size"); `swap_sides: true` alone turned it the wrong way on 2026-12-16.
2. `camera.y_m`: measure it (0.24 expected from the centre of rotation, CAD 0.16). Set the camera height and pitch too (0.66 m, -1 deg).
3. RealSense: |acceleration| at rest outside 9.3-10.3 m/s2 = a problem shown and a restart of the IMU stream.
4. Core: when the newest attitude is up to 0.5 s old, use it instead of dropping to the floor model; compare camera and base with the turn at the picture's own time (hold a picture until its IMU data are in).
5. `odometry.fuse.creep_mps` 0.15 -> 0.05, `quality_overrule` 0.6 -> 0.4, after the smooth-wall case (Webots easy 3) passes with them. Keep `steer: false` on the rover until 1-4 are done.
6. Recorder: keep the raw wheel counts, then drive 2 m by tape with a tag ahead. That one recording answers what is open here.
7. Simulator: `sim.noise.imu_gyro_sigma` 0.004 -> 0.003, a start bias of 0.1 deg/s, shake of 0.2 / 0.35 deg, IMU delay 0-0.34 s, camera 0.24 m off centre, speed x2.3 and 0.4 s delay as an error case.

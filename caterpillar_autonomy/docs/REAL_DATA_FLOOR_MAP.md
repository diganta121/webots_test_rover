# The floor map on real recordings (2026-12-25)

Offline only: the two hardware recordings were replayed through the unchanged `TerrainRuntime` with `tools/replay_terrain.py`. Nothing was tuned.
Both show a **glossy tiled indoor floor**. There is **no sand, no crater, no slope and no rock** in them: this says how the map treats flat ground and
furniture, nothing about the arena. Config = `robot.yaml` + profile `hardware` with the `--floor-map steer` switches, without `user_overrides.yaml`.

## 1. What the recordings contain

| | 20261212_114415 ("A") | 20261216_175558 ("B") |
|---|---|---|
| length, ticks | 409 s (with a 74 s gap), 5001 | 1124 s, 15903 |
| rover | stands, by hand moved twice; motor link never up | drives and turns among chairs, tables, a suitcase, people |
| colour 1280x720 JPEG | 3043 (7.4 / s) | 11118 (9.9 / s) |
| depth 160x120 float (fx 96.75, own intrinsics, not aligned to colour) | 3019 (7.4 / s) | 10463 (9.3 / s) |
| IMU | about 100 / s in the log, 200 Hz sample spacing in bursts | same |
| wheels, LiDAR | none | none (encoders "uncalibrated") |
| pose | useless (stands) | jumps: 153 steps > 0.15 m, one of about 10 m |

- Colour intrinsics: fx 907.5, fy 907.4, cx 649.2, cy 377.0.
- **There is no independent BNO055 / BNO085 attitude in either file.** The "fused" IMU stream carries the RealSense attitude: its roll / pitch equals
  `cam_gravity` to 0.01 deg while standing. A check of one IMU against the other is therefore not possible.
- `cam_gravity` is stamped with the monotonic clock of the rover's computer, everything else with wall time (section 5).

## 2. Camera mount (floor plane fitted in 1 / depth, one fit per picture; median [5 %..95 %])

| part | pictures | height m | pitch deg (+ down) | roll deg (+ left up) |
|---|---|---|---|---|
| A 0-90 s | 805 | 0.658 [0.657..0.660] | +1.04 [0.96..1.11] | -0.18 [-0.21..-0.14] |
| A 346-409 s | 762 | 0.656 [0.654..0.657] | +0.72 [0.64..0.80] | -0.43 [-0.47..-0.39] |
| B 0-110 s | 869 | 0.661 [0.655..0.668] | -1.03 [-1.80..-0.12] | +0.72 [0.39..0.98] |
| B 125-700 s | 2425 | 0.667 [0.655..0.688] | -1.05 [-2.08..-0.17] | +2.26 [1.53..2.72] |
| B 700-1000 s | 1847 | 0.673 [0.667..0.678] | -1.57 [-1.84..-1.07] | +2.50 [2.22..2.68] |

- **camera.z_m 0.366 (or 0.35) and pitch -10 are wrong for both days. depth.z_m 0.67 / pitch 0 is right to 1.5 cm and 1.6 deg.** One device, so
  both blocks should hold the same numbers: about 0.66 m, about +0.7..1.0 deg (12 Dec) or -1.0..-1.6 deg (16 Dec), roll up to 2.5 deg.
- The mount **moved**: about 2 deg in pitch between the two days, and about 1.6 deg in roll within B between 110 and 120 s, when the picture is
  filled by a chair (a bump is likely, not proven). It is not stiff; `depth.roll_deg` is not set anywhere.
- These are values of 12 and 16 December. `user_overrides.field.yaml` notes about 0.60 m on 22 December: measure again before use.

### Gravity and floor disagree by 1.8 deg

Floor pitch minus gravity pitch: **-1.86 deg in A (346 s on), -1.74 to -1.82 deg in B until 1000 s**; roll -0.15 to -0.4 deg. Fitted against the
heading (B, standing), the constant part is -1.99 deg and the part that turns with the rover (a real floor slope) 0.34 deg. So it belongs to the camera, not
to the floor. Likely cause: the uncalibrated D435i accelerometer (|a| reads 9.70). Not proven: a check with vertical lines in the colour pictures was too
scattered (+-1.7 deg) to say which of the two is right. Effect: a level floor is mapped as a 1.8 deg slope that turns with the rover (3 cm per metre).

## 3. The floor map on flat floor

Truth = the floor plane of each picture itself; a cell is floor when three pictures saw floor and none a thing in or beside it. Pictures without a usable
floor (72 in B 0-110 s, 950 of 1810 in B 125-480 s: a chair or a leg fills the view) have no truth and are left out, so **the crowded part is judged
only by its easier half**. A cell is 5 cm: 400 cells per m2.

| case | mount / attitude | height std cm | 5-95 % cm | easy / medium / hard % | false obstacle, crater per m2 | not filled % |
|---|---|---|---|---|---|---|
| A stands (8.6 m2) | config, as today | 2.0 | -8.3..-2.0 | 95 / 4 / 1 | 0, 0 | 62 |
| | fitted + corrected | 1.0 | -1.5..1.7 | 96 / 3 / 0 | 0, 0 | 62 |
| | camera.* with a body IMU | 17.8 | -12.6..18.4 | 25 / 70 / 4 | 0.6, 0 | 61 |
| A stands, **wrong gravity** (6.7 m2) | config, as today | 53 | -51..121 | 11 / 0 / 24 | 28 + **75 too steep** | 60 |
| B 0-110 s drives (20 m2) | config, as today | 5.9 | -7.4..4.0 | 89 / 6 / 5 | 0, 0 | 43 |
| | fitted + corrected | 5.0 | -3.3..3.5 | 99 / 1 / 0 | 0.05, 0 | 41 |
| | attitude from the floor itself | 0.9 | -1.3..1.1 | 98 / 1 / 1 | 0, 0 | 41 |
| | camera.* with a body IMU | 10.4 | -26..-2.6 | 71 / 19 / 10 | 0.15, 0 | 47 |
| B 125-480 s, crowded (8.1 m2) | config, as today | 2.5 | -0.1..7.5 | 95 / 3 / 2 | 0.25, 0 | 51 |
| | fitted + corrected | 1.8 | 4.1..9.0 | 95 / 3 / 1 | 0, 0 | 51 |
| B 700-1124 s (3.1 m2) | config, as today | 3.5 | 2.5..13.9 | 92 / 7 / 1 | 1.6, 0 | 25 |
| | fitted + corrected | 2.4 | 3.9..11.8 | 98 / 2 / 0 | 0.3, 0 | 28 |

- "Too steep" on flat floor: 0 everywhere except with the wrong gravity.
- Safety: share of pictures with a stop point 0.25-1.2 m ahead on true floor: 0.2 % / 1.3 % / 0 % in the three parts of B with today's settings, **99 % with
  the wrong gravity**.
- While gravity comes from the camera, the mount pitch cancels out and only the 1.8 deg stays. A wrong mount pitch counts in full as soon as the
  attitude comes from another IMU (the "body IMU" rows; simulated here from the camera's gravity, no such IMU was recorded).
- With `--all-pictures`, B 0-110 s gives 7.7 "false" impassable cells per m2 (6.1 obstacle, 1.7 crater). That number is an upper bound: part of it are real
  things that only the pictures without truth show.
- With the recorded pose instead of the gyro track: 3.8 cm height std, no false obstacle. Flat floor hides position errors; the smeared things
  in the pictures do not. **The position of things in the map cannot be judged with these poses.**

### Most far floor is never filled

The camera streams 640x480, the filters keep every 2nd pixel, the ROS link every 2nd again (`ros.link.depth_stride: 2`), and `terrain.stride: 2` drops
every 2nd once more: the map sees 80x60 of 640x480. Picture rows then lie more than 5 cm apart from 1.3 m on.

| `terrain.stride` | not filled A / B 0-110 s | things marked, B 0-110 s | false obstacle, crater per m2, B 0-110 s | easy %, B |
|---|---|---|---|---|
| 2 (today) | 62 % / 41 % | 7 of 13 | 0.05, 0 | 99 |
| 1 | 10 % / 8 % | 12 of 13 | 0.55, **1.55** | 91 |

Stride 1 finds nearly twice as many things but makes false craters and rough ground at 3-4 m. The cause is the fixed pattern of section 4, which the
noise model does not know. It needs a range limit or a larger noise term with it; that was not tried.

### Other things that broke

- **Something that passes the bumper stays.** A at 384 s: a person walks past 0.2-0.6 m in front of the camera; at 400 s there is still an
  obstacle at the bumper (`real_floor_standing.png`, second row). The camera sees the floor only from 1.04 m on, so no ray ever clears it.
- The ground closer than 1.04 m to the camera is never seen by a standing rover (camera nearly level).

Pictures (colour, depth, classes, truth; 8x8 m, the arrow is the rover): `img/real_floor_standing.png`, `real_floor_standing_stride1.png`,
`real_floor_wrong_gravity.png`, `real_floor_drive_today.png`, `real_floor_drive_fitted_stride1.png`, `real_floor_wrong_mount.png` (camera.* with a body IMU;
the odometry has drifted there, so the things are smeared). They show the owner's lab with readable whiteboards: look before publishing them.

## 4. Sensor statistics for the simulator

Depth on flat floor while the rover stands (medians over 22 parts of A and up to 28 of B, 160x120 picture, z = depth):

| z m | flicker of one pixel, std m (A / B) | fixed pattern, std m (A / B) | height error of one picture, std m (A / B) |
|---|---|---|---|
| 1.0 | 0.004 / 0.005 | 0.007 / 0.005 | 0.005 / 0.005 |
| 1.4 | 0.008 / 0.008 | 0.011 / 0.013 | 0.007 / 0.007 |
| 1.8 | 0.016 / 0.013 | 0.026 / 0.027 | 0.011 / 0.012 |
| 2.2 | 0.028 / 0.021 | 0.038 / 0.061 | 0.015 / 0.020 |
| 2.6 | 0.038 / 0.037 | 0.057 / 0.097 | 0.018 / 0.027 |
| 3.0 | 0.052 / 0.064 | 0.128 / 0.125 | 0.031 / 0.032 |
| 3.8 | 0.091 / 0.054 | 0.270 / 0.227 | 0.053 / 0.042 |

- Flicker: about 0.005 z^2 (0.08-0.12 px of disparity). The map's `0.001 + 0.0055 z^2` fits it.
- **Fixed pattern: 1-2 x the flicker up to 2.2 m, 1.5-2.5 x at 2.6-3 m, about 0.007 z^2 rising to 0.014 z^2.** It is the same in every picture of a standing rover, so
  averaging does not remove it, and neither the map nor its Kalman variance knows it. Beyond 3 m the edges of furniture add to it.
- Missing pixels on floor: 0.1-0.15 % at 1-2.5 m, 0.24 % at 3 m, 3-4 % at 3.5-4 m (A). B 1-2 % at 1-2 m, 7 % at 3 m, 10 % at 4 m, including the shadows of
  things. The left 8 columns of 160 are blind (64-72 %). Points clearly below the floor (reflections): < 0.02 % to 2.5 m, 0.1 % at 3 m, up to 0.9 % at 4 m.

Attitude (RealSense, quiet windows: A 18 s, B 217 s):

| | value |
|---|---|
| gyro noise per sample (5 ms) | 0.002, 0.002, 0.004 rad/s |
| accelerometer noise per sample | 0.02, 0.02, 0.01 m/s2 |
| pitch / roll in one quiet window | std 0.02 / 0.01 deg, peak to peak 0.1 / 0.08 deg |
| heading drift while standing | A **-4.1 deg/min** (a constant -0.068 deg/s: the bias was not learned), B 0.0 (-0.5..+0.2) deg/min |
| attitude error while moving, against the floor | pitch 0.46, roll 0.61 deg (robust std); 95 %: 0.86 / 1.12 deg; 99 %: 1.15 / 1.38 deg |
| ... how long it lasts (pitch, standing and moving) | correlation 0.8 at 0.5 s, 0.6 at 2 s, 0.4 at 5 s: a slow wander, not white noise |

The moving error includes the floor's own slope (0.3 deg) and the slow movement of the mount.

Times (median, 95 %):

| | A | B |
|---|---|---|
| depth picture age at the tick | 0.14, 0.34 s | 0.15, 0.31 s |
| colour picture age | 0.11, 0.23 s | 0.10, 0.20 s |
| gravity age | 0.015, 0.08 s | 0.01, 0.13 s |
| gravity newer than the depth picture | 0.13, 0.30 s | 0.14, 0.28 s |
| tick length | 0.02, 0.22 s | 0.04, 0.22 s |

Stamps against the gyro while turning (picture shift between frames, B): colour +0.02 s, depth +0.03 s late, +-0.01 s between parts. The stamps are good.
What is not: `attitude_for` pairs a depth picture with the newest attitude. In B that costs 0.04 deg median, 0.6 deg at 95 %, 1.0 deg at 99 % in pitch.

## 5. Faults found in the code (1 - 3 fixed since, see section 7)

1. **Wrong gravity was believed.** In A, up to the restart at about 340 s, the accelerometer read |a| = 2.45 m/s2 (a quarter of g) and the gravity direction was
   24 deg off, growing to 41 deg, on a level rover. The live log shows "tilt 12 deg" from it. `ImuFusion` (adapters/realsense.py) rejects such readings
   (`g_ref` starts at 9.81), so the attitude then runs on the gyro alone and drifts, but it is still handed out as good (gyro calibration 3) and nothing
   reports it. That the first 24 deg came from the same drift is likely, not shown. The floor map turns it into a wall of "too steep".
2. **`cam_gravity` never reaches the map on the ROS path.** `base_node` shifts only the time of the state message, not the one inside `aux.cam_gravity`;
   `attitude_for` then sees it 1.8e9 s old, drops it (`max_age_s` 0.5) and falls back to the IMU sample. Found in the recordings and still so in today's source.
3. `attitude_for` uses the newest attitude instead of the one at the time of the picture (section 4).
4. In B the host and the brain used different mount pitches (IMU attitude computed with 0, `depth.pitch_deg` -1.09 in the brain's config).

## 6. Proposals, most useful first

1. When |a| stays away from 9.8 (+- 0.5) for some seconds, stop giving out the attitude: no map, a problem in the health panel. This must exist before `--floor-map steer` on the rover.
2. Compare gravity with the fitted floor at the start (rover on flat ground) and store the difference (here -1.8 / -0.2 deg) as a correction; warn above 3 deg.
3. Shift `aux.cam_gravity[0]` with the epoch offset, and take the attitude at the time of the depth picture.
4. One mount for `camera` and `depth`, with roll. Measure it again; fix the bracket mechanically.
5. `terrain.stride: 1` when the depth picture is already 160 wide, together with a fixed-pattern term (about 0.01 z^2, not lowered by averaging) or
   `max_range_m` 3. Check with this tool: the false craters must go away and 12 of 13 things must stay.
6. Forget cells in the blind zone that were seen only once or twice, or that nothing confirmed for some seconds.
7. Simulator: flicker 0.005 z^2, a fixed pattern of 0.007-0.014 z^2 that stays with the picture, attitude wander 0.5 deg with a time constant of 2-5 s, constant pitch error
   1.8 deg, depth 0.15 s old, left 5 % of the picture blind, 160x120 pixels.
8. Record on sand with a crater and a rock, `terrain.*` as it will run, both IMUs, encoders calibrated: only that can test the crater and slope classes.

## 7. After the fixes (2026-12-25, proposals 1, 2, 3, 4 and 6)

`terrain/attitude.py` (which attitude, of which moment, may it be believed, floor offset), `forget_unconfirmed` in `terrain/elevation.py`, one camera mount
(`realsense_mount`, `config.one_mount`), times in `aux` on ROS time. Same recordings, same truth. Before = mount 0.67 / 0, newest attitude, nothing forgotten.
After = the recorded samples go through the new code with today's config. **Offline only: not run on the rover.**

| case | height std cm | easy % | false obstacle + crater + too steep per m2 | false stop pictures % |
|---|---|---|---|---|
| A 0-60 s, wrong gravity | 44 -> **1.0** | 9 -> 98 | 111 -> **0** | 99 -> **0** |
| A from 345 s, standing | 2.0 -> 2.0 | 96 -> 93 | 0 -> 0.35 (3 cells) | 0 -> 0 |
| ... ground known to be level (`--level`) | -> **1.0** | -> 94 | -> 0.35 (3 cells) | -> 0 |
| B 0-110 s | 3.8 -> 3.9 | 90 -> 92 | 0.25 -> 0 | 0.2 -> 0 |
| B 125-480 s, crowded | 2.6 -> 2.6 | 93 -> 97 | 0.12 -> 0.10 | 0.8 -> 0.35 |
| B from 700 s | 3.6 -> 7.8 (one cell 2.2 m high; without outliers 2.6 -> 2.8) | 90 -> 89 | 1.3 -> 0.56 | 0 -> 0 |
| ... ground known to be level (`--level`) | -> 2.8 | -> 99 | -> 0 | -> 0 |

- **Gate**: the wrong gravity is refused from the first picture and named in the health panel; the floor plane of the pictures takes over. With that switched off
  too (`terrain.attitude.plane: false`) the map stays empty and the rover holds (when the map steers). No false alarm in the 19 minutes of B. The first version (median of
  |a|) gave false alarms: shaking makes |a| read up to 11.3 on a good sensor, so now it is the length of the mean vector.
- **Floor offset**: found as +1.79 deg (A) and +1.92 deg (B from 700 s) pitch. In the plain replay it is **not learned**: no tags give the start zone there, and
  the rover never stood at two headings 60 deg apart within its first 3 m. `--level` tells the tool that the ground is level. On the rover it needs the start tags or a turn
  on the spot with 3 s of standing before and after. Without it the height spread on level floor stays as it was before.
- **Blind zone**: the person at 384 s is gone after 3 s. Things lost by it: 2 of 8 in A, 1 of 24 in B 125-480 s, all three seen by only 3 pictures (0.4 s). No thing
  seen for longer was lost.
- The far floor is still not filled (proposal 5 was not done).

## Repeat

    python tools/replay_terrain.py recordings/20261216_175558_hardware_stage6 --t0 125 --t1 700 --fit-only
    python tools/replay_terrain.py recordings/20261216_175558_hardware_stage6 --t1 110 --mount fitted --att corrected --pics 30,60 --out x.png
    python tools/replay_terrain.py REC --mount z=0.67,pitch=0,roll=0,x=0 --att live --set terrain.blind.looks=0     # section 7, before
    python tools/replay_terrain.py REC --mount config --att code [--level]                                         # section 7, after

Tests: `python -m unittest tests.test_replay_terrain`. The statistics of section 4 came from throw-away scripts, not from this tool.

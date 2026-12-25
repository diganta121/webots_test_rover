# Odometry drift per 10 m (kinematic simulator, 2 seeds, no tag fixes; UNVERIFIED on the rover)

Error = distance between the source's own dead-reckoning track (or the filter) and the simulator truth after the drive; mean over seeds.
`pos_std` is what the filter claims at the end: it must not be far below the filter's error.

| inputs | cmd track (m) | imu track (m) | enc track (m) | ekf error (m) | ekf yaw (deg) | pos_std claimed (m) | source at the end |
|---|---|---|---|---|---|---|---|
| stage 1: camera only (no IMU, no wheels) | 1.75 | n/a | n/a | 1.72 | 115.18 | 1.08 | cmd |
| stage 2: + IMU | 0.93 | 1.15 | n/a | 1.15 | 0.95 | 1.71 | imu |
| stage 3: + wheel encoders | 0.77 | 0.55 | 1.18 | 0.04 | 0.95 | 0.33 | enc |

## Reading the table (2026-12-24)
- Commanded speed alone drifts about 0.17 m per metre here (1.75 m over 10 m); `odometry.drift_rel.cmd` is 0.20, so the filter now claims 1.08 m instead of the old ~0.2 m (REGR-C). Stage 1 has no heading source: the 115 deg yaw error is real, which is why the stage 1 rover must not drive near walls.
- With the IMU the position error is 1.15 m and the filter claims 1.71 m (conservative on purpose: `odometry.drift_rel.imu` 0.06 plus the IMU scale 1.5).
- With wheel encoders the filter is at 0.04 m; the raw `enc` track (1.18 m) is the wheels WITHOUT the skid correction the filter applies in turns, so it is not what the pose uses.
- The sim has no sand: real numbers will be worse. Re-measure on the rover (10 m tape drive) and set `odometry.drift_rel.*`.
- One Webots confirmation run of this table: NOT done (needs about 4 GB free RAM and the owner's go).
Rerun: `python tools/odom_drift.py --seeds 3 --out docs/ODOMETRY_DRIFT.md`.

## Webots confirmation (2026-12-24, from the zone runs, not a dedicated drift run)
With tags in the start zone only, the core's pose (wheels + IMU + filter, tag fixes at the start) stayed within **0.42 m** of the simulator truth over 98 m driven in `easy2:9x5` (distance error 0.9 %) and within **0.55 m** in `easy3:9x5` (distance error 7.6 %, mostly pivots and back-offs counted as |ds|). That is the filter with wheel encoders (Webots has them), i.e. the stage 3 row of the table. Sources with an input removed (IMU only, commanded only) were NOT run in Webots: UNVERIFIED there.

## Webots, wheel encoders REMOVED (2026-12-24, `easy:9x5` seed 1, `--overrides {"features":{"encoders":false}}`, visible, brain world ok)
Odometry then comes from the IMU speed (stage 2 behaviour) plus camera VO where fresh, with tag fixes at the start only. Result: mission **DONE at 679.0 s, 8 of 8 digs** (errors 0.098-0.403 m), 4 dumps, no lethal entry; the ONLY failed check is the odometry distance: **7.9 % off** (with encoders in the same world and seed: 1.3 %). pos_err_max 0.73 m, yaw_err_max 3.9 deg, align mean 0.144 max 0.724, dist err 7.9 %, state DONE t 679.0, fails ['distance 7.9 % off']. So losing the wheels costs distance accuracy but this easy world is still finished: one seed, easy terrain, UNVERIFIED on sand. IMU-only-without-camera and commanded-only were not run in Webots.

## Between tag sightings in the realistic Webots runs (2026-12-25)
`python tools/drift_split.py <run log>`: only steps without a tag fix; error that grew per stretch without a tag (easy 3: 23-86 s), mean, m. The parts are vectors, they can cancel.

| easy 3, switch | grown | heading | distance | sideways |
|---|---|---|---|---|
| none (acrylic) | 0.11 | 0.00 | 0.12 | 0.04 |
| depth | 0.12 | 0.00 | 0.08 | 0.06 |
| imu | 0.16 | 0.03 | 0.06 | 0.11 |
| mount | 0.09 | 0.01 | 0.07 | 0.07 |
| slip | 0.04 (it cancels out and back; way 5-8 % too long) | 0.01 | 0.05 | 0.03 |
| start | 0.07 | 0.01 | 0.03 | 0.07 |
| time | 0.14 | 0.01 | 0.11 | 0.14 |
| **all** | **0.39** | 0.10 | **0.27** | 0.18 |
| medium, all (473 s without a tag) | 0.52 | **0.52** | 0.34 | 0.15 |

**Cause of the distance part:** the wheels counted 17-21 % too much, the front camera with depth was right (0.99-1.02 x the truth), but a difference below `agree_tol` (15 %) was given to the wheels,
and noisy depth kept the camera's quality below `quality_overrule`. **Fix:** `OdomFuse._slips`: when the depth camera measured clearly less way than the wheels over the last `slip_way_m` (0.6 m), in both
halves of it, the camera is followed. Never the other way round: wheels that slip count too much, not too little. `slip_way_m: 1.0e+9` switches it off.

Way error without tags, all 12 logged runs rebuilt from their samples (about 4 per second: an approximation):

| | wheels | before | after |
|---|---|---|---|
| easy 3, all | +16.7 % | +13.5 % | +3.3 % |
| medium, all | +20.8 % | +15.7 % | +4.4 % |
| easy 3, slip | +16.5 % | +7.4 % | -0.7 % |
| mean error per 20 s, all 12 runs | 0.144 m | 0.095 m | 0.051 m |

Worse: easy 3 depth, 0.033 -> 0.055 m per 20 s. Real recording B with synthetic wheels (IMU late, as recorded), m per 20 s: wheels 0.10 m/s too fast 0.911 -> 0.174, x1.67 0.124 -> 0.099,
exact wheels 0.021 -> 0.042, 8 % too much 0.038 -> 0.072.
Risk: a camera that itself reads more than about 6 % too little is now followed. Kinematic simulator with the colour picture tilted 2 deg against the depth picture (camera 0.87 x): error at the end 0.15 -> 0.57 m.
Driven once in Webots (easy 3, all, seed 2; steps without a tag fix): signed way of the pose +1.8 % (old code, same case, +5.9 %; wheels +20 %). The score still said 19 % too long:
`dist_total` added every correction back and forth as way (3 m while standing). It now counts a move against the last direction only when it is longer than `odometry.way_min_m` (5 cm):
way of the logged pose +9.8 -> +3.2 % (4 samples per second); the new count itself is NOT driven in Webots yet. On the rover the fusion still only measures (`steer: false`).

`odometry.fuse.late_imu` (OFF): IMU data used by their time stamps. On recording B it takes false sideways motion from 0.26 to 0.03 m per 20 s; a levelling attitude 0.34 s old costs 6-9 mm per picture, the flat-floor
model used today instead 30-36 mm. Not driven yet.

## Wedged with turning wheels (Webots medium, realistic, 2026-12-25, t = 350-612 s)
The rover stood within 3 cm, the wheels counted 11.5 m, the position went 0.7-0.8 m off. The front camera did NOT say "standing": it gave no answer (`only 4-12 features with depth`, 14 needed; the
logged speed 0.0 is only the value of a failed answer). So nothing spoke against the wheels.
**Now** `GroundVO._standing` compares the picture with one up to 5 s older, without depth: strong corners all over the picture, none has moved against the others, and the way the wheels count would have moved them.
Then the wheels do not move the position (`vo.still_check`). Dark, blurred, plain, frozen pictures or the rover's own arm in view give no such answer: the wheels go on counting.
Real recording B (5970 pictures): an answer in 94 % of the standing pictures, 2620 answers, none of them while the rover had driven more than the answer allows for; none on darkened, blurred or plain copies.
The same with every depth answer taken out and wheels (synthetic) that turn 0.07 m/s too fast half of the time: false way while standing 17.2 -> 3.2 m; exact wheels stay within 3 mm per 20 s.
About 10 ms more per picture in the vision worker (not while it is seen to drive). NOT driven in Webots with it; the pictures of the wedged run were not saved, so whether its view is good enough is not known.

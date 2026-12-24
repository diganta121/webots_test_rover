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

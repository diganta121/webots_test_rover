# Odometry from both cameras, wheels and LiDAR (2026-12-24, owner request)

1. **Rear camera**: colour only, no depth. The host computes floor visual odometry (`GroundVO`, mount from `camera_rear`) beside the tag search and sends numbers: `aux["rear_vo"]`.
2. **Front camera**: the same `GroundVO` in the core's vision worker. In the Webots runs until now it was off: distance came from the wheels alone.
3. **LiDAR** (when the feature is on): motion between scans by point-to-line ICP against a keyframe scan (`LidarOdom`). `slam.ScanMatcher` needs an occupancy field per scan: too slow for this.
4. **Fusion** (`autonomy/odomfuse.py`): a small EKF beside the wheels / IMU / commanded speed ("base"). State: distance factor of the base (slip), extra forward speed
   the base does not see (dead wheel, sliding), sideways speed (side slope), turn-rate correction (used only without an IMU).
5. Every source measures a displacement over ITS interval `[t_prev, t]` and is compared with the base over the SAME interval (ring buffer). A changed factor is applied
   again from the start of that interval, so nothing is counted twice and a late picture still corrects the distance.
6. The heading stays the IMU's: the floor motion is solved again with the IMU turn, so a small picture rotation error does not become sideways motion.
7. Trust: sigma from inliers, chi-square gate; a source that keeps disagreeing with the others is dropped and named; an unmeasured mount (`verified: false`) must agree with the base first.
8. No floor texture: the source gives nothing, the base goes on alone, logged once.
9. Sideways motion goes into the pose filter: `predict(ds, dth, noise, dt, dl)` on PoseEKF, PoseUKF, PosePF, FilterBank.
10. `ekf.kind: auto`: EKF without a LiDAR, UKF with one. `ekf` / `ukf` still force one.
11. Master switch `vo.use_for_odometry`; `odometry.fuse.steer` lets the FUSION move the pose. Simulators: both on. Hardware: `steer: false`, it measures and shows only
    (the older front-camera path is unchanged there). UNVERIFIED on the rover.
12. Dashboard: rear camera card, its picture also under ROS (`aux["rear_jpg"]`, 320 px, 2 Hz), both speeds and the source in use.
13. Tests: `tests/test_odom_fusion.py`; drift table: `tools/odom_drift.py --fusion`.
14. Limits: the floor model is flat below the rover (hill crests give a few per cent error); with exactly two sources that disagree, the one nearer to the base wins.

## Measured (kinematic simulator, flat textured floor, 8 m with 90 deg turns, 2 seeds, no tag or wall fixes; UNVERIFIED in Webots and on the rover)
Error of the pose filter in metres, mean (max). Command: `python tools/odom_drift.py --fusion --seeds 2 --metres 8 [--slip 0.3 | --dead]`

| Sources | wheels fine | wheels count 30 % too much | encoders dead for the second half |
|---|---|---|---|
| wheels + IMU | 0.06 (0.08) | 0.78 (0.92) | 2.96 (3.17) |
| + front camera | 0.04 (0.04) | 0.04 (0.04) | 0.04 (0.04) |
| + rear camera | 0.04 (0.04) | 0.03 (0.03) | 0.11 (0.17) |
| + both cameras | 0.04 (0.04) | 0.04 (0.04) | 0.03 (0.03) |
| + both cameras + LiDAR (UKF) | 0.04 (0.04) | 0.03 (0.04) | not measured |

## Correction 2026-12-25: hills
First Webots run with the fusion (medium): position error up to 0.98 m, wheels alone 0.05-0.15 m. Cause: the flat-floor model. With the lens 0.6 m up, 1 deg of pitch between two
pictures looks like 1 cm of driving, and rising ground stretches distances. Now:
- **Front camera**: every feature gets its 3D point from the depth picture of the same moment, turned level with the IMU attitude (`GroundVO.update(..., depth, att)`).
- **Floor model** (rear camera; front without depth): only below `level_deg` (4) of tilt, with steady tilt, and where the floor map knows level ground; its sigma grows with tilt.
- **Wheels first**: a source within `agree_tol` (15 %) of sound wheels only confirms them. It corrects after 10 cm of lasting difference. Depth must have agreed with the wheels
  on that kind of ground (level / slope) before; one floor picture alone never overrules sound wheels, two that agree do. The slip factor is capped at 1.15 for sound wheels.
- **CPU**: fusion step 1.46 -> 0.29 ms mean, p95 1.2-1.6 ms (simulator, laptop, low priority); picture work in the vision worker, at most `vo.max_hz` (10).

Per picture on `medium` (rendered 640x480, simulator), measured / true distance: floor model 0.09-0.72 on slopes, depth 0.93-1.02.
Pose filter on `medium`, 60 s of driving, 1 seed, no tag or wall fixes (`python tools/odom_drift.py --hills [--slip 0.4]`), error at the end / largest, m:

| Odometry | wheels fine | wheels spin 40 % too much from 15 to 35 s |
|---|---|---|
| wheels + IMU | 0.05 / 0.07 | 1.57 / 1.60 |
| old fusion (floor model) | 1.89 / 1.89 | 1.94 / 1.97 |
| new fusion | 0.13 / 0.15 | 0.15 / 0.15 |

Not solved: slip from the very first metre (depth cannot prove itself, the wheels win); slip below 15 %. The Webots recording could not be replayed: its pictures are 106x60 px and
the file is damaged. UNVERIFIED in Webots and on the rover.

## Quality of one answer (2026-12-25, after Webots easy 3, t = 372-389)
Creeping and turning in front of the smooth wall, the front camera had 34-53 features instead of about 100, measured x0.49 and pulled the position 14 cm off sound wheels. Now each answer
has a quality 0..1: feature count against what this camera usually has, parts of the picture covered, spread across the main direction, residuals, turn rate. It widens sigma; below
`quality_min` the answer is "not usable here"; to contradict sound wheels it must average `quality_overrule` (0.6). Below `creep_mps` (0.15) one source alone that says "standing" does not win.
Status per source: `inl`, `sigma_mm`, `quality`.
`medium`, simulator, 1 seed, error at the end / largest: wheels fine 0.05 / 0.07 m (wheels alone 0.05 / 0.07; before this change 0.13 / 0.15); wheels +40 % from 15 to 35 s: 0.26 / 0.27 m
(wheels alone 1.57; before this change 0.15 / 0.15: slip is taken over a little later). UNVERIFIED in Webots and on the rover.

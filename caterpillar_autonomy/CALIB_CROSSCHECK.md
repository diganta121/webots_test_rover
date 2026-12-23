# Calibration cross-check (v9 CALIB, 2026-12-07)

Owner request: "check all the calibration stuff working as intended and crosscheck my temporarily adjusting the stuff like cam pos and focal length and
review how well it is getting it right". This page is the answer, in plain words. Everything here was measured on the CURRENT code of branch `v9/calib`
(it contains the v8 depth / prune / stall changes and the v9 work) in the kinematic simulator; the Webots part is in its own section with what ran
and what did not. **Nothing here was measured on the real rover**; the last section lists what only the rover can tell.

## The short version

1. **Every calibration that has a truth check still passes**, with one old known exception (`imu_mount`, 9.7 deg instead of the 5 deg target; the
   existing test allows 8 and is known flaky). 14 of 15 simulator checks PASS (table below).
2. **The mis-set camera test (new, `tools/calib_sweep.py`, 41 cases):**
   * **Focal length: found every time**, error 0.24 % for a start 5 % or 15 % off in either direction. **But only if the printed tag size is right.** The
     step solves "pixels = focal x tag size / distance": a tag size that is 5 % off gives a focal length 5 % off (tag distances still look right, floor
     distances, bearings and visual odometry do not). Measure the tag with a ruler.
   * **Yaw: found every time**, residual 0.04 deg (start 3 deg off).
   * **Height / pitch / forward offset from the tag board (`cam_mount`): the answer does not depend on where you start, but it is only good to about
     +-0.3 deg and +-8 mm in the simulator, and worse for a camera tilted down 10 deg (+1.3 deg, +4 cm height, -4 cm forward).** Height, pitch and forward
     position trade off against each other when the board is straight ahead at 1.5 m. Tag positions barely care (the error stays under 1 cm); **distances to
     things on the floor care a lot**: 0.27 deg of pitch at a camera height of 0.2 m is about 10 % at 5 m.
   * **The depth camera's floor plane (`depth_floor`) gets height and pitch exactly in the simulator** (0 mm, 0.01 deg). Using its answer as the camera
     height / pitch took the 5 m floor-distance error from +9 % to under 1 %. It is the best measurement of the camera tilt the stack has, provided the depth
     and colour cameras share the mount (the RealSense has both in one module; the offset between them is assumed small and was NOT verified).
   * **Weak or blind:** the forward offset `camera.x_m` is measured but never written (stays wrong by the full 5 cm); a shifted principal point (the lens
     centre not in the image centre) in x turns into a fake camera yaw (10 px = 1 deg) and in y into a fake height (10 px = 3 cm) and 80 % floor-distance error at
     5 m, and only the chessboard step can see it, with a warning threshold (3 % of the width = 19 px) that is too loose for this; **`vo_scale` cannot tell height
     from pitch**: 3 deg of pitch error produced a "set `camera.z_m` to 1.19 m" proposal.
3. **One real bug found and fixed** (test first): the YOLO ground projector ignored `camera.yaw_deg`, so a camera really yawed by 3 deg put every rock and
   person 3 deg to the side (27 cm at 5 m) even after the yaw calibration. One small honesty fix: `cam_focal` now says when the tag size was not measured.
   Everything else is listed under "Findings" and in `TODO.md`.

## How the sweep works (so you can trust the table, or not)

`python tools/calib_sweep.py --list | --groups single combined truth vo all | --cases NAME ... | --no-tour` (levels in `tools/calib_sweep.yaml`).
The simulator RENDERS a true camera (height 0.199 m, forward 0, pitch 0, yaw 0, hfov 1.04 rad: the Webots profile). The stack's config is TOLD
`truth + error` ("a temporarily wrong setting"). The self-test steps then run with scripted answers that are the simulator's truth (tape distances),
in the rover's order: **`cam_focal` -> `cam_mount` (a tag board built from `calib_pattern`, 1.5 m ahead) -> `cam_yaw` -> `depth_floor`** (`vo_scale` in
its own runs). The settings the steps write are compared with the truth. Before and after, three consequences are measured:

* **tag position** in the robot frame (what the pose filter is fed), three views (2 m, 4 m, 3 m and 0.5 m to the side), against the simulator's truth;
* **floor distance**: a floor point 1.5 / 3 / 5 m ahead is seen by the TRUE camera and back-projected by the stack's own ground projector (the code
  YOLO rocks, craters and people use);
* **a short mission** (drive to the stand-off of tag 1, then tag 2; two simulator seeds): mean pose-estimate error and the stand-off error, with the
  wrong camera, with the recovered camera, and with a perfect camera ("ideal"). This measure is noisy (the same ideal camera gives 0.17 m +- 0.06 m
  between settings): only big differences mean something (focal +-15 %, the combined cases).

Errors are always **config minus truth**. Residual = recovered setting minus truth. "recovered" = inside the tolerance in `calib_sweep.yaml`.
Results: `calib_lab_out/sweep_baseline.md` / `.json` (every number, including each step's message).

**What the simulator cannot express** (say so, do not guess): lens distortion (the Webots lab covers it, `CALIB_LAB.md`), a rolled camera (the stack does
not model roll either), rolling shutter, motion blur, sunlight on the depth sensor, real depth noise at 3-5 m, the colour / depth baseline of a RealSense
(1.5 cm) and its separate intrinsics. Simulator image noise is small (blur 0.8 px, noise 3 grey levels): real tag corner noise is larger, so every
"+-" below is a best case.

## 1. Inventory: every calibration / self-test step, what it measures, how it is run, and whether it has a truth check

The self-test page has 32 steps and the Tools tab 8 auto-tune experiments (`autonomy/selftest.py`, `autonomy/autotune.py`). Bold = camera calibrations
(the ones the owner asked about).

| # | Step / experiment (id) | What it measures | Config key(s) it writes | How it is run on the rover | Truth check that exists today |
|---|---|---|---|---|---|
| 1 | Connections (`links`), Receiver / CH5 (`rc`), Mechanism board (`mechanism`) | board and stream presence, CH5 switch | none | Self-test, no motion | none needed (boolean checks); `rc` / `mechanism` only exercised in Webots `--all-steps` (skipped/warn) |
| 2 | LiDAR bandwidth (`bandwidth`), LiDAR rate (`lidar_rate`) | bytes/s vs link, scans/s, points, coverage | none (thresholds in `calibration.*`) | Self-test, rover still, 3 s | `tests/test_selftest_v8.py`; Webots `--all-steps` |
| 3 | LiDAR axes (`lidar_axes`) | LiDAR yaw and mirror from one object in front / left | `lidar.yaw_deg`, `lidar.mirror` | Self-test, one object at 0.5-1.5 m, ~40 s | **none** (simulator and Webots skip it: "the LiDAR frame is defined by the world file") |
| 4 | Camera / LiDAR alignment (`cam_lidar`) | LiDAR yaw from a tag pole seen by both sensors | `lidar.yaw_deg` | Self-test, tag with a pole at LiDAR height, 6 s | `sim_calib_check` (5 deg -> -4.95), `tests/test_tools.py`; Webots skips (no pole) |
| 5 | Self-detection mask (`selfmask`) | which LiDAR / depth returns are the rover's own parts | `selfmask.mask` (file) | Self-test, nothing within 1.2 m, 6 s (+ pivot 10 s) | `tests/test_selfmask.py`, `test_selftest_v8.py` (simulated parts); never a real arm |
| 6 | IMU stream (`imu`), BNO055 board (`imu_board`), BNO055 calibration (`imu_cal`) | rate, noise, flags | none | Self-test, still; `imu_cal` ~40 s of hand tilting | `imu` in Webots; `imu_board` / `imu_cal` skipped in both simulators |
| 7 | IMU mounting (`imu_mount`) | IMU rotation on the rover | `imu.mount_matrix` | Self-test, rest + short push, 6-15 s | `sim_calib_check`: **FAIL 9.7 deg vs 5 deg target** (known, 8-10 deg); `tests/test_tools.py` (limit 8, flaky) |
| 8 | IMU turn direction (`imu_axes`) | yaw sign by hand | `imu.yaw_sign` | Self-test, turn by hand CCW | none (by hand; Webots skips) |
| 9 | Gyro units (`gyro_scale`) | rad/s vs deg/s | `imu.gyro_scale` | Self-test, left ~60 deg | `sim_calib_check` (exact), `test_tools.py` |
| 10 | IMU drift (`imu_drift`) | still yaw drift | `imu.yaw_drift_deg_per_min` | Self-test, still 20 s | `sim_calib_check` (3.0 -> 3.0), `test_selftest_v8.py` |
| 11 | IMU comparison (`imu_compare`) | two IMUs: noise, bias, scale | `imu.fusion.noise_prior.*` | Self-test, still 20 s + 90 deg by hand | `tests/test_imu_fusion.py` (simulated second IMU) |
| 12 | Camera and tag scale (`camera`) | fps, sharpness, one tag range vs tape | `camera.hfov_rad` or `vision.tag_size_m` (asks) | Self-test, tag + tape, 10 s | `sim_calib_check`, Webots (1.35 %) |
| 13 | **Camera focal length (`cam_focal`)** | focal length from a tag at 3 tape distances | `camera.hfov_rad`, `vision.tag_size_m` (if you typed a measured size) | Self-test, ~5 min, tag + tape + ruler | `sim_calib_check`, Webots, `test_camera_model.py`, **`calib_sweep`** |
| 14 | **Camera intrinsics, chessboard (`cam_intrinsics`)** | lens model (fx, fy, cx, cy, distortion) | `camera.calibration_file`, `camera.hfov_rad` | Self-test, ~20 board views, 2-5 min | `calib_lab.py` in Webots only (clean world: fx 0.1 %, lens_tilt world: WARN on cy). Not in either simulator |
| 15 | **Camera mount from a tag pattern (`cam_mount`)** | camera pitch, yaw, height (x / y reported) by one PnP over 6 tags | `camera.pitch_deg`, `camera.yaw_deg`, `camera.z_m` | Self-test, board 1.5 m ahead, ~1 min after the board is built | `calib_lab.py` in Webots (0.06 deg / 1 mm), `tests/test_extrinsics.py` (synthetic), **`calib_sweep`** |
| 16 | **Camera yaw (`cam_yaw`)** | bearing of a tag on the centre line | `camera.yaw_deg` | Self-test, tag on the centre line 1.5-3 m, 30 s | `sim_calib_check` (4 -> 4.01), Webots (4.03), **`calib_sweep`** |
| 17 | **Depth floor (`depth_floor`)** | floor plane from the depth image: camera height and pitch | `depth.z_m`, `depth.pitch_deg` | Self-test, open floor, 3 s | `tests/test_tools.py` (default mount only), Webots 4 mm; **`calib_sweep`** (first run with a wrong mount) |
| 18 | Depth marker (`depth_tag`) | tag range from picture vs depth: tag size / focal / depth scale | `tagdepth.depth_scale` | Self-test, tag 1-3 m, 5-14 s | `tests/test_selftest_v8.py`, `tests/test_tagdepth.py` (simulated boards) |
| 19 | Pose filter calibration (`filter_cal`) | tag-fix scatter = measurement noise | `ekf.tag_sigma_pos0`, `ekf.tag_sigma_yaw0` | Self-test, rover still 10 s at 1.5-3 m from a tag | `tests/test_filters.py` |
| 20 | YOLO ground projection (`yolo_cal`) | `camera.pitch_deg` from one rock at a measured distance | `camera.pitch_deg` | Self-test, one rock, 30 s, needs a rock model | **none** (needs YOLO weights; `tools/vision_accuracy.py --photo` checks the projection by hand) |
| 21 | VO scale (`vo_check`) / VO vs tag range (`vo_scale`) | VO distance vs reference / tag range change | `camera.z_m`, `vo.scale` | Self-test, drives 0.6 / 1.5 m, textured floor | `sim_calib_check` (`vo_scale` one case), **`calib_sweep`** (vo group) |
| 22 | Motors (`motors`), Encoders (`encoders`), Watchdog (`watchdog`) | wheel side / sign, counts, command timeout | `hardware.swap_sides / invert_*`, `encoders.*` | Self-test, **wheels raised** | `tests/test_encoders_hw.py`, `test_watchdog.py`; need the rover for the real answer |
| 23 | **Turn direction and size (`turn_check`)** | turn sign, IMU / gyro size, stop lag, command-model turn gain | `hardware.invert_turn`, `imu.yaw_sign`, `imu.yaw_scale`, `imu.gyro_scale`, `search.turn_stop_lag_s`, `cmd_model.w_gain` | Self-test, 1 m of free floor, 40 s | `sim_calib_check` (sign, x0.5, x2), Webots (+-86 deg), `test_turns.py` |
| 24 | Search-turn PWM (`turn_cal`) | PWM that starts a pivot | `search.turn_pwm`, `search.turn_rate_rad_s` | Self-test, floor, 40 s | none (skipped in both simulators: needs the motor board) |
| 25 | Auto-tune: `cmd_model`, `latency` | v / w gains of the command model; camera latency | `cmd_model.*`, `camera.latency_s`, `cmd_model.lag_s` | Tools tab, 1.4 m + 70 deg / 100 deg | `sim_calib_check` (v_gain 0.945 vs 1.0, w_gain exact, latency exact), `test_turns.py` budgets |
| 26 | Auto-tune: `turn_sweep`, `heading_pid`, `ramps`, `approach`, `deadband`, `straight` | controller / actuator settings | `search.*`, `approach.k_w / kd_w`, `safety.accel_mps2`, `hardware.pwm_min`, `hardware.trim_right` | Tools tab | motion budgets only (`test_turns.py::TunerBudgetTests`); no truth value for the result |

**Gap list (no automated truth check at all, or only a stand-in):**

1. `lidar_axes` (LiDAR yaw / mirror from one object): skipped in both simulators; only a person with an object on the rover tests it.
2. `imu_axes`, `imu_board`, `imu_cal`: need a hand-turned rover / a BNO055; skipped in the simulators.
3. `cam_intrinsics` (chessboard): checked only in Webots by `calib_lab.py` (clean world fx 0.1 %; a distorted-lens world warns about the principal point); **not in the
   kinematic simulator** (no chessboard), so the sweep's principal-point rows only show what happens when nobody runs it.
4. `yolo_cal` (pitch from one rock): needs a rock model, no check; the projection itself was checked on rendered photos (`tools/vision_accuracy.py`).
5. `turn_cal`, `motors`, `watchdog`, `encoders`, `rc`, `mechanism`: need the motor board / receiver; only fake-board unit tests exist.
6. Auto-tune experiments except `cmd_model` and `latency`: only the motion budget is tested, nothing compares the proposed value with a truth.
7. `vo_check` (older VO scale drive): nothing at all; `vo_scale` now has the sweep (its result is bad, see findings).
8. `cam_mount` on a real printed board and a real lens: only the ideal-lens Webots lab and the synthetic unit test.
9. The Webots "every step once" run (`webots_calib_check.py --all-steps`) lists 26 of the 32 steps: `selfmask`, `imu_compare`, `cam_mount`, `filter_cal`, `depth_tag`, `encoders` are not in its list.
10. Combined effects of an uncalibrated lens plus the board steps on a real camera (the lab world `lens_tilt` is the nearest thing).

## 2. The existing truth checks, re-run on the current code

**Kinematic simulator** (`python tools/sim_calib_check.py`, 4 minutes, run before any change of mine): 14 PASS, 1 FAIL. Same as the last documented run.

| calibration | injected error | truth | recovered | result |
|---|---|---|---|---|
| cam_focal | rendered hfov 0.8 / 1.3, config 1.04 | 0.8 / 1.3 | 0.8001 / 1.2892 | PASS (2 %) |
| camera (tag scale) | rendered hfov 0.80 | 0.80 | 0.8015 | PASS |
| cam_yaw | camera rotated 4 deg | 4.0 | 4.01 | PASS (+-0.7 deg) |
| cam_lidar | `lidar.yaw_deg` 5 deg off | -5.0 | -4.95 | PASS |
| imu_mount | IMU rotated [90, 0, 180] deg | R_true | **9.7 deg off** | **FAIL (known, 8-10 deg)** |
| gyro_scale | firmware sends deg/s | 0.017453 | 0.017453 | PASS |
| imu_drift | 3.0 deg/min | 3.0 | 3.0 | PASS |
| turn_check direction / size | sides swapped; heading x0.5, x2 | invert / 2.0, 0.5 | invert / 1.992, 0.4994 | PASS |
| vo_scale | height 0.30 vs config 0.35 | 0.30 | 0.332 | PASS (ratio 1.05, partial) |
| cmd_model v_gain / w_gain | simulated wheels | 1.0 / 0.88 | 0.945 / 0.88 | PASS (10 %) |
| latency | camera frames 100 ms late | 0.10 | 0.10 | PASS |

**Webots** (`tools/webots_calib_check.py`, `--all-steps`, `tools/calib_lab.py`): all re-run on the current code, headless, one at a time (full output: `calib_lab_out/webots_run_v9.md`). Webots was busy with another agent for about 20 minutes first.

| check | result now | last documented | verdict |
|---|---|---|---|
| `cam_focal` (camera fieldOfView 0.80, config 1.04) | 0.8108 (1.35 % off, tolerance 2 %) | 1.32 % | PASS |
| `camera` (tag scale) after it | range 1.76 m vs tape 1.76 m | same | PASS |
| `cam_yaw` (camera rotated 4 deg) | 4.03 deg | 4.03 | PASS |
| `turn_check` (left 90, right 90, normal rover) | +86.1 / -86.2 deg, no wrong-direction fix | 85.8 | PASS |
| every step once (26 of 32 in the script's list) | links, imu, gyro_scale, imu_drift, camera, turn_check, mechanism pass; rc and lidar_rate warn; `cam_focal` fails only because the all-steps run answers every prompt with Skip ("need the tag at 2-3 measured distances"); the rest skipped (no motor board, no chessboard, features off) | same | unchanged |
| `calib_lab` clean world: `cam_intrinsics` / `cam_mount` | PASS fx 559 (0.1 %), rms 0.16 px / PASS pitch 0.04, yaw -0.06 deg, z 0.198 m; tags 0.4-0.5 cm | run 3 | PASS |
| `calib_lab` lens_tilt world (distorted lens, camera pitched 6 deg, yawed 3 deg) | `cam_intrinsics` WARN (principal point 5 % off centre, cy 224); `cam_mount` pitch 5.38 (6), yaw 2.46 (3), z 0.188 (0.199), **x -3.7 cm (0)**; tags 9.4 cm with the config, 2.6 cm with the measured mount, **1.3 cm with the measured mount + chessboard** | run 3 | as documented |

The lens_tilt row is the Webots twin of finding F3: even with a good fit (2.6 px) `cam_mount` is 0.6 deg / 1.1 cm / 3.7 cm off in pitch / height / forward, and the pair
chessboard + board is what brings the tag positions down to 1.3 cm. `calib_lab`'s clean world confirms the simulator's `cam_mount` bias (0.27 deg) is the simulator's: Webots gets 0.04-0.06 deg.

## 3. The mis-set camera test: results

Reading the tables: "before -> after" is before and after the four steps ran. Floor distance error is at 3 m / 5 m; "n/a" = the point was outside the
picture for the wrong camera (pitch -8 deg tilts the floor out of view). "Depth mount" = the same floor projection after copying what `depth_floor`
measured (`depth.z_m`, `depth.pitch_deg`) into the camera height and pitch.

### Single errors (config minus truth), recovery and downstream effect

| injected error | recovered setting: residual (verdict) | tag position error, worst of 3 views (cm) before -> after | floor distance error at 3 m / 5 m (%) before -> after cam_mount | ... with the depth_floor mount | mission pose error mean (m) before -> after (ideal) |
|---|---|---|---|---|---|
| z_m -0.08 m | -0.008 m (recovered) | 1.2 -> 0.6 | -40 / -40 -> +4 / +10 | -0 / -0 | 0.168 -> 0.167 (0.168) |
| z_m -0.03 m | -0.008 m (recovered) | 1.1 -> 0.6 | -15 / -15 -> +4 / +9 | -0 / -0 | 0.168 -> 0.169 (0.168) |
| z_m +0.03 m | -0.008 m (recovered) | 1.1 -> 0.6 | +15 / +15 -> +4 / +9 | -0 / -0 | 0.168 -> 0.169 (0.168) |
| z_m +0.08 m | -0.008 m (recovered) | 1.1 -> 0.6 | +40 / +40 -> +4 / +9 | -0 / -0 | 0.168 -> 0.169 (0.168) |
| x_m -0.05 m | -0.0038 m (recovered) [fit only, never written] | 6.1 -> 5.5 | -2 / -1 -> +2 / +9 | -2 / -1 | 0.119 -> 0.106 (0.168) |
| x_m +0.05 m | -0.0038 m (recovered) [fit only, never written] | 4.7 -> 5.1 | +2 / +1 -> +6 / +11 | +2 / +1 | 0.105 -> 0.113 (0.168) |
| pitch_deg -8 deg | -0.28 deg (recovered) | 8.2 -> 0.7 | n/a / n/a -> +4 / +10 | -0 / -0 | 0.111 -> 0.167 (0.168) |
| pitch_deg -3 deg | -0.27 deg (recovered) | 2.9 -> 0.6 | +378 / n/a -> +4 / +9 | -0 / -0 | 0.149 -> 0.169 (0.168) |
| pitch_deg +3 deg | -0.28 deg (recovered) | 0.8 -> 0.7 | -44 / -57 -> +4 / +10 | -0 / -0 | 0.166 -> 0.167 (0.168) |
| pitch_deg +8 deg | -0.27 deg (recovered) | 1.3 -> 0.7 | -68 / -78 -> +4 / +9 | -0 / -0 | 0.156 -> 0.169 (0.168) |
| yaw_deg -3 deg | -0.04 deg (recovered) | 21.2 -> 0.6 | -0 / -0 -> +4 / +9 | -0 / -0 | 0.187 -> 0.169 (0.168) |
| yaw_deg +3 deg | -0.04 deg (recovered) | 20.7 -> 0.6 | +0 / +0 -> +4 / +9 | -0 / -0 | 0.173 -> 0.169 (0.168) |
| focal_pct -15 % | +0.24 % (recovered) | 60.7 -> 0.7 | -15 / -15 -> +4 / +10 | -0 / -0 | 0.306 -> 0.167 (0.168) |
| focal_pct -5 % | +0.24 % (recovered) | 20.8 -> 0.7 | -5 / -5 -> +4 / +9 | -0 / -0 | 0.127 -> 0.169 (0.168) |
| focal_pct +5 % | +0.24 % (recovered) | 19.1 -> 0.7 | +5 / +5 -> +4 / +9 | -0 / -0 | 0.119 -> 0.169 (0.168) |
| focal_pct +15 % | +0.24 % (recovered) | 59.0 -> 0.6 | +15 / +15 -> +4 / +9 | -0 / -0 | 0.305 -> 0.169 (0.168) |
| tag_size_pct -10 % | -10 % (not recovered) | 40.8 -> 5.3 | -0 / -0 -> +16 / +25 | +11 / +11 | 0.168 -> 0.243 (0.168) |
| tag_size_pct -5 % | -5 % (not recovered) | 20.8 -> 2.9 | -0 / -0 -> +10 / +16 | +5 / +5 | 0.168 -> 0.124 (0.168) |
| tag_size_pct +5 % | +5 % (not recovered) | 19.1 -> 2.1 | -0 / -0 -> -1 / +3 | -5 / -5 | 0.168 -> 0.127 (0.168) |
| tag_size_pct +10 % | +10 % (not recovered) | 39.0 -> 4.5 | -0 / -0 -> -6 / -2 | -9 / -9 | 0.168 -> 0.204 (0.168) |
| principal point cx -10 px | yaw_deg -1.01 (not recovered); z_m -0.008 (recovered); pitch_deg -0.27 (recovered) | 6.9 -> 0.4 | +0 / +0 -> +4 / +9 | +0 / -0 | 0.168 -> 0.173 (0.168) |
| principal point cx +10 px | yaw_deg +1.03 (not recovered); z_m -0.008 (recovered); pitch_deg -0.27 (recovered) | 7.4 -> 1.2 | +0 / +0 -> +4 / +9 | +0 / -0 | 0.168 -> 0.158 (0.168) |
| principal point cy -10 px | yaw_deg -0.04 (recovered); z_m -0.034 (not recovered); pitch_deg -0.26 (recovered) | 1.1 -> 0.6 | +37 / +82 -> +26 / +91 | +37 / +81 | 0.168 -> 0.164 (0.168) |
| principal point cy +10 px | yaw_deg -0.03 (recovered); z_m +0.019 (not recovered); pitch_deg -0.29 (recovered) | 1.2 -> 0.6 | -21 / -31 -> -8 / -17 | -21 / -31 | 0.168 -> 0.174 (0.168) |

### Combined errors and a camera that really differs from the config

| case | injected | residuals after the steps (focal %, pitch deg, z m, yaw deg) | tag err cm | floor 5 m % (cam_mount / depth mount) | pose err (ideal) | stand-off err m |
|---|---|---|---|---|---|---|
| tape_measured_mount | x_m +0.02, z_m +0.02, pitch_deg +3, yaw_deg +1.5, focal_pct +5 | +0.2, -0.28, -0.008, -0.04 | 24.2 -> 2.1 | -51 -> +10 / +0 | 0.142 -> 0.162 (0.168) | 0.037 -> 0.078 (ideal 0.096) |
| guessed_focal_and_pitch | z_m -0.03, pitch_deg -8, focal_pct +15 | +0.2, -0.27, -0.008, -0.04 | 51.0 -> 0.6 | n/a -> +9 / -0 | 0.266 -> 0.169 (0.168) | 0.073 -> 0.094 (ideal 0.096) |
| everything_high | x_m +0.05, z_m +0.08, pitch_deg +8, yaw_deg +3, focal_pct +15 | +0.2, -0.27, -0.008, -0.04 | 66.8 -> 5.1 | -67 -> +10 / +1 | 0.312 -> 0.101 (0.168) | 0.218 -> 0.048 (ideal 0.096) |
| everything_low | x_m -0.05, z_m -0.08, pitch_deg -8, yaw_deg -3, focal_pct -15 | +0.2, -0.27, -0.008, -0.04 | 75.2 -> 5.5 | n/a -> +8 / -1 | 0.416 -> 0.107 (0.168) | 0.484 -> 0.137 (ideal 0.096) |
| focal_plus_unmeasured_tag | focal_pct +10, tag_size_pct -5 | +5.5, -0.29, -0.009, -0.04 | 17.1 -> 2.9 | +10 -> +16 / +5 | 0.224 -> 0.124 (0.168) | 0.072 -> 0.027 (ideal 0.096) |
| pitch_with_principal_point | pitch_deg +3 | +0.2, -0.27, -0.008, +1.03 | 7.4 -> 1.2 | -57 -> +9 / -0 | 0.166 -> 0.165 (0.168) | 0.085 -> 0.089 (ideal 0.096) |
| real_yaw_3deg_config_zero | yaw_deg -3 | +0.1, -0.15, -0.004, +0.00 | 21.0 -> 0.9 | -0 -> +5 / -0 | 0.183 -> 0.163 (0.162) | 0.117 -> 0.101 (ideal 0.101) |
| real_pitch_10deg_config_zero | pitch_deg -10 | +2.9, +1.28, +0.041, -0.02 | 11.6 -> 9.9 | n/a -> -27 / -9 | 0.108 -> 0.096 (0.039) | 0.205 -> 0.102 (ideal 0.127) |

### What the tables say

* **Same answer whatever the start.** Recovered focal error 0.24 %, yaw -0.04 deg, pitch -0.27 deg, height -8 mm for every start: the steps do not drag
  the old belief along. What is left is the method's own bias, so it shows up identically in every row.
* **Focal length (cam_focal):** 0.24 % for +-5 / +-15 %. Tag position error 60 cm -> 0.7 cm. The tag distances in the table are right because the step
  fits the tag SIZE and the focal length together.
* **Printed tag size (not a calibration, a measurement):** an unmeasured tag size passes straight into the focal length 1:1 (-10 % -> +11 %). Tag
  positions still come out within 5 cm (so the pose filter sees nothing wrong), but floor distances are off by 5-25 % and the mission is worse than before for
  -10 % / +10 % (pose error 0.17 -> 0.24 m). Cure: ruler on the printed black square before the focal step; type it in.
* **Height (z):** a +-8 cm error changes tag positions by 1 cm (tags do not care) but floor distances by +-40 %. `cam_mount` brings it to -8 mm; with the
  depth plane it is exact. **Pitch:** a 3 deg error makes the floor 5 m ahead 57 % too near (pitch +3) or the floor 3 m ahead 380 % too far (pitch -3); recovered to 0.27 deg by `cam_mount`, 0.01 deg by `depth_floor`.
* **Forward offset (x):** `cam_mount` finds it to 4 mm but **never writes it**, so a 5 cm error stays: 5 cm tag-position error and +-3 % floor distance. The
  tape measure is the only thing that fixes `camera.x_m` today.
* **Yaw:** 3 deg off = 21 cm sideways at a tag 4 m away; fixed to 0.04 deg by `cam_mount` and `cam_yaw`.
* **Principal point:** x shift 10 px = camera yaw 1.0 deg (`cam_mount` writes that yaw: self-consistent for bearings, so harmless, but "not recovered"
  against the true yaw). **y shift 10 px = 3 cm of fake height or 1 deg of pitch** and the board cannot tell which: floor distance at 5 m is 80 % too far
  (-10 px) or 17-31 % too near (+10 px) AFTER all four steps. Only the chessboard (`cam_intrinsics`) sees it, and warns only above 3 % of the image width (19 px).
* **The four combined mount cases (a tape-measured mount plus a guessed focal, up to 8 cm / 8 deg / 15 % off) end up with 0.6-5.5 cm tag error and 8-10 % floor
  error at 5 m (0-1 % with the depth mount)**; the two combined cases with an unmeasured tag size or a 10 deg camera tilt end at 16 % and 27 % (5 % and 9 % with
  the depth mount). The mission is as good as with a perfect camera (pose 0.10-0.17 m against 0.17 ideal; stand-off 0.05-0.14 m against 0.10 ideal). The worst
  cases (everything 8 cm / 8 deg / 15 % off) cost 0.3-0.5 m of pose error and stand-off error before calibration: a rover with a badly guessed camera
  still drives, just not to the right place.
* **A camera that really is tilted 10 deg down while the config says 0** (last row): `cam_mount` finds 11.3 deg (should be 10), height 0.24 m (0.199), forward -4 cm
  (0): the fit is wrong in three numbers that cancel on the board, and the floor is 27 % off at 5 m afterwards. **`depth_floor` finds 9.99 deg and 0.199 m exactly.**
* **vo_scale (separate runs, textured floor, camera truth height 0.30 m, pitch 12 deg):** with a perfect camera the VO / tag-range ratio is 0.79 (the
  simulated VO reads 20 % short; it was 10 % in the older run with other settings), so a "PASS" band of +-5 % is smaller than the baseline offset. A height
  error of +-3 / 8 cm moves the ratio 0.47 - 0.95 and the step proposes a height that is 5-17 cm wrong in every case (even for a perfect config it proposes
  0.38 m for a true 0.30 m). A **pitch error of 3 deg moves the ratio to 0.25 / 1.74** and the step still blames `camera.z_m` (proposals up to +0.89 m); pitch +-8 deg fails ("too little
  motion"). **`vo_scale` is a consistency check at best, never a height measurement.**

## 4. Which calibrations to trust, and how far

| calibration | trust | accuracy (simulator; Webots where known) | blind spot / distrust when |
|---|---|---|---|
| `cam_focal` | yes, if the tag size was typed | focal 0.24 % (sim), 1.3 % (Webots, dim render); needs 3 tape distances | tag size not measured (error 1:1), residuals > 3 %, offset > 10 cm, tag narrower than ~80 px, lens distortion (not modelled by the fit) |
| `cam_yaw` | yes | 0.04 deg sim, 0.03 deg Webots | tag not exactly on the centre line (the step shows the tag's own tilt) |
| `cam_mount` yaw | yes | 0.04 deg | principal point x shift folds in (1 deg per 10 px) |
| `cam_mount` pitch / z / x | **only as a cross-check** | pitch +-0.3 deg, z +-8 mm sim (0.06 deg / 1 mm Webots, ideal lens); 1.3 deg / 4 cm / 4 cm with the camera tilted 10 deg | the three trade off; a y principal-point shift ends up as fake height; z / pitch disagree with `depth_floor` or the tape |
| `depth_floor` z / pitch | **yes, best measure of camera tilt and height** | 0 mm, 0.01 deg sim; 4 mm RMS Webots | a wall in the view (refused by the plausibility check), a non-flat floor, real depth noise / scale, depth and colour not on the same mount |
| `cam_intrinsics` | yes (only chessboard sees fx, cx, cy, distortion) | fx 0.1 % clean (Webots lab) | principal point warning at 3 % is loose (see finding) |
| `vo_scale` / `vo_check` | **no**, as a calibration | sim baseline 20 % off | pitch vs height confusion; VO on a plain floor |
| `cam_lidar` | yes | 0.05 deg sim | needs a pole at LiDAR height |
| `turn_check`, `gyro_scale`, `imu_drift` | yes | within 1 % / 25 % (turn size) | need the real rover |
| `imu_mount` | weak | 9.7 deg sim | known; use "push by hand" and check the attitude view |

## 5. What to do on the real rover (camera calibration, about 45 minutes)

1. **Measure first (10 min, tape and ruler):** lens height above the floor (+-5 mm), lens position forward / left of the rover origin (+-1 cm), the printed tag's
   black square (+-1 mm). Put `camera.z_m`, `x_m`, `y_m`, `vision.tag_size_m` in. These three are the ones the software cannot find well (x), cannot
   find at all (tag size) or finds less well than a tape (z with a pitch error).
2. **`cam_focal`** (5 min, tape + a tag at 1-3 m): type the tag size. Expect residuals under 3 % and an offset under 5 cm. Distrust it when it says the
   tag size was NOT measured, or the residuals are above 3 %, or the offset is more than 10 cm.
3. **`depth_floor`** (3 s, open flat floor, nothing within 3 m): expect flatness under 15 mm RMS, height within 1.5 cm of your tape, pitch a few degrees. If
   it disagrees with the tape by more than 1.5 cm, the tape or the depth scale is wrong: look at "Depth marker" next. Then copy `depth.z_m` and
   `depth.pitch_deg` into `camera.z_m` and `camera.pitch_deg` (by hand today; see TODO) when the camera is the RealSense colour stream.
4. **`cam_mount`** (build the board first, 15 min; run 1 min): use it for the YAW and as a cross-check of pitch (expect within 0.7 deg of `depth_floor`). Distrust its
   z / x / pitch when it disagrees with the tape / depth; never let its x replace a tape x.
5. **`cam_yaw`** (30 s, a tag on the centre line at 2 m): expect a correction under 3 deg and "points straight" on the repeat.
6. **`cam_intrinsics`** (5 min, chessboard) for a webcam; the RealSense colour camera comes with factory intrinsics (check `cam_focal` agrees within 3 %). A principal point
   more than 1.5 % from the centre is worth a re-do with the board near the top / bottom edges.
7. **Check with something you can measure:** a box or rock on the floor at 2 m, 3 m and 5 m; the overlay / map distance must be within 5 %, 5 m is the sensitive one
   (it tells you about pitch). Run `vo_scale` only as a consistency check.
8. **Do not trust:** a camera pitch that only `cam_mount` supports; the tag size as typed if the ruler was not used; any step that ended WARN without you reading why.

## 6. Findings

Fixed in this round (test first):

* **F1 (bug, fixed):** `GroundProjector.ground_point` (`autonomy/yolo.py`) ignored `camera.yaw_deg`, so every YOLO rock / crater / person was rotated by the camera yaw
  (3 deg = 27 cm sideways at 5 m, found with `real_yaw_3deg_config_zero`: -27 cm lateral AFTER calibration before the fix, 0.0 after). The tags and the dashboard overlay did apply it. Test: `tests/test_calib_sweep.py::GroundProjectorYaw`.
* **F2 (honesty, fixed):** `cam_focal` passed with no word when the tag size prompt was skipped, although the result then inherits the tag size error 1:1. It
  now adds "the printed tag size was NOT measured" to the message and `tag_size_measured` to its data. Tests: `tests/test_camera_model.py`.

Need code changes (listed in `TODO.md`):

* **F3:** `cam_mount` is blind to the pitch / height / forward trade-off. Cheapest cure: let `depth_floor` (and the tape) provide z and pitch, and
  make the cam_mount step compare with them and warn on disagreement (> 1.5 cm, > 0.7 deg); optionally fit with z fixed.
* **F4:** `cam_mount` measures `camera.x_m` / `y_m` (4 mm in the simulator) but only reports them. Propose them with Discard, like the other fixes.
* **F5** (fixed 2026-12-23: a height more than 30 % from the setting is not proposed any more)**:** `vo_scale` proposes `camera.z_m` for any ratio error, including those caused by pitch (proposals up to 1.19 m); refuse to propose z beyond +-30 %, and say
  "pitch" when `cam_mount` / `depth_floor` exist. The step's +-5 % pass band is smaller than the simulated VO's own 20 % offset.
* **F6:** the principal-point warning of `cam_intrinsics` (3 % of the image size) does not protect the floor distance: a y shift of 10 px (1.5 %) gives 80 % error at 5 m. Make it a
  config key (it is a literal in the step today) and tighten it, or fold cy into the pitch check.
* **F7:** `depth.yaw_deg` is read by the depth cloud, but no step writes it; `cam_yaw` and `cam_mount` write `camera.yaw_deg` only. On a RealSense the two are the same mount.
* **F8:** `cam_mount` has a simulator floor of 0.27 deg / 8 mm (Webots 0.06 deg / 1 mm with the ideal lens). The pair (pitch -0.27 deg, height -8 mm) hardly changes
  the picture of a board 1.5 m ahead, so image noise picks a point along that nearly flat direction: the same degeneracy as F3, not a coding error (not analysed further).
* **F9:** the old known one, `imu_mount` 9.7 deg.

## 7. What cannot be verified without the real rover

* Real lens distortion and a real principal point (the sweep has none; the Webots lab has a modelled lens only).
* The RealSense depth against the colour image: depth noise at 3-5 m, depth scale, the 1.5 cm baseline, sunlight, a shiny floor. `depth_floor`'s exactness here is simulator exactness.
* Whether a hand-built tag board on a real floor reaches 0.5 px reprojection (the simulator's tags are perfect squares).
* The VO on the real floor; the printed tag's true size; the tape measurements themselves.
* IMU mount, gyro scale, drift, motors, encoders, turn size on sand (simulator only).

## 8. Files

`tools/calib_sweep.py`, `tools/calib_sweep.yaml`, `tests/test_calib_sweep.py`, `calib_lab_out/sweep_baseline.md` / `.json`, the simulator options
`sim.camera_true.cx_shift_px / cy_shift_px` and `sim.depth_true` (`autonomy/sim/kinsim.py`, `config/robot.yaml`), the two fixes in `autonomy/yolo.py` and
`autonomy/selftest.py`. The older checks: `CALIBRATION.md` ("Measured accuracy"), `CALIB_LAB.md`, `CALIB_REVIEW.md`.

## Migrating the calibration tools

The calibration tools are going to move into a different repository later. **Nothing has been moved yet**; this section is the plan and the list of what the move has to carry. The rule applied to everything added in this round: one self-contained file per tool, one marked "COUPLING" import block at the top (`tools/calib_sweep.py`), no absolute paths (the stack is found with `--stack-root` / `CALIB_STACK_ROOT`, the levels come from `--config`), temp folders for config and data.

### Files that would move

| Group | Files | Needs from the stack (besides the table below) |
|---|---|---|
| Tools | `tools/calibrate_camera.py` (chessboard, standalone: only cv2 / numpy / yaml), `tools/sim_calib_check.py`, `tools/calib_sweep.py` + `tools/calib_sweep.yaml`, `tools/calib_lab.py`, `tools/webots_calib_check.py` | see "Stack interface" |
| Webots launching | `tools/webots_launch.py` (shared, PID-safe), `tools/webots_run.py` (not a calibration tool, but `webots_calib_check.py` subclasses `WebotsRun` from `webots_launch.py`; it would stay in the stack or be vendored) | `adapters/webots_env.py`, `webots_run:` in `config/robot.yaml`, `worlds/lunar_arena.wbt`, `tools/make_world.py` (`replace_markers`, `match_brace`), the Rosbot proto (not in this repository) |
| Library | `autonomy/extrinsics.py` (pure numpy / cv2, **no stack imports**: moves as is; the stack then imports it back, or vendors it) | none |
| Self-test steps | `autonomy/selftest.py` steps `t_cam_focal`, `t_cam_mount`, `t_cam_yaw`, `t_cam_intrinsics`, `t_depth_floor`, `t_vo_scale`, ... live inside the stack's `SelfTest` class (2150 lines, needs the running `App`). **They do not move**; the migrated tools drive them through the `App` / the dashboard API | `autonomy.selftest.SelfTest` |
| Docs | `CALIBRATION.md`, `CALIB_LAB.md`, `CALIB_REVIEW.md`, `CALIB_CROSSCHECK.md`, the calibration part of `ROVER_DAY.md`, `calib_lab_out/*.md` (baselines) | |
| Tests | `tests/test_extrinsics.py`, `tests/test_calib_sweep.py`, `tests/test_camera_model.py`, the calibration cases of `tests/test_tools.py`, `tests/test_selftest_v8.py` | `tests/__init__.py` (`IsolatedTest`), `tests/apprun.py`, `tests/harness.py` |
| Worlds / data | the calibration world is generated at run time by `calib_lab.py` from `worlds/lunar_arena.wbt` (a temp copy): the base world and `worlds/textures/` must be reachable (`--stack-root`) | `worlds/lunar_arena.wbt`, `worlds/textures/` |

### Stack interface the new repository must keep (or vendor)

| Interface | Used by | Why it matters for the move |
|---|---|---|
| `tests.apprun.SimApp(stage, overrides, start, speed)` with `.app .core .sim .cfg .io .wait_sim() .wait_thread() .stop()` | `sim_calib_check`, `calib_sweep`, `selftest_timing`, tests | the kinematic simulator + control loop in one thread; the biggest dependency |
| `tests.harness.front_of_cfg`, `run_mission`, `standoff_world` | `sim_calib_check`, `calib_sweep` | start poses and a synchronous mission |
| `autonomy.sim.kinsim` options `sim.camera_true` (`hfov_rad, x_m, y_m, z_m, pitch_deg, yaw_deg, tag_size_m, cx_shift_px, cy_shift_px`), `sim.depth_true` (`z_m, pitch_deg, x_m, y_m`), `sim.marker_noise_*`, `sim.floor_texture`, `sim.imu_mount_deg`, `sim.gyro_units`, `sim.turn_sign`, `sim.imu_yaw_scale`, `sim.imu_drift_rad_s`, `sim.camera_delay_s` | all simulator checks | the "inject a known error" side; this is the contract: the simulator renders the truth, the config is told something else |
| `app.selftest` (`SelfTest.run(id)`, `.step(id)`, `.fixes`, `.auto_answer`, `.worker`) and the step ids | all simulator checks | scripted answers; prompts are matched by text (`"Distance 1 of 3"`, `"tag id"`, `"Optional 4th"`), so a reworded prompt breaks the scripts |
| Dashboard HTTP API (`/api/state`, selftest endpoints) | `webots_calib_check`, `calib_lab` | Webots runs have no in-process access |
| `autonomy.config.load_config(profile, stage, overrides)`, env `CATERPILLAR_CONFIG_DIR`, `CATERPILLAR_DATA_DIR`, `CATERPILLAR_PORT` | every tool | temp-folder isolation |
| `autonomy.extrinsics` (`pattern_tags, solve_mount, to_robot_frame, R_from_ypr, project`), `autonomy.vision` (`CameraModel, TagDetector, ground_to_pixel`), `autonomy.yolo.GroundProjector`, `autonomy.mathutil.wrap` | `calib_lab`, `calib_sweep`, tests | library calls |
| `adapters.webots_env`, `tools/webots_launch.py` (`WebotsRun`) | `webots_calib_check`, `calib_lab`, `webots_run` | process-tree stop that only kills PIDs it started |

### Config keys the tools read and write

* **Read:** `camera.*` (`width, height, hfov_rad, x_m, y_m, z_m, pitch_deg, yaw_deg, calibration_file`), `depth.*` (`enabled, z_m, pitch_deg, x_m, y_m, min_range_m`), `vision.tag_size_m`, `markers.*`, `calib_pattern`, `calibration.*` (step thresholds), `webots_run.*`, `sim.*`, `start_pose`, `mission.tour`.
* **Written by the steps (through `fix()`, applied live, saved by the user):** `camera.hfov_rad`, `camera.pitch_deg`, `camera.yaw_deg`, `camera.z_m`, `camera.calibration_file`, `vision.tag_size_m`, `depth.z_m`, `depth.pitch_deg`, `tagdepth.depth_scale`, `lidar.yaw_deg`, `lidar.mirror`, `imu.mount_matrix`, `imu.gyro_scale`, `imu.yaw_sign`, `imu.yaw_scale`, `imu.yaw_drift_deg_per_min`, `hardware.invert_*`, `hardware.swap_sides`, `search.turn_pwm`, `search.turn_rate_rad_s`, `search.turn_stop_lag_s`, `cmd_model.v_gain / w_gain / lag_s`, `camera.latency_s`, `ekf.tag_sigma_*`, `vo.scale`.
* **Tools' own settings:** `tools/calib_sweep.yaml` (levels, tolerances, placement); `calib_lab.py` and `sim_calib_check.py` still hold their numbers in the code (the lab's world layout, the check's injected values) and should get the same treatment during the move.

### Suggested minimal package layout

```
calibtools/
  pyproject.toml                  # depends on numpy, opencv-python, pyyaml; optional: the stack (editable install or --stack-root)
  calibtools/
    extrinsics.py                 # moved from autonomy/extrinsics.py (no stack imports)
    stack.py                      # THE coupling: one module that imports SimApp, front_of_cfg, run_mission, load_config, CameraModel, GroundProjector
                                  # and exposes them; every tool imports from here (today the same list is the marked block in calib_sweep.py)
    chessboard.py                 # tools/calibrate_camera.py
    sim_check.py                  # tools/sim_calib_check.py   (inject known error -> run the step -> compare)
    sweep.py + sweep.yaml         # tools/calib_sweep.py
    webots_check.py, lab.py, launch.py   # webots_calib_check, calib_lab, webots_launch
  docs/  CALIBRATION.md  CALIB_LAB.md  CALIB_REVIEW.md  CALIB_CROSSCHECK.md
  tests/ test_extrinsics.py  test_sweep.py  ...
  worlds/ (only the generated calibration world's inputs, or a pointer to the stack's)
```

Recommended order for the move: (1) make `tests/apprun.py` + `tests/harness.py` importable as a small `stack_testkit` from the stack (they are what couples every simulator tool); (2) move `extrinsics.py` and the chessboard tool (no coupling); (3) move the sweep and the sim check behind `calibtools/stack.py`; (4) move the Webots tools last (they need the launcher, the world generator and the Rosbot proto). Until then the stack keeps its copies; do not delete the originals before the new repository's tests pass.

# Calibration suite review (v8 CAL)

Scope: `autonomy/selftest.py` (29 steps now), `autotune.py` (not changed), the Self-test page of the dashboard, `CALIBRATION.md`.
Accuracy numbers are the ones MEASURED in the simulator / Webots (`tools/sim_calib_check.py`, `tools/webots_calib_check.py`, CALIBRATION.md
"Measured accuracy"). Nothing here was measured on the rover. "Self-check" = what the step itself tells you about how far to trust its number.
Rover time = simulation seconds in `tools/selftest_timing.py` (stage 5 + depth, tag 2 m ahead, automatic answers), so prompts cost 0 s here and
a person adds their own time.

## Per step

| step | measures | accuracy (sim / Webots) | self-check before v8 | v8 change | rover time | gaps left |
|---|---|---|---|---|---|---|
| links | board / stream presence | n/a | none needed | no longer FAILs in the simulator | 0 s | - |
| rc | CH5 manual / auto | n/a | yes (both states) | - | 2 prompts | needs a transmitter |
| bandwidth | LiDAR bytes/s vs link | n/a | load % | in the passive window | 3 s | TCP / sim: skipped |
| lidar_rate | scans/s, points, coverage | exact | scans/s, points | thresholds in `calibration.*`, warn below 5 /s, warn when < 90 % of the sectors have returns (blocked LiDAR), live plot | 3 s | no per-sector gap list |
| lidar_axes | `lidar.yaw_deg`, `lidar.mirror` | +-1 deg | repeats 6 x, needs 3 | - | ~40 s with person | one object only |
| **selfmask (new)** | which returns belong to the rover | exact in sim (parts seen at sensor angle / pixel) | residual: unmasked near returns after applying; refuses a mask over `mask_max_deg` / `mask_max_depth_frac` | new step, pivot proof, live check | 6 s (+ pivot ~10 s) | untested on a real arm; LiDAR height plane vs arm height unknown |
| imu | rate, noise | n/a | noise vs 1 deg | threshold in config | 3 s | - |
| imu_board / imu_cal | BNO055 present / calibration flags | n/a | flags | - | 3 / ~40 s | not run in sim |
| imu_mount | `imu.mount_matrix` | 8-10 deg (known flaky test) | none: no residual | **bug fixed**: `set_param` refused a list for the `null` default, so the step ERRORED in every simulator run | 6.5 s | residual of the mount fit is not reported (accuracy 8-10 deg at control rate in sim) |
| imu_axes | `imu.yaw_sign` | sign only | needs >10 deg | - | by hand | - |
| gyro_scale | `imu.gyro_scale` | ratio 1.00 | ratio | - | 3 s | - |
| imu_drift | `imu.yaw_drift_deg_per_min` | 1.4 deg/min (true 1.4) | **none**: one 20 s number | waits until the rover is still (measured 12-16 deg/min while it was still coasting from the previous step), two 10 s halves = repeatability, fail > 10 deg/min, warn > 3 | 20 s | needs warm-up time on a real BNO055 |
| camera | fps, sharpness, tag range | n/a | tape check optional | - | 5 s | - |
| cam_focal | `camera.hfov_rad` | 0.02 x hfov | per-point residual % | - | prompts | - |
| cam_intrinsics | lens model | not verified in sim | RMS reprojection | - | prompts | no chessboard in either simulator |
| cam_mount | pitch / height / yaw | 0.06 deg / 1 mm (Webots) | rms px, pitch spread | - | prompts | - |
| cam_yaw | `camera.yaw_deg` | +-0.7 deg | - | - | 2 s | - |
| filter_cal | tag scatter -> `ekf.tag_sigma_*` | consistent | n fixes, scatter | in the late passive window | 10 s | bias not included |
| cam_lidar | LiDAR yaw vs camera bearing | +-1 deg | - | - | 6 s | - |
| depth_floor | `depth.z_m`, `depth.pitch_deg` | 4 mm RMS | rms only | **plausibility check** (a wall in view gave "pitch 88.5 deg, height 0.75 m" and was APPLIED), fits repeatability, warn / fail from config | 2.6 s | - |
| **depth_tag (new)** | tag range vs depth, focal vs gyro, depth scale vs tape | ratio within 0.3 % in sim | scatter, offset | new step + live check | 1.5-14 s | RealSense alignment and depth noise at 3-4 m not measured |
| yolo_cal | `camera.pitch_deg` from a rock | - | - | - | prompts | single sample |
| vo_check / vo_scale | VO scale / camera height | - | ratio | - | 15 / 25 s | VO off by default |
| motors / turn_check / turn_cal / watchdog | direction, size, PWM, timeout | +-10 deg turn | guarded turns | - | 20-40 s | need the rover |
| mechanism | handshake | n/a | - | - | 3 s | - |

## What changed (all logic in Python, the page only draws it)

1. **Dependencies and guided order** (`META` in selftest.py): *Run all* skips nothing silently; a step whose dependency failed is `blocked` with the reason.
2. **Proposals**: every `fix()` records before / after / state (`applied`, `saved`, `discarded`, `proposed`), **Discard** restores the old value, **Save** writes it and logs the time in `calibration_log.json`.
3. **Quick check**: `run_quick()` (button) runs only the `quick` steps, `readonly`: nothing is asked, `fix()` only records, a measured value that differs from the setting by more than `calibration.quick_tol_rel` turns the step into WARN with "would change a -> b".
4. **"What to do"** text per step (`META[...]["todo"]`) next to every warn / fail.
5. **Efficiency**: waits are event driven (the app notifies the self-test after every control tick; no 5 ms polling); passive steps (rover still, nothing asked) run in parallel threads in ONE capture window (`early` group: bandwidth, LiDAR rate, IMU, drift, depth floor; `late` group after the camera / LiDAR calibrations: self-detection mask, filter calibration, depth marker).
6. **GUI**: status chips, mode chips (reads only / proposes settings / moves the rover), dependency chips, per-step detail with before -> after + Discard, live plot of the running step, remaining time bar, quick-check banner, printable report with the `CALIBRATE` placeholders (measured when, or still placeholder).

## Rover time, before / after (simulator, automatic answers)

Measured with `python tools/selftest_timing.py` (per step) and a script that runs the same 7 passive steps one by one and then through *Run all*:

| | before v8 (original code) | after v8 |
|---|---|---|
| bandwidth / lidar_rate / imu / depth_floor | 3.0 / 3.15 / 3.05 / 2.4 s | 3.3 / 3.2 / 3.1 / 2.7 s (same; they now overlap) |
| imu_drift | 20.1 s (and wrong: 12.3 deg/min while the rover still coasted) | 20.7 s (waits for stillness first; 1.4 deg/min) |
| filter_cal | 10.15 s | 10.2 s |
| 7 passive steps, one after the other | about 44 s (sum of the above plus depth_tag) | 44.8 s |
| the same 7 steps in *Run all* | n/a (always one after the other) | **30.5 s** (one capture window per group: -32 %) |
| quick check (7 steps, nothing asked / moved / changed) | n/a | **3.9 s** of rover time (limit 120 s) |
| whole list one by one, automatic answers | 78.3 s (several steps ERRORED or were skipped, so this is not a like-for-like total) | 94 s with the two new steps (14 s of that is `depth_tag` waiting for a tag that had left the view in the harness) |

Wall time of one 5 ms-polled step is dominated by the simulation speed; the event-driven wait removes the 5 ms polling and a wait now ends
within one control tick of its time (not measured separately: it is below the noise of the simulation speed). The saving that matters on the
rover is the shared capture window: the rover stands still once, not seven times.

## Honest limits

* All numbers are from the simulator. The self-detection mask and the depth marker check have never seen a real arm or a real RealSense.
* Threshold values in `calibration:` are first guesses (drift fail 10 deg/min, mask limits); they are in `robot.yaml` so they can be tuned.
* `autotune.py` (tuner experiments) was not reviewed in this round.
* The known flaky `test_imu_mount_calibration_on_a_rotated_imu` (10.1 deg vs 8) is unchanged.

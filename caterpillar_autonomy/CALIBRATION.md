# Calibration guide: how to calibrate all of it

Everything here is a **Self-test** step (header button) or an **Auto-tune** experiment (Tools tab). Fixes apply live; press
**Save fixes** / **Save** to keep them (written to `config/user_overrides.yaml`, block of your profile). The accuracy numbers come
from `tools/sim_calib_check.py` (kinematic simulator) and `tools/webots_calib_check.py` (headless Webots): see "Measured accuracy"
at the end, which says what ran where.
The v9 cross-check with deliberately wrong camera settings (height, pitch, yaw, focal length, tag size, principal point) is `CALIB_CROSSCHECK.md`: read its "what to do on the real rover" before the camera steps.

## Quick order (rover, about 45 minutes)

1. **Measure the printed tag** with a ruler (edge of the BLACK square) and put it in `vision.tag_size_m` (dashboard slider "Printed tag size"). Never use that value to correct distances.
2. Connections, Receiver / CH5, then **Motor mapping** (wheels raised) and **Turn direction and size** (floor). If anything turns the wrong way, fix it here first: everything else depends on it.
3. IMU: BNO055 calibration, IMU mounting orientation, Gyro units, IMU heading drift.
4. Camera: **Camera focal length**, Camera yaw offset, Camera and tag scale (only as a check), then **Visual odometry vs tag range**.
5. LiDAR axes, Camera / LiDAR alignment.
6. Auto-tune: Minimum drive PWM, Command model, Drive straight, Latencies, Search sweep speed.
7. Run the pattern test (Tools) and compare the odometry sources. Save.

To undo anything: delete its line in `config/user_overrides.yaml`, or use **Revert** in the Behaviour tab for the navigator settings, or set the slider back (all sliders save instantly).

## What every motion does (read this before pressing Run)

Every step or experiment that moves the rover shows, BEFORE it moves, a prompt that says exactly what it will do, how far, and how much space it needs (the dashboard banner repeats it while it runs). It waits for **Ready**. Moves are small, one at a time, at low speed. Turns are **closed loop** (measured by the IMU, or the camera gyro): they stop on a wrong sign (10-15 degrees the wrong way), never exceed the request + 45 degrees (no second lap), and stop early by the measured stop lag. Each auto-tune experiment also has a declared **motion budget** (total turning, total driving); when the measurement exceeds it the experiment stops and says so.

| Step / experiment | Motion (what it will do) | Budget |
|---|---|---|
| Motor mapping | wheels RAISED: each side forward 1.5 s | none (wheels free) |
| **Turn direction and size** | LEFT 90 deg slowly (0.3 rad/s), stop, RIGHT 90 deg back | 180 deg + stop lag, aborts at 15 deg wrong way or 1.5 x |
| Search-turn PWM | pivot pulses from PWM 40 up, stops at the first that turns it | about 150 deg in total |
| IMU mounting orientation | rest, a short forward push or 0.3 m drive, a 25 deg left turn | 0.3 m, 25 deg |
| Gyro units | LEFT about 60 deg, stops by itself (or by hand) | 60 deg, aborts if it turns the wrong way |
| Visual odometry vs tag range | forward 1.5 m toward a tag at 0.12 m/s | 1.5 m |
| Visual odometry scale | forward 0.6 m | 0.6 m |
| Auto-tune: Search sweep speed | for each speed: LEFT 45 deg, back RIGHT 45 deg, tag straight ahead (6 speeds: about 540 deg in all) | rot = settings x 45 deg x 1.3 + 30 |
| Auto-tune: Minimum drive PWM | creeps forward with rising PWM until it moves | 0.5 m |
| Auto-tune: Turn PID | 12 short turns of 30 deg, alternately left / right | about 360 deg x 1.4 |
| Auto-tune: Acceleration limit | 4 pulses forward 0.4 m and back | 3.6 m path |
| Auto-tune: Approach trials | a normal mission step to the tag per setting, at most 60 s each, 720 deg limit per spot applies | time-bounded |
| Auto-tune: Command model | forward 0.3 m and 0.45 m toward the tag and back, then LEFT 20 deg and RIGHT 20 deg | 1.4 m, 70 deg |
| Auto-tune: Drive straight | forward and back 2 x 0.36 m (rover only) | 2 m |
| Auto-tune: Latencies | 3 wiggles of 15 deg each way, then one 30 deg turn, tag straight ahead | about 100 deg |

(The numbers are computed from the experiment's settings: edit the value lists and the prompt / budget follow.)

## The calibrations, in the order to do them

Each entry: what it fixes / symptom when wrong / what you need / clicks / time / how to check / key written / typical good values.

### Turn direction and size (`turn_check`)  -- NEW, do it right after the motor mapping
* **Fixes**: the turn goes the wrong way (`hardware.invert_turn`, `imu.yaw_sign`), a heading that reads too little or too much (`imu.yaw_scale`, `imu.gyro_scale`), the stop lag (`search.turn_stop_lag_s`), the real turn rate vs the command (`cmd_model.w_gain`).
* **Symptom when wrong**: the rover turns about 180 degrees for a 90 degree request, or 360 + 90 for a 90; it keeps spinning during a search; "turn sign mismatch" faults.
* **Cause (found on the rover)**: a closed-loop turn computes `remaining = goal - turned` from the MEASURED rotation. If that has the opposite sign to the command (`swap_sides`, `invert_turn`, `imu.yaw_sign`, a rotated IMU mount), `remaining` grows while the rover turns and only a time-out (12-14 s at 0.8 rad/s = 550 deg, tuner loops 45 s per revolution) stops it. Before v5 nothing checked the sign.
* **Need**: free floor, a circle of 1 m. A tag in view (or the simulator / Webots ground truth, or a protractor angle you type) is the independent size reference.
* **Clicks**: Self-test, `Turn direction and size`, Run, Ready. 40 s.
* **Check**: it reports left / right turned by the IMU, the gyro, the command model and the tag; it passes when LEFT gives about +90 and RIGHT about -90 and the reference agrees within 10 %.
* **Typical**: stop lag 0.1-0.3 s; w_gain 0.5-0.9; yaw_scale 1.000.

### Motor mapping (`motors`) -- wheels raised
`hardware.swap_sides`, `invert_left`, `invert_right`. Wrong: it drives backwards or in a circle. 2 minutes.

### Search-turn PWM (`turn_cal`) -- floor
`search.turn_pwm`, `search.turn_rate_rad_s`; if a left command turned CLOCKWISE it toggles `hardware.invert_turn` (v5: it no longer toggles `swap_sides`; the motor mapping step owns that). 1 minute. Typical turn_pwm 70-110, rate 0.3-0.6 rad/s.

### Camera focal length (`cam_focal`) -- NEW, no chessboard
* **Fixes**: `camera.hfov_rad`. **This is what is wrong when tag distances are wrong and visual odometry has the wrong scale** (a zoomed-in webcam has a narrower field of view than the 1.05 rad in the config). The old fix of changing `vision.tag_size_m` hides the error at one distance only.
* **Need**: a ruler for the printed tag (black square edge), a tape, a tag on a post or wall, a flat floor, 3 distances of about 1, 2 and 3 m (keep the tag at least ~80 pixels wide).
* **Clicks**: Self-test, `Camera focal length`, Run; type the tag size; for each of 3 distances put the tag straight ahead, measure from the lens with a tape, type it, Submit (30 detections are averaged). Optional 4th point: the tag to the side at a measured offset checks the bearing. 5 minutes.
* **How it works**: `side_px = fx * size / (d + c)` fitted by least squares over the distances (the offset `c` catches a camera that is not where you measured from); `hfov = 2 atan(W / 2fx)`. With a calibration file it only reports the disagreement.
* **Check**: residuals under 3 % (shown); turn on **check overlay** (camera card): the grid lines 0.5 m apart must sit on tape marks placed on the floor at known distances.
* **Typical**: a 720p webcam with 60-70 degrees hfov: 1.0-1.2 rad. A narrow lens: 0.7-0.9.
* **If it warns about an offset of more than 10 cm**: you did not measure from the lens, or `camera.x_m` is wrong, or the tag size is wrong. Measure the tag again.

### Camera and tag scale (`camera`)
A single-distance range check. If the range is wrong it now offers: fix the focal length (recommended if the tag size is measured), fix the tag size, or neither. It no longer changes the tag size silently. Use `cam_focal` for the real fit.

### Camera intrinsics, chessboard (`cam_intrinsics`)
Optional, more complete (distortion). Print a chessboard, hold it at about 20 positions; writes `config/camera_calibration_WxH.yaml` and sets `camera.calibration_file`. When a calibration file is present every consumer (tags, ground VO, camera gyro, YOLO projection) removes the lens distortion and the hfov slider has no effect. 5 minutes.

### Camera mount from a tag pattern (`cam_mount`) -- NEW, after the chessboard
Six tag36h11 tags (ids 10-15) on a flat board 1.5 m in front of the rover, described in `calib_pattern` (robot.yaml); the rover stands
still. One PnP over all corners gives `camera.pitch_deg`, `yaw_deg`, `z_m` (applied) and x / y (reported). Refuses rms > 3 px or a
pitch spread > 1 deg (a tag is not where `calib_pattern` says). Verified against the truth in Webots: 0.06 deg / 1 mm with an ideal
lens; with a distorted lens the tags then land within 1.3 cm (`CALIB_LAB.md`). The chessboard step now also warns when the principal
point is more than 3 % off centre.

### Camera yaw offset (`cam_yaw`)
`camera.yaw_deg`. Wrong: the rover drives off to one side while looking straight at a tag. Need: a tag straight ahead on the centre line, 1.5-3 m. 2 minutes. Typical: within +-3 degrees.

### Visual odometry vs tag range (`vo_scale`) -- NEW
Drives 1.5 m toward a tag and compares the visual odometry distance with the change of the tag range. Both scale with the focal length, so a disagreement points at the camera height (`camera.z_m`), the pitch (`camera.pitch_deg`) or the printed tag size, NOT the field of view. Optional tape measurement says which one is wrong. It can set `camera.z_m` or, as a last resort, `vo.scale`. 3 minutes. Check: ratio within 5 %.

### Visual odometry scale (`vo_check`)
The older 0.6 m drive against encoders / truth / tape. Same idea, smaller.

### IMU group
BNO055 calibration (gyro 3/3, accelerometer 2+, stored on the board), IMU mounting orientation (`imu.mount_matrix`), IMU turn direction (`imu.yaw_sign`, by hand), Gyro units (`imu.gyro_scale`: 0.017453 if the firmware sends deg/s), IMU heading drift (`imu.yaw_drift_deg_per_min`, 20 s still). The magnetometer is off (rulebook): the heading drifts, tag sightings re-zero it.

### IMU comparison (`imu_compare`) -- V8, only with two IMUs (D435i + BNO055 / BNO085)
Still 20 s, then turn the rover by hand about 90 deg: noise, bias, bias drift and relative scale of both gyros, and a recommendation for `imu.source`
(bno055 | realsense | fused). Run it with `imu.source` bno055 or realsense (not fused), the other IMU is read as the cross-check. It proposes `imu.fusion.noise_prior.*`.
Procedure and the simulator numbers: `IMU_FUSION.md`. Not yet run on a rover.

### LiDAR group
LiDAR axes (`lidar.yaw_deg`, `lidar.mirror`), Camera / LiDAR alignment (`lidar.yaw_deg` fine offset), bandwidth and rate checks.

**RPLIDAR A2M12 (`lidar.kind: rplidar`, the hardware default): `mirror` and `yaw_deg` are CALIBRATE values.**
* `lidar.mirror: true` is the assumption that the A2M12 angles run clockwise seen from above (Slamtec's convention). If a wall the
  rover drives straight at shows up on the wrong side of the map (left / right swapped), set `mirror: false` and re-run the wall check.
* `lidar.yaw_deg` is the mounting angle of the unit's 0-degree mark relative to the robot front (CCW +). Find it with a tag or a wall
  straight ahead: the LiDAR point at the front of the rover must be on the robot's x axis. Measure, do not guess; the hardware profile
  keeps 0.0 until it is measured.
* `lidar.x_m` is the unit's position forward of the robot origin (CALIBRATE with the mount).

### Pose filter calibration with the tags (`filter_cal` + the Pose filters card) -- NEW
**Fixes / symptom when wrong**: a pose that jumps at every tag (filter too confident: it trusts odometry too much) or that lags behind reality for a long time
(too cautious); tag fixes rejected by the gate although the tag is right (tag sigma too small). **Needs**: stage 4+, a tag in view. **Tag noise (10 s, rover still)**:
put the rover 1.5-3 m from a tag and run the step: the scatter of ~100 tag fixes is the measurement noise; compared with `ekf.tag_sigma_pos0 + tag_sigma_pos_k * range`
(and yaw), set when more than a factor 2 off (`ekf.tag_sigma_pos0`, `ekf.tag_sigma_yaw0`). **Check**: run it again: PASS. A bias (every fix off the same way) is NOT in the
scatter: that is the focal length / tag size (above) or the tag position in Setup. **Process noise (passive, while driving)**: Vision tab > Pose filters: per filter the RMS
error against the tag fixes and the mean NIS; 3 = consistent. Above 4.5 = too confident, below 1.5 = too cautious; "Apply suggested noise scales" writes `ekf.noise_scale.<ukf|ekf|pf>`
(a multiplier of the process noise `q_*`), then collect a fresh window (8+ fixes closer than 3.5 m) and check the verdict is "consistent". Typical on sand with encoder slip: the
suggested scale is above 1. **Which filter**: `ekf.mode shadow` shows all three next to each other for one run; `chain [ukf, pf]` is the safe choice when the start pose may be wrong.

### YOLO models, ground projection (`yolo_cal`) and the pothole / object models
The ground projection (camera height, pitch, field of view) is shared by all models: the **YOLO ground projection** step (one rock at a measured distance, any model that
finds rocks) fixes `camera.pitch_deg`. A pothole becomes a crater at the floor point of the lower part of its box, a person or unknown object at the bottom edge of its box (feet),
so a wrong pitch shifts all of them along the viewing direction: check one object at a tape-measured distance after the calibration. Confidence and rate per model: Live tab
"Vision models". The pothole weights were trained on road photos: expect to raise `yolo.models.pothole.conf` or fine-tune on photos of your own arena (`models/README.md`).

**Object distance from one photo (no rock model needed)**: stand a person (or any COCO object) 2-3 m in front of the rover with the feet fully in view, save a camera frame and run
`python tools/vision_accuracy.py --photo pic.jpg --dist 2.5` (`--lat` for a side offset, `--model pothole|objects`, `--cls chair`). It prints the distance the code gets and
the `camera.pitch_deg` that makes it right. Set `camera.z_m` first. **Measured on rendered images** (`python tools/vision_accuracy.py`, person cut-out on a rendered sand floor,
1280x720): geometry right -> 1-5 % error at 1.5-8 m (median 0.05-0.08 m); config pitch 3 deg off -> 20-330 % too far, lost past ~6 m; one sample at 2.5 m recovered the pitch to
0.01 deg. The pitch matters more than anything else for object distance. **Your rover still has the profile's -10 deg (tilted up), never measured**: with it at 0.366 m the
camera does not see floor closer than ~2.9 m.

**Cut-off boxes** (`yolo.cut_frac`, 0.02): when a box reaches the bottom 2 % of the image the floor contact is not visible, and projecting the cut edge put a person at 1 m at
2.9 m. Such a box is now placed at the range where the nominal width (2 x `yolo.nominal_r`) looks that wide, never farther than the nearest visible floor, and is marked
`cut` (narrative: "person within 1.2 m"). Rendered test: errors at 1-3 m went from +40..+190 % to mostly -25..+5 % (reads closer: the safe side); a box that is also cut at the
side can still read too far (one case in the table). Tags: rendered 0.8-6 m under blur / dark / low contrast / noise, both pass modes: found every time, range error < 0.1 %.

### Tag multi-pass (`vision.pass_mode`)
No calibration; check it with `python tools/bench_vision.py --pass-mode all --webcam-run`: the per-pass table says which preprocessing finds tags on YOUR camera (`best` column);
drop passes that never win from `vision.passes` to save time. Keep `fallback` when the job time at your camera rate exceeds the frame period.

### Potential field (`lidar.field.*`)
Look at the map card: the white zone is where the body may never go (radius from `robot.length_m / width_m` and `safety.margin_m`: CALIBRATE those first), the colours outside it
the repulsive potential. Too close to rocks while driving: raise `cost_gain` or `rho0_m`; paths too long / refuses narrow gaps: lower `cost_gain` (0 = shortest path);
slow or zig-zag near obstacles: keep `apf_gain` at 0 (default) or lower `apf_max_deg`.

### Auto-tune experiments
Search sweep speed (`search.sweep_rate_rad_s`, `turn_pwm`), Minimum drive PWM (`hardware.pwm_min`), Turn PID (`approach.k_w`, `kd_w`), Acceleration limit (`safety.accel_mps2`), Approach trials, Command model (`cmd_model.v_gain`, `w_gain`), Drive straight (`hardware.trim_right`), Latencies (`camera.latency_s`, `cmd_model.lag_s`, `imu.predict_max_s`). Results are pending until Apply / Save.

### v8: the self-test page, quick check and report (`autonomy/selftest.py`, `autonomy/calreport.py`; review in `CALIB_REVIEW.md`)
* **Guided order**: *Run all* follows the list order. A step whose dependency FAILED is shown as `blocked` (with why) instead of producing a
  wrong number. Passive measurements (rover still, nothing asked) share ONE capture window per group, so the rover time is the longest of them,
  not the sum.
* **Proposals**: a step applies its result live (the next steps need it) but it stays a proposal: the detail pane shows *before -> after* per
  setting, **Discard** takes one back, **Save fixes** keeps them (and records when in `calibration_log.json` next to the learned map).
* **Quick check** (button): under 2 minutes of rover time, asks nothing, moves nothing, changes nothing. It re-measures what can be measured
  while standing still (LiDAR rate, IMU noise, depth floor plane, self-detection mask, tag vs depth) and says which stored setting no longer
  matches (`would change: depth.z_m 0.199 -> 0.35`).
* **Report** (button, printable): every step with result, time, duration and changes, and every `CALIBRATE` placeholder of `robot.yaml` with
  "placeholder" or "measured <when> by <step>".
* **Self-detection mask** (`selfmask`): rover standing still, nothing but the rover within 1.2 m: the returns of the arm / mast / cables are
  stored per LiDAR bin and per depth cell and removed before mapping / safety. The floor is never masked (the depth cell must be nearer
  than the floor plane), a mask that would hide more than `calibration.mask_max_deg` / `mask_max_depth_frac` is refused as "the world, not the
  rover", *Capture and pivot* keeps only what moves with the rover. A rock beyond the part (further range, same direction) is never hidden.
  While driving, a NEW unmasked return fixed to the rover goes into the problems list. File: `<memory dir>/self_mask.npz`.
* **Depth marker and field of view** (`depth_tag`): tag range from the picture vs the median depth inside the tag quad, at up to 3
  distances. `ratio = z_tag / z_depth` must be 1 +- `tagdepth.warn_ratio`. A wrong ratio is blamed on the tag size when the camera model is
  factory / calibrated, on the focal length when a pivot test (gyro, independent of tag size and depth) says so, and a tape distance checks
  the depth scale (`tagdepth.depth_scale`). With the rover still and a tag in view, the same comparison runs live in the core
  (`tagdepth.live_check`) and reports in the problems list.

## Troubleshooting

### "My distances are wrong"
1. Measure the printed tag; enter it in the slider "Printed tag size" (`vision.tag_size_m`).
2. Run **Camera focal length**. Turn on **check overlay** and compare the grid with tape on the floor.
3. Wrong only at one distance: tag size or the tape distance. Wrong by a constant factor everywhere: the focal length (hfov). Wrong near the horizon only: `camera.pitch_deg`.
4. Quick try: the **hfov slider** (Calibration group); distances and visual odometry follow at once. A calibration file (if present) takes precedence.
5. Check the camera delivers what the config says (Connections tab: size / fps): a 640x480 image with `camera.width: 1280` is rescaled automatically and logged.

### "Visual odometry drifts / has the wrong scale"
Run **Visual odometry vs tag range**. Ratio above 1: VO reads more than the truth: `camera.z_m` too large, or pitch wrong. Then check the floor has texture (VO refuses a plain floor: "floor too uniform"). `vo.scale` is the last resort.

### "It turns the wrong amount / the wrong way / keeps spinning"
Run **Turn direction and size**. The log says `turn sign mismatch` when the guard stopped a turn; `pivot stalled` when a pivot produced no rotation (stuck in sand: it does not turn harder).

### "The webcam is slow (8-15 fps)"
In dim light with automatic exposure many webcams drop to 8-15 fps. Set `camera.exposure` (slider "Camera exposure", e.g. -6) or add light; the health panel (Connections) shows the backend, format, delivered fps and a hint. DirectShow (default on Windows) or MSMF can be chosen in Connections; 960x540 / 640x480 can be selected there too.

## Measured accuracy

A known error is injected, the calibration runs, the recovered value is compared with the truth. **Ran in** says where: Webots (headless, `tools/webots_calib_check.py`, a temporary copy of the world, never your `worlds/*.wbt`) or the kinematic simulator (`tools/sim_calib_check.py`) for what Webots cannot do (no serial link / motors, no chessboard in the world, the IMU is an InertialUnit without a mounting rotation, the tag boards have no LiDAR pole, plain floor for VO).

### Webots (headless, `python tools/webots_calib_check.py`)

| calibration | injected error | truth | recovered | error | tolerance | result |
|---|---|---|---|---|---|---|
| cam_focal | Webots camera fieldOfView 0.80; config camera.hfov_rad 1.04 | 0.8 | 0.8108 | 1.35 | 2 % | PASS |
| camera (tag scale) | same world | 0.8 | 0.8108 | 1.35 | proposes the focal-length fix (single distance: 5 %) | PASS |
| cam_yaw | Webots camera rotated 4 deg (CCW) on the rover | 4 | 4.03 | 0.03 | +-0.7 deg | PASS |
| turn_check | none (normal rover): left 90 then right 90 | +90 / -90 deg | 85.8 / -85.8 |  | +-10 deg, no wrong-direction fix | PASS |

Notes: the Webots tag boards sit about 0.24 m in front of their pole position and the headless render is dim, so the `cam_focal` fit reports a range offset of -24 cm (the focal length is fitted WITH it) and the check lowers `vision.min_decision_margin` to 8. Distances 1.5 / 2.25 / 3.0 m (a tag under ~100 px wide is under-measured in this dim render: with 2 / 3 / 4 m the fit was 4.4 % off). The `camera` row ran after `cam_focal` in the same session, so it only confirms the range is accurate afterwards (1.76 m vs 1.76 m); its single-distance behaviour is in the simulator table. `turn_check` in Webots: measured left +86 / right -86 deg, no wrong-direction fix.

### Kinematic simulator (`python tools/sim_calib_check.py`)

| calibration | injected error | truth | recovered | tolerance | result | ran in |
|---|---|---|---|---|---|---|
| cam_focal | rendered hfov 0.8, config 1.04 | 0.8 | 0.8001 | 2 % | PASS | simulator |
| cam_focal | rendered hfov 1.3, config 1.04 | 1.3 | 1.289 | 2 % | PASS | simulator |
| camera (tag scale) | rendered hfov 0.80, config 1.04 | 0.8 | 0.8015 | proposes the focal fix (5 %) | PASS | simulator |
| cam_yaw | camera rotated 4 deg | 4 | 4.01 | +-0.7 deg | PASS | simulator |
| cam_lidar | lidar.yaw_deg 5 deg off | -5 | -4.95 | +-1 deg | PASS | simulator |
| imu_mount / imu_axes / gyro axes | IMU rotated [90, 0, 180] deg | R_true | error 10.1 deg | < 5 deg (known flaky 8-10 deg) | FAIL | simulator |
| gyro_scale | firmware sends deg/s | 0.01745 | 0.01745 | 2 % | PASS | simulator |
| imu_drift | gyro drift 3.0 deg/min | 3 | 3 | +-0.5 deg/min | PASS | simulator |
| turn_check (direction) | sides wired the other way (turn_sign -1) | invert_turn | hardware.invert_turn | proposes invert_turn, stops < 40 deg | PASS | simulator |
| turn_check (size) | IMU heading reads x0.5 | 2 | 1.992 | 25 % | PASS | simulator |
| turn_check (size) | IMU heading reads x2.0 | 0.5 | 0.4994 | 25 % | PASS | simulator |
| vo_scale | camera height 0.30 m, config 0.35 | 0.3 | 0.332 | flags camera.z_m, moves toward 0.30 | PASS | simulator |
| cmd_model v_gain | wheel gains / slip of the simulated rover | 1 | 0.947 | 10 % | PASS | simulator |
| cmd_model w_gain | turn slip 0.88 | 0.88 | 0.88 | 10 % | PASS | simulator |
| latency (camera) | camera frames arrive 100 ms late | 0.1 | 0.1 | +-0.03 s | PASS | simulator |

Notes and honest failures:
* **imu_mount**: FAIL (10.1 degrees off against the 5 degree target). One IMU sample per control step (20 Hz in the simulator) limits the forward-direction estimate of the push; the existing test allows 8 degrees and is known to be flaky (8-10). I tried averaging the braking part too: it made the synthetic mount test worse, so it was reverted. On the rover use "push it by hand" or a longer drive, and check with the attitude view.
* **vo_scale**: the simulated VO reads about 10 % short even with the right height, so the 17 % height error shows as a ratio of 1.05 and the proposed `camera.z_m` 0.332 moves toward the true 0.30 but does not reach it. The step names the right suspect (camera.z_m).
* **cmd_model v_gain**: 0.947 against a true 1.0 (5 % off); w_gain exact. `latency`: exact after fixing a one-frame quantisation in the simulator's frame delay.
* **cam_intrinsics (chessboard)**: not verified in Webots or the simulator (neither world contains a chessboard). Hardware-only steps (motors, turn_cal, straight, deadband, watchdog, bandwidth, IMU board / BNO055 calibration, RC) cannot run without a serial link: they report SKIPPED with the reason (table below).

### Every self-test step once in Webots (answering every optional prompt with Skip)

| step | status | message |
|---|---|---|
| links | pass | all required links up |
| rc | warn | no valid iBUS frames (transmitter off?). Firmware then allows host autonomy. |
| bandwidth | skipped | not a serial link (TCP or simulation): no baud limit |
| lidar_rate | warn | only 120 points/scan |
| lidar_axes | skipped | simulation: LiDAR frame is defined by the world file |
| imu | pass | IMU alive, noise 0.00 deg |
| imu_board | skipped | simulator / Webots: no sensor board |
| imu_cal | skipped | simulator / Webots: the simulated IMU is always calibrated |
| imu_mount | skipped | Webots: the simulated IMU already reports in the robot frame (an InertialUnit), there is no mounting rotation to find |
| imu_axes | skipped | Webots: the rover cannot be turned by hand |
| gyro_scale | pass | gyro is in rad/s (ratio 1.001) |
| imu_drift | pass | drift 0.00 deg/min while still; the filter now assumes 0.3 deg/min (with margin) |
| camera | pass | 42.4 fps, brightness 104, sharpness 85 |
| cam_focal | fail | need the tag at 2-3 different measured distances |
| cam_intrinsics | skipped | skipped |
| cam_yaw | skipped | skipped |
| cam_lidar | skipped | Webots: the tag boards have no pole at the LiDAR height, so the camera and LiDAR cannot see the same object (the kinematic simulator checks this step) |
| depth_floor | skipped | depth camera off (turn it on in Sensors on / off) |
| yolo_cal | skipped | YOLO off (turn it on in Sensors on / off) |
| vo_check | skipped | visual odometry off (turn it on in Sensors on / off) |
| vo_scale | skipped | visual odometry off (turn it on in Sensors on / off) |
| motors | skipped | no motor ESP32 attached (simulation/Webots) |
| turn_check | pass | left +86 deg, right -86 deg measured by IMU (asked +-90). turn rate 13 deg/s for a 17 deg/s command: cmd_model.w_gain = 0.737; the rover keeps turning |
| turn_cal | skipped | no motor ESP32 attached (simulation/Webots) |
| watchdog | skipped | no motor ESP32 attached (simulation/Webots) |
| mechanism | pass | mechanism board answered |

### Auto-tuner motions measured in the simulator (true rotation / path against the declared budget)

| experiment | true turning | true path | declared |
|---|---|---|---|
| Search sweep speed | 168 deg | 0 | 2 settings x 2 passes x 45 deg x 1.3 + 30 = 147 deg + guard slack |
| Turn PID | 119 deg | 0 | 2 x 1 x 2 x 30 deg x 1.4 + 30 |
| Acceleration limit | 14 deg | 3.69 m | 4.46 m |
| Command model | 41 deg | 0.92 m | 1.4 m |
| Latencies | 103 deg | 0 | about 200 deg |

(`tests/test_turns.py::TunerBudgetTests` asserts these against the declared budgets with the simulator's true motion; the declared numbers follow the experiment's settings.)



## Pattern test notes (v8)

* Run it after the turn calibration (`search.turn_pwm`, "Turn direction and size"): a square is only as good as the yaw source
  it is closed on (the segment table names it). On the real rover run it with the LiDAR stream healthy; a LiDAR watchdog hold
  shows as "held by safety" and aborts the run after `pattern.hold_abort_s` instead of silently skipping the turns (the
  2026-12-02 rover log: motors held, only the first leg ran).
* A square that closes in the simulator within 0.15 m / 10 deg measured by truth is the regression bar (tests/test_tools.py).

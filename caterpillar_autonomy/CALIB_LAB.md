# Calibration lab: every camera calibration checked against the TRUTH (Webots)

`python tools/calib_lab.py --case all --out calib_lab_out` (about 12 minutes, headless Webots; never edits `worlds/*.wbt`,
`config/` or `data/`). Results of the last run: `calib_lab_out/run3/calib_lab.json` + sample frames.

**The numbers below are from the small robot used until 2026-12-23** (camera 0.199 m high, level). The tool now takes the camera from `config/robot.yaml`
(0.60 m high, 12 deg down) and sets the boards higher to match. Not run in Webots since.

## The setup

A copy of `lunar_arena.wbt` with the rocks, craters and arena tags removed, and:

* **5 chessboards** (9 x 6 inner corners, 30 mm squares): three on an east wall (x = 4.6 m, facing west) at different heights and
  tilts (upright / tilted back 28 deg / tilted forward 22 deg + rotated 12 deg), two on a west wall (x = 1.0 m) high and low so the
  views also cover the top and bottom of the image.
* **A tag pattern**: six 16 cm tag36h11 tags (ids 10-15) in two rows (14 and 48 cm high) on the east wall, plus three tilted 45 deg
  near the floor (ids 16-18) half a metre in front. Every corner's position is known exactly.
* The robot is **teleported** to 63 known poses in front of the boards and 9 in front of the pattern; at each one the raw frame
  (`/frame_raw.png`) and the true pose are saved.

Two worlds: `clean` (the world's camera: fov 1.04, level, mount x 0 / y 0.011 / z 0.199 m) and `lens_tilt` (+ radial lens
distortion, camera pitched 6 deg down and yawed 3 deg: the errors a real webcam on a bracket has).

## What is checked

| | What | Against |
|---|---|---|
| A | chessboard intrinsics, offline (`cv2.calibrateCamera` on the saved views) | true fx = 320 / tan(fov / 2) = 558.9 px, centre (320, 240) |
| B | the **self-test step `cam_intrinsics`** through the dashboard API while a thread teleports the robot (the rover's code path) | same |
| C | the camera **mount** from the tag pattern (`autonomy/extrinsics.py`), with the config's hfov model and with the chessboard model | the mount written into the world |
| D | tag positions from the real `TagDetector` (robot frame), with the config mount / true mount / measured mount | the true tag positions |
| E | the **new self-test step `cam_mount`** through the API (robot at a known spot, `calib_pattern` measured from it) | the mount written into the world |

## Results (run 3)

| | clean | lens_tilt |
|---|---|---|
| A chessboard (offline) | fx 557.7, cx 319.3, cy 240.1, rms 0.33 px, 40 / 63 views | fx 531.2, cx 316.2, **cy 224.2**, k1 -0.169, rms 0.36 px, 26 / 63 |
| B `cam_intrinsics` step | **PASS** fx 559, rms 0.16 px | **WARN** (new check): principal point 5 % off centre |
| C mount, hfov model | pitch 0.06, yaw -0.05 deg, z 0.199 m, 0.3 px | pitch 5.43 (6), yaw 2.46 (3), z 0.188 m, 2.6 px |
| C mount, chessboard model | pitch 0.09, yaw 0.03 deg | pitch 4.82, yaw 3.58, z 0.201 m, 1.2 px |
| E `cam_mount` step | **PASS** pitch 0.04, yaw -0.06 deg, z 0.198 m | **PASS** pitch 5.38, yaw 2.46 deg, z 0.188 m |
| D tags, config as it is | 0.4 cm (median) | 9.4 cm |
| D tags, true mount, hfov | 0.4 cm | 6.5 cm (the lens, not corrected) |
| D tags, measured mount, hfov | 0.5 cm | 2.6 cm |
| D tags, measured mount + chessboard | 0.6 cm | **1.3 cm** |

## What this taught (the reasoning)

1. **Both self-test steps work end to end.** `cam_intrinsics` had never been run anywhere (CLAUDE.md open item); in the clean
   world it recovers fx to 0.1 %. The new `cam_mount` finds the mount to 1 mm / 0.06 deg when the lens is ideal.
2. **Judge a calibration by where the tags land, not by each number.** With the distorted lens the chessboard's principal point
   is 16 px low and the pattern then says pitch 4.8 deg instead of 6. Each number is "wrong", but the pair is self-consistent: tags
   land within 1.3 cm, better than with the TRUE mount and the chessboard model (7.0 cm). The lab therefore reports D, and the
   steps should be run in this order on the rover: chessboard first, then `cam_mount`, both with the same camera settings.
3. **Webots' lens model is not OpenCV's.** The fitted k1 is -0.169 for Webots' -0.22: -0.22 x (558.9 / 640)^2 = -0.168, so Webots
   normalises the radius by the image width, not the focal length, and the distorted image has a different effective fx (531).
   Do not compare coefficients across the two; compare D.
4. **Why cy was biased here, and why the rover is better off.** The lab can only move the robot (slide and turn on the floor);
   the boards' tilts are fixed, and with the camera pitched down the high board leaves the view. The views do not constrain the
   vertical centre well, and it trades off against the distortion. A board held by hand moves in every axis. The step now
   **warns when the principal point is more than 3 % from the image centre** (it caught both lens_tilt runs).
5. **The single biggest win for the rover is the mount.** Measured mount alone took the tag error from 9.4 to 2.6 cm; the camera
   pitch on the rover was never measured, and object distances on the floor depend on it far more than tag positions do (3 deg off
   = 20-330 % range error, CLAUDE.md).

## Doing it on the real rover

1. **Chessboard** (`Camera intrinsics (chessboard)`): print 10 x 7 squares, glue it flat, measure a square. Move it slowly: centre,
   all four corners, the TOP and BOTTOM edges, near and far, tilted both ways. PASS needs rms < 0.8 px and the principal point
   within 3 % of the centre.
2. **Tag pattern** (`Camera mount from a tag pattern`, new): print six tag36h11 tags (ids 10-15), black square 16 cm (or set
   `calib_pattern.board.size_m`). Fix them on a flat board standing square to the rover, 1.5 m in front of the rover origin, in
   two rows (about 20 and 55 cm high) and three columns (40 cm apart): the default `calib_pattern` in `config/robot.yaml`
   describes exactly this. Measure where they really are and edit the numbers; the rover must stand still. The step applies
   `camera.pitch_deg`, `camera.yaw_deg` and `camera.z_m` (x / y are only reported) and refuses a poor fit (rms > 3 px or the pitch
   wandering > 1 deg between frames), which usually means a tag is not where `calib_pattern` says.
3. Check with `tools/vision_accuracy.py --photo` and a tape: a tag at a measured spot should land within a few cm.

## Files

`tools/calib_lab.py` (world, capture, analysis), `autonomy/extrinsics.py` (pattern geometry, PnP over all tags, angle
conventions), `selftest.t_cam_mount`, the principal-point check in `selftest.t_cam_intrinsics`, `calib_pattern` in
`config/robot.yaml`, `tests/test_extrinsics.py`. The other calibration checks (`tools/webots_calib_check.py`,
`tools/sim_calib_check.py`) were rerun on this branch: Webots focal length 1.3 %, camera yaw 4.03 deg (4), turn check +-85.8 deg;
simulator 15 / 16 PASS, the one FAIL is the known IMU-mount case (10 deg, CLAUDE.md).

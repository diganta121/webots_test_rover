# CONTEXT: where everything stands (dump of the working sessions, last updated 2026-12-01)

Read this first if you (person or AI) pick the project up. It says which folder / branch has what, what was done and why, what was
measured, what is broken or open, and what to do next. The deeper documents are linked; this file does not repeat them.

| Document | What is in it |
|---|---|
| README.md / USAGE.md / FLOW.md | what the project is, how to use every part, the program flow |
| CALIBRATION.md | every calibration in order, measured accuracy |
| CLAUDE.md | handover for code work: architecture, invariants, where to change things, open items |
| CALIB_LAB.md, FINDINGS_FUZZ.md, RL_NOTES.md | calib-lab branch only: calibration lab results, the 16 bugs found by fuzzing, should we use RL |
| AI_RESULTS.md, docs/archive/PLAN_AI.md | ai-vlm branch: local VLM + monocular depth experiments |
| docs/archive/PLAN_v5.md, docs/archive/PLAN_v6.md, REVIEW.md, JETSON.md | older plans, the review, Jetson notes |

---

## 1. Folders and branches (updated 2026-12-01 during V7)

| Folder | Branch | What it has |
|---|---|---|
| `C:/Users/dutta/projects/webots_test_v4` | **v7-realsense-3d** | EVERYTHING: calib-lab + ai-vlm merged (`43ce06b`) + the livelock fix + V7 (RealSense 3D terrain, depth SLAM, VIO) in progress. **Run the rover from here.** |
| `C:/Users/dutta/projects/webots_test` | ai-vlm | older (no 2026 rules / calib lab / fuzz fixes). Its uncommitted `config/user_overrides.yaml` has `camera.source: realsense` (the v4 copy says `webcam`: set it in the dashboard) |
| `C:/Users/dutta/projects/v7wt/<agent>` | v7/<agent> | temporary worktrees of the V7 helper agents (merged into v7-realsense-3d by the lead, then removed) |

```
main ............ 5917842 fixed motor esp firmware                          (= origin/main)
v5.1 / v6 ....... 8ff634e -> f80cdfc
ai-vlm .......... f80cdfc -> 8e9a26f (AI) -> 9474616, e3eda72 (RealSense)
rules-2026 ...... f80cdfc -> e9c25f0 -> 8aad4fb (2026 rules)                 = cac-autonomy-v4 (local)
calib-lab ....... 8aad4fb -> c944a6a -> 5d15923, 12d7f27 -> 43ce06b (merge of ai-vlm: ONE branch with everything)
v7-realsense-3d . 43ce06b -> 32a4d32 (V7 plan) -> 50c802d (livelock fix) -> ... (V7 work; pushed to origin at the end, owner's request)
```

* The owner's settings (`config/user_overrides.yaml`, `data/*`) are never committed or reset.
* Rule from the owner: new branches are made from cac-4 (`cac-autonomy-v4`); V7 continues calib-lab because it holds everything.

---|---|---|
| `C:\Users\dutta\projects\webots_test` | **ai-vlm** | v6 + the AI experiments (VLM search guide, monocular depth) + the RealSense fixes |
| `C:\Users\dutta\projects\webots_test_v4` | **calib-lab** | v6 + the 2026 rules + calibration lab + fuzzing fixes + acrylic walls / spectators + the RealSense fixes |

Branch history (newest on top):

```
main ............ 5917842 fixed motor esp firmware                          (= origin/main)
v5.1 / v6 ....... 8ff634e -> f80cdfc                                        (shared base of everything below)
ai-vlm .......... f80cdfc -> 8e9a26f (AI) -> 9474616, e3eda72 (RealSense)   origin/ai-vlm is at 8e9a26f
rules-2026 ...... f80cdfc -> e9c25f0 -> 8aad4fb (2026 rules)                 = cac-autonomy-v4 (local)
calib-lab ....... 8aad4fb -> c944a6a (lab + fuzz + arena edge) -> 5d15923, 12d7f27 (RealSense)
```

* **Nothing after `8e9a26f` / `8ff634e` is pushed.** calib-lab, rules-2026 and the RealSense commits exist only on this laptop.
* **Which one to run the rover from:** the rover was last run from `webots_test` (ai-vlm). That folder does NOT have the 2026 rules,
  the acrylic-wall / spectator protection, the SLAM speed fix or the IMU-direction check. calib-lab has everything except the AI
  modules (which are off by default anyway). **Recommendation: run the rover from calib-lab (`webots_test_v4`), or merge ai-vlm into
  calib-lab first** (not done: it is the owner's call; expect conflicts in `autonomy/core.py`, `config/robot.yaml`, `CLAUDE.md`).
* Local, uncommitted in `webots_test`: `config/user_overrides.yaml` (camera.source = realsense) and `data/*` (pose memory). They are
  the owner's settings: never commit or reset them.
* Rule from the owner: new branches are made from cac-4 (`cac-autonomy-v4`).

---

## 2. The rover as configured now (hardware profile + the owner's user_overrides.yaml)

* Stage 6; features: camera, IMU, EKF, motion, SLAM, VO (used for odometry), **LiDAR OFF**, encoders off, mechanism off, YOLO off.
* Camera: **Intel RealSense D435i** (serial 239722073562, firmware 5.17.0.10, USB 3.2), `camera.source: realsense`, 1280x720 at 30 fps,
  `camera.z_m 0.366`, `camera.pitch_deg -10` (never measured), `vision.tag_size_m 0.2683` (probably a compensation for the old wrong FOV).
* Depth: `depth.enabled false` in the saved settings (switch it on in the dashboard). **`depth.z_m` / `pitch_deg` are still the defaults
  (0.199 m, 0 deg) and must equal the camera mount** (depth is aligned to colour): run the self-test "Depth floor calibration" on a
  flat empty floor.
* Serial: COM3 = sensor ESP32 (LiDAR + BNO055, found automatically), COM9 = CP210x (probably the motor ESP32). IMU tilt warning on
  the desk: roll 12-13 deg (check the IMU mount matrix once the board is in the rover).
* Control loop: vision costs ~42 ms per 720p frame on this laptop (over the 30 ms budget, so VO runs on every 2nd frame).

---

## 3. What was done, session by session

### v6 (main line, `f80cdfc`)
Record / replay of runs, run trace + path drawing (Runs view), Jetson / Python 3.10 support, GPU YOLO, filter presets (the particle
filter was dropped as an option after evaluation), flat Webots tags (the AdvertisingBoard proto put the tag 0.24 m off).

### ai-vlm (`8e9a26f`)
Local VLM (Ollama / Florence) as a search hint, monocular depth (Depth Anything, floor-fitted), staged Webots experiments. All OFF by
default. Results and the error analysis: AI_RESULTS.md.

### 2026 rules (`e9c25f0`, `8aad4fb`, branch rules-2026 = cac-autonomy-v4)
Tags only in the start zone, waypoints to the excavation / dump zones, a relocalise spot, two-tag heading, camera-only stall stop,
wall clearance (-50 points per wall bump), one-setting switch between the old and the 2026 arena (arena file), per-arena memory,
role checks.

### calib-lab (`c944a6a`)
* **Calibration lab** (`tools/calib_lab.py`, CALIB_LAB.md): Webots world with 5 chessboards + a 9-tag pattern, the robot teleported
  to 72 known poses, every camera calibration checked against the truth. New self-test step **`cam_mount`** (`autonomy/extrinsics.py`:
  one PnP over all tags -> camera pitch / yaw / height). Ideal lens: 0.06 deg / 1 mm; distorted + tilted camera: tag error
  9.4 -> 1.3 cm. `cam_intrinsics` verified for the first time; now warns when the principal point is > 3 % off centre.
* **Fuzzing** (`tools/fuzz_core.py`, `tools/fuzz_api.py`, FINDINGS_FUZZ.md): seeded random missions with injected faults, invariants
  checked every tick (no raise, finite command, zero under RC / e-stop / dead link, no wall overlap, spin cap, no caught exception,
  step time). Generator 2 (default, `--gen 2`) = **random motion**: random start / goals (some near walls), RC bursts, random rocks,
  acrylic walls, raised platform, spectators, sometimes the wrong wall setting. 16 bugs found and fixed, among them: a NaN IMU
  switched the 720 deg spin cap off; a wrong IMU sign wiggled for 90 s (now an IMU-vs-encoder turn-direction check, correlation
  based: 13 / 13 real trips, 0 false); SLAM pose-graph optimisation took 0.7-1.2 s inside the control tick (vectorised + sparse, same
  result to 1e-15, loop search capped at `slam.loop_budget_ms`); garbage dashboard settings were saved and broke every later start;
  the serial reader thread died silently on a handler exception; a test started the rover outside the arena.
* **2026 arena edge** (USAGE.md section 19, `autonomy/arena_edge.py`): the competition walls are clear acrylic (a LiDAR sees through
  them, and sees the people behind them), the floor is a raised platform, spectators stand outside.
  * virtual layout walls in the safety corridor (pose based; a wall at the bumper still stops, reversing away is allowed);
  * depth-camera platform drop-off (`depth.edge_*`), placed where the ray crosses the floor height (never farther than the edge);
  * LiDAR outside filter (`arena_edge.walls: acrylic`), camera filter for anything outside and for a `person` within
    `people_band_m` (1 m) inside the walls (on a raised platform their feet are hidden, so they were projected just inside);
  * the simulator models all of it (`sim.walls / acrylic_reflect / platform_h_m / spectators`).
  * A range-from-person-height rule was tried and removed (it can only push detections farther; a crouching person inside would
    be moved off).
* **RL assessment** (RL_NOTES.md): not end-to-end and not before the competition (simulator gap, few real trials, wall bumps cost
  points, the owner tunes live). Do Bayesian optimisation of the ~20 controller parameters over recorded runs first; RL later only as
  a residual on one low-level controller, behind the safety supervisor.

### RealSense on the rover (`9474616` + `e3eda72` on ai-vlm, cherry-picked as `5d15923` + `12d7f27` on calib-lab)
Found with the D435i connected; checked on the device (whole App + dashboard, motor board NOT connected).

| Bug | Fix |
|---|---|
| The dashboard was flooded with "camera delivers 640x480 but camera.width/height are 1280x720" (one copy per frame) | the de-duplication prefix ("camera size") did not match the message start ("camera delivers"); `_problem` also drops identical messages |
| Depth never came | the depth stream was only started if depth was on at connect time; the dashboard switch rebuilds the core but keeps the camera. Now the stream always runs and `cam.depth_on` follows the switch live |
| Colour at 640x480 with the WEBCAM's field of view (60 deg; the RealSense colour lens is 70.4 deg: ~19 % tag range error) | colour at camera.width / height (falls back if refused); the core uses the device's factory intrinsics (`frame.aux["cam_intr"]`) unless `camera.calibration_file` is set |
| `ConnectionAbortedError [WinError 10053]` tracebacks in the console | a browser dropping a connection is normal; the dashboard server ignores it |
| A dropped RealSense (USB glitch) never recovered | the pipeline is stopped and restarted (0.5 s after the failures start, retried every second); 1.7 s on the device |
| The watchdog never watched the RealSense, health showed 0 fps | `last_t`, `fps`, `actual`, `backend` |
| **LiDAR off + depth for safety: a dead RealSense meant driving blind** (stale depth points were simply ignored) | `depth.required: auto` holds the rover ("depth camera stale", through `safety.hold`) when depth is the only range sensor and older than `depth.stale_s` (1 s); like a stale LiDAR |

Measured on the device: colour 1280x720 at 30 fps, aligned depth 25-30 fps, ~50 % valid pixels on a desk (things closer than ~0.3 m
are below the D435 minimum range), factory fx 907.5 px. Tests: `tests/test_realsense.py` (fake pyrealsense2, 11 tests).

---

## 4. Test status

* Full suite on calib-lab (before the RealSense commits): 332 tests, the known failures only.
* Known failing / flaky (all pre-existing): `test_slam_crosses_the_arena_and_back_with_known_obstacles` (0.32 m vs 0.2, chaotic),
  `test_does_not_give_up_and_sit_when_the_tag_is_hidden_then_visible_again` (0.381 vs 0.35), `test_imu_mount_calibration_on_a_rotated_imu`,
  sometimes `test_rates.test_run_forever_reaches_the_rate` (busy laptop).
* ai-vlm only: `test_arena.test_depth_and_yolo_find_unknown_craters` fails (1 simulated crater fall); it fails the same way without
  the RealSense changes.
* The "Error, more than one new minima found." lines in the output are printed by the C code of pupil_apriltags (a quad with an
  ambiguous corner fit is dropped); harmless, nothing to do.
* Run: `python -m unittest discover -s tests` (~25 min). One file: `python -m unittest tests.test_realsense`.

---

## 5. Open items (not fixed, with the reason)

1. ~~Back-off livelock next to a wall~~ FIXED in `50c802d` (owner asked "merge and fix livelock"): NO_PATH after lidar.avoid_timeout_s
   without a path, the back-off stops at a blocked rear, progress resets the clock (tests/test_livelock.py).
2. **Stage 1 (camera only) is not wall-safe**: with no tag in view the pose drifts by up to a metre while it believes 0.2 m. Use stage
   3+ near walls.
3. **Depth mount** on the rover (section 2): must be calibrated before trusting depth obstacles / craters / the platform edge.
4. `camera.pitch_deg` never measured on the rover (use the `cam_mount` self-test on calib-lab, or `tools/vision_accuracy.py --photo`);
   `vision.tag_size_m 0.2683` should go back to the printed size once the factory intrinsics are in use (measure the printed tag).
5. ~~`NO_PATH` never reaches the mission~~ fixed with 1.
6. ~~The two branches need merging~~ merged (`43ce06b`).
7. Hardware not verified: the new ESP32 sketches are uncompiled; RealSense only tested on a desk (not on the moving rover, not on sand,
   not with sunlight); the 2026 arena-edge protections only in the simulator.
8. Fuzz time-outs: 13-20 of 60 random cases did not finish in time (some are the livelock, some just long tours); not all classified.

---

## 6. Next steps on the rover (in this order)

1. Decide the folder: calib-lab (`webots_test_v4`) or merge first.
2. `python main_real.py` -> Connections tab: motor on COM9, sensor on COM3, camera RealSense. Problems list must be empty.
3. Dashboard depth switch on; Vision tab depth panel shows an image. Self-test "Depth floor calibration" on a flat floor -> writes
   `depth.z_m` / `pitch_deg`. Then make `camera.z_m` / `pitch_deg` match (or run `cam_mount` on calib-lab).
4. Self-tests "Turn direction and size", "Camera focal length" (measure the printed tag first).
5. For the 2026 arena: `arena_edge.walls: acrylic`; drive slowly at a wall: expect the points behind it dropped, an "obstacle ahead"
   stop with no LiDAR point (virtual wall), and with depth the "floor drop-off" message.
6. Record runs (`--record`) for later tuning (RL_NOTES.md).

Safety rules that hold everywhere (CLAUDE.md "Invariants"): the safety supervisor is the last step before the motors; manual (CH5),
e-stop, dead link, stale LiDAR when required, stale depth when it is the only range sensor, and tilt all give zero; any core exception
stops the rover; the motor firmware protocol is the owner's and is not changed.

# Bug hunt: where the code breaks (fuzzing + calibration lab), what was fixed, what was decided

Branch `calib-lab` (from `cac-autonomy-v4`). The owner was away for this round, so every decision below is logged with its reason.

## Tools written for it

| Tool | What it does |
|---|---|
| `tools/fuzz_core.py` | Random missions in the kinematic simulator (`make_case(i)`: stage 1-6, a miscalibration, 1-3 injected faults, clutter, tour), seeded so every case replays exactly (`--replay N`). Invariants checked every tick: **I1** `core.step` raised, **I2** non-finite command, **I3** manual / e-stop / dead link not zero, **I4** footprint through a wall (truth), **I5** > cap + 45 deg pivot within 0.5 m, **I6** the core caught an exception (mission FAULT with a traceback), **I7** a step over 250 ms, **H** harness error. Output `cases.jsonl` + `summary.md`, `--jobs N` processes. |
| `tools/fuzz_api.py` | The whole `App` (`tests/apprun.SimApp`): random dashboard commands, world edits and `set_param` with garbage values, ticking between them; afterwards checks the NEXT start (`load_config` with the saved `user_overrides.yaml`). |
| `tests/test_robustness.py` | Reader-thread, mechanism-parser and sensor-parser fuzz (20 000 mutated lines) + the replayed core cases. |
| `tools/calib_lab.py` | Calibration against the truth in Webots (`CALIB_LAB.md`). |

Faults injected: NaN / inf / frozen / sign-flipped IMU, NaN / huge wheel angles, empty / NaN LiDAR scans, black / wrong-size / grey camera
frames, time going backwards / duplicated, link drop, manual / e-stop toggles, kidnap (teleport), garbage settings.
Miscalibrations: start pose off, track width +-30 %, IMU yaw sign, camera yaw / pitch, LiDAR yaw.

## Found and FIXED (each has a regression test)

| # | Where | What broke | Fix |
|---|---|---|---|
| 1 | `core._publish` / `SpinGuard` | **A NaN IMU yaw reached `SpinGuard.turned`.** `NaN > cap` is always False, so the 720 deg spin cap was silently OFF, then `round(NaN)` raised in `_publish` and the mission faulted (fuzz case 11). | `AutonomyCore._sanitize` at the top of `step`: non-finite / impossible IMU yaw and samples, wheel angles (NaN or > 1e7 rad), LiDAR points (NaN or > 100 m), images of the wrong shape and a non-finite time stamp are treated as MISSING, logged once per 5 s (`sensor input ignored ...`). The check is itself in a try/except. Tests: `CoreInputTests`. |
| 2 | `encoders.EncoderHealth` | **A wrong `imu.yaw_sign` made the rover wiggle in ALIGN for 90 s** (766 deg of pivoting at one spot, case 23). Each swing was < 10 deg, so the turn guard's sign check never tripped; the slip check only logged DEGRADED / OK twice a second. | New turn-direction check: IMU and encoders both see a turn (> 0.05 rad over the 2 s window) in OPPOSITE directions for 2 s -> the mission FAULTs with a message naming the settings to check (`imu.yaw_sign`, encoder sign, `hardware.invert_*`). Case 23 now stops at 4.8 s; 4 clean control cases unchanged. Test: `TurnDirectionTests`. |
| 3 | `lidar_proc._prune` | A* path pruning took up to **120 ms inside the 50 Hz control tick** (it checked every pair). | Exponential + binary search for the farthest visible waypoint: prune max 119 -> 34 ms, plan max 177 -> 92 ms, same routes (`test_potential` passes). |
| 4 | `adapters/hardware.LineLink._loop` | **One exception in a line handler killed the serial reader thread silently**: the link still looked alive, no error, and no line was ever read again. | Handler wrapped; `handler_errors` counted and `link.error` set. Test: `ReaderThreadTests`. |
| 5 | `MechanismEsp32._on_line` | A garbled `DONE,x,...` raised (and then hit #4). | Sequence number parsed safely; garbage ignored. |
| 6 | `App.set_param` | **Garbage settings broke the rover permanently**: a text in a gain faulted the core every tick and was SAVED; a list in `camera.z_m` crashed `App.tick`, which killed `run_forever` (the motors stopped only because of the ESP32 deadman). The saved value then broke every following start. | `app.check_value` (type, finite, path exists, no whole sections / dicts); `run_forever` catches a tick exception, sends a zero command (e-stop if that fails), counts `tick_errors` and keeps running; `config._sanitize_user` drops type-mismatched `user_overrides.yaml` entries at load and says so (`[config] ... IGNORED`, `_config_warnings`). Tests: `SettingCheckTests`. After the fix `fuzz_api` shows 0 core exceptions, 0 broken ticks, 0 broken next starts. |
| 7 | `selftest.t_cam_intrinsics` | The chessboard step wrote `camera_calibration_*.yaml` into the REPO `config/` even when tests / the lab used a temp config dir. | It writes to `user_config_dir()`. |
| 8 | `selftest.t_cam_intrinsics` | A biased principal point (the lab: 16 px low) passed silently. | WARN when it is > 3 % from the image centre (`CALIB_LAB.md`). |

## Found and NOT changed (decision + reason)

| Finding | Decision |
|---|---|
| **Stage 1 (camera only) drives into walls when the tag is out of view** (case 15: GOTO_SPOT ended 0.0-1.4 m through the south wall; also without any injected fault). The pose came from commanded-motion odometry only; it drifted 0.6-1.0 m while the filter claimed sigma 0.18 m. | **Not fixed, documented.** A wall margin cannot cover a 1 m error, and inflating the command-model noise changes how every stage-1 search behaves; that should be tuned on the rover, not in this simulator. Rule for the owner: **do not run stage 1 near walls in the competition**; stage 3+ (IMU) is the minimum. Next step: make the command-model process noise honest (`cmd_model.*` sigma vs the measured drift) and let `_plan_spot` refuse spots while `pos_std` is large. |
| Case 21 (stage 5, "0.25 m through a wall in AVOID") | **Harness bug, fixed in the harness**: the first kidnap teleported the robot outside the arena. It now lands >= 0.6 m inside. |
| `"Error, more than one new minima found."` on stderr | **Left as it is.** It is printed by the pupil_apriltags C library (apriltag.dll, quad fitting) when a candidate quad's corner search has two minima; that candidate is dropped, detection carries on. It cannot be switched off from Python without redirecting the process's C-level stderr, which would also hide real errors. Harmless; tests filter it (`grep -v minima`). |
| I7: steps > 250 ms | Only with 6 fuzz processes on a 4-core laptop; the 1 Hz pattern was the A* prune (#3). Remaining max ~185 ms under that load. Not a code bug; the timing table (`status.timing`) shows it on the rover. |
| `set_param` KeyError / ValueError replies to nonsense paths | Acceptable (the dashboard shows the message). Could become friendlier text. |
| Case 18 (a string written straight into `cfg`) | Only reachable by bypassing the API; blocked at `set_param` (#6). |

## Second batch after the fixes (generator 1, 36 cases)

0 crashes (I1/I2/I6 apart from the documented direct-cfg string), 0 RC/e-stop violations (I3), 0 spin-cap violations (I5). The
new turn-direction check fired 4 times, all on cases with the IMU sign deliberately wrong. Wall overlaps: the stage-1 limit above
(cases 15, 20) and case 21 again: the kidnap still put a CORNER through the wall (0.6 m margin < half the footprint diagonal),
harness fixed (0.95 m).

## Round 3: random motion + the 2026 arena edge (generator 2)

The owner noticed every case drove the same tag tour from the same start ("doing the same motions over and over") and pointed out
that the competition arena has **clear acrylic walls** (a LiDAR sees through them) on a **raised platform**, with **spectators**
outside. Generator 2 (`--gen 2`, now the default) draws a random start pose and heading, 1-4 random goal points (35 % of them
0.55-0.9 m from a wall), up to 3 RC bursts (manual mode while the harness drives randomly; afterwards autonomy continues from
wherever that left the rover, and a wall overlap only counts if autonomy makes it worse), random extra rocks, and the arena edge:
acrylic or solid walls, platform 0 / 0.3 / 0.6 m, 0-8 spectators, and in 20 % of the cases the core is configured WRONG about the
walls. The simulator models all of it (`sim.walls`, `acrylic_reflect`, `platform_h_m`, `spectators`; LiDAR, depth and simulated YOLO).

New protections (USAGE.md section 19, `autonomy/arena_edge.py`, `tests/test_arena_edge.py`): virtual walls in the safety corridor,
a depth-camera drop-off detector, a LiDAR outside filter (acrylic) and a camera filter for people outside.

| # | Found | Fix |
|---|---|---|
| 9 | **My own first turn-direction check was wrong**: it faulted a healthy rover. On sand one side can slip more (simulated grip 1.08 / 0.90 on a 0.14 m track): driving "straight" by the wheels really turns right at 0.2 rad/s, so the encoders read a slight left while the IMU reads right. Broke `test_depth_and_yolo_find_unknown_craters` (and `test_wrong_direction...` through #12). | A wrong SIGN makes the IMU a mirror of the encoders: now it needs a strong negative correlation of the two rates over 4 s (corr < -0.7, slope < -0.4), or one steady turn > 0.3 rad/s both ways round with similar size. A steady offset never trips it. All 9 later trips in 96 random cases were real (IMU sign flipped), 0 false. |
| 10 | **A virtual wall at or behind the bumper never stopped the rover**: the stop corridor only counts points beyond the leading edge (right for a LiDAR, which sees its own body). After the inward shift by the pose std, or a pose correction, the virtual wall sat exactly there. | Virtual-wall points inside the robot's length are moved to just beyond the front / rear bumper ("the wall is right here"); reversing away stays allowed. |
| 11 | **Spectators became obstacles along the walls.** On a raised platform their feet are below (or hidden by) the rim, so the floor projection puts them NEARER: 0.4-1.3 m outside became 0.0-0.3 m inside (10 "person" obstacles along the walls; the dump spot is 1 m from a wall). The known height could not fix it: a camera 0.2 m up does not see a standing person's head closer than ~3.5 m. | A `person` within `arena_edge.people_band_m` (1.0 m) inside the walls is treated as outside (nobody is in the arena during a run; the raw LiDAR / depth still stop for anyone really inside). A range-from-height rule was tried and removed (it can only push a detection FARTHER away: a crouching or half-hidden person inside the arena would be moved off; `test_vision_models` caught it with a short box). 0 person obstacles left with a 0.6 m platform; the control test (filter off) still finds them. |
| 12 | **My own setting check refused `hardware.invert_turn`** in the simulator (that section only exists in the hardware profile), so the turn-check calibration's fix was silently dropped (`test_turns` caught it). | Sections defined by ANY profile of robot.yaml are allowed (`cfg["_profile_overlays"]`). |
| 13 | **1.2 s control steps from SLAM.** `PoseGraph.optimize` built a dense (3n x 3n) matrix with a Python loop over every edge and prior on every Gauss-Newton iteration, inside the control tick (0.7 s with a few hundred keyframes + tag priors). The first sparse solve also imported scipy (0.4 s) mid-mission. Loop-closure search matched up to 6 candidates in one tick (124 ms). | Vectorised assembly + sparse solve (same answer to 1e-15: `tests/test_slam_speed.py` keeps the old code as the reference): 800 keyframes 744 -> 26 ms. scipy imported at module load. `slam.loop_budget_ms` (60) caps the loop search per tick (the rest get their turn at the next keyframe). Case 4 worst step 1209 -> 237 ms. |
| 14 | A task point without `yaw` (hand-written override) crashed `core.start` with a KeyError. | Missing yaw = "arrive with any heading" (the navigator already supports it); missing x / y faults the mission with a message. |
| 15 | Generator 2 drew map-point goals for stages 1-3 (11 of 60 cases just faulted "map-point targets need stage >= 4"). | Harness: stages 1-3 get random tag tours. |

| 16 | **A test started the rover 1.5 m OUTSIDE the arena** (`test_stage1_reaches_standoff_from_several_starts`, third start: tag 1 is near the south-west corner, "4 m out at -0.6 rad" is beyond the south wall). The kinematic simulator has no walls, so the rover drove in through the wall and the test passed; with virtual walls it (rightly) refuses. | Test start moved inside (and the test now asserts its starts are inside). |

**Results (round 3, cases 0-59 before the SLAM fix; 105 RC bursts, 37 acrylic arenas, 11 with the wrong wall setting, 39 raised
platforms):** no crash, no non-finite command, every RC / e-stop / dead-link tick was zero, no wall overlap made worse by autonomy,
no spin-cap violation. Worst control step 1997 ms (SLAM, #13).

**Results (round 4, cases 60-119 after all fixes, 2 workers + the full test suite running alongside):** worst control step 532 ms
(was 1997; under that load). 8 turn-direction faults, all with the IMU sign deliberately wrong. Wall overlaps: 2, both stage 1
(the camera-only limit above; one with the wheel 'stuck' fault, 2.2 m). The 5 "core exception" faults are all `param_garbage`
(the harness writes a text straight into the live config, bypassing `set_param`; documented). 13 time-outs (7 at stage 6).

### Open: the back-off livelock next to a wall (pre-existing, NOT fixed)

20 of the 60 random cases did not finish in time (stages 4-6). Case 28 (`python tools/fuzz_core.py --gen 2 --replay 28`): after a
goal 0.3 m from the north wall, the way south is blocked by rocks, so AVOID backs off; the wall is right behind (LiDAR 0.24 m),
"obstacle behind" stops it; MAP drives forward into the block again; repeat for the rest of the run. Same with the virtual walls
switched off, so it is not caused by them. The back-off never asks what is behind it before choosing to reverse.
**Decision: documented, not changed** (it changes how the rover avoids everywhere; it needs its own round and the owner's say).
Fix idea: when the rear is blocked, AVOID should pivot (if `circle_clearance` allows) or ask A* for a path instead of reversing,
and the navigator should treat "blocked both ways" as its own state with a time-out (today `NO_PATH` never reaches the mission:
CLAUDE.md). The other timeouts are not yet classified (some are just long tours in 60 s).

# TODO

Legend: 🔴 bug / rule violation · 🟡 incomplete feature · 🟢 not started

## In Progress (2026-12-06, branch `v7-realsense-3d`, plan `caterpillar_autonomy/PLAN_v8.md`; agents on Sonnet, max 4 at a time, in worktrees `C:/Users/dutta/projects/v7wt/v8*`; running: LEAD2, CAL, MAP, ARM; queued: GUI, AI)
- [ ] 🟡 ARM (v8/arm): 4-DOF arm FK/IK from config, excavation sequence, current sensing (left / right / total + voltage) with overload correction, mechanism ESP32 v2 sketch (5 servos), "Arm" config tab, sim arm + soil.
- [ ] 🟡 GUI (v8/gui): telemetry stream (`TELEMETRY.md`) + separate ground-station app rendering locally; measured latency / tick time.
- [ ] 🟡 CAL (v8/cal): calibration suite review + new GUI + faster steps; self-detection masks (LiDAR + depth); depth-based marker / FOV calibration and live check.
- [ ] 🟡 MAP (v8/map): learned map for the garage (LiDAR + depth, saved / reloaded), STVL voxel layer, 3D mesh export + WebGL viewer.
- [ ] 🟡 AI (v8/ai): VLM server on the laptop (Ollama `qwen2.5vl:3b`), remote backend for the rover / Jetson, latency measured.
- [ ] 🟡 LEAD2 (v8/lead): pattern test closed-loop (square went straight); `autonomy.mode: competition | debug` with an automatic recovery ladder per fault.

## Done
- [x] HW workstream merged (b524c6f): motor ESP32 v2 firmware (compiles, esp32 core 3.3.10; not flashed), ENC parsing + encoder health, "Encoders" self-test, RPLidar adapter, BNO085 adapter (Blinka only), `caterpillar_autonomy/HARDWARE_V2.md`. 78 tests OK after merge. Hardware wheel radius typo 0.80 -> 0.08 fixed.
- [x] Stuck forward/back at a blocked stand-off (tag visible + obstacle) — 89e69c9: `Navigator._blocked_cycle`, ARRIVED short / NO_PATH after 3 cycles.
- [x] Depth-only collisions (rock inside the camera's minimum range) — 89e69c9: `autonomy/near_memory.py`.
- [x] "Turn went too far" faults on the rover (2026-12-02) — 27ff291: IMU speed estimate no longer integrates the pivot's centripetal acceleration.
- [x] Pattern "square went straight" — root cause found (safety held pivots; clock-driven pattern skipped them) — fix in LEAD2.
- [x] `rules-2026` and `calib-lab` are in the repo (pushed by the friend), contained in `v7-realsense-3d`.
- [x] Merge the friend's branches into `main` via PR #1 (`merge-all-branches` → `main`) — e64b2c8, 2026-12-03.
- [x] Add the Claude rules library (`.CLAUDE/`, `tools/`, `.gitignore`, `LICENSE`, `VERSION`) — 81137d2.
- [x] Untrack 197 committed `__pycache__/*.pyc` files — 0d9bdbd.
- [x] Merge `ai-vlm` (which already contains `cac-autonomy-v3` and `cac-autonomy-v4`) — 1b8462a. One conflict (`.gitignore`), resolved.
- [x] Record `cac-aoto-v2` as merged (`-s ours`) and archive its two docs in `docs/archive/` — ddb8f45.
- [x] Write `docs/BRANCHES.md` (branch map and merge record) and `docs/README.md` (documentation index); rewrite `.CLAUDE/CLAUDE.md`, `README.md`, this file and the log for the merged stack.

## Not Started

### 🔴 Must do before relying on `main`
- [ ] Merge `v7-realsense-3d` (+ the v8 workstreams) into `main` via a PR after the full suite.
- [ ] **Stop tracking personal state:** `caterpillar_autonomy/config/user_overrides.yaml` and `caterpillar_autonomy/data/*` are committed, but CONTEXT.md says never commit/reset them. Gitignore + untrack, add `user_overrides.example.yaml`. (Needs the friend's agreement — it changes what they see after pulling.)
- [ ] Triage the test run of the merged branch (319 tests, 3 failures, 2 errors; details in `.CLAUDE/CLAUDE.md` → Known Technical Debt): add `matplotlib` to requirements (or guard `tools/plot_run.py`); investigate `test_vo_scale_flags_a_wrong_camera_height` and `test_stage1_reaches_standoff_from_several_starts` (not on the friend's known list); retry on Python 3.10 (the supported floor).

### 🟡 First rover run of the merged code (friend's "next steps", `CONTEXT.md` §6)
- [ ] `python main_real.py` → Connections tab: motor (COM9 last seen), sensor (COM3), camera RealSense; problems list must be empty.
- [ ] Depth switch on; self-test "Depth floor calibration" on a flat floor (depth mount must equal the camera mount).
- [ ] Self-tests "Turn direction and size" and "Camera focal length" (measure the printed tag first; `vision.tag_size_m` 0.2683 is probably a FOV compensation).
- [ ] Measure `camera.pitch_deg` (never measured; -10° is the profile value).
- [ ] 2026 arena: `arena_edge.walls: acrylic` — exists only on `calib-lab`.
- [ ] Record runs with `--record` for tuning.

### 🟡 Incomplete / unverified (from the friend's open items)
- [ ] Compile and test both new ESP32 sketches (`lidar_imu_esp32`, `mechanism_esp32`); set real servo angles and `LIMITS_CONFIRMED`.
- [ ] Rover: flash `motor_esp32_v2`, check GPIO12 boot with the MDD10A connected, run the "Encoders" self-test (sets `encoders.invert`, `counts_per_rev`); RPLidar: `lidar.mirror` true, raise the Delta2C 4 m range caps.
- [ ] Set real tag positions in `config/arena.yaml` (placeholders).
- [ ] Back-off livelock next to a wall (`tools/fuzz_core.py --gen 2 --replay 28`, `calib-lab` only); `NO_PATH` never reaches the mission; Stage 1 is not wall-safe.
- [ ] Jetson path (TensorRT, V4L2/GStreamer) untested on a Jetson.
- [ ] Pothole YOLO weights were trained on road photos — fine-tune on sand before trusting.

### 🟢 Owner's 2026-12-06 list, not started yet
- [ ] ROS 2 on WSL2 + bridge from the telemetry stream (/scan, /odom, /tf, depth, imu, /map). Blocked: WSL2 needs "Virtual Machine Platform" (admin) + BIOS virtualization + reboot (HCS_E_HYPERV_NOT_INSTALLED).
- [ ] RealSense D435i IMU (no magnetometer) + BNO055 / BNO085 gyro fusion and bias estimation; compare against the BNO055 first.
- [ ] RGB-D VIO (wired in core, off by default): measure in sim before enabling.
- [ ] Terrain planner output -> navigator (planner exists, not yet steering).
- [ ] Physical rover (from 2026-12-07): self-tests in order, `imu.vel_tau_s` back to 2.5 now that pivots are fixed, record runs.

### 🔴 Full suite 2026-12-06 (511 tests, 1053 s): 6 failures, 2 errors
- [x] `test_review_fixes.ImuHeartbeatTests` ×2 (test fake missing `_imu_src`) and `test_hostinfo` (3.12-only f-string in `tools/make_terrain_world.py`) — fixed.
- [ ] `test_arena.test_full_cycle_with_mechanism_in_cluttered_arena`: FAULT "no path around obstacle" at 69 s (seed 4). Already failing before this session (checked on 89e69c9^); target for the competition-mode recovery (LEAD2), recheck after merge.
- [ ] Known flaky (friend's list): `test_slam_crosses_the_arena_and_back_with_known_obstacles` (0.32 m vs 0.2), `test_does_not_give_up_and_sit_when_the_tag_is_hidden_then_visible_again` (0.381 vs 0.35), `test_imu_mount_calibration_on_a_rotated_imu`, `test_depth_and_yolo_find_unknown_craters`.

### 🟢 Housekeeping
- [ ] Fix the known failing/flaky tests (list in `.CLAUDE/CLAUDE.md`).
- [ ] Reconcile small doc drifts in `caterpillar_autonomy/` (CALIBRATION.md listed twice in README; 282/283 vs ~300 tests; references to `CALIB_LAB.md` / `FINDINGS_FUZZ.md` / `RL_NOTES.md` that live only on `calib-lab`).
- [ ] Pin or constrain `requirements.txt` (all unpinned).
- [ ] Decide the fate of `rover-waypoints-code/` and `esp-ARM-dump-automation/` (superseded/experimental, undocumented, hardcoded config).
- [ ] `webots-sim1..4` and `components/` are duplicates — **do not modify (owner)**; decide later whether to archive.
- [ ] Root `VERSION` (0.1) and `LICENSE` come from the Claude template; set real values for the rover.
- [ ] Log file location: `CLAUDE-COMMON.md` says root `Claude_log.md`; this repo uses `.CLAUDE/CLAUDE-LOG.md` (recorded as a project override).
- [ ] Consider migrating to `uv` (planned per `PROJ_STARTER.md`).

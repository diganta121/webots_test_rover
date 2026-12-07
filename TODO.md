# TODO

Legend: 🔴 bug / rule violation · 🟡 incomplete feature · 🟢 not started

## In Progress
- [ ] **ROS 2 wrapper GUI, route A (chosen 2026-12-04):** wrap and update `caterpillar_autonomy/`; plan and phases in `docs/ROS_GUI_PLAN.md`. Phase 0 first: get `rules-2026` + `calib-lab` merged, and answer the open questions there. GUI laptop OS: **dual boot Ubuntu (decided 2026-12-04)**; **distro changed 2026-12-07 to Ubuntu 24.04 + ROS 2 Jazzy** (was 22.04 + Humble). **Phases 1-2 code written 2026-12-07** in `caterpillar_autonomy/ros/` (pure logic tested on Windows; node, GUI, install script **not yet run**).
- [ ] **Owner on Ubuntu 24.04:** dual boot, run `bash ros/setup/install_ubuntu.sh --dry-run` then `--role both`, work through the first-run checklist in `caterpillar_autonomy/ros/README.md` section 6, report what breaks. Also run the stack's own tests on Ubuntu (`python3 -m unittest discover -s tests`) to find Windows-only assumptions.
- [ ] **Owner on Ubuntu:** work through `caterpillar_autonomy/gazebo/README.md` section 5 (`gz sdf --check`, textures, tag not mirrored, craters are holes) and report what breaks. Then: rover model (1.5 x 0.75 x 0.75 m skid steer, LiDAR, depth camera, IMU) + `ros_gz_bridge` to the wrapper; a stand-in for excavate/dump since Gazebo has no sand physics.
- [ ] **Decide the Jetson OS:** JetPack 6 = Ubuntu 22.04 has no Jazzy. Options in `ros/README.md` section 4 (24.04 image, Docker `ros:jazzy`, or Humble on both). Open question 3 in the plan.

## Done
- [x] CAC 2027 arena for Gazebo Harmonic: `caterpillar_autonomy/gazebo/` (`arena_2027.yaml`, generated world + terrain mesh + textures, launch file) and `tools/make_gazebo_world.py` (rule checks, `--seed` random layouts), 28 tests, `--with-gazebo` in the install script — 2026-12-07 (not yet opened in Gazebo).
- [x] ROS 2 Jazzy wrapper + GUI code (phases 1-2 of `docs/ROS_GUI_PLAN.md`): `ros/` package, `ros:` config block, 5 test files (96 tests, pass on Windows without ROS), `ros/setup/install_ubuntu.sh` (dry-run checked only) — 2026-12-07 (commit in the next log entry).
- [x] CAC 2027 rules + build gap analysis (`docs/CAC2027_BUILD_ANALYSIS.md`, rules PDF, arena image) — a412098, 2026-12-04.
- [x] Add `KL-Mithunvel/ROS_LAB` as a reference git submodule (`reference/ROS_LAB`) and write `docs/ROS_GUI_PLAN.md` — 2026-12-04 (commit in the next log entry).
- [x] Merge the friend's branches into `main` via PR #1 (`merge-all-branches` → `main`) — e64b2c8, 2026-12-03.
- [x] Add the Claude rules library (`.CLAUDE/`, `tools/`, `.gitignore`, `LICENSE`, `VERSION`) — 81137d2.
- [x] Untrack 197 committed `__pycache__/*.pyc` files — 0d9bdbd.
- [x] Merge `ai-vlm` (which already contains `cac-autonomy-v3` and `cac-autonomy-v4`) — 1b8462a. One conflict (`.gitignore`), resolved.
- [x] Record `cac-aoto-v2` as merged (`-s ours`) and archive its two docs in `docs/archive/` — ddb8f45.
- [x] Write `docs/BRANCHES.md` (branch map and merge record) and `docs/README.md` (documentation index); rewrite `.CLAUDE/CLAUDE.md`, `README.md`, this file and the log for the merged stack.

## Not Started

### 🔴 Must do before relying on `main`
- [ ] **Get `rules-2026` and `calib-lab` into the repo.** They exist only on the friend's laptop (per `caterpillar_autonomy/CONTEXT.md` §1). Ask the friend to push them (`git push origin calib-lab rules-2026`) or send a bundle, then merge on top of this branch. Expect conflicts in `autonomy/core.py`, `config/robot.yaml`, `CLAUDE.md`. The friend recommends running the rover from `calib-lab`.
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
- [ ] Encoders: add the `ENC,ts,fl,fr,rl,rr` feed to the motor firmware (`USE_ENCODERS=false` today) and set `encoders.counts_per_rev`.
- [ ] Set real tag positions in `config/arena.yaml` (placeholders).
- [ ] Back-off livelock next to a wall (`tools/fuzz_core.py --gen 2 --replay 28`, `calib-lab` only); `NO_PATH` never reaches the mission; Stage 1 is not wall-safe.
- [ ] Jetson path (TensorRT, V4L2/GStreamer) untested on a Jetson.
- [ ] Pothole YOLO weights were trained on road photos — fine-tune on sand before trusting.

### 🟢 Housekeeping
- [ ] Fix the known failing/flaky tests (list in `.CLAUDE/CLAUDE.md`).
- [ ] Reconcile small doc drifts in `caterpillar_autonomy/` (CALIBRATION.md listed twice in README; 282/283 vs ~300 tests; references to `CALIB_LAB.md` / `FINDINGS_FUZZ.md` / `RL_NOTES.md` that live only on `calib-lab`).
- [ ] Pin or constrain `requirements.txt` (all unpinned).
- [ ] Decide the fate of `rover-waypoints-code/` and `esp-ARM-dump-automation/` (superseded/experimental, undocumented, hardcoded config).
- [ ] `webots-sim1..4` and `components/` are duplicates — **do not modify (owner)**; decide later whether to archive.
- [ ] Root `VERSION` (0.1) and `LICENSE` come from the Claude template; set real values for the rover.
- [ ] Log file location: `CLAUDE-COMMON.md` says root `Claude_log.md`; this repo uses `.CLAUDE/CLAUDE-LOG.md` (recorded as a project override).
- [ ] Consider migrating to `uv` (planned per `PROJ_STARTER.md`).

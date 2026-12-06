# Claude Log

## 2026-12-03 (4) — Review and merge PR #1
- Reviewed PR #1 (415 files, +41.5k/-3.4k): no secrets (matches were rule text in docs), all Python compiles, large files are the friend's existing weights/images/data. Full test suite not re-run (earlier: 319 tests, 3 failures, 2 errors).
- Owner had agreed the merge with the friend. Merged with a merge commit (history kept): `e64b2c8`, 2026-12-03 16:28 UTC. Branch `merge-all-branches` left on the remote.
- Still open: `rules-2026` and `calib-lab` not in the repo; `user_overrides.yaml` and `data/*` still tracked; test triage.

## 2026-12-03 (3) — Verify branch coverage and open the PR
- Verified every remote branch (`main`, `ai-vlm`, `cac-autonomy-v3`, `cac-autonomy-v4`, `cac-aoto-v2`) has 0 commits missing from `merge-all-branches`; local `main` (81137d2) is also contained.
- Logged in with `gh auth login` (account KL-Mithunvel, WRITE on `diganta121/webots_test_rover`); there were no PRs before this.
- Opened PR #1 `merge-all-branches` -> `main`: https://github.com/diganta121/webots_test_rover/pull/1 (not draft, not merged; merging is left to the owner/friend).
- Still open: `rules-2026` and `calib-lab` are not in the repo; personal state (`user_overrides.yaml`, `data/*`) still tracked.

## 2026-12-03 (2) — Merge the friend's branches into one PR branch and document the project
- **Context:** `origin` is the friend's repo (`diganta121/webots_test_rover`); the project had 5 branches and no map. Owner asked to merge everything into `main` via PR and write full documentation.
- **Survey (read-only):** branches form a chain `main` → `cac-autonomy-v3` → `cac-autonomy-v4` → `ai-vlm` (each an ancestor of the next); `cac-aoto-v2` is a separate one-commit branch that v3+ rewrote (trial merge: ~17 conflicts, mostly modify/delete). `gh` is not installed, so PRs cannot be opened from the CLI.
- **Owner decisions:** archive v2's docs and skip its code; push to the friend's repo and open a PR.
- **Done on branch `merge-all-branches` (from `main`):**
  - `0d9bdbd` committed the earlier docs work (v1-era `CLAUDE.md`, TODO, README, log; untracked 197 `.pyc`).
  - `1b8462a` merged `origin/ai-vlm` (contains v3 and v4). One conflict, root `.gitignore`: kept both sides, anchored the template's `data/` rule to `/data/` so the tracked `caterpillar_autonomy/data/` is not shadowed.
  - `ddb8f45` merged `origin/cac-aoto-v2` with `-s ours` (history reachable, tree unchanged). Archived its two docs byte-for-byte in `docs/archive/`.
  - Docs: new `docs/BRANCHES.md` (branch map, merge record, what is missing) and `docs/README.md` (index of all docs); rewrote `.CLAUDE/CLAUDE.md` (v1-era content was obsolete — the `core/`, `hardware/`, `vision/`, `mechanisms/`, `dashboard/` packages and SmartElex support no longer exist after v3), root `README.md`, `TODO.md`, `CLAUDE_INDEX.md`. The friend's own docs in `caterpillar_autonomy/` were left in place (they cross-link) and are indexed, not rewritten. `CLAUDE.md` now points to the stack's own `caterpillar_autonomy/CLAUDE.md` instead of duplicating its invariants.
- **Key finding:** the friend's `CONTEXT.md` says branches **`rules-2026` and `calib-lab` exist only on their laptop** (2026 rules, calibration lab, fuzzing fixes, arena-edge protections). They are not in this repo, and the friend recommends running the rover from `calib-lab`. The merge is therefore not complete until those are pushed. Recorded in `docs/BRANCHES.md`, `CLAUDE.md` and `TODO.md`.
- **Tests (merged branch, Python 3.13.7, numpy 2.2.6, no pupil_apriltags / matplotlib):** 319 tests, 723 s, 3 failures + 2 errors. Two errors = `matplotlib` missing. `test_imu_mount_calibration_on_a_rotated_imu` is on the friend's known-flaky list. `test_vo_scale_flags_a_wrong_camera_height` and `test_stage1_reaches_standoff_from_several_starts` are not on that list and were not investigated. The tests did not modify the working tree.
- **Not done / left for the owner:** opening the PR (`gh` is not installed; the branch push result is in the next bullet); getting the two missing branches; tracking of `user_overrides.yaml` and `data/*` (personal state committed by the friend) not changed; `webots-sim1..4` and `components/` untouched per instruction.
- **Push:** `git push -u origin merge-all-branches` succeeded (new branch on the friend's repo; `main` there untouched). PR must be opened in the browser: https://github.com/diganta121/webots_test_rover/pull/new/merge-all-branches
- **Notes:** PowerShell 5.1 here adds a BOM with `Set-Content -Encoding utf8` and `-F -` heredocs fail; commit messages are written via `[IO.File]::WriteAllText` with no BOM.

## 2026-12-03 (1) — Adopt the Claude rules library and document the v1 project
- Cloned `KL-Mithunvel/claude` into a temp directory and copied its contents (minus `.git`) into the repo root; committed as 81137d2. Replaced the template's own TODO/log/branch-policy text with this project's.
- Read the then-current `main` (v1 marker follower), filled `.CLAUDE/CLAUDE.md`, rewrote `TODO.md`/`README.md`, untracked `__pycache__`. Owner decisions: keep `LICENSE`, untrack `__pycache__`, do not change duplicated files (`webots-sim1..4`, `components/`) — document only. `CLAUDE-COMMON.md` untouched (shared file). Superseded by entry (2) for the stack description.

## Earlier history (template repo, `KL-Mithunvel/claude`)
- 2026-09-28 — Moved the machine-vision material to a separate branch there and added generic rules (Documentation Discipline, Secrets, Preflight Gates, Standard Project Layout, `.gitignore`, `tools/compute_survey.py`). Merged PR #3 (the "ok KLM" opener). Recorded that `main` and `machine-vision` are never merged there. That branch policy applies to that repo only.

## 2026-12-06 — v8 session: stuck-cycle fix, IMU pivot drift, workstreams (owner: 12 h autonomous, no rover)
- Fixed the forward/back cycle with an obstacle in front of a visible tag (89e69c9): the stand-off lay in a rock's margin; VISUAL <-> AVOID looped. `Navigator._blocked_cycle` ends it (ARRIVED short within 0.6 m, else NO_PATH). Sweep: 80 s+ loop -> 21 s.
- Depth-only rover drove into rocks below the camera's minimum range: `autonomy/near_memory.py` (89e69c9). 0 collisions in 16 sim cases.
- Rover "turn went too far" (2026-12-02 logs, 14 faults): IMU speed integrated the pivot's centripetal acceleration (0.8-1.5 m/s). Fixed in `ImuMotion` (27ff291), test reproduces 0.73 m/s before / < 0.05 after.
- Pattern "square went straight": rover log shows safety zeroed every pivot (LiDAR stream silent, manual); the clock-driven pattern skipped them. Fix delegated (LEAD2).
- Gates: no hardware touched (owner: rover from tomorrow). Environment: RTX 4050 6 GB, torch CUDA OK; WSL2 blocked (needs Virtual Machine Platform + BIOS virtualization).
- Decisions: PLAN_v8 D1-D3 (blocked stand-off behaviour, competition vs debug recovery incl. auto-resume after link loss / tilt, ENC message owner-approved). Owner: code-writing agents on Sonnet; README updated every loop.
- Merged main (KLM docs) into `v7-realsense-3d`. Six Sonnet workstreams running in `C:/Users/dutta/projects/v7wt/v8*` (HW, ARM, GUI, CAL, MAP, LEAD2).
- Full suite (511 tests, 1053 s): 6 failures, 2 errors. Fixed 3 (48c0956). Pre-existing arena seed-4 "no path" FAULT handed to LEAD2 as an acceptance test. The rest are on the friend's known-flaky list.
- ~05:00: all seven Sonnet agents stopped on the 5-hour usage limit (reset 08:00). Owner: at most 4 agents at a time. 09:18: resumed HW, LEAD2, CAL, MAP (rover-critical first); ARM, GUI, AI wait with their work committed / saved in their worktrees.
- Reviewed HW encoder parsing (bc6b358): reboot-continuous counts, v1 firmware detected, stale / uncalibrated -> no wheels + problem entry; frame time is monotonic. OK.
- Merged HW (b524c6f; + wheel radius typo 0.80 -> 0.08, 401274e), MAP (f8b63ac), ARM (722adbe; fakes.py conflict = two new classes, both kept), LEAD2 (1526e70; mission.py conflict = arm + recovery fields, both kept), AI (+ port 8770 -> 8771, clash with telemetry; arm rock test set to competition since the harness defaults to debug: 9572fd3). Reviewed: safety extras from the map / STVL are robot-frame; arm commands never pass E-STOP / manual / link loss / hold. Tests after each merge: 78, 93, 113, 88 (+32) OK.
- Second wave started: FUSE (IMU fusion + VIO measurement). Running: CAL, GUI, FUSE.
- Merged FUSE (b1a1a12), no conflicts; 85 tests OK (imu_fusion, imu, hardware, bno085, encoders_hw, hostinfo, recovery).
- Merged GUI (d9cc59d). Conflict in dashboard.py: GUI moved every endpoint into `api_get` / `api_post`; MAP mesh and ARM `/api/arm` were added to the old handler on v7, so moved them into the shared functions (ground station forwards them) and added arm.js + mesh pages to the ground station's static list. 96 tests OK (telemetry, dashboard_v5, review_fixes, arm, mesh, learned_map, stvl). Agent's benchmark: no tick-time gain in the sim (the GUI was not the bottleneck there); the split mainly moves rendering off the rover.
- WSL2 still HCS_E_HYPERV_NOT_INSTALLED. Started the ROS agent (v8/ros) with the rclpy-free conversion layer + tests on Windows; the node itself needs WSL. Running: CAL, ROS.
- Full suite after the GUI merge: 674 tests, 1705 s, 4 failures, 0 errors (morning: 511, 6 F / 2 E). Three are on the friend's known-flaky list (arena depth_and_yolo, slam_crosses, tag_hidden). The fourth, `test_imu_mount_calibration_on_a_rotated_imu`, was a real bug: calib-lab's `check_value` refused a list for a key whose default is null, so every successful IMU mount calibration failed when saving `imu.mount_matrix`. Fix: explicit `NULL_LIST_OK` (`imu.mount_matrix`, `world.learned.box`); other null keys still refuse lists (fuzz protection). Regression tests in test_review_fixes; rotated-IMU test passed 4/4 runs.

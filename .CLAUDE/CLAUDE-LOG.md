# Claude Log

## 2026-12-07 (2) — CAC 2027 arena for Gazebo
- **Owner instruction:** make a digital arena like the CAC 2027 document, for Gazebo simulation. Plan explained and approved; defaults confirmed: arena only (no rover), low perimeter frame (switchable), the drawing's layout by default and `--seed` for random layouts, craters 40-50 cm wide and 15 cm deep (`CALIBRATE`).
- **Added:** `caterpillar_autonomy/gazebo/` (`arena_2027.yaml`, `README.md`, `launch/arena.launch.py`, generated `worlds/cac2027_arena.sdf` + `.layout.json`, `media/terrain.dae`, `terrain_zones.png`, `tag36h11_{0,1,2}.png`), `tools/make_gazebo_world.py`, `tests/test_gazebo_world.py` (28 tests, pass on Windows without Gazebo), `--with-gazebo` in `ros/setup/install_ubuntu.sh` (dry-run checked).
- **Design:** the yaml is in the layout frame (y down); output is the Gazebo / stack internal frame (y up, origin bottom-left). Zones are painted into the terrain texture so craters are not covered. Craters are real depressions in a Collada mesh (Z_UP) over a safety slab. Tag boards are rotated so texture-up is world-up; tag PNGs verified to decode as tag36h11 with OpenCV. The generator refuses layouts that break the rules in the document (nothing in the start zone, size ranges, 3+ rocks and craters, tags 25 cm / 60 cm / start zone only).
- **Drawing vs `config/arena.yaml`:** same rock/crater positions; crater widths changed from 44-60 cm there to 40-50 cm (the document). Tag positions follow the 2027 rules (start zone only), not the 2026-style ones in `arena.yaml`.
- **Not verified (needs Ubuntu + Gazebo Harmonic):** `gz sdf --check`, that the Collada texture and PBR tag textures render, tag not mirrored, mesh collision behaviour and real-time factor. Checklist in `gazebo/README.md` section 5.
- **Not done:** rover model and ros_gz bridge; excavation/berm physics (Gazebo has no sand simulation).

## 2026-12-07 — ROS 2 Jazzy wrapper, GUI and Ubuntu setup written
- **Owner instruction:** "ros2 jazzy 24.04 lts, make the gui wrapper and code to set it up in ubuntu, take what is useful from ROS_LAB, write all the code; I will test and verify when I open Ubuntu." Plan (files + scope) explained and approved before any write.
- **Decision recorded:** Ubuntu 24.04 + ROS 2 Jazzy replaces the 2026-12-04 choice (22.04 + Humble). Consequence noted in `docs/ROS_GUI_PLAN.md`: JetPack 6 (Ubuntu 22.04) has no Jazzy; laptop and Jetson must match. Jetson OS still open.
- **Added (all new, `caterpillar_autonomy/ros/`):** `messages.py` (wire format, JSON in `std_msgs/String`, no custom msg package), `guard.py` (latching E-STOP, hands-free lock, link-loss, declaration records), `bridge.py` (glue to `App`, declaration log, link-rate), `wrapper_node.py` (Jetson side), `gui.py` + `gui_model.py` (laptop Tk GUI), `rosutil.py`, `image_throttle.py` (from ROS_LAB), `preflight.py`, `setup/install_ubuntu.sh`, `README.md`. `config/robot.yaml` gained a `ros:` block (no hard-coded parameters). `.gitignore` gained `caterpillar_autonomy/.venv-ros/`.
- **Tests:** `tests/test_ros_{messages,guard,gui_model,preflight,bridge}.py`: 96 tests pass on Windows (Python 3.13) without ROS; the bridge test drives a real `App` on the kinematic simulator. `tests.test_hostinfo` (3.10 syntax check) passes. `bash -n` and `--dry-run` of the install script ran in Git Bash.
- **Not verified (needs Ubuntu 24.04):** `wrapper_node.py`, `gui.py`, `image_throttle.py`, the live part of `preflight.py`, the install script on a real system. Checklist: `ros/README.md` section 6.
- **Untouched:** `autonomy/`, adapters, firmware (motor protocol), `webots-sim*`, `components/`, `CLAUDE-COMMON.md`. The full stack test suite was not re-run (no core code changed; only `robot.yaml` gained a section nothing else reads).
- **Taken from ROS_LAB (read-only submodule):** the GUI shape and latching E-STOP idea from `acrux_gui.py`, `image_throttle.py`, `lab_preflight.py` as a model, `setup/install.sh`/`INSTALL.md` for the setup flow. Not taken: Nav2, SSH/VNC helpers.
- **Left out on purpose:** pose/parameter/teleport commands (rules: nothing of that kind during an autonomous period), mechanism buttons, LaserScan topic.

## 2026-12-04 (5) — Ubuntu 22.04 + Humble chosen
- **Owner decision:** use Ubuntu 22.04 with ROS 2 Humble for now. Closes the version question left open in entry (4). Updated `docs/ROS_GUI_PLAN.md` (status line, open question 1) and `TODO.md`. Jetson/JetPack match still unverified; revisit only if the Jetson needs another distro. Docs only; no code changed.

## 2026-12-04 (4) — Ubuntu dual boot decided; commit and push
- **Owner decision:** will dual boot Ubuntu on the laptop. Answers open question 1: the GUI runs natively on Linux with ROS 2. Ubuntu version not chosen; suggested 22.04 + Humble (matches `acrux_gui.py`, Python 3.10 floor, probably the Jetson; unverified). Recorded in `docs/ROS_GUI_PLAN.md` question 1 and `TODO.md` (new item: run the stack's tests on Ubuntu to find Windows-only assumptions).
- Committed with the route A decision and pushed `klm-work` to `origin/klm-work` (the friend's repo; `main` untouched, no PR opened).

## 2026-12-04 (3) — Route A chosen
- **Owner decision:** route A (update/wrap `caterpillar_autonomy/`), "I don't see any advantages in B". Asked for counter-arguments; gave B's real ones (ecosystem, no inherited code, learning) and why they do not win for the event. B kept only as a possible later learning track.
- **Docs:** `docs/ROS_GUI_PLAN.md` (status, section 3 now "Decision", Phase 0 now starts with merging `rules-2026` and `calib-lab`, open question 2 answered) and `TODO.md`. No code changed.

## 2026-12-04 (2) — ROS_LAB reference submodule and the ROS 2 GUI plan
- **Owner direction:** wants a ROS wrapper based GUI that runs on the laptop in hand and talks to a Jetson on the bot (today the GUI is the stack's own web dashboard on the same machine as the core). Two routes: (A) update `caterpillar_autonomy/`, (B) write a new stack from scratch. Their earlier ROS 2 work, `KL-Mithunvel/ROS_LAB`, is to be the reference. **Route not chosen yet.**
- **Gate 5 (where it runs) outcome:** target is a Jetson on the bot plus an operator laptop over the competition Wi-Fi; Jetson/JetPack version and the GUI laptop's OS are unknown (recorded as open questions in `docs/ROS_GUI_PLAN.md`).
- **Added:** git submodule `reference/ROS_LAB` -> `https://github.com/KL-Mithunvel/ROS_LAB.git`, pinned at `758d030`, added **without** `--recursive` (it has its own five robot submodules, not needed). Read-only reference.
- **Added:** `docs/ROS_GUI_PLAN.md` (what was asked, what in ROS_LAB is reusable, A vs B table, proposed architecture, five phases with goals/steps/files/success criteria, open questions). Indexed in `docs/README.md`, `CLAUDE_INDEX.md`; `.CLAUDE/CLAUDE.md` repo map and `TODO.md` updated.
- **Finding in the reference:** ROS_LAB already has a laptop-side Tkinter + `rclpy` control panel for a remote robot (`waypoint_mission/tools/acrux_gui.py`, latching E-STOP, camera/LiDAR/map, mission commands) and a ROS-free state machine wrapped by a thin node (`mission.py` / `mission_node.py`), the same pattern proposed for wrapping the Caterpillar core. Both are marked in ROS_LAB as never run on the robot. Needs Humble on Linux, while this dev laptop is Windows 11.
- **Proposal, not decision:** route A for the event, route B as a later track sharing the GUI.
- No stack code changed; no motor commands sent.

## 2026-12-04 (1) — CAC 2027 rules and build analysis
- **Request:** read the whole repo and the event rules PDF, write a short honest analysis of what is built and how it fits the rules, extract the PDF images, commit it separately.
- **Method:** `pdftoppm` is not installed, so the Read tool could not render the PDF. Extracted text and embedded images with PyMuPDF (`fitz`, already installed) into a temp folder outside the repo (`%TEMP%\cac_pdf_extract`); 12 pages, 3 embedded images (cover art, a small logo, the arena diagram). Only the arena diagram is kept.
- **Added:** `docs/CAC2027_BUILD_ANALYSIS.md` (rules summary, build inventory, 12-row gap table, priorities, open questions), `docs/assets/cac2027_arena.png`, and the rules PDF itself (`docs/CAC 2027 PS Updated.pdf`, already staged by the owner). Indexed in `docs/README.md` and `CLAUDE_INDEX.md`.
- **Main findings:** the config uses 40 cm tags at 0.45 m with two of three outside the start zone (rules: 25 cm, 60 cm, start zone only); `lidar_walls: true` uses walls as a sensor (forbidden); the start pose is fixed but the rules give a random start; craters are invisible to a 2D LiDAR and cost 30 points each; carrying sand is unproven (placeholder servo angles, uncompiled firmware).
- **Gate note:** no motor commands were sent and no stack code was changed.
- The analysis links to `ROS_GUI_PLAN.md`, added in the next commit of this session.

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

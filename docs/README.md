# Documentation index

Where every document in this repository lives and what it is for. The friend's detailed docs stay next to the code in `caterpillar_autonomy/` (they cross-link each other, so they were not moved). Everything new goes in this folder.

## Start here

| Read | When |
|---|---|
| [`../README.md`](../README.md) | Overview, repo map and the current status line. |
| [`../TODO.md`](../TODO.md) | Open work, owner decisions, what is done (with commits). |
| [`../caterpillar_autonomy/ROVER_DAY.md`](../caterpillar_autonomy/ROVER_DAY.md) | The older first-run checklist for `main_real.py` (no ROS), in order (debug mode first), every step with Run / Expect / If not; uses `tools/rover_preflight.py` and `main_real.py --mode`. |
| [`../caterpillar_autonomy/docs/TESTBOT.md`](../caterpillar_autonomy/docs/TESTBOT.md) | The small test bot: wiring, start, course in the room, and the changes of 2026-12-28 (position, tags). |
| [`HANDOVER.md`](HANDOVER.md) | **Where the work stands (2026-12-25):** results, what we learned, the owner's facts and rules. |
| [`../caterpillar_autonomy/START_HERE.md`](../caterpillar_autonomy/START_HERE.md), [`FIELD_TEST.md`](../caterpillar_autonomy/FIELD_TEST.md) | **Next rover session:** quick test, then the one-hour plan. |
| [`../caterpillar_autonomy/ROVER_SH.md`](../caterpillar_autonomy/ROVER_SH.md) | **`rover.sh`: examples for every command and option.** |
| [`BRANCHES.md`](BRANCHES.md) | Branch map and merge record. **`main` is the current code** since 2026-12-25. |
| [`../caterpillar_autonomy/ROS_HOWTO.md`](../caterpillar_autonomy/ROS_HOWTO.md) | Current node-based ROS 2 run guide (`scripts/rover.ps1`): modes, safety, commands, verification status. |
| [`ROS2_DESIGN.md`](ROS2_DESIGN.md) | Design of the current ROS 2 node stack: nodes, ports and data flow. |
| [`NAVIGATION_V11_PLAN.md`](NAVIGATION_V11_PLAN.md) | **Plan only (no code yet):** navigation overhaul in phases 0-5 (global localisation, slope-aware map, AVOID livelock rewrite, terrain planner steers, Webots acceptance); per phase what it requires and how to do it. |
| [`../caterpillar_autonomy/ROS_ROUTES.md`](../caterpillar_autonomy/ROS_ROUTES.md) | ROS route overview and route selection. |
| [`OVERVIEW.md`](OVERVIEW.md) | Short project purpose, repository areas and entry points. |
| [`GRILL-ME.md`](GRILL-ME.md) | Interview-driven workflow for resolving plans and designs into shared understanding. |
| [`QUICKSTART.md`](QUICKSTART.md) | **Start here to run the real rover by hand** (`main_real.py`, ROS nodes, ROS wrapper), then simulator, Webots, replay. |
| [`ARCHITECTURE.md`](ARCHITECTURE.md) | Core modules, SensorFrame and the one-core-three-frontends design. |
| [`RUNTIME-FLOW.md`](RUNTIME-FLOW.md) | Startup, threads, control tick, mission, navigator and safety flow. |
| [`HARDWARE.md`](HARDWARE.md) | ESP32 roles, protocols, cameras, RealSense and real-rover bring-up. |
| [`SIMULATION.md`](SIMULATION.md) | Kinematic simulator, Webots, recordings and replay. |
| [`CONFIGURATION.md`](CONFIGURATION.md) | YAML precedence, tunable areas, arena setup and coordinate frames. |
| [`CALIBRATION.md`](CALIBRATION.md) | Camera, IMU, LiDAR, depth and pose calibration sequence. |
| [`DEVELOPMENT.md`](DEVELOPMENT.md) | Tests, module locations, invariants and contribution boundaries. |
| [`CURRENT-STATUS.md`](CURRENT-STATUS.md) | Verified features, hardware gaps, known risks and open TODOs. |
| [`../README.md`](../README.md) | Repository-level overview and quick commands. |
| [`BRANCHES.md`](BRANCHES.md) | How the repo got into this state: which branches existed and what was merged. |
| [`../.CLAUDE/CLAUDE.md`](../.CLAUDE/CLAUDE.md) | Project brief for AI sessions (rules, gates, architecture summary, debt). |
| [`../caterpillar_autonomy/CONTEXT.md`](../caterpillar_autonomy/CONTEXT.md) | The friend's status dump (2026-12-01, up to v6 / `calib-lab`): what was done, test status, open items. |
| [`NAV_ROBUSTNESS_PLAN.md`](NAV_ROBUSTNESS_PLAN.md) | Navigation robustness plan (never FAULT, never reverse blind, phases, self-test fixes). |
| [`CAC2027_BUILD_ANALYSIS.md`](CAC2027_BUILD_ANALYSIS.md) | **The 2027 event rules in short, what this repo builds, and the gap table between the two.** Source PDF: [`CAC 2027 PS Updated.pdf`](CAC%202027%20PS%20Updated.pdf); arena drawing in `assets/`. |
| [`ROS_GUI_PLAN.md`](ROS_GUI_PLAN.md) | **Plan for a ROS 2 wrapper GUI on the operator's laptop talking to a Jetson on the bot;** route A (update this stack) vs B (new stack), phases, open questions. Reference code: `../reference/ROS_LAB` (git submodule). |
| [`../caterpillar_autonomy/ros/README.md`](../caterpillar_autonomy/ros/README.md) | **The ROS 2 Jazzy wrapper node + laptop GUI that implement the plan:** topics, safety rules, Ubuntu 24.04 install script, run commands, first-run checklist (written 2026-12-07, not yet run on Ubuntu). |
| [`../caterpillar_autonomy/gazebo/README.md`](../caterpillar_autonomy/gazebo/README.md) | **The CAC 2027 arena for Gazebo Harmonic** (9 x 5 m, zones, berm, craters as real depressions, boulders, start-zone AprilTags), its generator `tools/make_gazebo_world.py` and the first-run checklist (written 2026-12-07, not yet opened in Gazebo). |
| [`../TODO.md`](../TODO.md) | Open work. |

Sizes below are line counts on `v7-realsense-3d`, 2026-12-06. All files are in `caterpillar_autonomy/`.

## The stack: how to use, calibrate and change it

| Document | Content | Lines |
|---|---|---|
| `README.md` | What the stack is, doc list, folder / module tree, quick start, stages 0–6, what was verified. | 164 |
| `USAGE.md` | How to use every part, step by step (section 13 tests, 17 v6, 18–19 the 2026 rules and arena edge, 20 everything new in v8). | 770+ |
| `CALIBRATION.md` | Every calibration in order, how to check it, measured accuracy. | 277 |
| `CALIB_REVIEW.md` | v8 review of every self-test step: what it measures, accuracy, self-check, time, gaps; self-detection masks; depth marker check. | 71 |
| `CALIB_CROSSCHECK.md` | v9 calibration cross-check: inventory + gap list, truth checks re-run, the mis-set-camera sweep (height, pitch, yaw, focal length, tag size, principal point), what to trust, rover procedure, findings, plan to move the calibration tools to another repository. | 338 |
| `FLOW.md` | Program flow, threads, one control tick, decision diagrams (mission / navigator / search / safety). | 419 |
| `CLAUDE.md` | **Developer handover**: architecture, frames and units, invariants, "where to change things", testing, history, v7 / v8 module maps. Binding for code work. | 211 |
| `JETSON.md` | Jetson Orin Nano notes (untested on a Jetson). | 66 |
| `models/README.md` | YOLO weights, sources, licences, checksums. | 35 |
| `firmware/*/` | ESP32 sketches: `motor_esp32` (owner's protocol, unchanged), `lidar_imu_esp32` (+`-nowifi`), `mechanism_esp32`, `motor_esp32_test`; v8 perfboard: `motor_esp32_v2` (MDD10A, encoders, iBUS; compiles, not flashed), `mechanism_esp32_v2` (5 servos, current / voltage ADC; compiles, `LIMITS_CONFIRMED` false). | — |

## v8 (2026-12-06): perfboard v2, arm, recovery, garage map, GUI split, ROS, calibration

| Document | Content | Lines |
|---|---|---|
| `docs/archive/PLAN_v8.md` | The owner's list, decisions D1–D3, workstreams, integration order, status. | 85 |
| `docs/archive/PLAN_v9.md` | 2026-12-07 plan: ROS 2 here (WSL2 blocked, native / WSL1 paths), Webots bridge, RViz + STVL, self-fix proof, GUI split, rover readiness; per part goal / steps / files / success / risks. | 138 |
| `ROVER_DAY.md` | First rover run of the v8 / v9 code: checklist in order, each step with the command, the expected output and what to do if not; preflight and dry run. | 129 |
| `HARDWARE_V2.md` | Perfboard v2 wiring and first power: motor ESP32 v2, mechanism ESP32 v2, RPLidar, BNO085 on the Jetson. | 55 |
| `RECOVERY.md` | `autonomy.mode: competition | debug`; recovery ladder per fault; budget. | 29 |
| `MAPPING.md` | Learning the garage map, STVL voxel layer, 3D mesh + `/mesh` viewer, the depth-only loop-closure fix. | 53 |
| `TERRAIN.md` | 3D terrain layer: depth -> elevation map -> traversability -> safety points / planner mask -> mesh; every `terrain:` key, how to switch it on, hard limits vs the risk, measured vs placeholder, what is not wired yet. | 210 |
| `V8_REGR_NOTES.md` | Open regression items REGR-B / D / E (what is known, smallest test, proposed fix, what blocks); `runtime.deterministic` for repeatable sim runs. | 50 |
| `ARM.md` | 4-DOF arm: kinematics / IK config, Arm tab, excavation, current overload handling. | 54 |
| `IMU_FUSION.md` | D435i + BNO055 / BNO085 fusion (`imu.source: fused`), sim numbers, VIO measurement. | 90 |
| `GUI_SPLIT.md`, `TELEMETRY.md` | Telemetry stream + separate ground station: how to run, protocol, measurements (v8 and v9 second step: `--headless-rover`, `world` channel, time alignment, VLM on the ground station), shared token. | 188 / 71 |
| `ROS_BRIDGE.md` | ROS 2 bridge on the telemetry stream: topics, frame mapping, WSL2 setup, what is untested. | 104 |
| `WEBOTS_ROS.md` | v9 part 2: how headless Webots streams the autonomy core's telemetry (`tools/webots_run.py`, `tools/webots_launch.py`, `adapters/webots_env.py`), design + first measurements; results in ROS_BRIDGE.md "Webots". | 47 |
| `SELFFIX_WEBOTS.md` | v9 part 4: faults injected into headless Webots (`adapters/fault_wrap.py`, `tools/webots_selffix.py`), competition vs debug, table + raw log excerpts + findings (`SELFFIX_WEBOTS.json`). | 393 |
| `AI_LAN.md` | VLM hint server on the laptop (port 8771), remote backend, latency. | 47 |
| `V8_AGENT_BRIEF.md` | Rules given to the v8 coding agents. | 25 |

## v7 and `calib-lab` (RealSense 3D terrain, VIO, calibration lab, fuzzing)

| Document | Content | Lines |
|---|---|---|
| `docs/archive/PLAN_v7.md` | RealSense D435i as the range sensor: 3D terrain map, depth SLAM, VIO, terrain navigation. | 196 |
| `caterpillar_autonomy/reports/V7_PROGRESS.md`, `caterpillar_autonomy/reports/V7_RESULTS.md` | What happened in the v7 session; numbers and decisions for the owner. | 31 / 23 |
| `V7_AGENT_BRIEF.md`, `PROMPT_v7_AUTONOMOUS.md` | Agent rules and the session prompt for v7. | 58 / 296 |
| `CALIB_LAB.md` | Calibration lab: every camera calibration checked against the Webots truth. | 83 |
| `FINDINGS_FUZZ.md` | Fuzzing + calibration lab bug hunt: 16 bugs fixed, decisions. | 92 |
| `RL_NOTES.md` | Should the next stage use reinforcement learning? | 57 |

Planned in PLAN_v7 / PROMPT_v7 but **never written**: `REALSENSE.md`, `REVIEW_v7.md` (`TERRAIN.md` was written 2026-12-07). The RealSense desk numbers are in `caterpillar_autonomy/reports/V7_RESULTS.md` /
`caterpillar_autonomy/reports/V7_PROGRESS.md`; the terrain defaults are commented in `autonomy/terrain/__init__.py` (`DEFAULTS`) and `traversability.py`; how to switch it on: `TERRAIN.md`, USAGE.md 20.5, MAPPING.md.

## Older plans and reviews

| Document | Content | Lines |
|---|---|---|
| `REVIEW.md` | The critical review that shaped v1. | 102 |
| `docs/archive/PLAN_v5.md`, `docs/archive/PLAN_v6.md` | Version plans and status. | 551 / 94 |
| `docs/archive/PLAN_AI.md`, `AI_RESULTS.md` | Local VLM and monocular-depth experiments and results (`ai-vlm`). | 141 / 182 |

## Archive (older generations, kept for history)

| Document | Content |
|---|---|
| [`archive/v2_AUTONOMY_V2_HANDOVER.md`](archive/v2_AUTONOMY_V2_HANDOVER.md) | Handover of the abandoned `cac-aoto-v2` rewrite (1,971 lines). |
| [`archive/v2_IMPLEMENTATION_STATUS.md`](archive/v2_IMPLEMENTATION_STATUS.md) | v2 implementation status and blockers. |
| [`archive/PLAN_v5.md`](archive/PLAN_v5.md), [`PLAN_v6.md`](archive/PLAN_v6.md), [`PLAN_v7.md`](archive/PLAN_v7.md), [`PLAN_v8.md`](archive/PLAN_v8.md), [`PLAN_v9.md`](archive/PLAN_v9.md) | Finished version plans (moved from `caterpillar_autonomy/` on 2026-12-24). Rows above still name them for their topic. |
| [`archive/PLAN_AI.md`](archive/PLAN_AI.md) | Plan of the finished `ai-vlm` experiments (results: `caterpillar_autonomy/AI_RESULTS.md`). |
| [`archive/PLAN_2026-12-10.md`](archive/PLAN_2026-12-10.md) | Integration plan of 2026-12-10 (done). |

## Older, separate code with little or no documentation

| Path | What it is |
|---|---|
| `rover-waypoints-code/` | Click-to-add waypoint driver with encoder/heading odometry and its own `IDENT?`/`M,l,r` serial protocol and three microcontroller sketches. Superseded by `caterpillar_autonomy/`. |
| `esp-ARM-dump-automation/` | Standalone PCA9685 + time-of-flight scoop/dump sketch. |
| `webots-sim1` … `webots-sim4` | Near-identical snapshots of the first Webots controller (single `robot_controller.py` that follows an AprilTag), each with its own copy of `components/`. Not modified (owner's instruction). |
| `components/`, `simulations/` | PythonRobotics-style library and demo scripts. Not imported by `caterpillar_autonomy`. |
| `tools/compute_survey.py` | CPU/RAM/disk/GPU survey from the Claude template. |
| `caterpillar_autonomy/tools/rover_preflight.py` | v9 part 7: read-only GO / NO-GO check before starting the rover (ports, `HELLO,1` identify only, config, calibration placeholders, mode, token, disk); thresholds in the `preflight:` block of `config/robot.yaml`; tests `tests/test_rover_preflight.py`. |

## Rules for keeping docs current

- Update docs in the same commit as the code change (`.CLAUDE/CLAUDE-COMMON.md` → Documentation Discipline).
- Add every new document here and to `.CLAUDE/CLAUDE_INDEX.md`.
- Two `CLAUDE.md` files exist on purpose: `.CLAUDE/CLAUDE.md` is the repo-wide AI brief; `caterpillar_autonomy/CLAUDE.md` is the stack's developer handover. The first points to the second; do not duplicate its invariants in the first.

## README review (2026-12-11)

This review covers every README-named file in the repository, including the vendored upstream note. Generated pytest cache notices are recorded separately because they are not project documentation.

### Repository and autonomy stack

- [`../README.md`](../README.md): the status paragraph is dated 2026-12-06 and describes work as paused and ROS as blocked, while newer docs describe merged work and a working ROS node stack. The quick start had mixed simulator, real hardware, and stale test counts. It now gives one safe simulator-first route; the status paragraph and stale references still need a single current source of truth.
- [`../caterpillar_autonomy/README.md`](../caterpillar_autonomy/README.md): useful subsystem detail, but repeated document links and conflicting test totals (674 vs 319) obscure the current state. Historical v4-v8 feature claims dominate the entry path. Replace duplicated lists with a compact start section and move version history to a changelog/status page.
- [`../caterpillar_autonomy/gazebo/README.md`](../caterpillar_autonomy/gazebo/README.md): unusually explicit about unverified behavior and placeholders. Still, it mixes precise geometry with guessed rule interpretation and has not been run in Gazebo; label inferred dimensions in the table itself and update the first-run checklist with actual results when available.
- [`../caterpillar_autonomy/models/README.md`](../caterpillar_autonomy/models/README.md): records provenance, checksums, and model limitations well. The legal/licensing interpretation is stated too conclusively for a project README, while CUDA commands are hardware/version-specific and large downloads are easy to trigger. Link authoritative license texts and separate tested install instructions from examples.
- [`../caterpillar_autonomy/ros/README.md`](../caterpillar_autonomy/ros/README.md): its opening note correctly says the node-based stack supersedes this route, but the rest is a long, stale first-run guide whose claims conflict with that note. Reduce it to an archive/compatibility notice and point all active usage to `ROS_HOWTO.md`.

### Documentation index and ROS_LAB project

- [`README.md`](README.md) (this file): the index repeats links and status descriptions, preserves stale branch dates/counts, and splits the “Start here” table into disconnected chunks. Consolidate it around a current start path and separate current docs from historical records.
- [`../reference/ROS_LAB/README.md`](../reference/ROS_LAB/README.md): broad and helpful map, but the setup instructions do not show a concise first task, while five submodules and multiple experimental projects create a large first impression. Add a “first 15 minutes” path and distinguish required lab material from optional references.
- [`../reference/ROS_LAB/learn/README.md`](../reference/ROS_LAB/learn/README.md): the learning tracks and sequence are clear. Several links and numbers are fragile as files move, and the guide assumes significant ROS/Linux context. Add prerequisites and periodically validate links and titles against actual files.
- [`../reference/ROS_LAB/robot_calc/README.md`](../reference/ROS_LAB/robot_calc/README.md): detailed feature and extension guide. It mixes Windows and Unix setup, describes estimates as if they were ready for design use, and does not prominently warn that results are educational estimates. Add a short calculator limitation note near the top and explain input validation/units.
- [`../reference/ROS_LAB/uno_car/readme.md`](../reference/ROS_LAB/uno_car/readme.md): only a product title; no indication of what this folder contains, how to wire/run it, or whether it has been tested. Replace with a project README or remove it if it is just an upstream placeholder.
- [`../reference/ROS_LAB/waypoint_mission/README.md`](../reference/ROS_LAB/waypoint_mission/README.md): good on placeholders and unverified robot integration. The main mission command still relies on a generic distro placeholder, and the separate lab-tools sequence omits some safety gates from the primary run. Add one simulation-first end-to-end example and make robot prerequisites explicit.
- [`../reference/ROS_LAB/waypoint_mission/tools/README.md`](../reference/ROS_LAB/waypoint_mission/tools/README.md): thorough runbook, but it embeds fixed IPs, account names, filesystem paths, and operational details for a specific lab robot. Move local configuration into an ignored example-based config; keep generic instructions here and clearly mark every hardware-only command.
- [`../reference/ROS_LAB/tunnel_rig/README.md`](../reference/ROS_LAB/tunnel_rig/README.md): strong wiring, protocol, and test-status disclosure. The unauthenticated UDP link is acknowledged but the document still presents remote drive setup as a normal path. Put isolation and wheels-up checks before flash/run steps, and identify tested firmware/core versions.
- [`../reference/ROS_LAB/tunnel_rig/pi/README.md`](../reference/ROS_LAB/tunnel_rig/pi/README.md): clearly says the Pi deployment is untested and documents wiring. Deployment uses a fixed host/user and manual copy commands with no rollback or service verification; parameterize the host and include a safe service status/stop check.
- [`../reference/ROS_LAB/beetle_patrol/README.md`](../reference/ROS_LAB/beetle_patrol/README.md): valuable candid robot findings, but it prints robot IP/user/key-path details and combines stale test status, simulator instructions, and real-robot actions. Remove personal connection details, refresh status, and make a safe simulator route the default before any hardware command.
- [`../reference/ROS_LAB/beetle_patrol/robot/README.md`](../reference/ROS_LAB/beetle_patrol/robot/README.md): compact and candid about unverified files. The “commands for the human” section puts deployment and launch commands close together and depends on machine-specific workspaces. Add an explicit prerequisite gate and a clear verify/rollback sequence.
- [`../reference/ROS_LAB/beetle_patrol/sim/README.md`](../reference/ROS_LAB/beetle_patrol/sim/README.md): good description of simulated topics, isolation, and limits. The three-terminal procedure repeats environment setup and could be shorter; make one shared setup snippet and state the expected success signal before proceeding.
- [`../reference/ROS_LAB/beetle_patrol/sim_gazebo/README.md`](../reference/ROS_LAB/beetle_patrol/sim_gazebo/README.md): useful result and known-limit reporting. It does not state Gazebo/ROS package versions or a clean-install prerequisite check, and the single run result can read like a general guarantee. Add tested environment details and label the result as one run.
- [`../reference/ROS_LAB/docs/beetlebot/README.md`](../reference/ROS_LAB/docs/beetlebot/README.md): acts as a vendor-document index, but mostly reproduces marketing-level descriptions and gives no local status or distinction between original and verified material. Label it as upstream documentation and indicate which tutorials were checked against the lab robot.
- [`../reference/ROS_LAB/docs/beetlebot/net/README.md`](../reference/ROS_LAB/docs/beetlebot/net/README.md): provenance and redaction notes are useful. The sample commands copy a config straight into `/etc/netplan`, a network-breaking action, and the filename is Wolf-branded. Require backup/console access, show validation/rollback, and explain the legacy names.
- [`../reference/ROS_LAB/docs/ros-install/README.md`](../reference/ROS_LAB/docs/ros-install/README.md): appropriately says official ROS docs take precedence. It still recommends a script with `sudo` and a 15-minute estimate without pinning/checking the script revision; add provenance/version and a review-before-run warning.
- [`../reference/ROS_LAB/docs/ros-install/UPSTREAM_README.md`](../reference/ROS_LAB/docs/ros-install/UPSTREAM_README.md): preserved source text, not a safe current guide. It recommends `apt upgrade`, `pip --break-system-packages`, editing `/etc/hosts`, and an outdated Ubuntu version label. Keep it clearly marked archival/unreviewed and route readers to the local wrapper README or official installation docs.
- [`../reference/ROS_LAB/docs/wolf/README.md`](../reference/ROS_LAB/docs/wolf/README.md): useful vendor tutorial table, but it advertises ROS 2 Foxy on Ubuntu 20.04 without warning that this is legacy/EOL. Label the age and compatibility limits prominently.
- [`../reference/ROS_LAB/docs/wolf/net/README.md`](../reference/ROS_LAB/docs/wolf/net/README.md): explains provenance and placeholders well. As with the BeetleBot network guide, applying a netplan file can cut off access; add backup, `netplan try`, and recovery guidance before `apply`.

### Generated or empty README files

- [`../caterpillar_autonomy/ros2_ws/build/caterpillar_ros/.pytest_cache/README.md`](../caterpillar_autonomy/ros2_ws/build/caterpillar_ros/.pytest_cache/README.md) and [`../caterpillar_autonomy/ros2_ws/src/caterpillar_ros/.pytest_cache/README.md`](../caterpillar_autonomy/ros2_ws/src/caterpillar_ros/.pytest_cache/README.md): generated pytest notices, not repo guidance. Their presence in the checkout suggests generated cache/build artifacts may be tracked or included; verify `.gitignore` and remove generated files from version control if tracked.
- [`../caterpillar_autonomy/logs/tmp/movis/README.md`](../caterpillar_autonomy/logs/tmp/movis/README.md): empty file with no reader value. Remove it or replace it with a real explanation of the directory.

### Cross-cutting fixes

1. Establish one maintained status/test-count source and link to it; remove stale dated status paragraphs from entry-point READMEs.
2. Give every active project a short “what this is / prerequisites / safest first run / expected result / stop” path before detailed reference material.
3. Mark commands by host (Windows, WSL, Linux, robot) and clearly distinguish simulation, read-only checks, and actions that can move hardware or change network configuration.
4. Remove personal infrastructure details from tracked guides; use example config files and ignored local settings.
5. Validate internal links, code paths, command names, versions, and generated-file status when docs change. The repository's documented `scripts/doc_manager.py` harness is currently absent, so these checks are not automated here.

## Field-test readiness (2026-12-24; files are under `caterpillar_autonomy/docs/`)
- `../FIELD_TEST.md` (steps) and `../FIELD_TEST_DETAILS.md` ("New on 2026-12-24"): what to do at the rover. `PLAN_MAP3D.md`, `PLAN_ROCKS.md`, `PLAN_STRATEGY.md`: plans of 2026-12-24. `KNOWN_TEST_FAILURES.md`. `PLAN_NAV.md`: Nav2 on the floor map, never give up a target, the three sensor modes (2026-12-24, UNVERIFIED in Webots).
- `ODOMETRY_AUDIT.md`: what feeds the pose, what each dead input does, gaps. `ODOMETRY_DRIFT.md`: drift per 10 m per source (kinsim, UNVERIFIED on the rover).
- `SENSOR_FAULT_TABLE.md`: fault -> behaviour -> pass/fail from the seeded sensor error models and fuzz runs (written by Track C).
- Tools: `tools/field_doctor.py` (read-only GO / NO-GO), `tools/odom_drift.py`, `scripts/install_ubuntu.sh`.
- Also (stack `docs/`): `ODOMETRY_DRIFT.md`, `SENSOR_FAULT_TABLE.md`, `TAG_BACKEND_COMPARE.md`, `reports/EXPLORER_COMPARISON.md` (partial), `DECISION_TREE_PROPOSAL.md` (proposal only), `reports/RVIZ_DROPOUTS.md`, `reports/LITERALS_AUDIT.md`, `reports/EASY3_RUN_ANALYSIS_2026-12-24.md` (why the easy3 zone run failed its checks). Tools: `tools/ekf_tune.py` (proposes EKF / UKF values from drift), `tools/odom_drift.py`, `tools/tag_backend_compare.py`, `tools/fuzz_core.py --sim-errors-table`.
- Stack `docs/`: `PLAN_NAV.md` (navigation on the floor map, sensor modes), `reports/FUZZ_RESULTS.md` (40 random cases with sensor errors, findings), `WEBOTS_FAULT_TABLE.md` (written by `tools/webots_faults.py`).
- Stack `docs/` (2026-12-25): `PLAN_BT.md` (what the rover does when the way is blocked: the ladder, better routes, seconds per run), `PLAN_ODOM.md` (odometry from both cameras, wheels and LiDAR: fusion, hills, quality of an answer). Results of the Webots queue of the night 2026-12-24/25 and the comparison old setup / friend's numbers / now: `../caterpillar_autonomy/EXPLORER.md`, section "Nav2 on the 3D floor map is the default (2026-12-25)". How to start (`--nav explorer` is the default, `--floor-map`, `clutterN`): `../caterpillar_autonomy/ROS_HOWTO.md` section 3a.
- `caterpillar_autonomy/reports/`: finished reports moved out of the stack root and `docs/` on 2026-12-24 (`EASY3_*`, `EXPLORER_COMPARISON`, `FUZZ_RESULTS`, `LITERALS_AUDIT`, `RVIZ_DROPOUTS`, `V7_PROGRESS`, `V7_RESULTS`); see its `README.md`.

## Added 2026-12-25

**[`HANDOVER.md`](HANDOVER.md): read first.** State, lessons, rover facts and rules on 2026-12-25; run scripts in `caterpillar_autonomy/tools/run_analysis/`.

| Where | Content |
|---|---|
| `caterpillar_autonomy/reports/` | Finished analysis and result reports (`README.md` there says what was moved and what stayed). |
| `archive/readmes/` | Old READMEs: the root README of 2026-12-06 and the single-node ROS wrapper README of 2026-12-07. |
| Root `README.md` | Current branch, branch table and the timeline of what has happened. |
| `caterpillar_autonomy/START_HERE.md`, `FIELD_TEST.md`, `FIELD_TEST_DETAILS.md`, `OPEN_ITEMS.md`, `EXPLORER.md`, `ROS_HOWTO.md` | The rover-day and Nav2 explorer documents of 2026-12-13 to 12-25. |
- For agents: `/AGENTS.md` (goal, scoring, limits, council: read first), `agents/COUNCIL.md` (deciding without the owner), `agents/PROJECT_DETAILS.md` and `agents/STACK_DETAILS.md` (the former long CLAUDE.md files, word for word), `DECISIONS.md` (decisions, newest first).
- Real rover data: stack `docs/REAL_DATA_FLOOR_MAP.md` and `docs/REAL_DATA_ODOMETRY.md` (two recordings of December: camera mount, sensor noise, turn direction, camera odometry).
- `NO_WALLS.md`: driving without using the arena walls (`competition.no_walls`): what it turns off, the proof tool, the risk, what the judges must answer.

- `CALIBRATION_FINAL.md`: what is calibrated on the final bot and what is open (2027-01-02).

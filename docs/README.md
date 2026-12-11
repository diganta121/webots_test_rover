# Documentation index

Where every document in this repository lives and what it is for. The friend's detailed docs stay next to the code in `caterpillar_autonomy/` (they cross-link each other, so they were not moved). Everything new goes in this folder.

## Start here

| Read | When |
|---|---|
| [`../README.md`](../README.md) | Overview, repo map and the current status line. |
| [`../TODO.md`](../TODO.md) | Open work, owner decisions, what is done (with commits). |
| [`../caterpillar_autonomy/ROVER_DAY.md`](../caterpillar_autonomy/ROVER_DAY.md) | **Next rover session:** the first-run checklist, in order (debug mode first), every step with Run / Expect / If not; uses `tools/rover_preflight.py` and `main_real.py --mode`. |
| [`BRANCHES.md`](BRANCHES.md) | Branch map and merge record. **`v7-realsense-3d` is the current code** (contains `rules-2026` + `calib-lab` + v7 + v8; on GitHub since 2026-12-06, not yet merged into `main`). |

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
| [`BRANCHES.md`](BRANCHES.md) | How the repo got into this state: which branches existed, what was merged, **what is still missing** (two unpushed branches). |
| [`../.CLAUDE/CLAUDE.md`](../.CLAUDE/CLAUDE.md) | Project brief for AI sessions (rules, gates, architecture summary, debt). |
| [`../caterpillar_autonomy/CONTEXT.md`](../caterpillar_autonomy/CONTEXT.md) | The friend's status dump (2026-12-01, up to v6 / `calib-lab`): what was done, test status, open items. |
| [`../caterpillar_autonomy/CONTEXT.md`](../caterpillar_autonomy/CONTEXT.md) | The friend's status dump (2026-12-01): what was done, test status, open items, next steps on the rover. Some parts are about branches not in this repo — see `BRANCHES.md`. |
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
| `PLAN_v8.md` | The owner's list, decisions D1–D3, workstreams, integration order, status. | 85 |
| `PLAN_v9.md` | 2026-12-07 plan: ROS 2 here (WSL2 blocked, native / WSL1 paths), Webots bridge, RViz + STVL, self-fix proof, GUI split, rover readiness; per part goal / steps / files / success / risks. | 138 |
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
| `PLAN_v7.md` | RealSense D435i as the range sensor: 3D terrain map, depth SLAM, VIO, terrain navigation. | 196 |
| `V7_PROGRESS.md`, `V7_RESULTS.md` | What happened in the v7 session; numbers and decisions for the owner. | 31 / 23 |
| `V7_AGENT_BRIEF.md`, `PROMPT_v7_AUTONOMOUS.md` | Agent rules and the session prompt for v7. | 58 / 296 |
| `CALIB_LAB.md` | Calibration lab: every camera calibration checked against the Webots truth. | 83 |
| `FINDINGS_FUZZ.md` | Fuzzing + calibration lab bug hunt: 16 bugs fixed, decisions. | 92 |
| `RL_NOTES.md` | Should the next stage use reinforcement learning? | 57 |

Planned in PLAN_v7 / PROMPT_v7 but **never written**: `REALSENSE.md`, `REVIEW_v7.md` (`TERRAIN.md` was written 2026-12-07). The RealSense desk numbers are in `V7_RESULTS.md` /
`V7_PROGRESS.md`; the terrain defaults are commented in `autonomy/terrain/__init__.py` (`DEFAULTS`) and `traversability.py`; how to switch it on: `TERRAIN.md`, USAGE.md 20.5, MAPPING.md.

## Older plans and reviews

| Document | Content | Lines |
|---|---|---|
| `REVIEW.md` | The critical review that shaped v1. | 102 |
| `PLAN_v5.md`, `PLAN_v6.md` | Version plans and status. | 551 / 94 |
| `PLAN_AI.md`, `AI_RESULTS.md` | Local VLM and monocular-depth experiments and results (`ai-vlm`). | 141 / 182 |

## Archive (older generations, kept for history)

| Document | Content |
|---|---|
| [`archive/v2_AUTONOMY_V2_HANDOVER.md`](archive/v2_AUTONOMY_V2_HANDOVER.md) | Handover of the abandoned `cac-aoto-v2` rewrite (1,971 lines). |
| [`archive/v2_IMPLEMENTATION_STATUS.md`](archive/v2_IMPLEMENTATION_STATUS.md) | v2 implementation status and blockers. |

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
| `caterpillar_autonomy/ROS_HOWTO.md` | **How to run the node-based ROS 2 stack** (`scripts/rover.ps1`: modes, options, nodes, topics, safety, real rover checklist, troubleshooting, verified vs not verified). Rewritten 2026-12-11; replaces the older single-node guide. |
| `docs/ROS2_DESIGN.md` | Design of the node-based ROS 2 stack (2026-12-11): nodes, ports, data flow. |
| `caterpillar_autonomy/ROS_ROUTES.md` | Which ROS route to use when, and why |

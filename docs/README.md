# Documentation index

Where every document in this repository lives and what it is for. The friend's detailed docs stay next to the code in `caterpillar_autonomy/` (they cross-link each other, so they were not moved). Everything new goes in this folder.

## Start here

| Read | When |
|---|---|
| [`OVERVIEW.md`](OVERVIEW.md) | Short project purpose, repository areas and entry points. |
| [`GRILL-ME.md`](GRILL-ME.md) | Interview-driven workflow for resolving plans and designs into shared understanding. |
| [`QUICKSTART.md`](QUICKSTART.md) | Install and run the real rover, simulator, Webots or replay. |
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
| [`../caterpillar_autonomy/CONTEXT.md`](../caterpillar_autonomy/CONTEXT.md) | The friend's status dump (2026-12-01): what was done, test status, open items, next steps on the rover. Some parts are about branches not in this repo — see `BRANCHES.md`. |
| [`../TODO.md`](../TODO.md) | Open work. |

## The stack: `caterpillar_autonomy/` (friend's docs)

| Document | Content | Size |
|---|---|---|
| `README.md` | What the stack is, folder layout, quick start, stages 0–6, hardware notes, what was/was not verified. | 115 lines |
| `USAGE.md` | How to use every part, step by step (largest doc; section 13 lists the test files, section 17 v6, section 19 the 2026 arena edge). | 591 lines |
| `CALIBRATION.md` | Every calibration in order, how to check it, measured accuracy. | 187 lines |
| `FLOW.md` | Program flow, threads, one control tick, decision diagrams (mission / navigator / search / safety). | 361 lines |
| `CLAUDE.md` | **Developer handover**: architecture, frames and units, 18 invariants that must not break, "where to change things" table, testing, history, open items. Binding for code work. | 167 lines |
| `REVIEW.md` | The critical review that shaped v1. | 89 lines |
| `PLAN_v5.md`, `PLAN_v6.md` | Version plans and status. | 491 / 74 lines |
| `PLAN_AI.md`, `AI_RESULTS.md` | Local VLM and monocular-depth experiments and results (`ai-vlm`). | 119 / 145 lines |
| `JETSON.md` | Jetson Orin Nano notes (untested on a Jetson). | 54 lines |
| `models/README.md` | YOLO weights, sources, licences, checksums. | 35 lines |
| `firmware/*/` | ESP32 sketches: `motor_esp32` (owner's protocol — do not change), `lidar_imu_esp32` (+`-nowifi`), `mechanism_esp32`, `motor_esp32_test`. Uncompiled per the friend's notes. | — |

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

## Rules for keeping docs current

- Update docs in the same commit as the code change (`.CLAUDE/CLAUDE-COMMON.md` → Documentation Discipline).
- Add every new document here and to `.CLAUDE/CLAUDE_INDEX.md`.
- Two `CLAUDE.md` files exist on purpose: `.CLAUDE/CLAUDE.md` is the repo-wide AI brief; `caterpillar_autonomy/CLAUDE.md` is the stack's developer handover. The first points to the second; do not duplicate its invariants in the first.

# Webots Test Rover — Caterpillar rover autonomy

Autonomy stack for a Caterpillar / Lunabotics-style rover (skid steer, 0.51 m wide, 4-DOF arm, off for now) in a 9 × 5 m arena with three AprilTag markers, rocks and craters. **One Python core, three front ends:** the real rover, Webots, and a fast kinematic simulator. A laptop runs the core; ESP32 boards run the motors, a LiDAR + IMU, and the mechanism.

Code by the friend who built it (GitHub `diganta121`); taken over by kl mithunvel. Version 0.1 · see `LICENSE`.

> **Status (2026-12-25):** the working branch is **`nav/realsense-explorer`** (also on GitHub, far ahead of `main`; `main` is still the 2026-12-11 state and nothing has been merged into it since). It contains everything that was built after the friend's v1 to v6 stack: `ai-vlm`, `rules-2026`, `calib-lab`, V7 (RealSense, 3D terrain, VIO), the v8 workstreams (perfboard v2 hardware, garage map / STVL / mesh, 4-DOF arm, competition mode, GUI split, calibration suite), v9 (ROS 2 node stack, Webots self-fix runs), and the work of 2026-12-13 to 2026-12-25 below. The rover has **not** yet been driven with this version; Webots and the simulator are where it is verified. Task list: [`TODO.md`](TODO.md). First rover run: [`caterpillar_autonomy/START_HERE.md`](caterpillar_autonomy/START_HERE.md) (quick test), [`caterpillar_autonomy/FIELD_TEST.md`](caterpillar_autonomy/FIELD_TEST.md) (one hour) and [`caterpillar_autonomy/ROVER_DAY.md`](caterpillar_autonomy/ROVER_DAY.md).

## What has happened so far

| When | What |
|---|---|
| 2026-10-24 to 11-22 | The friend's v1: marker follower, motor ESP32 protocol, first Webots worlds (`webots-sim1..4`, `rover-waypoints-code/`). |
| 2026-11-26 to 12-01 | v3 `autonomy/` rewrite (one core, three front ends), v4 multi-rate / UKF, v5.1 Behaviour tab / YOLO / filter bank, v6 record-replay and Jetson, `ai-vlm` (local VLM, mono depth). All merged into `main` on 2026-12-03 (`docs/BRANCHES.md`). |
| 2026-12-02 to 12-07 | V7: RealSense D435i as range sensor, 3D terrain, VIO, calibration lab, fuzzing (16 bugs); the 2026 rules (tags only in the start zone). CAC 2027 rules gap analysis. |
| 2026-12-06 to 12-10 | v8 / v9 workstreams: perfboard v2 firmware with encoders, RPLidar, two-IMU fusion, garage map and mesh viewer, 4-DOF arm protections, competition / debug mode with self-recovery, telemetry + ground station, auth token, ROS 2 bridge, integration branch `integration/2026-12-10`. |
| 2026-12-11 to 12-12 | ROS 2 Jazzy node-based stack (`ros2_ws/`, `scripts/rover.ps1`), full test results recorded. |
| 2026-12-13 to 12-17 | RealSense explorer stack (Nav2), zone missions, recovery modes, never-reverse-blind navigation, calibration improvements. |
| 2026-12-22 to 12-23 | Zone mission runs, rock memory, field-test documents; the real CAD rover size (0.51 x 0.47 m) in Webots; 4-DOF arm host protections; one-page field test. |
| 2026-12-24 | Saved persistent 3D floor map, field doctor, Ubuntu installer, odometry watch; Nav2 steers on the floor map; repo clean-up (finished plans archived, scratch output untracked). |
| 2026-12-25 | Nav2 stack is the default (`--nav explorer`), always-a-next-move routing, camera odometry with a quality judge, crater-rim avoidance; `/mesh` floor viewer (coloured by difficulty, rover, both routes); finished reports moved to `caterpillar_autonomy/reports/`; READMEs updated and old ones archived (`docs/archive/readmes/`). |

Open now (details in `TODO.md`): the first real-rover run of this version, the easy3 / easy2 / easy / medium Webots table, rough ground (medium, hard), the `/mesh` pictures, merging `nav/realsense-explorer` into `main`.

## Branches (2026-12-25)

| Branch | State |
|---|---|
| `main` | Old: 2026-12-11. Do not assume it is what runs. Target of the merge PR. |
| `nav/realsense-explorer` | **Current**, on GitHub. Contains `chore/repo-cleanup` and `perf/terrain-step`. |
| `chore/repo-cleanup`, `perf/terrain-step` | Local, already contained in the current branch. |
| `update-main-2026-12-24` | On GitHub, not contained in the current branch (a main-update attempt; read before reuse). |
| `nav/nav2-3d-terrain`, `trial/floor-nav` | Trials (2026-12-13 / 12-24), not contained; kept for reference. |
| `integration/2026-12-10`, `rescue/2026-12-10-*`, `wip/main-2026-12-09` | Rescue and integration snapshots of the 2026-12-10 work. |
| `origin/v7-realsense-3d`, `origin/v9/viz`, `origin/ai-vlm`, `origin/cac-autonomy-v3`, `-v4`, `origin/cac-aoto-v2`, `origin/klm-work`, `origin/wip/mission-timing` | Older lines on GitHub. Merge record of the early ones: `docs/BRANCHES.md`. |

## Where things are

| Path | Purpose |
|------|---------|
| [`caterpillar_autonomy/`](caterpillar_autonomy/) | **The stack — start here.** `README.md` (what/quick start), `CONTEXT.md` (status), `USAGE.md`, `CALIBRATION.md`, `FLOW.md`, `CLAUDE.md` (developer handover). |
| [`docs/`](docs/) | Documentation index (`README.md`), branch/merge record (`BRANCHES.md`), `archive/` (finished plans, v2 docs, old READMEs in `archive/readmes/`). |
| [`caterpillar_autonomy/reports/`](caterpillar_autonomy/reports/) | Finished analysis and result reports (run analyses, audits, comparisons, session results). |
| [`.CLAUDE/`](.CLAUDE/) | AI rules, project brief (`CLAUDE.md`), index, log. |
| [`TODO.md`](TODO.md) | Open work. |
| `rover-waypoints-code/`, `esp-ARM-dump-automation/` | Older, separate approaches (superseded / experimental). |
| `webots-sim1` … `webots-sim4`, `components/`, `simulations/` | Near-identical snapshots of the first Webots controller and a PythonRobotics-style library. Kept as-is. |

## Quick start (PowerShell)

For the first run, use the native Windows simulator. This path does not need ROS, Webots,
or rover hardware. Run the commands from the repository root:

```powershell
cd .\caterpillar_autonomy
python -m venv .venv ; .\.venv\Scripts\Activate.ps1
pip install -r requirements.txt
python main_sim.py
```

Open http://127.0.0.1:8765 for the simulator dashboard. Stop it with Ctrl+C in PowerShell.
The simulator is the recommended first run; it does not connect to real motor hardware.

For the ROS 2 node stack, follow [`caterpillar_autonomy/ROS_HOWTO.md`](caterpillar_autonomy/ROS_HOWTO.md).
For a real rover, follow the hardware checklist in [`docs/QUICKSTART.md`](docs/QUICKSTART.md)
and check its preflight result before starting. Do not use `main_real.py` and `rover.ps1 up hw`
at the same time; both need the same device ports.

## ROS 2

The node-based ROS 2 stack (Jazzy in WSL) is run with `caterpillar_autonomy\scripts\rover.ps1`: `check`, `setup`, `up sim`. How to run it and what is verified: `caterpillar_autonomy/ROS_HOWTO.md`.

## Safety

The rover never moves until **Start** is pressed in the dashboard (or `--autostart`). RC channel CH5 > 1500 (manual) and the dashboard **E-STOP** always win. On a new rover: wheels lifted, power cut-off in reach, run the dashboard **Self-test** top to bottom first. Many hardware values are still provisional or unverified — see `.CLAUDE/CLAUDE.md` → Known Technical Debt and `TODO.md`.

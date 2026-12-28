# Webots Test Rover — Caterpillar rover autonomy

Autonomy stack for a Caterpillar / Lunabotics-style rover (skid steer, 0.51 m wide, 4-DOF arm, off for now) in a 9 × 5 m arena with three AprilTag markers, rocks and craters. **One Python core, three front ends:** the real rover, Webots, and a fast kinematic simulator. A laptop runs the core; ESP32 boards run the motors, a LiDAR + IMU, and the mechanism.

Code by the friend who built it (GitHub `diganta121`); taken over by kl mithunvel. Version 0.1 · see `LICENSE`.

> **Status (2026-12-25):** **`main` is the current code** (it took over `nav/realsense-explorer` on 2026-12-25; before, it was the state of 2026-12-11). Verified in Webots and the kinematic simulator only: **this version has not driven on the real rover.** Work goes on in Ubuntu 24.04. Read first: [`docs/HANDOVER.md`](docs/HANDOVER.md), task list [`TODO.md`](TODO.md). First rover run: [`caterpillar_autonomy/START_HERE.md`](caterpillar_autonomy/START_HERE.md) (quick test), then [`caterpillar_autonomy/FIELD_TEST.md`](caterpillar_autonomy/FIELD_TEST.md) (one hour).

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
| 2026-12-26 to 12-29 | Small test bot (LiDAR, webcam, no encoders): it lost its position when the motors stopped answering. Fixes for that, two rigid tag pairs and map keeping are on `nav/realsense-explorer`. Run on the bot 2026-12-29: two runs of 2 cycles (no arm), but the position jumped and the last dump was 0.49 m short; a heading setting reads 19 % short (`caterpillar_autonomy/docs/TESTBOT.md`). |

Goal: **3 full dig-dump trips in 600 s**, nothing touched. With all measured rover errors switched on in Webots no course passes yet (best: 3 trips in 423 - 505 s, but with other faults; table in `docs/HANDOVER.md`).
Open now (details in `TODO.md`): the first real-rover run, a dig of about 60 s, position drift while turning on slopes, tags in view with the camera 20° down.

## Branches (2026-12-25)

| Branch | State |
|---|---|
| **`main`** | **Current. Use this one.** |
| `nav/realsense-explorer`, `perf/terrain-step` | The work branches; the same code as `main` on 2026-12-25. |
| `update-main-2026-12-24` | A clean-up of the older code that was also done on the work branch. Not needed any more. |
| `nav/nav2-3d-terrain`, `origin/wip/mission-timing` | Trials with one commit each that is not in `main`; kept for reference. |
| `trial/floor-nav`, `wip/main-2026-12-09`, `rescue/2026-12-10-*` | Old backups, only on the Windows PC. |
| all others on GitHub | Older lines, contained in `main`. Record: `docs/BRANCHES.md`. |

## Where things are

| Path | Purpose |
|------|---------|
| [`caterpillar_autonomy/`](caterpillar_autonomy/) | **The stack — start here.** `README.md` (what/quick start), `EXPLORER.md` (navigation results), `USAGE.md`, `CALIBRATION.md`, `FLOW.md`, `CLAUDE.md` (developer handover). |
| [`docs/`](docs/) | Documentation index (`README.md`), branch/merge record (`BRANCHES.md`), `archive/` (finished plans, v2 docs, old READMEs in `archive/readmes/`). |
| [`caterpillar_autonomy/reports/`](caterpillar_autonomy/reports/) | Finished analysis and result reports (run analyses, audits, comparisons, session results). |
| [`.CLAUDE/`](.CLAUDE/) | AI rules, project brief (`CLAUDE.md`), index, log. |
| [`TODO.md`](TODO.md) | Open work. |
| `rover-waypoints-code/`, `esp-ARM-dump-automation/` | Older, separate approaches (superseded / experimental). |
| `webots-sim1` … `webots-sim4`, `components/`, `simulations/` | Near-identical snapshots of the first Webots controller and a PythonRobotics-style library. Kept as-is. |

## Quick start

**Ubuntu 24.04** (laptop or Jetson; written for it, only tried inside WSL so far):

```bash
git clone https://github.com/diganta121/webots_test_rover.git && cd webots_test_rover/caterpillar_autonomy
bash scripts/install_ubuntu.sh --dry-run     # shows every step, changes nothing
bash scripts/install_ubuntu.sh               # ROS 2 Jazzy, permissions, Python, the rover's settings file. Then log out and in
bash scripts/rover.sh fix-opencv && bash scripts/rover.sh build && bash scripts/rover.sh check
bash scripts/rover.sh up sim                 # simulator, no hardware. Ctrl+C stops all
```

**Windows, simulator only** (no ROS, no Webots, no hardware):

```powershell
cd .\caterpillar_autonomy
python -m venv .venv ; .\.venv\Scripts\Activate.ps1
pip install -r requirements.txt
python main_sim.py
```

Dashboard of both: http://127.0.0.1:8765. ROS on Windows (nodes in WSL): `caterpillar_autonomy\scripts\rover.ps1 check`, `setup`, `build`, `up sim`; guide: [`caterpillar_autonomy/ROS_HOWTO.md`](caterpillar_autonomy/ROS_HOWTO.md).

Examples for every `rover.sh` command: [`caterpillar_autonomy/ROVER_SH.md`](caterpillar_autonomy/ROVER_SH.md).

**Real rover:** `bash scripts/rover.sh up hw`, only after the steps in [`START_HERE.md`](caterpillar_autonomy/START_HERE.md) (wheels raised, direction check). Never together with `main_real.py`: both need the same ports.

## Safety

The rover never moves until **Start** is pressed in the dashboard (or `--autostart`). RC channel CH5 > 1500 (manual) and the dashboard **E-STOP** always win. On a new rover: wheels lifted, power cut-off in reach, run the dashboard **Self-test** top to bottom first. Many hardware values are still provisional or unverified — see `docs/agents/PROJECT_DETAILS.md` (Known Technical Debt) and `TODO.md`.

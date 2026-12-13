# Webots Test Rover — Caterpillar rover autonomy

Autonomy stack for a Caterpillar / Lunabotics-style rover (skid steer, 1-DOF arm + dump) in a 9 × 5 m arena with three AprilTag markers, rocks and craters. **One Python core, three front ends:** the real rover, Webots, and a fast kinematic simulator. A laptop runs the core; ESP32 boards run the motors, a LiDAR + IMU, and the mechanism.

Code by the friend who built it (GitHub `diganta121`); taken over by kl mithunvel. Version 0.1 · see `LICENSE`.

> **Status (2026-12-06):** branch `v7-realsense-3d` holds everything: `ai-vlm`, `rules-2026`, `calib-lab`, the V7 RealSense / 3D terrain / VIO work and the v8 fixes. Those fixes are the stuck forward/back cycle at a blocked stand-off, depth-only collisions, and the IMU pivot drift behind "turn went too far". Work in progress: `caterpillar_autonomy/PLAN_v8.md` (encoders + perfboard v2, 4-DOF arm, GUI split, calibration suite, garage map / STVL / mesh, competition-mode self-recovery, VLM on the LAN). Merged so far: HW (perfboard v2 motor firmware with encoders, RPLidar, BNO085: `HARDWARE_V2.md`), MAP (garage map, STVL, 3D mesh: `MAPPING.md`), ARM (4-DOF arm + current overload handling: `ARM.md`), LEAD2 (competition / debug mode and self-recovery: `RECOVERY.md`; closed-loop pattern test), AI (VLM server on the LAN: `AI_LAN.md`), FUSE (two-IMU fusion: `IMU_FUSION.md`), GUI (telemetry stream + separate ground station: `GUI_SPLIT.md`, `TELEMETRY.md`), ROS (ROS 2 bridge, needs WSL2: `ROS_BRIDGE.md`), AUTH (optional LAN token), MAPFIX (depth-only false loop closures) and CAL (self-detection masks, depth marker / FOV check, reworked self-test: `CALIB_REVIEW.md`); all under `caterpillar_autonomy/`. The workstreams run (max 4 at a time) and are merged here one at a time after review (order in PLAN_v8 → Integration order). **Paused 2026-12-06 afternoon (owner).** Left: REGR (3 tests that fail on this branch but passed on `main`; the SLAM one bisects to the calib-lab commit), then a full suite and a PR to `main` (the branch is on GitHub since 2026-12-06); ROS needs WSL2 enabled (admin); owner questions in `TODO.md` → Open from the merged workstreams. Task list: [`TODO.md`](TODO.md). First rover run: [`caterpillar_autonomy/ROVER_DAY.md`](caterpillar_autonomy/ROVER_DAY.md).

## Where things are

## Current high-priority work

- Competition starts vary slightly in the rover's position and heading from run to run. The simulator and autonomy benchmarks must apply the same bounded start variation so localization is tested under the same conditions; the variation must be recorded per run.
- The RealSense IMU sits on a cantilevered stick and is vibration-prone. Vibration has falsely triggered “turning the wrong way” twice. Add a sliding average over a configurable number of samples at its 200 Hz polling rate, then tune additional filtering against real traces so it suppresses vibration without hiding or delaying a genuine turn.
- Navigation rewrite v12 is in progress on `nav/nav2-3d-terrain`: Nav2, global 3D terrain costs, shared camera/depth calibration, direct waypoint mode, and the easy/medium/hard Webots benchmarks. See [`TODO.md`](TODO.md) and [`docs/NAVIGATION_V12_PLAN.md`](docs/NAVIGATION_V12_PLAN.md).

| Path | Purpose |
|------|---------|
| [`caterpillar_autonomy/`](caterpillar_autonomy/) | **The stack — start here.** `README.md` (what/quick start), `CONTEXT.md` (status), `USAGE.md`, `CALIBRATION.md`, `FLOW.md`, `CLAUDE.md` (developer handover). |
| [`docs/`](docs/) | Documentation index (`README.md`), branch/merge record (`BRANCHES.md`), archived v2 docs. |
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

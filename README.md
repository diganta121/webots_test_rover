# Webots Test Rover — Caterpillar Challenge autonomy

An autonomous rover that finds AprilTag markers (family `tag36h11`) in order **0 → 1 → 2**, digs at one and dumps at another. The same navigation code runs in a **Webots** simulation and on a **real four-wheel robot** driven from a laptop over USB serial (two ESP32 boards, or a SmartElex 10D motor driver).

Version 0.1 · see `LICENSE`.

## Where things are

| Path | Purpose |
|------|---------|
| `caterpillar_autonomy/` | **Main stack** — start here. Its `README.md` covers setup, running, calibration, serial protocols and safety notes; `ESP32_INTEGRATION.md` covers the two-board layout. |
| `rover-waypoints-code/` | Earlier waypoint-click approach with its own microcontroller sketches and protocol. |
| `esp-ARM-dump-automation/` | Standalone arm/dump sketch (PCA9685 + time-of-flight sensor). |
| `webots-sim1` … `webots-sim4` | Near-identical snapshots of earlier Webots projects (kept as-is). |
| `components/`, `simulations/` | PythonRobotics-style control/localisation/mapping library and demos (not used by the main stack). |
| `.CLAUDE/` | Rules, index, log and skills for AI-assisted development. Start with `.CLAUDE/CLAUDE.md`. |
| `TODO.md` | Open tasks, bugs and housekeeping. |

## Quick start (laptop, PowerShell)

```powershell
cd caterpillar_autonomy
py -3.11 -m venv .venv
.\.venv\Scripts\Activate.ps1
pip install -r requirements.txt
python main_real.py --camera 0 --motor-backend none   # vision/navigation only — do this first
```

Dashboard: `http://127.0.0.1:8765`. For Webots, open the world and set the robot controller to `caterpillar_controller`.

## Safety

Real-robot runs start with the wheels raised, at the lowest practical speed, with a physical power cut-off within reach. Several hardware values (servo pins/angles, tag size, camera intrinsics, encoders) are still provisional — see `.CLAUDE/CLAUDE.md` and `TODO.md` before powering actuators.

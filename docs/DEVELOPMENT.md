# Development

## Local workflow

Activate a virtual environment before Python commands:

```powershell
cd caterpillar_autonomy
.\.venv\Scripts\Activate.ps1
```

Use the kinematic simulator and tests before hardware work.

## Test commands

```powershell
python -m unittest discover -s tests
python -m unittest tests.test_realsense
python -m unittest tests.test_imu -v
python -m unittest tests.test_search.SweepTests -v
python -m unittest tests.test_slam.LoopClosureTests.test_slam_finds_loop_and_corrects_drift
```

The full suite takes roughly 20-25 minutes. Known flaky tests and current unresolved failures are documented in the existing developer handover and TODO list.

## Test isolation

Tests set temporary config and data directories. Do not let tests write to:

- `config/user_overrides.yaml`
- `data/`
- real rover recordings or runtime logs

New App or mission tests should derive from `tests.IsolatedTest`, `tests/harness.py` or `tests/apprun.SimApp`.

## Where to change things

| Goal | Main location |
|---|---|
| search behavior | `autonomy/navigator.py`, `autonomy/explore.py` |
| mission sequence | `autonomy/mission.py` |
| approach control | `autonomy/navigator.py::_approach` |
| avoidance/planning | `autonomy/navigator.py`, `lidar_proc.py`, `potential.py` |
| pose estimation | `ukf.py`, `ekf.py`, `filters.py` |
| IMU/motion | `imu.py`, `imu_motion.py` |
| LiDAR/SLAM | `lidar_proc.py`, `slam.py`, `delta2c.py` |
| camera/vision | `vision.py`, `camera model` |
| depth/YOLO/VO | `depth.py`, `yolo.py`, `vo.py` |
| dashboard data | `app.py`, `dashboard.py`, `web/` |
| hardware I/O | `adapters/hardware.py` |
| Webots I/O | `adapters/webots_io.py` |
| simulator | `autonomy/sim/kinsim.py` |
| one-part tools | `tools/run_part.py` |

## Binding invariants

Read `caterpillar_autonomy/CLAUDE.md` before changing core behavior. Important rules include:

- `SafetySupervisor.filter()` is last before output
- core exceptions stop the rover
- motor protocol is not changed casually
- sensor protocol and parser/tests change together
- tests isolate config/data
- users can tune only through config or dashboard registries
- spin limit never exceeds 720 degrees
- closed-loop turns use rotation guards
- pose filter implementations share one API
- YOLO never blocks the control loop
- worker stalls trigger safe hold behavior
- Potential fields must not reduce the old lethal inflation

## Adding a feature

A new sensor or feature should pass through:

1. adapter sensor field
2. processing module
3. `core.step()` integration
4. status and logging
5. dashboard graph/API
6. tests and documentation

A new dashboard setting belongs in `app.PARAMS` or `app.TOGGLES` if live control is required.

A new navigator or mission state requires:

- a state constant
- FSM spec node and edge entries
- timeline annotations
- completeness test coverage

## Code style

- keep Python 3.10 compatibility
- guard optional imports
- do not hard-code tunable values
- prefer existing abstractions and test helpers
- keep hardware addresses and ports in config
- use meaningful log categories and event helpers
- preserve the last-step safety behavior

## Hardware changes

Separate logic that can be verified on the laptop from device-specific work. Hardware changes require a real serial/board smoke test only after the development simulator and test suite pass.

Never issue real motor commands without the owner confirming wheels are raised and a power cut-off is reachable.

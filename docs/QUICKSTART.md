# Quickstart

## Development environment

Windows PowerShell:

```powershell
cd c:\Users\dutta\projects\webots_test\caterpillar_autonomy
py -3.11 -m venv .venv
.\.venv\Scripts\Activate.ps1
python -m pip install --upgrade pip
pip install -r requirements.txt
```

Linux/macOS:

```bash
cd caterpillar_autonomy
python3 -m venv .venv
source .venv/bin/activate
python -m pip install --upgrade pip
pip install -r requirements.txt
```

Python 3.10 is the Jetson floor and should remain supported. Python 3.10-3.12 is the normal development range in the existing usage documentation.

## Run the kinematic simulator

```powershell
cd caterpillar_autonomy
python main_sim.py
```

Useful options:

```powershell
python main_sim.py --clean --stage 4
python main_sim.py --depth --yolo --vo
python main_sim.py --speed 3
python main_sim.py --imu-mount 90 0 180
python main_sim.py --no-autostart --port 8770
python main_sim.py --record
```

The dashboard is available at `http://127.0.0.1:8765` by default.

## Run Webots

```powershell
cd caterpillar_autonomy
python tools/make_world.py
```

Open `worlds/lunar_arena.wbt`, press Webots play, then open `http://127.0.0.1:8765`.

## Run replay

```powershell
cd caterpillar_autonomy
python main_replay.py
python main_replay.py recordings/<name>.jsonl
python main_replay.py recordings/<name>.jsonl --speed 2
python tools/replay.py recordings/<name>.jsonl --plot
```

Replay does not send motor commands. It serves the dashboard and reconstructs recorded state.

## Run on the real rover

Lift the wheels and keep a physical power cut-off reachable before running hardware. Start with the dashboard and selected connections, not with `--autostart`.

```powershell
cd caterpillar_autonomy
python main_real.py
python main_real.py --stage 5
python main_real.py --motor-port COM7 --lidar COM8
python main_real.py --lidar tcp://192.168.4.1:8888
python main_real.py --camera-source realsense --depth
python main_real.py --yolo --vo
python main_real.py --record
```

Default real-rover stage is 1. Start only after the required connections and self-tests are clear.

## Run one subsystem

```powershell
python tools/run_part.py lidar
python tools/run_part.py imu
python tools/run_part.py camera --yolo
python tools/run_part.py depth --camera-source realsense
python tools/run_part.py motors
python tools/run_part.py calibrate
python tools/run_part.py pattern square
python tools/run_part.py tune
```

Add `--sim` to a one-part command to exercise the subsystem against the simulator where supported.

## Run tests

```powershell
python -m unittest discover -s tests
python -m unittest tests.test_realsense
python -m unittest tests.test_imu -v
```

The full suite takes roughly 20-25 minutes and includes known flaky or unresolved tests. Use a focused test file while developing.

## Optional packages

- `pupil-apriltags`: faster and more accurate AprilTag decoding; OpenCV fallback remains available.
- `ultralytics` and `torch`: YOLO models.
- `pyrealsense2`: Intel RealSense colour and depth.

Their matching features report unavailable status rather than stopping the core.

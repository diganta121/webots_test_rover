# Quickstart

## Run the real rover by hand (start here)

Every step below was run on this laptop on 2026-12-11 **without pressing Start**, so nothing has driven yet. Copy one line at a time.

### 0. Every time, before anything

1. **Wheels off the ground** (or motor battery unplugged) and a way to cut motor power within your reach.
2. Turn the RC transmitter on. CH5 up (above 1500) = you drive by hand, and that always beats the computer.
3. Plug three USB cables into the laptop: motor ESP32, RPLIDAR, RealSense camera.
4. Close Arduino IDE / any serial monitor (it would hold the COM port).
5. Open **PowerShell** (Windows key, type `powershell`, Enter) and go to the code:

```powershell
cd C:\Users\dutta\projects\webots_test_int\caterpillar_autonomy
```

6. Check that Windows sees the devices:

```powershell
Get-CimInstance Win32_PnPEntity | Where-Object Name -match 'COM\d|RealSense' | Select-Object Name
```

You should see two `CP210x ... (COMx)` lines and two `RealSense` lines (2026-12-11: motor board COM9, LiDAR COM4). A line missing = bad cable or port: replug.

7. Run the read-only check. It sends nothing that can move the rover:

```powershell
py -3 tools\rover_preflight.py --stage 5 --mode debug --camera-source realsense --depth
```

The last lines must say `RESULT: GO`. If it says `NO-GO`, each failure has a `->` line telling you what to do.

**Run only ONE of the three ways below at a time.** They all want the same COM ports.

| Way | Use it for | Real camera + IMU |
|---|---|---|
| A. `main_real.py` | normal rover use, self-test, calibration. **Simplest: use this one first** | yes |
| B. ROS 2 nodes (`rover.ps1`) | the ROS version | yes |
| C. ROS wrapper | the older single-node ROS route | no |

### A. `main_real.py` (Windows only, no ROS)

```powershell
py -3 main_real.py --stage 5 --mode debug --camera-source realsense --depth
```

1. Wait for `[dashboard] open http://127.0.0.1:8765`, then open that address in Chrome.
2. Look at the **Connections** tab: motor ESP32 and LiDAR connected, camera picture moving.
3. Nothing moves until you press **Start** on the page. Press it only with the wheels raised. **E-STOP** on the page stops.
4. To quit: click the PowerShell window and press **Ctrl+C**.

Add `--record` to save the run for replay. Do not add `--autostart`. Always type `--stage`: the saved setting is 6.

### B. ROS 2 nodes (Windows runs the hardware, WSL `cac-jazzy` runs ROS)

You do not open WSL yourself: the script does it. First time, and again after the code changes:

```powershell
.\scripts\rover.ps1 check
.\scripts\rover.ps1 build
```

`check` must end with `ALL NEEDED PARTS PRESENT.` (If it reports OpenCV, run `.\scripts\rover.ps1 setup`.) Then start:

```powershell
.\scripts\rover.ps1 up hw -Stage 5 -MaxPwm 51 -NoRviz
```

* Wait about 30 seconds. A window **Caterpillar operator** opens with a green `connected` bar, and every 5 s the terminal prints
  `[io_server] nodes: base,lidar,imu,camera ... gate v=0.0 w=0.0`. `nodes: none` in the first 30 seconds is normal.
* `-MaxPwm 51` limits the motors to 20 % power. `-NoRviz` matters on this laptop: with the RViz 3D window open, the sensor data stalls
  and the rover stops again and again. Leave `-NoRviz` out only for looking, not for driving.
* **Start** in that window (or on http://127.0.0.1:8765) moves the rover. **E-STOP** (or the Space key) stops it.
* To quit: **Ctrl+C** in the PowerShell window. Or from a second PowerShell window, in the same folder: `.\scripts\rover.ps1 down`.
* Check nothing is left: `.\scripts\rover.ps1 status` shows `none` everywhere.

More: `caterpillar_autonomy/ROS_HOWTO.md`.

### C. ROS wrapper (`ros/wrapper_node.py`, the older route)

**C1, on the simulator in WSL (safe, no hardware).** Window 1:

```powershell
cd C:\Users\dutta\projects\webots_test_int\caterpillar_autonomy
wsl -d cac-jazzy -- bash scripts/ros_wsl.sh wrapper
```

Window 2 (same `cd` first):

```powershell
wsl -d cac-jazzy -- bash scripts/ros_wsl.sh gui
```

Optional window 3, a 7-line health check (all `PASS`): `wsl -d cac-jazzy -- bash scripts/ros_wsl.sh preflight`.
Quit with Ctrl+C in windows 1 and 2.

**C2, on the real boards.** WSL cannot see the COM ports, so this uses the Windows ROS install (`C:\Users\dutta\projects\ros2_win`, ROS 2
Humble), not `cac-jazzy`. Window 1:

```powershell
cd C:\Users\dutta\projects\webots_test_int\caterpillar_autonomy
. .\scripts\ros2.ps1
python -m ros.wrapper_node --source real --stage 5 --camera-source webcam
```

(The first line of the second command starts with a dot and a space: type it exactly.) Window 2:

```powershell
cd C:\Users\dutta\projects\webots_test_int\caterpillar_autonomy
. .\scripts\ros2.ps1
python -m ros.gui
```

Quit with Ctrl+C in both (the GUI prints a `KeyboardInterrupt` traceback: that is normal).

**Limit:** this Windows ROS has no RealSense library and no YOLO, so there is no IMU and the rover **holds still** even after Start. Use it
only to check the boards and the operator window. For real runs use A or B.

### Just the motors, from Windows

Only the motor board needs to be plugged in. No camera, LiDAR or WSL.

```powershell
cd C:\Users\dutta\projects\webots_test_int\caterpillar_autonomy
py -3 tools\run_part.py motors
```

Open http://127.0.0.1:8765, **hold** a button on the drive pad to move, let go to stop. **E-STOP** stops. Ctrl+C quits. It must print
`motor ESP32 on COMx`; if not, another program has the port. Check once, wheels raised, that forward / back / left / right turn the wheels
the right way.

### How Windows and WSL talk (way B)

```
motor board, LiDAR, RealSense  --USB-->  Windows: io_server.py  <--TCP 127.0.0.1:8780-8783-->  WSL cac-jazzy: ROS nodes and the brain
```

WSL never opens a USB device. The brain sends the drive command back over the same link, and the Windows side writes it to the motor board
(and zeroes it if the link goes quiet). `rover.ps1 up hw` starts both sides; each motor line is logged in `logs\ros_run\motor_lines.txt`.

### Directly on Linux (later, no Windows)

Ubuntu 24.04 with ROS 2 Jazzy. Everything runs on one machine, so the same TCP link stays inside it. **Not yet run on a native Linux
machine**: only inside WSL without devices (host, nodes and brain start and connect).

Once:

```bash
git clone https://github.com/diganta121/webots_test_rover.git && cd webots_test_rover && git checkout integration/2026-12-10 && cd caterpillar_autonomy
sudo apt install python3-pip python3-numpy python3-yaml python3-serial python3-pil python3-pil.imagetk python3-tk
sudo apt install ros-jazzy-desktop ros-jazzy-navigation2 ros-jazzy-nav2-bringup ros-jazzy-spatio-temporal-voxel-layer ros-jazzy-xacro \
                 python3-colcon-common-extensions
python3 -m pip install --user --break-system-packages --no-deps pyrealsense2 pupil-apriltags     # --no-deps keeps ROS's numpy
sudo usermod -aG dialout $USER                                                                  # then log out and in
bash scripts/rover.sh fix-opencv
bash scripts/rover.sh build
```

The RealSense also needs Intel's udev rules (`99-realsense-libusb.rules` from the librealsense project, into `/etc/udev/rules.d/`, then
replug). Then, every time:

```bash
bash scripts/rover.sh check                                    # warns about missing ports, group or modules
bash scripts/rover.sh up hw --stage 5 --max-pwm 51 --no-rviz   # Ctrl+C to stop
```

`main_real.py` also works on Linux (`python3 main_real.py --stage 5 --mode debug --camera-source realsense --depth`) after
`export PYTHONPATH=$HOME/.local/share/caterpillar-pylib` (the newer OpenCV).

### If something is wrong

| You see | Do this |
|---|---|
| `could not open port` / motor board not found | Another program holds it: close the other PowerShell windows, run `.\scripts\rover.ps1 down`, replug the USB |
| `running scripts is disabled on this system` | Once: `Set-ExecutionPolicy -Scope CurrentUser RemoteSigned` |
| `port 8765` busy | An old run is still alive: close its window, or `.\scripts\rover.ps1 down` |
| **`obstacle ahead` / `obstacle behind` / `pivot blocked`** and no motion | Something is close to the LiDAR. Clear about 1 m around the rover. This is the safety stop working |
| Page says **tilt** and the rover will not move | The camera (its IMU) is not level. Mount it level; if it still says tilt, run the IMU mounting self-test on the page (way A) |
| `IMU fused: bno055 not streaming` | Only appears with your own LiDAR/IMU board connected (an RPLIDAR has no IMU): check the BNO055 wiring on it |
| Rover will not move, page says manual | CH5 on the transmitter is up: flip it down |
| You are not sure what is happening | **Cut motor power**, then Ctrl+C |

## Development environment

The folder above (`webots_test_int`, branch `integration/2026-12-10`) runs with the system Python (`py -3`). For a new machine, or to make a
virtual environment:

Windows PowerShell:

```powershell
cd caterpillar_autonomy
py -3 -m venv .venv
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

## Other `main_real.py` options

The step-by-step version is at the top of this page. Lift the wheels and keep a physical power cut-off reachable before running hardware. Start with the dashboard and selected connections, not with `--autostart`.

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

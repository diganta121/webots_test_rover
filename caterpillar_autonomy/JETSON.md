# Running on a Jetson Orin Nano

The same code runs on the laptop (Windows, x86-64) and on an NVIDIA Jetson Orin Nano (Linux, ARM64, JetPack 6). Nothing
in this file has been run on a real Jetson yet (there is none here); what WAS checked is listed at the end.

## What is different on the Jetson (and handled in code)

| Piece | Laptop | Jetson | Where |
|---|---|---|---|
| Python | 3.13 here | 3.10 (JetPack 6) | the code is checked to compile and its tests to pass under a real Python 3.10 |
| Settings for the computer | `platforms.windows` | `platforms.jetson` (YOLO 416 px + TensorRT + fp16, 3 detector threads, V4L2 camera, 50 Hz) | `config/robot.yaml`, applied by `autonomy/hostinfo.py` before your dashboard settings |
| Camera | DirectShow / MSMF | V4L2 (USB webcam) or GStreamer (`camera.backend: gstreamer`, CSI camera through `nvarguscamerasrc`) | `adapters/hardware.py` |
| Control-loop timer boost | `timeBeginPeriod(1)` | not needed (Linux timers are fine); `runtime.windows_timer` ignored | `autonomy/app.py RateBoost` |
| YOLO | CUDA torch, fp16 | JetPack torch, fp16, **TensorRT engine** exported once per model and size (`yolo.engine: tensorrt`) | `autonomy/yolo.py tensorrt_engine` |
| Serial ports | `COM7` | `/dev/ttyUSB0`, `/dev/ttyACM0` (`hardware.motor_port: auto` lists both) | Connections tab |

Check what was detected: the first log line says `computer: name jetson, ...` and `status.host` in the dashboard.
To try the Jetson settings on the laptop: `platform.force: jetson` in `config/user_overrides.yaml` (hardware block).

## Setup (Ubuntu 24.04 + ROS 2 Jazzy as on the dev stack; JetPack 6.x notes below are for Ubuntu 22.04 images; Python 3.10 floor)

Shortcut (2026-12-24): `bash scripts/install_ubuntu.sh --dry-run`, then `--yes` (apt, ROS Jazzy, dialout + plugdev, udev for ESP32 and RealSense, venv with `--system-site-packages` on a Jetson, pip). Real install UNVERIFIED. Then `python tools/field_doctor.py`. Checklist: `FIELD_TEST.md`.


```bash
sudo apt update && sudo apt install -y python3-pip python3-venv git cmake build-essential libopenblas-dev
sudo usermod -aG dialout $USER            # serial ports without sudo (log out and in)
sudo nvpmodel -m 0 && sudo jetson_clocks  # MAXN power mode, clocks up (fan on!). Check: sudo nvpmodel -q
git clone <this repo> && cd caterpillar_autonomy
python3 -m venv --system-site-packages .venv && . .venv/bin/activate     # system site packages: JetPack's OpenCV (GStreamer) + TensorRT
pip install -r requirements-jetson.txt
```

PyTorch for the Jetson is NOT the pip.org wheel: use NVIDIA's (JetPack 6, Python 3.10), for example from the Jetson AI Lab index:
```bash
pip install torch torchvision --index-url https://pypi.jetson-ai-lab.io/jp6/cu126     # the index for YOUR JetPack version
python3 -c "import torch; print(torch.__version__, torch.cuda.is_available())"         # must say True
pip install ultralytics
```
`pupil-apriltags` builds from source on ARM64 (needs cmake; a minute or two). Without it the tag detector falls back to OpenCV's
ArUco AprilTag support (slower, fewer far tags).

OpenCV: keep JetPack's (it has GStreamer for the CSI camera). If pip pulls `opencv-python` in over it, the CSI camera stops
working (USB webcams still work with V4L2): `pip uninstall opencv-python opencv-contrib-python`.

## RealSense: when the build does not work (2026-12-25)
Do not build librealsense by hand. In this order (`bash scripts/rover.sh ...`):
1. `fix-realsense`: Intel's ready-made ARM package for Python 3.10 (JetPack 6) or 3.12 (Ubuntu 24.04). No sudo, no build. With the camera plugged in it says what
   works. This package uses the kernel's camera driver.
2. `fix-realsense --build`: only when step 1 finds no camera, no depth or no IMU. Builds just the Python module, without the kernel driver (RSUSB), CUDA, viewer
   and tools. No kernel patch. One compiler per 2 GB of free memory, so it does not run out; after a failure the same command goes on where it stopped. Intel
   names limits: less speed, trouble with several RealSense cameras. The package of step 1 is kept as `pyrealsense2.old` in `~/.local/share/caterpillar-pylib`.
3. No IMU from the camera: use the BNO055 (`imu.source: bno055`, the default; `auto` changes over by itself). No depth at all: the rover does not drive autonomously by the floor map; repair it first.

The camera must be on USB 3, and the udev rule of `scripts/install_ubuntu.sh` (step 5) must be there. The ROS packages `realsense2-camera` / `librealsense2` are not
needed: our own adapter reads the camera. Tested on an Intel laptop without a camera, UNVERIFIED on a Jetson.

## First start

```bash
python3 main_real.py --host 0.0.0.0        # dashboard from the laptop: http://<jetson-ip>:8765 (no password: trusted network only)
python3 tools/bench_vision.py --webcam-run # the whole vision job on the real camera: is 30 fps reachable?
python3 tools/bench_vision.py --yolo       # with the YOLO models (first run exports the TensorRT engines: several minutes)
```

## Expected speed (estimates, not measured here)
* Tag detector (pupil_apriltags, 1280x720, decimate 2, 3 threads): about 2-3x slower than this laptop's 19-21 ms median: ~40-60 ms.
  Consider `camera.width/height: 960x540` or `vision.quad_decimate: 3` if the vision job does not keep up with the camera.
* YOLOv8n / v8s at 416 px with TensorRT fp16: roughly 8-15 ms / 15-25 ms per image (NVIDIA's published Orin Nano numbers are in
  this range); PyTorch without TensorRT: 2-4x slower.
* The control loop (core step 3-4 ms p95 on the laptop) at 50 Hz is fine; 100 Hz probably too.
* Memory: 8 GB shared by CPU and GPU. Two YOLO models + the tag detector fit; keep the dashboard camera view at its default
  6 Hz (`dashboard.overlay_hz`).

## Checked here (without a Jetson)
* Every Python file compiles under Python 3.10.22, and 9 test files pass under 3.10 with numpy / OpenCV / pupil-apriltags
  (`tests/test_units`, `test_camera_model`, `test_turns`, `test_runlog`, `test_record_replay`, `test_world`, `test_imu`,
  `test_hardware`, `test_fsm`; results in docs/archive/PLAN_v6.md).
* No Python 3.11+ standard-library features are used (searched).
* `platforms.jetson` applied with `platform.force: jetson` (test `tests/test_hostinfo.py`).
* The V4L2 / GStreamer camera code paths are NOT tested (no Linux camera here); TensorRT export NOT tested (no tensorrt package).

## Memory budget, power mode, fallbacks (2026-12-24, all UNVERIFIED on a Jetson)
| Part | Rough RAM (8 GB shared CPU + GPU) | Note |
|---|---|---|
| OS + desktop | 1.0-1.5 GB | run headless / no desktop if short |
| ROS 2 nodes + Nav2 + rtabmap | 1.5-2.5 GB | `up hw --nav explorer`; RViz only on the laptop |
| Brain (core, SLAM, depth) | 0.5-1.0 GB | |
| YOLO (1-2 models, TensorRT fp16) | 0.8-1.5 GB | keep `yolo.imgsz` 416 |
| Webots | do not run on the Jetson | simulate on the laptop |
Use `field_doctor.py` (RAM line) and watch `free -m`; below ~1 GB free: stop RViz / the second YOLO model first.
* Power: `sudo nvpmodel -m 0 && sudo jetson_clocks` (needs the fan); on battery check the brown-out margin before the first drive. Check `sudo nvpmodel -q`.
* No CUDA / TensorRT: YOLO falls back to CPU (`imgsz_cpu`), slower; tags fall back to OpenCV ArUco without `pupil-apriltags`. Both must show in the health panel, not silently.
* RealSense on a USB 3 port (the doctor warns below 5000 Mbps); the camera backend is `v4l2` for a webcam, `realsense` for the D435i.

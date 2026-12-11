# ROS 2: which route to use when (decision 2026-12-10: keep both, split by machine)

> **Note (2026-12-11): superseded for the node-based stack by [`ROS_HOWTO.md`](ROS_HOWTO.md).** The node-based stack (`ros2_ws/`, `scripts/rover.ps1`) is the way to run ROS now. `ros/gui.py`, `ros/messages.py`, `ros/guard.py` and `ros/bridge.py` are still used. `ros/wrapper_node.py` and `scripts/ros_wsl.sh` are the older single-node route.

> **Just want to run it? Open `ROS_HOWTO.md`** (step by step, copy-paste, with the what to expect). This page is the overview and the reasons.

The repo has two ROS 2 integrations. They do not overlap in code (`ros_bridge/` and `ros/` are different packages) and do not need each other.
None of the ROS pieces is required to drive the rover: the web dashboard and `main_real.py` work without any ROS.

| | Route A: Ubuntu (`ros/` + `gazebo/`) | Route B: Windows laptop (`ros_bridge/`) |
|---|---|---|
| Written by | owner, `klm-work` branch (2026-12-04 / 12-07) | v9 sessions, `v9/int` (2026-12-07) |
| What it is | a ROS 2 **wrapper node** that runs the stack on the Jetson / dev machine and exposes it as topics + commands, an operator **GUI** (Tk), a read-only **preflight**, a Gazebo **CAC 2027 arena** | a **bridge** that reads the stack's telemetry stream (TCP 8770) and publishes ROS topics (+ RViz config, STVL / terrain layers) |
| OS / ROS | Ubuntu 22.04 + **Humble** (owner's decision 2026-12-04; the right one for a Jetson Orin Nano on JetPack 6) or Ubuntu 24.04 + Jazzy (script default) | Windows 11, native ROS 2 **Humble** via RoboStack + pixi (no admin, no WSL) |
| Setup | `bash ros/setup/install_ubuntu.sh --distro humble --role jetson` (or `--role laptop`); `--dry-run` first | see `ROS_SETUP.md`; `. .\scripts\ros2.ps1` per PowerShell window (WSL2: `scripts/setup_ros_wsl.sh`, blocked until virtualization is on) |
| Run | `python3 -m ros.wrapper_node` (rover) and `python3 -m ros.gui` (laptop); preflight: `python3 -m ros.preflight --distro humble` | `py -3.13 main_sim.py --telemetry --no-dashboard` (or `main_real.py --telemetry`), then `python -m ros_bridge.node`, then `rviz2 -d ros_bridge\rviz\caterpillar.rviz` |
| Docs | `ros/README.md`, `gazebo/README.md`, `../docs/ROS_GUI_PLAN.md` | `ROS_SETUP.md`, `ROS_BRIDGE.md`, `WEBOTS_ROS.md`, `TELEMETRY.md`, `GUI_SPLIT.md` |
| Tests (no ROS needed) | `tests.test_ros_wrapper_bridge test_ros_guard test_ros_gui_model test_ros_messages test_ros_preflight test_gazebo_world` | `tests.test_ros_bridge` (+ `test_telemetry`) |
| Verified | **2026-12-10 in WSL (`cac-jazzy`, Ubuntu 24.04 + Jazzy):** 134 unit tests, wrapper on the simulator, GUI + heartbeat, 7/7 preflight, `start` / `estop` over ROS. Not yet: how the GUI looks, the install script in WSL, the real rover from WSL (usbipd), Gazebo | the bridge + RViz ran on this laptop (screenshot in `ROS_SETUP.md`); the Webots stream was measured |

## Which one do I use?
* **On the Windows laptop, to look at the rover (RViz, layers, STVL, terrain): Route B.**
* **On the Jetson / an Ubuntu machine, to run the stack as ROS nodes, use the operator GUI, or simulate in Gazebo: Route A** with `--distro humble` on JetPack 6.
* The rover's own control (`main_real.py`) never depends on either; the safety supervisor stays the last step before the motors in both (the wrapper only calls `App.command`).

## Open items (not done, only the owner can do them)
* Route A now runs in WSL (Ubuntu 24.04 + Jazzy), see `ROS_HOWTO.md`. Still open: the install script on a fresh Ubuntu, the real rover from WSL (needs usbipd-win), Gazebo, the Jetson (JetPack 6 = Ubuntu 22.04 = Humble).
* Ubuntu 24.04's OpenCV is 4.6 and the stack SEGFAULTS with it (needs >= 4.7): `bash scripts/ros_wsl.sh fix-opencv` (no sudo) fixes it; the install script's venv route also does.
* The `ros/README.md` and `ros/setup` default to Jazzy; the owner's 2026-12-04 decision says Humble. Pass `--distro humble` (documented above) or change the default.
* WSL2 works on this laptop now (two distros: `Ubuntu` without ROS, `cac-jazzy` with ROS 2 Jazzy). Route B's native Windows ROS stays for RViz.

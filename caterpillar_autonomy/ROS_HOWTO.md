# ROS 2: how to run it (idiot-proof)

Written 2026-12-10 from commands that were actually run on this laptop. Every "you should see" block below is real output.
Nothing here moves a real rover: both routes below run against the **simulator** unless a section says otherwise.

**Which one do I follow?**

| I want to ... | Follow |
|---|---|
| run the ROS wrapper + the operator window on this laptop, using **WSL** (Ubuntu 24.04, ROS 2 **Jazzy**) | **Part A** (the main one) |
| see the robot in **RViz** on Windows (map, scan, odometry) | **Part B** |
| something went wrong | **Part D** (troubleshooting) |

Why Jazzy and not Humble: both WSL distros on this laptop are Ubuntu **24.04**. Humble needs Ubuntu 22.04. Jazzy is what 24.04 uses, and it is what the
`ros/` code is written for. (A Jetson Orin Nano on JetPack 6 is Ubuntu 22.04 and uses Humble: see `ROS_ROUTES.md`.)

---

## Part A. WSL: the wrapper (rover side) + the operator window (laptop side)

### A0. What each piece is (read once, 30 seconds)
* **wrapper** = the autonomy stack wearing a ROS 2 coat. Here it drives the **simulator**. It publishes `/caterpillar/telemetry`, `/world`, `/camera/compressed`.
* **GUI** = a window (Tk) that shows the map and camera, and has **Start**, **E-STOP** and a drive pad. It also sends a heartbeat.
* **Nothing moves until the GUI sends Start.** If the GUI dies, a plain Start run continues; the drive pad stops.

### A1. Open the right Ubuntu (once per window)
You have two WSL distros. Only **`cac-jazzy`** has ROS 2 installed. Check with PowerShell or Windows Terminal:

```powershell
wsl -l -v
```
You should see (names may have more lines):
```
  NAME         STATE           VERSION
* Ubuntu       Running         2
  cac-jazzy    Running         2
```
Open a window in the right one, and go to the project:
```powershell
wsl -d cac-jazzy
cd /mnt/c/Users/dutta/projects/webots_test_int/caterpillar_autonomy
```
The prompt now says `cac@...`. (If it says `dutta@...` you are in the other distro, which has **no** ROS: type `exit` and use the command above.)

> `/mnt/c/...` is how WSL sees `C:\...`. Windows `C:\Users\dutta\projects\webots_test_int` is `/mnt/c/Users/dutta/projects/webots_test_int`.

### A2. Check everything is ready (30 seconds, safe, changes nothing)
```bash
bash scripts/ros_wsl.sh check
```
**Good result** (last line is `ALL GOOD`):
```
Ubuntu:   Ubuntu 24.04.5 LTS
  PASS  Ubuntu 24.04 (what ROS 2 Jazzy needs)
  PASS  ROS 2 jazzy is installed
  PASS  python module rclpy
  ...
  PASS  OpenCV 4.10.0 (the stack needs 4.7 or newer)
  PASS  a display is available (WSLg), the GUI window can open
ALL GOOD. Next:  bash scripts/ros_wsl.sh wrapper ...
```

**If you see `FAIL  OpenCV 4.6.0 is CRASH`** (this happens on a fresh Ubuntu 24.04): that is a known problem. Ubuntu's OpenCV 4.6 makes the stack die with the one line
`Segmentation fault` and no explanation. The fix needs **no sudo and no password**, takes about a minute (downloads 50 MB), and touches only `~/.local/share/caterpillar-pylib`:
```bash
bash scripts/ros_wsl.sh fix-opencv
bash scripts/ros_wsl.sh check          # must now end with ALL GOOD
```

If another line says `FAIL ... python module ... is missing`, the line itself prints the one `sudo apt install ...` command that fixes it (it asks for your Ubuntu password).

### A3. Start the rover side (wrapper), in window 1
```bash
bash scripts/ros_wsl.sh wrapper
```
You should see, and then it just keeps running (that is correct, do not close it):
```
Starting the rover side on the SIMULATOR. Nothing moves until the GUI sends start. Stop with Ctrl+C.
[INFO] [...] [caterpillar_wrapper]: wrapper up on /caterpillar; domain 42; waiting for the GUI heartbeat. Nothing moves until a GUI sends start.
[INFO] [...] [caterpillar_wrapper]: payload rate 381 kbps (limit 4000); link ok: False
```
`link ok: False` is normal until the GUI is running.

### A4. Start the operator window (GUI), in window 2
Open a **second** Windows Terminal tab / PowerShell window and repeat **A1** (`wsl -d cac-jazzy`, then `cd /mnt/c/Users/dutta/projects/webots_test_int/caterpillar_autonomy`). Then:
```bash
bash scripts/ros_wsl.sh gui
```
You should see in the terminal `GUI up on /caterpillar, ROS_DOMAIN_ID 42`, and **a window opens on the Windows desktop** (WSLg does this by itself).
Within about 10 seconds the wrapper window prints `link ok: True`. That means the two halves found each other.

### A5. Check it from a third window (read-only)
Window 3 (same two commands as A1), then:
```bash
bash scripts/ros_wsl.sh preflight
```
**Good result**, all seven lines `[PASS]`:
```
[PASS] os: Ubuntu 24.04
[PASS] ros: ROS_DISTRO=jazzy
[PASS] domain: ROS_DOMAIN_ID=42
[PASS] topic: /caterpillar/telemetry is visible
[PASS] telemetry: stage 6, mission STOPPED, seq 115
[PASS] heartbeat: wrapper hears a GUI heartbeat
[PASS] bandwidth: wrapper payload 304.9 kbps of 4000 (DDS overhead not counted)
```
(`[WARN] heartbeat` just means the GUI is not running yet.)

### A6. Use it
In the GUI window: **Start** runs the simulated mission (the rover moves in the simulator only); **E-STOP** latches and refuses everything else until you release it
(Release asks you to confirm). Real proof that this works, from the test run on 2026-12-10: a `start` command moved the mission `STOPPED -> GOTO`, and an `estop` moved it back to `STOPPED`.

To look at the raw ROS data yourself (any WSL window, after `source /opt/ros/jazzy/setup.bash`):
```bash
ros2 topic list                                   # /caterpillar/ack /camera/compressed /command /heartbeat /telemetry /world
ros2 topic echo /caterpillar/telemetry --once     # one JSON message
```

### A7. Stop everything
Press **Ctrl+C** in window 1 (wrapper) and window 2 (GUI), or from any WSL window:
```bash
bash scripts/ros_wsl.sh stop
```
Expected: `wrapper stopped` and `GUI stopped`.

### A8. The real rover from WSL: NOT tested
`--source real` exists, but WSL cannot see USB serial ports unless you install **usbipd-win** and attach each device. That has **not** been tried. Until it has been, run the real rover
the normal way (Windows, `python main_real.py`, with wheels raised and a power cut-off in reach: see `CLAUDE.md`), and use ROS only for the simulator and for looking.

---

## Part B. Windows: RViz (the pretty 3D/2D view). Verified 2026-12-10

This route needs no WSL. ROS 2 **Humble** is installed on Windows through pixi (`ROS_SETUP.md` explains how it got there). Three PowerShell windows, each starting in
`C:\Users\dutta\projects\webots_test_int\caterpillar_autonomy`.

**Window 1: the simulator that streams its data**
```powershell
..\..\webots_test\caterpillar_autonomy\.venv\Scripts\python.exe main_sim.py --no-autostart --clean --telemetry --depth
```
(Use any Python that has the project requirements; the path above is the project's own virtual environment.) You should see `[telemetry] ground stations connect to 127.0.0.1:8770`.

**Window 2: the bridge**
```powershell
. .\scripts\ros2.ps1
python -m ros_bridge.node
```
You should see `ROS 2 environment active (ROS_DOMAIN_ID=42 ...)` and `telemetry client -> 127.0.0.1:8770`.

**Window 3: RViz**
```powershell
. .\scripts\ros2.ps1
rviz2 -d ros_bridge\rviz\caterpillar.rviz
```
Real topics seen on 2026-12-10: `/caterpillar/scan`, `/odom`, `/imu`, `/map`, `/obstacles`, `/path`, `/camera/image/compressed`, `/depth/image`, `/tf`. A real `/caterpillar/odom` message and a 360-degree `/caterpillar/scan`
(`angle_min -3.14`, `range_max 12.0`) were read back.

> Windows ROS (Humble) and WSL ROS (Jazzy) are **different** ROS versions. Do not expect a Windows RViz to read a WSL wrapper's `/caterpillar/telemetry`
> (that one is JSON text for the Tk GUI, not an RViz layer). Use Part A for the operator window, Part B for RViz.

---

## Part C. Which scripts exist (so you do not have to guess)

| File | What it is |
|---|---|
| `scripts/ros_wsl.sh` | **Part A.** `check`, `fix-opencv`, `wrapper`, `gui`, `preflight`, `stop`. Needs no sudo. |
| `scripts/ros2.ps1` | **Part B.** Puts the Windows ROS environment into the current PowerShell window only. |
| `ros/setup/install_ubuntu.sh` | Installs ROS 2 + the packages on a **fresh** Ubuntu (needs sudo). Use `--dry-run` first. Not needed for `cac-jazzy`. Untested inside WSL. |
| `scripts/setup_ros_wsl.sh` | The older WSL setup script from the Humble plan. Do not use it on 24.04. |
| `ros/preflight.py` | What `preflight` runs. Read-only. |

---

## Part D. Troubleshooting (every row is something that really happened)

| You see | It means | Do this |
|---|---|---|
| `Segmentation fault` right after starting, no other message | Ubuntu's OpenCV 4.6 (the stack needs 4.7+) | `bash scripts/ros_wsl.sh fix-opencv` |
| `ros_wsl.sh: ROS 2 jazzy is not installed in this Ubuntu` or the prompt says `dutta@` | You are in the `Ubuntu` distro, which has no ROS | `exit`, then `wsl -d cac-jazzy` |
| `ModuleNotFoundError: No module named 'rclpy'` | ROS was not sourced, or something replaced `PYTHONPATH` | Use `bash scripts/ros_wsl.sh ...` (it does this correctly) |
| `/opt/ros/jazzy/setup.bash: AMENT_TRACE_SETUP_FILES: unbound variable` | A script of yours uses `set -u`, ROS's setup does not allow it | Remove `set -u` from your script |
| `link ok: False` forever | The GUI is not running, or it uses another `ROS_DOMAIN_ID` | Start `bash scripts/ros_wsl.sh gui`; the domain is 42 in both |
| `[FAIL] telemetry: nothing received in 4 s` | The wrapper is not running, or still starting (about 20 s on the first start) | Wait 20 s, run `preflight` again |
| GUI window does not open | WSLg (the Linux-window feature) is missing | PowerShell: `wsl --update`, then `wsl --shutdown`, open WSL again |
| `check` says no DISPLAY | Same as above | Same as above |
| W / A / S / D keys stay "stuck" in the GUI drive pad | Tk on Wayland loses key-release events | Use the on-screen pad buttons, or an X11 session |
| `python3 -m venv` says `ensurepip is not available` | `python3-venv` is not installed (needs sudo) | Not needed for Part A. For a fresh Ubuntu use `ros/setup/install_ubuntu.sh` |
| You are asked for a password | `sudo apt install ...` needs your **Ubuntu** password (WSL user), not your Windows one | Type it (nothing shows while you type), press Enter |

## What was verified, what was not (2026-12-10)

**Verified** (WSL `cac-jazzy`, Ubuntu 24.04.5, ROS 2 Jazzy, Python 3.12): the 134 ROS unit tests pass on Linux; `ros_wsl.sh check` / `fix-opencv` / `wrapper` / `gui` / `preflight` / `stop`;
all 7 preflight checks pass with the GUI running; `start` and `estop` sent over ROS change the simulated mission as expected. **Windows route B:** bridge + topics + real odom and scan messages.

**Not verified:** how the GUI window *looks* (it was started and heartbeats flow, but nobody looked at it); the install script inside WSL; the real rover from WSL (usbipd); two machines on a real Wi-Fi network;
Gazebo (`gazebo/`, needs `install_ubuntu.sh --with-gazebo`).

# ROS 2 wrapper and operator GUI (ROS 2 Jazzy, Ubuntu 24.04)

> **Note (2026-12-11): superseded for the node-based stack by [`../ROS_HOWTO.md`](../ROS_HOWTO.md).** The node-based stack (`ros2_ws/`, `scripts/rover.ps1`) is the way to run ROS now. `ros/gui.py`, `ros/messages.py`, `ros/guard.py` and `ros/bridge.py` are still used. `ros/wrapper_node.py` and `scripts/ros_wsl.sh` are the older single-node route. To run the wrapper today (simulator in WSL, or the real boards from the Windows ROS install): section C at the top of [`../../docs/QUICKSTART.md`](../../docs/QUICKSTART.md); that is newer than the "never been run" text below.

Written 2026-12-07 on Windows. **Pure logic is tested here; the ROS node, the GUI and the install script have never been run** (they need Ubuntu 24.04 + ROS 2 Jazzy). Section 6 is the checklist for the first run. Plan and decisions: [`../../docs/ROS_GUI_PLAN.md`](../../docs/ROS_GUI_PLAN.md).

```
 Operator laptop (Ubuntu 24.04)                      Wi-Fi                  Jetson / dev machine
 python3 -m ros.gui  ---- heartbeat, command ------------------------>  python3 -m ros.wrapper_node
   Tk window          <--- telemetry, world, camera, ack -------------      Bridge -> App -> AutonomyCore -> SafetySupervisor -> motors
```

The core (`autonomy/`) is not changed. The wrapper only calls `App.command(...)` (the same calls the web dashboard makes) and reads `core.status`. The safety supervisor stays the last step before the motors; no drive command is ever published around it.

## 1. Files

| File | Needs ROS? | Role |
|---|---|---|
| `messages.py` | no | Topic names, status → telemetry JSON, command parsing/clamping, `load_ros_config`, `RateGate`. |
| `guard.py` | no | The rules: latching E-STOP, hands-free lock, link loss, declaration records. |
| `bridge.py` | no | Glue to a running `App`: executes what the guard allows, builds payloads, writes the declaration log. |
| `gui_model.py` | no | The GUI's decisions: staleness, hands-free sync, key/pad → drive, map geometry, texts. |
| `preflight.py` | live part only | Read-only checks (OS, distro, domain id, serial, telemetry seen). |
| `rosutil.py` | yes | QoS profiles and `ROS_DOMAIN_ID` handling shared by node and GUI. |
| `wrapper_node.py` | yes | **Jetson side.** Runs the control loop in a thread, publishes, subscribes. |
| `gui.py` | yes + Tk + Pillow | **Laptop side.** |
| `image_throttle.py` | yes | Optional: forward a camera driver's own topic at a lower rate. |
| `setup/install_ubuntu.sh` | – | Installs ROS 2 and dependencies. `--dry-run` first. |

Tests (no ROS needed, run on any OS): `python -m unittest tests.test_ros_messages tests.test_ros_guard tests.test_ros_gui_model tests.test_ros_preflight tests.test_ros_bridge` (the last one runs a real `App` on the simulator, a few seconds).

Settings: the `ros:` block in `config/robot.yaml` (just before `platform:`; namespace, `domain_id`, rates, `link_timeout_s`, drive limits, `stop_mission_on_link_loss`, declaration log path, `max_link_kbps`). Nothing is hard-coded in the Python.

## 2. Topics (namespace `/caterpillar`, all payloads JSON in `std_msgs/String` except the camera)

| Topic | Direction | QoS | Content |
|---|---|---|---|
| `telemetry` | wrapper → GUI | best effort | mission, nav, pose, cmd, safety, LiDAR/IMU summary, tags, problems, events, trail, `guard` (E-STOP latched, attempt active, link ok), `tx_kbps`. `ros.telemetry_hz`. |
| `world` | wrapper → GUI | best effort | arena, zones, obstacles, markers, robot, trail, LiDAR scan points (capped). `ros.world_hz`. |
| `camera/compressed` | wrapper → GUI | best effort | `sensor_msgs/CompressedImage` JPEG with the dashboard's overlay. `ros.camera_hz`, `ros.camera_jpeg_quality`. |
| `ack` | wrapper → GUI | reliable | One reply per command: accepted or refused, and why. |
| `command` | GUI → wrapper | reliable | `{"cmd": ..., "seq": n, ...}`; commands: `start stop estop clear_estop retry drive attempt_start attempt_end record`. |
| `heartbeat` | GUI → wrapper | best effort | `{"seq", "t", "hands_free"}` at `ros.heartbeat_hz`. |

Why JSON in `String` and no custom message package: no `colcon build` of interfaces on either machine, and a future route-B stack can serve the same GUI. Every consumer validates with `parse_command` / `parse_json`, which never raise.

There is **no** command that sets a pose, orientation, parameter or teleport: during an autonomous period nothing like that may be sent (rules), so those commands do not exist on the wire.

## 3. Safety behaviour (all in `guard.py`, all unit-tested)

- **Nothing moves by itself.** The wrapper has no autostart. `start` / `drive` / `attempt_start` are refused without a live heartbeat.
- **Software E-STOP latches.** `estop` is always accepted (even without a link or during an attempt). While latched every other command is refused. Release = `clear_estop` with `confirm: true` and a live link. The GUI repeats the E-STOP command until telemetry shows the latch. It is **in addition to** the physical battery cut-off, never a substitute.
- **Hands-free lock.** "Declare autonomy attempt" = `attempt_start`: starts the mission and refuses `drive`/`start`/`retry` until the attempt ends. `stop`, `estop`, `attempt_end`, mission DONE/FAULT/STOPPED or an RC takeover (MANUAL) end it. The GUI also publishes no control input while locked.
- **Link loss.** No heartbeat for `ros.link_timeout_s`: the running GUI drive pulse is cancelled and drive commands are refused. An autonomy run keeps going (a legal attempt must not stop because the GUI died); set `ros.stop_mission_on_link_loss: true` to stop it instead. Closing the GUI window is the same as link loss.
- **Declaration log.** Attempt start/end, E-STOP, link lost/restored are written to `ros.declaration_log` (default `logs/declarations.jsonl`) with monotonic and wall time.
- **A failed action** (exception while executing a command) stops the mission and ends any declared attempt.
- The stack's own invariants (CH5 manual, dead-link and stale-LiDAR holds, any core exception stops the rover) are untouched and still apply underneath.

## 4. Install (Ubuntu 24.04)

```bash
cd caterpillar_autonomy
bash ros/setup/install_ubuntu.sh --dry-run --role laptop      # read it first
bash ros/setup/install_ubuntu.sh --role laptop                # operator laptop
bash ros/setup/install_ubuntu.sh --role both                  # one machine, wrapper (simulation) + GUI
bash ros/setup/install_ubuntu.sh --role jetson                # rover computer (see the Jetson note)
```

The script: apt packages (Tk, Pillow, numpy, OpenCV, PyYAML, pyserial), the ROS 2 apt source (`ros2-apt-source` package), `ros-jazzy-desktop` (laptop/both) or `ros-jazzy-ros-base` (jetson), a venv `.venv-ros` with `--system-site-packages` (jetson/both), `dialout` group (jetson/both), and a marked block in `~/.bashrc` (`source /opt/ros/jazzy/setup.bash`, `export ROS_DOMAIN_ID=...`). Re-runnable. Open a new terminal afterwards.

If it fails, the manual route is <https://docs.ros.org/en/jazzy/Installation/Ubuntu-Install-Debs.html>, then: `sudo apt install python3-tk python3-pil python3-pil.imagetk python3-numpy python3-opencv python3-yaml python3-serial`.

**Jetson note.** JetPack 6 on an Orin Nano is Ubuntu 22.04, which has no Jazzy packages. Options: a JetPack/Ubuntu 24.04 image, Docker (`ros:jazzy` with `--net=host` and the serial devices passed in), or run Humble on the Jetson **and** the laptop (the code is distro-neutral: `bash ros/setup/install_ubuntu.sh --distro humble`). Laptop and Jetson must run the same distro. Unverified: decide before buying/flashing anything (`docs/ROS_GUI_PLAN.md` question 3).

## 5. Run

```bash
cd caterpillar_autonomy
source /opt/ros/jazzy/setup.bash            # already in ~/.bashrc after the install script

# Terminal 1: the wrapper on the simulator (dev machine). Jetson / real rover: see 5b.
python3 -m ros.wrapper_node --source sim --stage 6          # in the venv on jetson/both: .venv-ros/bin/python

# Terminal 2: the GUI
python3 -m ros.gui

# Terminal 3 (optional): read-only checks
python3 -m ros.preflight --role laptop
ros2 topic list                              # /caterpillar/telemetry ... 
ros2 topic echo /caterpillar/telemetry --once
```

**5b. The real rover** (preflight gates in `.CLAUDE/CLAUDE.md` first: wheels lifted, power cut-off within reach, lowest practical speed, dashboard-independent E-STOP and RC CH5 working):

```bash
.venv-ros/bin/python -m ros.wrapper_node --source real --stage 1      # then raise the stage as in USAGE.md
```

Ports and camera as in `main_real.py` (`--motor-port`, `--lidar`, `--camera-source realsense`, `--depth`, ...). The web dashboard is disabled in wrapper mode (`dashboard.enabled: false`), so Connections / Self-test pages are not available from this entry point: do the self-tests once with `python main_real.py` first, then use the wrapper.

Same `ROS_DOMAIN_ID` on both machines, same subnet. Over Wi-Fi: the rules require an assigned SSID and WPA2/3; average link ≤ 4,000 Kbps. The telemetry shows the wrapper's own payload rate (`tx_kbps`); DDS overhead is extra, so measure on the router.

## 6. First-run checklist on Ubuntu (what has NOT been verified)

1. `bash -n` and `--dry-run` of the install script were run on Windows; the real run was not. Note the first apt/ros2-apt-source line that fails.
2. `python3 -m unittest tests.test_ros_messages tests.test_ros_guard tests.test_ros_gui_model tests.test_ros_preflight tests.test_ros_bridge`: all must pass on Ubuntu (they passed on Windows, Python 3.13).
3. The stack's own test suite on Ubuntu (`python3 -m unittest discover -s tests`): finds Windows-only assumptions (serial names, timer boost). Known failures are listed in `.CLAUDE/CLAUDE.md`.
4. `python3 -m ros.wrapper_node --source sim`: "wrapper up on /caterpillar" and a "payload rate" line every 10 s. If `import rclpy` fails: ROS not sourced, or a venv without `--system-site-packages`.
5. `python3 -m ros.gui`: window opens; top bar turns green ("connected"); camera and map appear; E-STOP button works; Start runs the mission in the simulator.
6. Check by hand: E-STOP latches (button turns the rover's controls off; Release asks for confirmation); kill the GUI during a plain `Start` run: the mission continues, the drive pad pulse stops; "Declare autonomy attempt" locks the pad and keys and the log shows the declaration; `logs/declarations.jsonl` gets lines.
7. Possible trouble spots, in order of likelihood: Tk key-release events on Wayland (use an X11 session if W A S D sticks); DDS discovery across two machines (same domain id, firewall off for UDP, same subnet); `python3-pil.imagetk` missing (camera pane says so); QoS mismatch if you subscribe from another tool (telemetry is best effort: `ros2 topic echo --qos-reliability best_effort`).
8. Measure real bandwidth on the router with camera + telemetry + world running; lower `ros.camera_hz` / `ros.camera_jpeg_quality` if near the cap.

## 7. Not done (on purpose or not yet)

- No parameter / pose / world editing over ROS (see section 2); use the web dashboard locally for Setup.
- No Nav2, SLAM Toolbox or TF tree: the stack has its own SLAM and planner (route A). Route B would reuse these topics.
- No lidar scan as `sensor_msgs/LaserScan`; points travel inside the `world` JSON for the GUI only.
- Mechanism (arm / dump) buttons are not in the GUI yet: the mission drives them. Add `mech` commands to `messages.COMMANDS` + `guard.evaluate` + `bridge._execute` together if wanted.
- Real-hardware verification (serial, RealSense, DDS over the competition router, Jetson) is phase 3 of the plan.

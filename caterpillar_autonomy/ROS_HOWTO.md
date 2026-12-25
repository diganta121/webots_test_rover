# ROS 2: how to run the node-based stack

Written 2026-12-11. This replaces the older single-node route (`ros/wrapper_node.py`, `scripts/ros_wsl.sh`), see `ROS_ROUTES.md`.
Design: `../docs/ROS2_DESIGN.md`. Every command below runs from the `caterpillar_autonomy` folder in **Windows PowerShell**,
unless a line says WSL. The ROS nodes run in WSL (distro `cac-jazzy`); the hardware host runs on Windows.

**Examples for every command and option of `rover.sh`:** `ROVER_SH.md`.

**Just want to run it?** Click-by-click steps for `main_real.py`, this ROS stack and the old wrapper: top of `../docs/QUICKSTART.md`.

**What you should see after `up`:** an RViz window (rover model, map, red scan points, STVL voxels, planned path, camera picture) and the
operator window (green "connected" bar, camera, arena map, Start / Stop / drive pad / E-STOP). The terminal prints one `io_server` status line
every 5 s: which nodes are connected, the message rates and what the motor gate is doing. Section 4 lists what was checked, section 11 what was not.

---

## 1. What you need

* Windows 11 with the stack's Python environment (`requirements.txt`). The scripts use `.venv` if it exists, else `py -3`, else `python`.
* WSL distro **`cac-jazzy`** (Ubuntu 24.04, ROS 2 **Jazzy**). On the laptop it has Nav2, colcon, rviz2, STVL, the Nav2 collision monitor, RPP, rqt-graph, xvfb.
* OpenCV: Ubuntu's own OpenCV 4.6 makes the stack die with `Segmentation fault`. `setup` (section 2) installs a newer one without sudo.
* YOLO in ROS is optional. Run `setup-yolo` to install `requirements-yolo.txt` into `$HOME/.local/share/caterpillar-yolo`; launch exposes that environment only to `brain_node`.
* Webots R2025a, for `up webots` only. The script looks for `WEBOTS_EXE`, else `webots_run.exe` in `config\robot.yaml`.
* For the real rover: the motor ESP32, the LiDAR (RPLIDAR on its own USB port, or the sensor ESP32), the RealSense, the RC transmitter (CH5 > 1500 = manual).

## 2. First-time setup

```powershell
.\scripts\rover.ps1 check      # Windows Python modules, Webots (warning only), then the WSL checks
.\scripts\rover.ps1 setup      # WSL: downloads opencv-python-headless 4.10.0.84 (about 50 MB) into ~/.local/share/caterpillar-pylib, no sudo
.\scripts\rover.ps1 setup-yolo # optional: install Ultralytics + PyTorch in an isolated CPU venv for brain_node
.\scripts\rover.ps1 build      # WSL: colcon build of ros2_ws
.\scripts\rover.ps1 check      # run again after setup
```

Verified on 2026-12-11: `colcon build` clean, `colcon test` 28/28.

## 3. Start and stop

| Command | What starts | Can move a robot |
|---|---|---|
| `up sim` | `io_server.py --source sim` (kinematic simulator) and the ROS nodes with `source:=sim` | simulator only |
| `up webots` | Webots world `lunar_arena` with the controller in io-server mode (`CATERPILLAR_IO_SERVER=1`, `--realtime`) and the ROS nodes with `source:=webots` | Webots only |
| `up hw` | `io_server.py --source hw` (the **real** rover) and the ROS nodes with `source:=hw` | **yes, the real rover** |
| `up monitor` | RViz and the operator window only. No robot | no |

Options (any mode): `-Nav explorer|native|nav2` (default **`explorer`** since 2026-12-25), `-FloorMap record|steer`, `-NoRviz`, `-NoGui`, `-Stage N`, `-MaxPwm N` (caps every PWM on the host), `-Headless` (webots: no 3D view), `-Ai <spec>` (for example `ollama:qwen2.5vl:3b` or `mock`).

```powershell
.\scripts\rover.ps1 up sim
.\scripts\rover.ps1 up sim                       # = -Nav explorer: Nav2 (Smac 2D + Regulated Pure Pursuit) on the 3D floor map
.\scripts\rover.ps1 up sim -Nav native            # our own navigator, as before 2026-12-25
.\scripts\rover.ps1 up sim -Nav nav2              # Nav2 for the tag goals only (mission_node)
.\scripts\rover.ps1 up webots -Headless
.\scripts\rover.ps1 up hw -Stage 5 -MaxPwm 51     # 51 = 20 % PWM
.\scripts\rover.ps1 status                        # PIDs the script recorded, and the WSL run processes
.\scripts\rover.ps1 down                          # from a second window: stops everything
```

**Stop:** press **Ctrl+C** in the `up` window (the ROS nodes stop, then the host). Or run `down` from another window: it asks the host to stop
through a stop file, waits, then kills the process tree, then stops the WSL side. Verified: after Ctrl+C and after `down`, no process is left.

**Logs:** `up hw` also writes the motor board's serial lines to `logs\ros_run\motor_lines.txt` (`rover.sh up hw` on Linux too).

**From WSL:** `bash scripts/rover.sh up webots` also works: it starts Webots on Windows and stops it again on Ctrl+C or `down`.
(`up hw` and `up sim` from WSL run the hardware host inside WSL, which has no access to the COM ports: use `rover.ps1` for the real rover.)

**Linux / Jetson:** `bash scripts/rover.sh up sim|hw|webots|monitor [--nav explorer|native|nav2] [--floor-map record|steer] [--stage N] [--max-pwm N] [--no-server] [--ai MODEL]`.
`up sim|hw` starts `io_server.py` itself unless `--no-server` (it then runs elsewhere). Ctrl+C or `bash scripts/rover.sh down` stops all.
Not verified on a native Linux machine or a Jetson (section 11).

## 3a. Default navigation and the floor map (2026-12-25)
* `up` without `--nav` starts **`explorer`**. Old behaviour: `--nav native` (our navigator) or `--nav nav2`. NavFn + DWB inside explorer: `explorer.controller: dwb`.
* `--floor-map record|steer` (needs `--nav explorer`, one run only, nothing is saved):
  * The default is **steer**, on `hw` too since 2026-12-25: the floor map plans, limits the speed and takes part in the safety stop.
  * **record**: the map is built and shown, it cannot steer, slow or stop the rover. Use it for the first drives on the real rover: steering there is **UNVERIFIED**; do the stop test at a real hole and a low rock first (`FIELD_TEST.md`).
* The start prints `EXPLORER SETUP` (planner, floor map, sensors). `EXPLORER CONFIG ERROR` = nothing was started.
* Random courses for Webots runs: `python3 tools/zone_eval.py --out /tmp/z --case easy3:9x5:clutter8 --seeds 1 2 3`. The case option `clutterN` adds N random rocks (default 10) and N / 4 craters, a new layout per seed, always with a way through; the rover is told nothing about them. Other cases and options: the top of `tools/zone_eval.py`. Results of the Webots queue of 2026-12-24/25: `EXPLORER.md`.

## 3b. The calibration / setup website

`up` also starts the website of `main_real.py` at **http://127.0.0.1:8765** (served by the brain node; open it in the Windows browser).
Turn it off with `-NoDashboard` (`--no-dashboard`).

* On the real rover (`up hw`) ROS uses the same `config\user_overrides.yaml` **and the same `data\` folder** as `main_real.py`, so the arena
  layout, tag positions, self mask and saved map carry over both ways. Simulator and Webots runs keep their own `data_ros\` folder.
* Works under ROS: dashboard, Setup, sliders and switches, graphs, camera / map views, log, the self-test quick check and single passive steps.
* Refused under ROS on the real rover (the page's Log says why): reconnecting devices, every self-test step that moves the rover, the IMU
  board steps, the full self-test, the pattern test and the auto-tuner. For those, stop ROS and run `py -3 main_real.py`
  (or `.venv\Scripts\python.exe main_real.py` if the folder has a `.venv`).
* Never run `main_real.py` and `up hw` at the same time: they need the same COM ports.
* The website's Start / E-STOP go straight to the brain, not through the operator GUI's hands-free lock. During a declared attempt do not touch it.

Checked 2026-12-11 on the simulator (page and API from Windows, a slider saved, a stage change, quick check started). On the real devices
only reading the page's state was checked.

## 4. What was checked (2026-12-11)

* **Sim:** a mission from the GUI Start ran to DONE; operator checks 7/7 (`tools/ros_probe.py check`). With Nav2 + STVL: all 3 tag goals reached in 60 s.
* **Webots through ROS:** one full 3-cycle arena mission DONE, 386 s of sim time. Webots must run in real time (the script passes `--realtime`).
* **Real devices, motor power OFF, PWM cap 51:** IMU 201 Hz (from the RealSense; the BNO055 board was not connected), LiDAR (RPLIDAR on COM4) 12.4 Hz,
  colour and depth 15 Hz, motor ESP32 on COM9. Operator checks 7/7.
* **STOP on a killed node:** the motor board acknowledged STOP. Time to STOP after killing the node: brain 0.02 s, imu_node 0.38 s,
  lidar_node 0.55 s, camera_node 0.65 s. base_node put the motors to zero within 0.01 s.
* **GUI window (`ros/gui.py`), on the simulator:** its Start, Stop, drive pad, E-STOP and "release with confirm" buttons were clicked and work.
  On the real hardware the same commands were sent by the scripted operator, not clicked in the window.
* **RViz (simulator and Webots)** shows the model, map, scan, depth points, STVL voxels, hazards and the camera. RViz was not opened on the hardware run.

**Second hardware run, 2026-12-11 daytime** (RealSense, RPLIDAR, motor ESP32; Start never pressed; only `STOP` lines reached the motor board):

| What was open | Sensor-stream dropouts seen by the brain |
|---|---|
| RViz + operator window (about 120 s, with extra measuring tools) | IMU 83, LiDAR 19, camera 16; worst 1.36 s |
| operator window only, `-NoRviz` (109 s) | none |
| neither, `-NoRviz -NoGui` (98 s) | IMU 1, 0.33 s |

A dropout over the limits in section 7 stops the rover, so **on this laptop drive with `-NoRviz`**. The laptop had about 2 GB of RAM free.
E-STOP sent on `/caterpillar/command` latched, and `down` left no processes.
Later the same day (motor power off): drive pulses from the brain in WSL reached the motor board through the bridge (6 `DRIVE,±51` lines,
6 ACKs, 0 errors). Pivots did not get through: the LiDAR had objects around it (`pivot blocked`).

## 5. What each node does

The hardware host (`io_server.py` or the Webots controller) owns the COM ports, the RealSense and the Webots world. It also runs the **motor gate**
(`autonomy/linkgate.py`, not a ROS node): it outputs zero on a command timeout (0.3 s), a lost link, E-STOP, RC manual, a hard LiDAR stop or
the PWM cap. The host connects to the ROS nodes on `127.0.0.1` ports 8780 (base), 8781 (lidar), 8782 (imu), 8783 (camera) (`ros.link` in `config/robot.yaml`).

| Node (package `caterpillar_ros`) | What it does |
|---|---|
| `base_node` | Receives the rover state from the host (port 8780). Publishes `/rover/state`, `/rover/gate`, `/joint_states`, `/clock` (sim and Webots only). Forwards `/drive_cmd` to the host. Offers the `/rover/estop` service. |
| `lidar_node` | Port 8781. Publishes `/scan_points` (robot frame) and `/scan` (frame `laser`). |
| `imu_node` | Port 8782. Publishes `/imu/raw` (the exact stack sample) and `/imu/data` (standard message). |
| `camera_node` | Port 8783. Colour JPEG, camera info, depth in millimetres, and simulator detections. |
| `depth_cloud_node` | Turns the depth image into `/depth/points` for STVL and RViz. |
| `brain_node` | The autonomy core (`App` + `adapters/ros_io.py`). The only node that decides. Publishes `/drive_cmd`, `/odom`, the TF tree, `/map`, `/plan`, `/markers`, `/hazards` and the GUI topics. |
| `mission_node` | **nav2 mode only.** Sends one stand-off goal per tag to Nav2 (`NavigateToPose`). |
| `ai_advisor_node` | Optional. Asks a vision model about the newest frame and publishes `/ai/hint`. Advisory only. |
| `robot_state_publisher` | Publishes the URDF of the CAD model (`caterpillar_description`). Display only. |
| Nav2 servers / local costmap | nav2 mode: Nav2 plans and drives (through the brain). native mode: a local costmap with STVL for RViz only. |
| RViz, `ros.gui` | The viewer and the operator window. |

The brain has three modes. `explorer` (the default since 2026-12-25): our code picks the goals, Nav2 drives (Smac 2D + Regulated Pure Pursuit) on our 3D floor map;
our route goes to Nav2 as `FollowPath` when it is fresh (`EXPLORER.md`, "Nav2 on the 3D floor map is the default"). `native`: the core's own navigator drives (`--nav native` / `-Nav native`).
`nav2`: Nav2's `/cmd_vel` goes into the brain as the drive override. In every mode Nav2's `/cmd_vel` goes through the brain, so the core's safety supervisor still applies. The message types are in `caterpillar_interfaces`: `DriveCommand`, `GateStatus`, `RoverState`, `ImuRaw`.

**Process rules (launch file):** if the base node, the brain, or (nav2 mode) the mission node exits, the whole launch shuts down.
If the imu, lidar or camera node dies, the rover **stops and stays stopped**: those nodes are not restarted. Restart the stack.

## 6. Topics

| Topic | Type | Published by | Notes |
|---|---|---|---|
| `/rover/state` | RoverState | base_node | |
| `/rover/gate` | GateStatus | base_node | motor gate status |
| `/joint_states` | JointState | base_node | |
| `/clock` | Clock | base_node | sim and Webots only |
| `/drive_cmd` | DriveCommand | brain_node | brain -> base_node |
| `/rover/estop` | SetBool (service) | base_node | E-STOP |
| `/scan` | LaserScan | lidar_node | frame `laser` |
| `/scan_points` | PointCloud2 | lidar_node | robot frame |
| `/imu/raw` | ImuRaw | imu_node | brain subscribes to this one |
| `/imu/data` | Imu | imu_node | for standard tools |
| `/camera/image_raw/compressed` | CompressedImage | camera_node | JPEG, frame `camera_optical` |
| `/camera/camera_info` | CameraInfo | camera_node | |
| `/camera/factory_info` | CameraInfo | camera_node | only when the frame has intrinsics |
| `/camera/depth/image_rect_raw` | Image | camera_node | 16UC1, millimetres |
| `/camera/depth/camera_info` | CameraInfo | camera_node | |
| `/camera/sim_detections` | String | camera_node | simulator and Webots only |
| `/depth/points` | PointCloud2 | depth_cloud_node | camera_optical: x right, y down, z forward |
| `/odom` | Odometry | brain_node | TF odom -> base_link |
| `map` -> `odom` | TF | brain_node | pose-filter correction |
| `/map` | OccupancyGrid | brain_node | |
| `/plan` | Path | brain (native) or Nav2 planner (nav2) | |
| `/markers` | MarkerArray | brain_node | |
| `/hazards` | PointCloud2 | brain_node | craters, edges, fence: things the LiDAR cannot see |
| `/local_costmap/costmap`, `/local_costmap/voxel_grid` | costmap, STVL | local costmap | native mode, RViz only |
| `/cmd_vel` | Twist | Nav2 | nav2 mode, into the brain |
| `/mission/command` | String | GUI, brain -> mission_node | `start`, `stop` |
| `/mission/state` | String | mission_node | `IDLE`, `GOTO <tag>`, `DONE`, `FAILED <tag>` |
| `/ai/hint` | String | ai_advisor_node | the brain takes it only with `ai.backend: ground_station` |
| `/caterpillar/{telemetry, world, camera/compressed, ack, command, heartbeat}` | String / CompressedImage | ros.gui and brain_node | operator window channels |

## 7. Safety behaviour

* **Nothing moves until Start** is pressed in the GUI. E-STOP latches. Release asks for confirmation.
* The core's **SafetySupervisor** is the last step in the brain. The **motor gate** on the host is the second check (section 5).
* A sensor stream that goes silent stops the rover: imu 1.0 s, lidar 1.0 s, camera 1.5 s (`ros.link.stream_timeout_s`). Base state silent for 2.0 s = link lost (`state_timeout_s`). These were 0.3 / 0.35 / 0.5 and 0.5 until 2026-12-14, raised because the Windows -> WSL link flapped on the rover; the host's motor gate still stops the wheels 0.3 s after the last drive command. The host writes `logs/ros_run/io_server.log` (every line with the wall time, plus "slow cycle" lines).
  The LiDAR data also has a 0.6 s age limit in the gate (`gate_scan_age_s`).
* If the **host is killed**, it cannot send STOP. The ESP32 firmware's own 300 ms timeout would then stop the motors. **Not tested.**
* Nav2 never drives the motors directly. Its commands go through the brain.

## 8. Real rover checklist (in this order)

0. **Before the rover ever drives on the floor: measure it** (longest and widest points, arm lowered) and set
   `profiles.hardware.robot.length_m` / `width_m` in `config/robot.yaml`. They are unmeasured placeholders (0.5 x 0.45 m); the CAD model
   is 0.86 x 0.51 m and the project notes say about 1.5 x 0.75 m. Every stop and turn decision uses these two numbers.
1. Wheels raised **or** motor power off. A power cut-off within reach.
2. `.\scripts\rover.ps1 check` passes.
3. Start at low power: `.\scripts\rover.ps1 up hw -Stage 5 -MaxPwm 51 -NoRviz` (RViz causes dropouts, section 4).
4. In the GUI, check every device is connected (IMU, LiDAR, camera, motor board). Then press **Start** only when the wheels are raised.
5. In a second PowerShell window: `wsl -d cac-jazzy -- bash scripts/rover.sh probe check` (it moves the rover; wheels raised only).
   Other probes: `probe rates`, `probe mission`, `probe nav2`, `probe kill --node imu_node`.
6. **Ctrl+C**, then `.\scripts\rover.ps1 status` should show nothing running.
7. Read `logs\ros_run\motor_lines.txt` for the motor board's replies.

Not yet checked on hardware: motor direction, speed scale, and how the rover behaves on the floor (section 11).
Ports on the laptop on 2026-12-11: LiDAR COM4, motor ESP32 COM9. Your ports may differ.

## 9. Monitoring from another computer, and the AI model

* `up monitor` starts RViz and the operator window with no robot. `rqt_graph` is installed in WSL for looking at the node graph.
* Another computer on the same ROS network must use the same `ROS_DOMAIN_ID` (42, `ros.domain_id` in `config/robot.yaml`).
  **Not tested with two machines.**
* AI model: `-Ai ollama:qwen2.5vl:3b` (a local Ollama server) or `-Ai mock`. The brain accepts hints only when `ai.enabled: true` and
  `ai.backend: ground_station` are set for the profile (the `user_overrides.yaml` block). The safety supervisor does not read the hints.
  Tested with the **mock** model only. No Ollama server on this laptop.

## 10. Troubleshooting

| You see | It means | Do this |
|---|---|---|
| `Segmentation fault` at start | Ubuntu's OpenCV 4.6 | `.\scripts\rover.ps1 setup`, then `check` |
| Webots run is too slow, or ROS timing is wrong | Webots is not in real time | Keep `--realtime` (the script passes it). Do not remove it |
| `no state from the base node` | The hardware host is not running (`io_server.py` or the Webots controller) | Start it (`up sim` / `up hw` / `up webots`), or check `status` |
| `ROS link: silent streams ...` over and over, or `motor board is not answering` | The laptop is too busy, usually RViz | Start with `-NoRviz`, close the browser and VS Code |
| `nodes: none` in the first 30 s | The nodes are still loading from the Windows disk | Wait |
| port already in use | An earlier run still holds a port | `.\scripts\rover.ps1 down`, then start again |
| The system is slow or runs out of memory | WSL, Webots and VS Code together use several GB | Close Webots or VS Code, or use `-Headless` |
| The rover stopped and will not move | An imu, lidar or camera node died (not restarted) | Stop the run, start it again |
| `motor link lost on COMx (...): reconnecting` | The motor ESP32 serial link broke (cable, brownout, USB reset). The host reopens the SAME port by itself (waits 1 s, then 2, 4, 8 s; the board resets on open, ~1.6 s boot wait), repeats the handshake and asks for encoders again | Wait. The rover stays stopped meanwhile and never moves by itself when the link returns. If it never comes back, the port number changed: replug and restart the host |
| Encoder state `uncalibrated` / no wheel angles | `encoders.counts_per_rev` is still `null` (CALIBRATE), or the stage is below 3, or the board runs v1 firmware (no `ENC` lines) | Set the stage to 3 or more on the host AND the brain, measure the counts per wheel turn, flash the v2 firmware |
| `exit -11` from the native costmap while stopping | Known. Harmless, happens only at shutdown | Nothing |
| Processes left after Ctrl+C | Not expected (checked). | `.\scripts\rover.ps1 down` |

## 11. Verified and not verified

**Verified** (2026-12-11, WSL `cac-jazzy`, Ubuntu 24.04, ROS 2 Jazzy): `colcon build` and `colcon test` (28/28); the sim mission and Nav2 + STVL on the sim;
the Webots mission through ROS; the real devices with motor power off (rates, stop times, operator checks 7/7); the GUI window buttons and the RViz view on the simulator / Webots; Ctrl+C and `down` leave no processes.

**Not verified:**

* **Operator-window mouse clicks on hardware**, and the node-kill stop times after the sensor-node-loss fix (`probe kill` moves the rover).
* **No driving on the floor.** Motor direction, speed scale and behaviour still need a check with the wheels raised.
* **YOLO in ROS:** optional `$HOME/.local/share/caterpillar-yolo` install is available via `setup-yolo`; detection still needs a configured model and weights.
* **Nav2 mode** was checked on the sim only, not on Webots or the hardware. `mission_node` does not excavate or dump.
* **AI advisor:** the mock model only. The VIO grey image is not forwarded over the link.
* **Native-mode STVL costmap** exit code is -11 at shutdown (see section 10).
* **Host killed:** no STOP is sent; the firmware timeout was not tested.
* **Jetson and ROS 2 Humble:** not done (a later milestone). The Linux route (`rover.sh`) is not tested on native Linux.
* **CAD model:** display only. Its size differs from the Webots footprint. The footprint in `robot.yaml` is what safety uses.
* **Two machines** on a real network: not tested.

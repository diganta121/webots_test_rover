# rover.sh: examples for every command and option

Type everything from the `caterpillar_autonomy` folder. Short list in the terminal: `bash scripts/rover.sh help`. On Windows use `rover.ps1` (last section).
Every option appears here at least once, with the combinations that are useful. Options can be combined freely unless "What is refused" says otherwise.

**Safety:** `up hw`, `calibrate` and `probe` can move the real rover. Wheels raised, power cut-off in reach, direction check done (`START_HERE.md`).
After `up`, nothing moves until you press **Start** at http://127.0.0.1:8765 (or in the operator window).

## The five you need most
```bash
bash scripts/rover.sh check                          # is everything installed?
bash scripts/rover.sh build                          # after every git pull or code change
bash scripts/rover.sh up sim                         # simulator, no hardware
bash scripts/rover.sh up hw --floor-map record       # real rover, careful: the floor map only watches
bash scripts/rover.sh down                           # stop everything (from a second terminal; or Ctrl+C in the first)
```

## All commands
| Command | What it does | Moves the real rover? |
|---|---|---|
| `check` | lists what is installed and what is missing | no |
| `build` | builds the ROS nodes (minutes) | no |
| `up sim` | our fast simulator | no |
| `up webots` | the Webots 3D simulator | no |
| `up hw` | **the real rover** | **yes, after Start** |
| `up monitor` | only the windows (RViz, operator), to watch a run on another computer | its operator window can command a rover it is connected to |
| `status` | what is running now | no |
| `down` | stops everything | stops it |
| `calibrate` | stops ROS, opens the self-test website with the motors | **yes, when you say so there** |
| `probe ...` | test tool against a running stack | **yes, if `up hw` is running** |
| `fix-opencv` | newer OpenCV, needed once (Intel / AMD and, since 2026-12-25, ARM; UNVERIFIED on a Jetson, see JETSON.md) | no |
| `fix-realsense` | the RealSense package, ready made, no build. `--build` = fallback without the kernel driver (see JETSON.md) | no |
| `setup-yolo` | optional: object detection packages | no |
| `help` | the short help | no |

## First time on a new Ubuntu 24.04 computer
```bash
bash scripts/install_ubuntu.sh --dry-run             # shows every step, changes nothing
bash scripts/install_ubuntu.sh                       # then log out and in again
bash scripts/rover.sh fix-opencv
bash scripts/rover.sh build
bash scripts/rover.sh check
bash scripts/rover.sh setup-yolo                     # optional
```

## Simulator: `up sim`
```bash
bash scripts/rover.sh up sim                         # default: Nav2 on the floor map, all windows
bash scripts/rover.sh up sim --no-rviz               # without the 3D window (lighter)
bash scripts/rover.sh up sim --no-gui                # without the operator window
bash scripts/rover.sh up sim --no-rviz --no-gui      # website only
bash scripts/rover.sh up sim --no-dashboard          # without the website
bash scripts/rover.sh up sim --nav explorer          # the default, written out
bash scripts/rover.sh up sim --nav native            # our own navigator instead of Nav2
bash scripts/rover.sh up sim --nav nav2              # Nav2 for tag goals only
bash scripts/rover.sh up sim --floor-map record      # the floor map only watches, does not steer
bash scripts/rover.sh up sim --floor-map steer       # the floor map steers
bash scripts/rover.sh up sim --stage 5               # everything except the arm (stages: below)
bash scripts/rover.sh up sim --max-pwm 51            # motor power at most 20 % (255 = full)
bash scripts/rover.sh up sim --ai mock               # AI advisor with made-up answers (test)
bash scripts/rover.sh up sim --ai ollama:qwen2.5vl:3b   # AI advisor with a local Ollama model
bash scripts/rover.sh up sim --allow-stale           # start although the build is old (not for results that count)
bash scripts/rover.sh up sim --no-server             # io_server.py runs elsewhere: start it yourself, next line
python3 io_server.py --source sim                    # ... in a second terminal
```

## Webots: `up webots`
Ubuntu: Webots must be on the PATH or in `WEBOTS_EXE`. In WSL it starts Webots on Windows. `--max-pwm` has no effect here.
```bash
bash scripts/rover.sh up webots                      # world lunar_arena, with the 3D view
bash scripts/rover.sh up webots --headless           # without the 3D view
bash scripts/rover.sh up webots --headless --no-rviz --no-gui      # lightest
bash scripts/rover.sh up webots --world zones_2026   # another world, see below
bash scripts/rover.sh up webots --nav native
bash scripts/rover.sh up webots --nav nav2
bash scripts/rover.sh up webots --floor-map record
bash scripts/rover.sh up webots --stage 5
bash scripts/rover.sh up webots --ai mock
bash scripts/rover.sh up webots --no-server          # Webots is already open, started by you with CATERPILLAR_IO_SERVER=1
WEBOTS_EXE=/usr/local/webots/webots bash scripts/rover.sh up webots   # Ubuntu: Webots in its own folder
```
Every world (`worlds/NAME.wbt`):
```bash
bash scripts/rover.sh up webots --world lunar_arena
bash scripts/rover.sh up webots --world catterpillar-rover
bash scripts/rover.sh up webots --world zones_2026
bash scripts/rover.sh up webots --world v7_terrain_easy
bash scripts/rover.sh up webots --world v7_terrain_easy_tagoff
bash scripts/rover.sh up webots --world v7_terrain_easy2
bash scripts/rover.sh up webots --world v7_terrain_easy3
bash scripts/rover.sh up webots --world v7_terrain_medium
bash scripts/rover.sh up webots --world v7_terrain_hard
bash scripts/rover.sh up webots --world v7_terrain_real
```
This only opens the world. **Scored trips** (dig, dump, time, touches) are made with `tools/zone_eval.py`, see `ROS_HOWTO.md` section 3a.

## Real rover: `up hw`
Not tried on the real rover in this version. Order: `FIELD_TEST.md`.
```bash
bash scripts/rover.sh up hw --max-pwm 51 --no-rviz --floor-map record     # 1. very first start: 20 % power, map only watches
bash scripts/rover.sh up hw --no-rviz --floor-map record                  # 2. first drives on the floor
bash scripts/rover.sh up hw --no-rviz                                     # 3. everything on: the floor map steers, slows and stops
```
Every option on its own:
```bash
bash scripts/rover.sh up hw                          # all windows
bash scripts/rover.sh up hw --no-rviz                # recommended: RViz made the sensor data stall on the Windows laptop
bash scripts/rover.sh up hw --no-gui                 # no operator window, use the website
bash scripts/rover.sh up hw --no-rviz --no-gui       # rover computer without a screen
bash scripts/rover.sh up hw --no-dashboard           # no website: keep the operator window then, it has Start and E-STOP
bash scripts/rover.sh up hw --max-pwm 51             # motor power at most 20 %
bash scripts/rover.sh up hw --max-pwm 128            # at most 50 %
bash scripts/rover.sh up hw --floor-map record       # the floor map only watches
bash scripts/rover.sh up hw --floor-map steer        # the default, written out
bash scripts/rover.sh up hw --nav explorer           # the default, written out
bash scripts/rover.sh up hw --nav native             # our own navigator, no Nav2
bash scripts/rover.sh up hw --nav nav2               # Nav2 for tag goals only
bash scripts/rover.sh up hw --stage 5                # everything except the arm
bash scripts/rover.sh up hw --ai ollama:qwen2.5vl:3b # with the AI advisor
bash scripts/rover.sh up hw --no-server              # the boards are on another program's side: io_server.py runs elsewhere
```

## Only watching: `up monitor`
Starts no rover and no simulator. The other computer must use the same `ROS_DOMAIN_ID`.
```bash
bash scripts/rover.sh up monitor
bash scripts/rover.sh up monitor --no-gui            # RViz only
bash scripts/rover.sh up monitor --no-rviz           # operator window only
bash scripts/rover.sh up monitor --ai ollama:qwen2.5vl:3b   # plus the AI advisor on this computer
ROS_DOMAIN_ID=42 bash scripts/rover.sh up monitor    # 42 is the default number
```

## Calibrate, look, stop
```bash
bash scripts/rover.sh calibrate                      # stops ROS first. Press "Save fixes" before Ctrl+C
bash scripts/rover.sh calibrate --stage 5            # without the arm
bash scripts/rover.sh status
bash scripts/rover.sh down
```

## Test tool: `probe`
Needs a running stack in another terminal, best `up sim --no-gui`. **It presses Start and drives**: with `up hw` only with raised wheels.
```bash
bash scripts/rover.sh probe check                    # does it stand still before Start, drive, stop, react to E-STOP?
bash scripts/rover.sh probe mission                  # press Start, wait for the end (300 s)
bash scripts/rover.sh probe mission --timeout 600    # wait longer
bash scripts/rover.sh probe nav2 --timeout 300       # the same for a stack started with --nav nav2
bash scripts/rover.sh probe rates                    # messages per second; does not drive
bash scripts/rover.sh probe kill --node imu_node     # stop one node while driving: how fast do the motors go to zero?
bash scripts/rover.sh probe kill --node camera_node
bash scripts/rover.sh probe kill --node lidar_node
bash scripts/rover.sh probe kill --node imu_node --drive 0.1,0      # drive forward (m/s, rad/s) instead of turning
bash scripts/rover.sh probe check --ready 180        # slow computer: wait up to 180 s for the stack
```

## Settings in front of the command
```bash
ROS_DOMAIN_ID=50 bash scripts/rover.sh up sim        # another ROS network number; the same on every computer that should talk
CATERPILLAR_SLOT=1 bash scripts/rover.sh status      # look at parallel run 1 (made with tools/zone_eval.py --slot 1)
CATERPILLAR_SLOT=1 bash scripts/rover.sh down        # stop only that run
CATERPILLAR_OVERRIDES='{"explorer":{"ladder":{"stand":{"enabled":false}}}}' bash scripts/rover.sh up hw     # change a setting for ONE run
```
- `CATERPILLAR_SLOT=1 ... up` alone does not make a second run possible: the ports would clash. Use `tools/zone_eval.py --slot`.
- `CATERPILLAR_OVERRIDES` reaches the ROS nodes, not `io_server.py` (motors, sensors). In `sim` and `webots` it also **replaces** the automatic
  "depth camera on, floor map steers". A lasting change belongs in `config/user_overrides.yaml`.
- Rarely needed: `ROS_DISTRO_WANTED` (jazzy), `CATERPILLAR_PYLIB` (folder of `fix-opencv`), `CATERPILLAR_YOLO_ENV` (folder of `setup-yolo`).

## Stages
`--stage N`: 0 nothing moves, 1 camera, 2 + IMU, 3 + wheel encoders, 4 + position filter, 5 + LiDAR and map, 6 + arm. Without it the settings file decides (rover: 6).
Single parts can still be off in the settings: on the rover the LiDAR and the arm are off at stage 6 too.

## What is refused
| Typed | Why |
|---|---|
| `up hw` without `config/user_overrides.yaml` | the motors could run the wrong way round. `cp -n config/user_overrides.field.yaml config/user_overrides.yaml` |
| `up hw --allow-stale` | the real rover never runs an old build: `build` first |
| `up ...` after a code change | old build: `build` first |
| `--floor-map` with `--nav native`, `--nav nav2` or `monitor` | only the default navigation uses it |
| `--floor-map` together with `CATERPILLAR_OVERRIDES` | use one of them |
| `calibrate` or `main_real.py` while `up hw` runs | both need the same ports. `calibrate` stops ROS itself, `main_real.py` does not |

## Saved output of `up hw`
```bash
tail -f logs/ros_run/ros.log                         # everything that is printed
tail -f logs/ros_run/motor_lines.txt                 # every line to and from the motor board
```

## The same on Windows (PowerShell)
```powershell
.\scripts\rover.ps1 check
.\scripts\rover.ps1 setup                            # = fix-opencv
.\scripts\rover.ps1 setup-yolo
.\scripts\rover.ps1 build
.\scripts\rover.ps1 up sim -Nav native -NoRviz -NoGui
.\scripts\rover.ps1 up webots -World zones_2026 -Headless
.\scripts\rover.ps1 up hw -MaxPwm 51 -NoRviz -FloorMap record
.\scripts\rover.ps1 up hw -Stage 5 -NoDashboard -Ai mock
.\scripts\rover.ps1 up monitor
.\scripts\rover.ps1 status
.\scripts\rover.ps1 down
```
`calibrate`, `probe`, `--no-server` and `--allow-stale` exist only in `rover.sh`.

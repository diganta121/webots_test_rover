# Field test: details

The ONE-page procedure for the new navigation (`rover.sh up hw --nav explorer`) is **FIELD_TEST.md**. This file holds the longer explanations (moved here 2026-12-23) and,
at the end, the one-hour table of 2026-12-23 for `main_real.py` and the technical trace of the explorer start path (2026-12-24).

**Calibrate with `bash scripts/rover.sh calibrate`, not with `rover.sh up hw`.** Under ROS every step that moves the rover (motor mapping, wheel encoders, turn,
watchdog, 2 m pattern) is refused. The command stops ROS and opens the same page, http://127.0.0.1:8765. After each step press **Save fixes**: without it the
value is gone at the next start. ROS reads the saved values when you start it again.

Do the steps in order. Do not skip one: each fixes a fault found in the logs of 2026-12-22.
Wheels raised until the floor calibration (page step 6). One person keeps a hand on the power cut-off. RC transmitter OFF, unless you want to drive by hand. Arm unplugged.

## The steps in full

- **At home.** USB rule (commands under "Tonight"), RealSense in a USB 3 port, then unplug and plug it in again. **Go on when:** file `/etc/udev/rules.d/99-realsense-libusb.rules` exists. **Why:** the IMU gave no data all day.
- **Page step 3.** `bash scripts/rover.sh calibrate`, look at the **IMU** row. **Go on when:** it shows roll and pitch and they change when you tilt the rover. "NO DATA" = a zone mission will not start. **Why:** no tags at the far side: without the IMU it does not find back.
- **Page steps 4 and 5.** Wheels raised. **Turn left on the drive pad: the left wheels must run backwards, the right ones forwards** (the settings saved on 2026-12-22 would have mirrored it). Self-test **Motor mapping**, **Save fixes**. Then **front encoders:** turn each front wheel by hand and watch its number in the ENC lines (Dashboard, Motor ESP32 traffic). No change: check plug, 3.3/5 V and A/B wires. **Go on when:** a forward command turns all wheels forwards. Front encoders not solved in 5 min: go on, the rear ones are enough. **Why:** both front ones gave 0.
- **Page step 5.** Self-test **Wheel encoders**: it turns the wheels, then asks for 5 full turns of ONE wheel by hand. **Save fixes**. **Go on when:** `encoders.counts_per_rev` is in `config/user_overrides.yaml`. FAIL is normal while a front encoder is dead. Expected 2200-2400 if the wheels are 16 cm across: far off = count the turns again. **Why:** was never set.
- **Page step 6.** **Camera angle:** measured 0.60 m high and tilted 5.6 deg UP, so it sees no floor nearer than about 1.4 m. Tilt it DOWN by 15-20 deg and fix it. Write the rough new angle (+ = down, about 12) as `depth.pitch_deg` and `camera.pitch_deg` in `config/user_overrides.yaml` FIRST, restart, then **Depth camera floor calibration** on clear floor, **Save fixes**. **Go on when:** the step says PASS (it refuses angles more than 25 deg from the setting). **Why:** settings said 14.3 deg and 0.37 / 0.58 m.
- **Page step 7.** **2 m drive** on the ground, 3 m clear, with a tape and a stopwatch (details below). **Go on when:** shown distance within 5 % of the tape, speed within 20 % of 0.12 m/s. **Why:** it drove about 2.3 x too fast.
- **Page step 8.** **Measure the arena** and edit `config/arena_2026_zones.yaml`: inner size, start pose, every tag. Measure tag 0 to tag 1 directly too. **Go on when:** at the start spot: position within 10 cm, heading within 5 deg, no "pose doubtful", no "INTO or beyond a wall". **Why:** tags 0 and 1 were 1.10 m apart, the file said 1.50 m.
- **Page step 9.** Step in front with a box while it drives at 0.15 m/s. Press E-STOP once while it drives. **Go on when:** it stops both times.
- **Page step 10.** **1 cycle, recorded.** Put it anywhere in the start zone, any heading, 1 m clear around it. Start. It turns on the spot (up to 40 s) until the tags give its position, and only then drives off. **Go on when:** it says "position found from tags ..." and the tags fit the arena file to a few cm, the map shows it where it really stands, it digs and comes back to dump. Wrong place on the map: E-STOP, back to step 8. **Why:** the start is random in the competition.
- **Page step 11, and more cycles if time is left.** 3 cycles, or repeat what failed. Copy `recordings/`, `logs/`, `config/user_overrides.yaml`

**Automatic check (30 s to 1 min with a correction; try it after step 6, not yet proven on the rover):** rover on the floor, 1 m free all round, a tag 1.5-3 m straight ahead, hand on the cut-off.
`bash scripts/rover.sh calibrate`, Self-test, **Automatic check**, Start. It turns a little left and right and drives 0.3 m. Read the WRONG lines; **Apply and check again** if the proposal
makes sense, else **Keep the old values**. PASS: **Save fixes**. It does not replace the tape (step 7) or the hand-turned wheel (step 5).

## New on 2026-12-24

Nothing from this list has driven on the real rover. Tested in the simulators only.

| New | On the real rover | What it means for you |
|---|---|---|
| Wheel encoders start with `counts_per_rev` 4096 | **ON** | Before, the wheels gave no distance at all. If 4096 is wrong, every distance is wrong: do steps 5 and 7 before any mission. A value in your own `user_overrides.yaml` wins |
| 3D map, saved between runs | **ON, records and shows only** | Open http://127.0.0.1:8765/mesh and choose "3D map (saved)". It cannot steer, slow or stop the rover. It is wrong until camera height and angle are right (step 6). **Clear map** (Arena card) deletes it |
| Odometry watch | ON | Says when the distance no longer comes from the wheels, and makes the position less certain then |
| Rock memory, check along the curve, jam detection, lanes, time bank, narrower planner clearance | **OFF** | In `config/robot.yaml`, `profiles: hardware:`. Try one at a time, only after a good run without it. Leave jam detection off: it gave false alarms |

Fixed in the code that does run: the planner could plan through a thin wall right beside the start; ground behind a rock counted as a drop; "Clear map" also covers the 3D map.

**Known problems:**
- **Do not expect the simulator results of 2026-12-24.** Those Webots runs were driven by Nav2 (ROS). `main_real.py` uses our own route planner, which has only one easy3 result so far in the fast simulator: 4 of 8 digs and one rock touched. Start with one slow cycle, plenty of space, a hand on the cut-off.
- In the simulator the rover still touches small rocks (radius 8-12 cm) in some layouts. **For the first runs use no rocks, or only rocks you do not mind it touching.**
- Closer than about 0.7 m the camera cannot see the ground (1.4 m if it still points up). Tilt it down (step 6).
- `rover.sh up hw --nav explorer` (ROS, Smac + Pure Pursuit) is described on FIELD_TEST.md. Run `bash scripts/rover.sh build` first; `up hw` refuses an old build.

**To go back to the version from before:** `git checkout cb31bc3` (your settings and logs stay). Back again: `git checkout nav/realsense-explorer`.

## If it stops

**Read the reason:** it now names the source.

| It says | Do |
|---|---|
| "... the wall in the arena file ..." | Position or arena file is wrong: step 8, then press **Reset the pose estimate to the start pose** (Setup tab) |
| "... seen by the depth camera a moment ago" and nothing is there | Stop, press **Clear map and obstacles** (Arena card; NOT "Clear all", that deletes your setup). Comes back: step 6 |
| "... the depth camera sees it now" on clear ground | Step 6 |
| "the rover was moved by hand" | Put it on the start spot and press **Reset the pose estimate to the start pose** (Setup tab). Do this every time you carry it |
| "start position not found: ..." | It saw no tag, or tags that contradict the arena file: step 8, tag size, light. It does not drive off without a position |
| "the depth picture is frozen", "the depth camera sees nothing: lens covered or dazzled?" | It stands still on purpose. Clean the lens, check the plug. It goes on by itself |
| "IMU gone: a zone mission cannot steer without it" | It stands still, goes on when the IMU answers, gives up after 90 s. Check the RealSense plug |
| "wheel encoders: DEAD" | It goes on with distances from the motor commands: stop it if the digs are far off, check the encoder plug |
| "the wheels are spinning" | It is stuck in loose sand or against something |
| "the rover drives 2.x as fast as commanded" | Step 7 was not done |

## Background

Goal of the hour: **one complete cycle at 0.15 m/s, recorded.** More cycles and more speed only after that.
The fixes of 2026-12-23 have NOT run on the real rover. They were tested on its recording and in the simulators.

**What decides the hour is whether the rover knows how far it has driven.** It needs one working source: wheel encoders or the camera.

- `encoders.counts_per_rev` was never set, so the wheels have given no distance so far.
- Camera distance (`vo.use_for_odometry`, on in your settings) had two software faults: it could count distance twice, and it could be dropped. Both are fixed.
- Simulator: with either source, digs were within about 0.35 m (Webots). With neither, up to 3 m off (fast simulator).
- The camera needs visible texture on the ground. The simulated sand has it; check yours in the tape drive.

## Tonight, at home (15 min, laptop + RealSense only)

```bash
sudo curl -fsSL https://raw.githubusercontent.com/IntelRealSense/librealsense/master/config/99-realsense-libusb.rules -o /etc/udev/rules.d/99-realsense-libusb.rules
sudo udevadm control --reload-rules && sudo udevadm trigger
cd ~/webots_test_rover/caterpillar_autonomy
export PYTHONPATH=$HOME/.local/share/caterpillar-pylib
cp -n config/user_overrides.yaml config/user_overrides.backup.yaml      # a backup. Do NOT copy user_overrides.field.yaml over it: yours holds the calibration of this rover
python3 tools/rover_preflight.py --stage 6 --mode competition --camera-source realsense --depth
```

- RealSense plugged into a USB 3 port: the `realsense` line must say OK. The motor board fails until the rover is connected.
- `pyrealsense2` is already installed on this laptop.
- On the Windows laptop: the same `python` commands in PowerShell with the venv active; use `copy` for `cp`, and skip the `sudo` and `export` lines.
- Measure the printed tag's black square (`vision.tag_size_m`, and `size_m` in the layout file).
- Pack: tape measure, chalk or tape for the wheel mark, blocks to raise the wheels, spare USB cables.

## Before anything moves

Wheels raised, power cut-off in reach, E-STOP button and RC CH5 (manual) tested. One person keeps a hand on the cut-off the whole hour.

## Start command

Start the stack like this every time (`--record` keeps the evidence), then open http://127.0.0.1:8765:

```bash
export PYTHONPATH=$HOME/.local/share/caterpillar-pylib
python3 main_real.py --stage 6 --mode competition --camera-source realsense --depth --record
```

Nothing moves until you press **Start**.
Also worth it if there is time: `tools/rover_preflight.py` (command under "Tonight") must end with `RESULT: GO`, and Self-test **Command watchdog** with the wheels raised.

### EDIT lines

`config/user_overrides.yaml`:
- `mission.zones.excavation` and `dump`: metres from the START pose. x = along the long side, away from the start wall. y = up on the map, so **negative** when
  the zone lies further down the page than the start.
- `mission.cycles_total`: set **1** for the first run.
- `arena_edge.walls`: `acrylic` for clear walls, `solid` for painted or wooden ones. Solid is better: the rover then corrects its position from the walls.
  **Never write `solid` for clear walls.**

`config/arena_2026_zones.yaml`: arena inside size, start pose, and every tag's x, y, facing and height. In this file y points DOWN.

### Wheel encoders

1. Wheels raised. Run **Wheel encoders**. Each wheel must count up.
2. When it asks, turn the wheel it names (one whose encoder works) **exactly 5 full turns** by hand. Press **Save fixes**. That sets `encoders.counts_per_rev`.
3. Leave `vo.use_for_odometry: true` for now. The tape drive below decides which source to use.

No encoder signal after 10 minutes? Stop trying (the motor board may have the old firmware without `ENC` lines) and go on with the camera: with no encoders at all,
6 of 6 Webots runs still dug within 0.22 m.

### 2 m tape drive

Mark the start and keep 3 m clear ahead. Dashboard, **Tools** tab, **Pattern test**: pattern `straight`, size 2.0, speed 0.12, **Run**. When it stops, measure the
real distance with the tape. The result table has a line for `enc` (wheels) and `vo` (camera). Compare both with the tape.
(Do not read the "distance" lines in the odometry card: they cover only the last 10 seconds.)


- **Camera within 5 %:** keep `vo.use_for_odometry: true`, even if the wheels work too. On loose sand the wheels spin and count distance that was not driven;
  the camera is not fooled by that.
- **Camera worse, wheels work:** set `vo.use_for_odometry: false`, and `new wheel_radius_m = old x (tape / enc)`.
- **Camera worse, no wheels:** set `vo.scale: tape / vo`.

- **Speed:** time the 2 m. `new hardware.full_pwm_speed_mps = old x (tape metres / seconds) / 0.12`. The logs suggest about 0.6 to 0.7 (it is 0.30 now).
  A higher value sends less power. If the rover then hums without moving or cannot turn, go back to the old value and tell the team: it cannot drive slower.

Save, restart, repeat once.

### The first cycle

What should happen: it drives to a random spot up to 0.25 m from the excavation point and stands still (excavate command, or 3 s of waiting while the mechanism is off),
drives about 0.5 m in a random free direction, stands still again, then drives to the dump point. Settings: `mission.zones.dig` (`scoops` = how many times, `move_m`, `random_m`).
It cannot sit at the excavation any more: after 90 s near the point, or 60 s without getting closer, it goes to dump empty. A cycle is limited to 400 s.

| You see | Do |
|---|---|
| Position on the map is wrong before Start | A tag position or tag size is wrong. Fix it first, do not drive |
| Stops short of, or drives past, the excavation | Redo the tape drive |
| Status card: Pose check DOUBTFUL, or a large ± | It no longer knows where it is: stop and redo the tape drive |
| "obstacle ahead" on clear ground | Depth floor is off: self-test **Depth camera floor calibration** (1 min, clear floor in front) |
| Drives at a wall | **Cut the power.** Check `walls:` and the arena size |

### Faster

Only after a clean cycle. Set `approach.v_max_mps` **and** `robot.v_max_mps` to 0.20, step in front of the rover with a box: it must stop with room to spare.
Then 0.25. In the simulator, 3 cycles took about 370 s at 0.15 m/s and 260 s at 0.25.

## Skip these today

- Self-test **Pose filter calibration**: harmless since 2026-12-23, but it takes time and changes little.
- YOLO, LiDAR and the arm: all off in the field settings.

## Built-in planner or Nav2

`main_real.py` uses our own route planner and needs no ROS (fewest parts to fail). `rover.sh up hw --nav explorer` (Smac + Pure Pursuit, RTAB-Map) is the new navigation and the subject of FIELD_TEST.md:
nothing of it has run on the real rover. Clear the ground of loose rocks and steep heaps first.

## Take home

Copy `recordings/`, `logs/*_hardware.jsonl` and `config/user_overrides.yaml`, even from a bad run. The recording of 2026-12-22 is what made most of these faults findable.

## The one-hour table of 2026-12-23 (main_real.py, the old start)

Goal: **one complete dig and dump at 0.15 m/s, recorded.** This version has not driven on the real rover yet.
Do the steps in order. One person keeps a hand on the power cut-off all the time. More help for every step: **FIELD_TEST_DETAILS.md**.

**At home, first get this version** (branch `nav/realsense-explorer`; your settings file is kept):
```bash
cd ~/webots_test_rover && git status --short && git checkout nav/realsense-explorer && git pull
cd caterpillar_autonomy && python3 tools/field_doctor.py --camera-source realsense --depth     # reads only, moves nothing
```
What changed and what is switched off on the real rover: **FIELD_TEST_DETAILS.md**, "New on 2026-12-24".

IMU rule installed (commands: details, "Tonight"). Pack tape measure, blocks, spare USB cables.

| [ ] | Min | Do this | If it fails |
|---|---|---|---|
| 1 | 0-2 | **Settings file first:** `cd caterpillar_autonomy && cp -n config/user_overrides.field.yaml config/user_overrides.yaml` (keeps a file that is already there) | Do not go on without this file: the motors would run the wrong way round |
| 2 | 2-5 | **Wheels raised. Arm unplugged.** RC transmitter off. RealSense in a USB 3 port. `bash scripts/rover.sh calibrate`, open http://127.0.0.1:8765. Test the E-STOP button | Page does not open: read the last lines in the terminal, check the USB plugs |
| 3 | 5-7 | **IMU** row: roll and pitch change when you tilt the camera. It gave no data on 2026-12-22 | Install the IMU rule, unplug the RealSense, plug it in again. Without an IMU no mission starts; steps 4-9 still help |
| 4 | 7-11 | **Motor directions:** forward = all wheels forward. Left = left wheels backwards, right wheels forwards | STOP. Self-test **Motor mapping**, **Save fixes**, try again. Still wrong: do not put it on the floor |
| 5 | 11-18 | **Encoders:** turn each front wheel by hand and watch its ENC number (both were 0 all day on 2026-12-22). Then Self-test **Wheel encoders** (5 full turns by hand), **Save fixes**. The program now starts with 4096 counts per turn (owner's number, never checked): **the self-test decides** | Check plug, 3.3/5 V and A/B wires for 5 min at most, then go on: the camera also measures distance |
| 6 | 18-26 | **Front camera:** it was about 0.60 m high and tilted 5.6 deg UP. Tilt it 15-20 deg DOWN and fix it. Measure height and sideways position (CAD: 0.16 m left of the middle, setting: 0). Write height, sideways and rough new angle into the settings (names below), restart. On the floor: Self-test **Depth camera floor calibration**, **Save fixes**. Measure the **rear webcam** too and write it down | Refused: the angle you wrote is more than 25 deg off. Clear the floor in front and repeat |
| 7 | 26-34 | **2 m drive,** 3 m clear, tape and stopwatch. Tools tab, **Pattern test**, `straight`, size 2.0, speed 0.12. It drove 2.3 x too fast on 2026-12-22. New `hardware.full_pwm_speed_mps` = old x (metres / seconds) / 0.12. Restart, repeat once | Distance more than 5 % off: details, "2 m tape drive". It hums or cannot turn: put the old speed value back |
| 8 | 34-42 | **Measure the arena,** edit `config/arena_2026_zones.yaml`: inner size, start pose, every tag. Tags 0 and 1 stood 1.10 m apart, the file says 1.50 m. Set the dig and dump points and `cycles_total: 1` in the settings | Position on the map more than 10 cm or 5 deg off: measure the tags and the tag size again |
| 9 | 42-45 | **Stop test:** drive slowly, step in front with a box. Drive again, press E-STOP | It does not stop both times: cut the power, no mission today |
| 10 | 45-55 | **One cycle, recorded.** Stop the calibration (Ctrl+C), run the start command below. Rover in the start zone, 1 m clear around it. Press **Start**. It turns up to 40 s to find the tags, then drives | Wrong place on the map or driving at a wall: E-STOP or cut the power, back to step 8. It stands still: read the reason, details, "If it stops" |
| 11 | 55-60 | **Bring back** the folders `logs/` and `recordings/` and the file `config/user_overrides.yaml`, also after a bad run | |

**Start command (step 10):**
```bash
export PYTHONPATH=$HOME/.local/share/caterpillar-pylib
python3 main_real.py --stage 6 --mode competition --camera-source realsense --depth --record
```

**Names in `config/user_overrides.yaml` (step 6),** under `hardware:`. Set `camera` and `depth` the same, it is one camera: `z_m` height, `y_m` sideways (+ = left), `pitch_deg` angle (+ = down).

**Time left?** Self-test **Automatic check** after step 6 (rover on the floor, 1 m free, a tag 1.5-3 m ahead). New, tested only in the simulator: read what it proposes before you accept.


## The explorer start path on the real rover, traced (2026-12-24)

`bash scripts/rover.sh up hw --nav explorer` runs, in this order (scripts/rover.sh `cmd_up`): options checked (`--floor-map`, no `--allow-stale` on hw, settings file must exist) ->
output also written to `logs/ros_run/ros.log` (tee that ignores Ctrl+C) -> workspace built? (no: builds) -> **stale build refused** (`require_fresh_build`: file contents of every package
source against `ros2_ws/install`) -> OpenCV check -> `explorer_summary` (loads the config exactly as the launch does and prints `EXPLORER SETUP`; exit = nothing started) ->
`io_server.py --source hw` (the only process that opens serial ports; tap file `logs/ros_run/motor_lines.txt`) -> `ros2 launch caterpillar_ros bringup.launch.py source:=hw nav:=explorer`
-> `explorer.launch.py` -> RTAB-Map + Nav2 (planner, controller, behaviours, BT navigator, velocity smoother) from `config/nav2_explorer.yaml` filled by `params.py`.

**Which config applies (later wins):** `config/robot.yaml` -> `profiles.hardware` (source hw = profile hardware) -> ROS overrides (`ros_profile.ros_overrides("hw")`: no dashboard in
the launch, vision thread; memory stays in the normal `data/`) -> `config/user_overrides.yaml` block `hardware:` -> `CATERPILLAR_OVERRIDES` (what `--floor-map` sets). Every node reads it
through `common.load_for`. `io_server.py` does NOT read `CATERPILLAR_OVERRIDES` (it builds its own config): nothing the switch sets decides which devices it connects, on purpose.

| What | Value on hw without the switch | Comes from |
|---|---|---|
| `explorer.controller` | `pursuit` (Smac 2D + Regulated Pure Pursuit) | `profiles.hardware.explorer` (new 2026-12-24); the old default was `dwb` |
| `explorer.odom_source` | `fused` | `user_overrides.field.yaml` (robot.yaml says `raw`) |
| `terrain.enabled` / `terrain.use.planner,safety,speed` / `terrain.route.enabled` | true / false false false / false | `profiles.hardware.terrain` (use), robot.yaml (route) |
| Nav2 map layer, plan frame | RTAB-Map grid, `map` (the floor-map layer needs `use.planner` AND `fused`) | `params.terrain_layer_on` |
| sensors | RealSense only: `depth.enabled` true, `features.lidar` false | settings file (robot.yaml: depth off, stage 1) |
| stage | 6 | settings file (robot.yaml: 1) |
| `rockmap`, `jam`, `map3d` planner / safety, mission lanes and bank | off | `profiles.hardware` |

`--floor-map steer` = `explorer.controller pursuit`, `odom_source fused`, `terrain.enabled true`, `terrain.use.* true`, `terrain.route.enabled true` (the JSON is in `floor_map_overrides` in rover.sh;
`record` = use.* and route false). It refuses to start when the floor-map layer would still be off (no depth camera). Windows: `.\scripts\rover.ps1 up hw -Nav explorer -FloorMap steer`.

**Settings that are missing without `config/user_overrides.yaml`:** stage (1), depth (off), motor direction fixes (`swap_sides`, `invert_*`), `explorer.odom_source`, arena file and zones,
mechanism off. A fresh checkout therefore stops at `EXPLORER CONFIG ERROR: explorer needs a range sensor`, and `up hw` stops earlier with the `cp -n` command.

**Checked on the dev machine** (tests/test_hw_explorer_path.py, no ROS, no port): the config above for source hw, the rendered Nav2 file (Smac + RPP names, no DWB, no floor layer),
switch on and off, the old controller key, the refusals of rover.sh. **Not checked:** that Nav2 really starts with this file (needs ROS), anything on the rover.
Live test with a simulated source (no serial port): `bash scripts/rover.sh up sim --nav explorer --floor-map steer --no-rviz --no-gui` (uses the webots profile, so it proves the steering switch and the Nav2 files, not the hardware profile).

**Known gaps:** `regulated_linear_scaling_min_speed` 0.25 is above the rover's 0.15 m/s (harmless: the desired speed is the smaller one); `explorer.sensors.lidar_only_v_mps` is read only in LiDAR-only mode;
`--allow-stale` is refused on hw but works for sim.

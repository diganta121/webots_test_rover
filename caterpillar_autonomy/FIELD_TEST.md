# One-hour field test: start -> excavation -> dump (written 2026-12-22)

Goal of the hour: **one complete cycle at 0.15 m/s, recorded.** More cycles and more speed only after that.
Nothing here has run on the real rover yet. It was tested in the simulators only.

**What decides the hour is whether the rover knows how far it has driven.** It needs one working source: wheel encoders or the camera.

- `encoders.counts_per_rev` was never set, so the wheels have given no distance so far.
- Camera distance (`vo.use_for_odometry`, on in your settings) had two software faults: it could count distance twice, and it could be dropped. Both are fixed.
- Simulator: with either source, digs were within about 0.35 m (Webots). With neither, up to 3 m off (fast simulator).
- The camera needs visible texture on the ground. The simulated sand has it; check yours in the tape drive.

## Tonight, at home (15 min, laptop + RealSense only)

```bash
sudo usermod -aG dialout $USER          # serial ports; then log out and in
sudo curl -fsSL https://raw.githubusercontent.com/IntelRealSense/librealsense/master/config/99-realsense-libusb.rules -o /etc/udev/rules.d/99-realsense-libusb.rules
sudo udevadm control --reload-rules && sudo udevadm trigger
cd ~/webots_test_rover/caterpillar_autonomy
export PYTHONPATH=$HOME/.local/share/caterpillar-pylib
cp config/user_overrides.yaml config/user_overrides.mine.yaml 2>/dev/null       # keep your own copy, if there is one
cp config/user_overrides.field.yaml config/user_overrides.yaml
python3 tools/rover_preflight.py --stage 6 --mode competition --camera-source realsense --depth
```

- RealSense plugged into a USB 3 port: the `realsense` line must say OK. The motor board fails until the rover is connected.
- `pyrealsense2` is already installed on this laptop.
- On the Windows laptop: the same `python` commands in PowerShell with the venv active; use `copy` for `cp`, and skip the `sudo` and `export` lines.
- Measure the printed tag's black square (`vision.tag_size_m`, and `size_m` in the layout file).
- Pack: tape measure, chalk or tape for the wheel mark, blocks to raise the wheels, spare USB cables.

## Before anything moves

Wheels raised, power cut-off in reach, E-STOP button and RC CH5 (manual) tested. One person keeps a hand on the cut-off the whole hour.

## The hour

| Min | Do | Go on when |
|---|---|---|
| 0-8 | Measure; fill in the EDIT lines (below). Run the preflight | `RESULT: GO` |
| 8-20 | Wheels raised: self-tests **Motor mapping**, **Wheel encoders**, **Command watchdog** | encoders PASS and `counts_per_rev` saved, or 10 min are over |
| 20-26 | On the ground: 2 m tape drive | shown distance within 5 % of the tape |
| 26-30 | Tag check at the start pose | position within 10 cm, heading within 5 deg |
| 30-40 | **1 cycle at 0.15 m/s, recorded** | it digs and comes back to dump |
| 40-52 | 3 cycles | |
| 52-60 | Faster: 0.20, then 0.25 m/s. Or repeat what failed. Copy the logs | |

Start the stack like this every time (`--record` keeps the evidence), then open http://127.0.0.1:8765:

```bash
python3 main_real.py --stage 6 --mode competition --camera-source realsense --depth --record
```

Nothing moves until you press **Start**.

### EDIT lines (0-8 min)

`config/user_overrides.yaml`:
- `mission.zones.excavation` and `dump`: metres from the START pose. x = along the long side, away from the start wall. y = up on the map, so **negative** when
  the zone lies further down the page than the start.
- `mission.cycles_total`: set **1** for the first run.
- `arena_edge.walls`: `acrylic` for clear walls, `solid` for painted or wooden ones. Solid is better: the rover then corrects its position from the walls.
  **Never write `solid` for clear walls.**

`config/arena_2026_zones.yaml`: arena inside size, start pose, and every tag's x, y, facing and height. In this file y points DOWN.

### Wheel encoders (8-20 min)

1. Wheels raised. Run **Wheel encoders**. Each wheel must count up.
2. When it asks, turn the front-left wheel **exactly 5 full turns** by hand. That sets `encoders.counts_per_rev`.
3. Leave `vo.use_for_odometry: true` for now. The tape drive below decides which source to use.

No encoder signal after 10 minutes? Stop trying (the motor board may have the old firmware without `ENC` lines) and go on with the camera: with no encoders at all,
6 of 6 Webots runs still dug within 0.22 m.

### 2 m tape drive (20-26 min)

Mark the start and keep 3 m clear ahead. Dashboard, **Tools** tab, **Pattern test**: pattern `straight`, size 2.0, speed 0.12, **Run**. When it stops, measure the
real distance with the tape. The result table has a line for `enc` (wheels) and `vo` (camera). Compare both with the tape.
(Do not read the "distance" lines in the odometry card: they cover only the last 10 seconds.)


- **Camera within 5 %:** keep `vo.use_for_odometry: true`, even if the wheels work too. On loose sand the wheels spin and count distance that was not driven;
  the camera is not fooled by that.
- **Camera worse, wheels work:** set `vo.use_for_odometry: false`, and `new wheel_radius_m = old x (tape / enc)`.
- **Camera worse, no wheels:** set `vo.scale: tape / vo`.

Save, restart, repeat once.

### The first cycle (30-40 min)

What should happen: it drives to the excavation point, moves forward 0.3 m, backs out, then drives to the dump point.
It cannot sit at the excavation any more: after 90 s near the point, or 60 s without getting closer, it goes to dump empty. A cycle is limited to 400 s.

| You see | Do |
|---|---|
| Position on the map is wrong before Start | A tag position or tag size is wrong. Fix it first, do not drive |
| Stops short of, or drives past, the excavation | Redo the tape drive |
| Error ellipse turns red | It no longer knows where it is: stop and redo the tape drive |
| "obstacle ahead" on clear ground | Depth floor is off: self-test **Depth camera floor calibration** (1 min, clear floor in front) |
| Drives at a wall | **Cut the power.** Check `walls:` and the arena size |

### Faster (52-60 min)

Only after a clean cycle. Set `approach.v_max_mps` **and** `robot.v_max_mps` to 0.20, step in front of the rover with a box: it must stop with room to spare.
Then 0.25. In the simulator, 3 cycles took about 370 s at 0.15 m/s and 260 s at 0.25.

## Skip these today

- Self-test **Pose filter calibration**: with the rover standing still it finds almost no scatter and sets the tag error to 1 cm, which is far too confident.
- YOLO, LiDAR and the arm: all off in the field settings.

## Use the built-in planner first, Nav2 second

The command above uses the built-in planner. It needs no ROS and has the fewest parts to fail. Try Nav2 only if a full cycle already works and time is left:

```bash
bash scripts/rover.sh up hw --nav explorer
```

## Take home

Copy `recordings/`, `logs/*_hardware.jsonl` and `config/user_overrides.yaml`, even from a bad run. Earlier field runs left no logs, so their failure could only be
reproduced in the simulator.

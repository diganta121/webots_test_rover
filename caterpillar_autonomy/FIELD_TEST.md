# Field test: the new navigation on the real rover (2026-12-24)

For a person who did not write the code. **UNVERIFIED** = never tried on the real rover (only in simulators). Today that is **everything on this page**
except the old `main_real.py` start (section 7). One person keeps a hand on the power cut-off the whole time. More detail: **FIELD_TEST_DETAILS.md**.

## 1. Before you touch anything
- **Wheels raised** (blocks under the frame), **arm unplugged**, **power cut-off within reach**, RealSense in a USB 3 port.
- Turn the RC transmitter on only to test the stop in section 6 (CH5 up = manual = the program sends zero).
- Write down the version you are leaving: `git log --oneline -1` (needed to go back, section 7).
- Settings file (once): `cd ~/webots_test_rover/caterpillar_autonomy && cp -n config/user_overrides.field.yaml config/user_overrides.yaml`.
- **An older settings file is NOT replaced by that command.** Look at the difference: `diff config/user_overrides.field.yaml config/user_overrides.yaml`. The lines
  `swap_sides`, `invert_turn`, `invert_forward` must be the ones you check next.
- **DIRECTION CHECK, before anything else drives. Wheels raised, hand on the power cut-off:** in the dashboard give a short forward, then a short left turn. Forward: all
  wheels roll forward. **Left turn: right wheels forward, left wheels backward.** On 2026-12-16 the rover turned the WRONG way in every turn (recording), and the settings
  of today flip the turn the same way; they are right because the motors were rewired after that day (owner 2026-12-25), but check all the same. Wrong: change `invert_turn` (or `invert_forward`), restart, check again.
  Without it the motors can run the wrong way round, and `rover.sh up hw` refuses to start.

- **Camera by tape** (entered from the owner's word on 2026-12-25: 0.60 m high, about 20 deg down; not measured by tape yet, run 'Depth camera floor calibration' first): lens height, forward distance from the middle of the wheelbase, sideways distance. Enter them under `realsense_mount:`
  in `config/user_overrides.yaml` (`z_m`, `x_m`, `y_m`), then `x_verified: true`. Until then obstacles count as 20 cm nearer (stops earlier). Delete old `camera.z_m` lines.

## 2. Build (after every `git pull` or checkout)
```bash
cd ~/webots_test_rover/caterpillar_autonomy
bash scripts/rover.sh check      # all lines PASS; fix FAIL lines first
bash scripts/rover.sh build      # takes minutes
```
An old build is **refused** on the real rover: the start names the changed files and tells you to type `cd ... && bash scripts/rover.sh build`. `--allow-stale` does not work on `up hw`.

## 3. Start
```bash
bash scripts/rover.sh up hw --nav explorer
```
Dashboard: http://127.0.0.1:8765. Nothing moves until you press **Start** there. Everything printed is also saved in `logs/ros_run/ros.log`.

**What must be visible before you press Start:**
1. The block `EXPLORER SETUP` in the terminal says `Nav2 : Smac 2D planner + Regulated Pure Pursuit`, `floor map : ... records and shows only`, and the sensors you want (section 5).
   If it says `EXPLORER CONFIG ERROR`, nothing was started: read the reason.
2. After about a minute `ros.log` has both class names (the wording around them is UNVERIFIED; the names are what counts):
   `grep -E "SmacPlanner2D|RegulatedPurePursuit" logs/ros_run/ros.log`. If you see `NavfnPlanner` or `DWBLocalPlanner` only: it is the old setup, stop.
3. Dashboard, Connections tab: motor board, IMU and camera connected, problems list empty. The **IMU** row shows roll and pitch that change when you tilt the rover.

## 4. The floor map (the ground map from the depth camera)
- **Default, safe: it only records and shows.** It cannot steer, slow or stop the rover.
- `bash scripts/rover.sh up hw --nav explorer --floor-map steer` lets it steer for **this run only** (nothing is saved). **Do not use it before the same run passed in Webots.**
  `--floor-map record` is the default written out. Steering needs the depth camera; without it the start refuses.

## 5. Sensors: three modes (set once in `config/user_overrides.yaml`, under `hardware:`)
| Mode | `depth: enabled:` | `features: lidar:` | Sees craters, slopes, low rocks |
|---|---|---|---|
| RealSense only (the settings file as shipped) | true | false | yes (depth camera) |
| LiDAR only | false | true | **NO** |
| both | true | true | yes |

**A 2D LiDAR alone cannot see craters, slopes or rocks lower than its beam.** Use LiDAR only on flat, clear ground and never near a crater. The LiDAR needs `stage` 5 or 6.
After a change read the `sensors :` line of `EXPLORER SETUP`. All three modes: UNVERIFIED on the rover.

## 6. How to stop (fastest first)
1. **Power switch / cut-off.** The surest.
2. **RC transmitter, CH5 above 1500** (switch up) = manual, the program sends zero.
3. **Dashboard E-STOP** button.
4. **Ctrl+C** in the terminal, or `bash scripts/rover.sh down` from a second terminal: stops the motors and every ROS program.
Test 2 and 3 once with the wheels raised, before the first Start.

## 7. Going back
- **To `main_real.py` (no ROS):** `bash scripts/rover.sh down`, then
  `export PYTHONPATH=$HOME/.local/share/caterpillar-pylib; python3 main_real.py --stage 6 --mode competition --camera-source realsense --depth --record`.
  Same settings file, same dashboard address.
- **To the old Nav2 setup (NavFn + DWB), same ROS start:** under `hardware:` in `config/user_overrides.yaml` add `explorer:` with `controller: dwb` below it (remove them to get Smac back).
  `EXPLORER SETUP` must then say `NavFn planner + DWB`.
- **To the previous code (git):** `git status --short` empty (else `git stash`), then `git checkout <version from section 1>` and `bash scripts/rover.sh build`
  (the start refuses to run until you do). `git checkout cb31bc3` is the older version that was tried. Settings and logs stay. Back to this version: `git checkout nav/realsense-explorer`.

## 8. Not tried on the rover (all UNVERIFIED)
Smac + Pure Pursuit on the real floor; the floor map (recording and steering); the three sensor modes; the build check on the rover; the `ros.log` wording.
Also unmeasured: camera height and angle, wheel encoders (`counts_per_rev` 4096 comes from the owner, not checked by driving a measured distance), real speed against commanded (2.3 x too fast on 2026-12-22): do the steps in FIELD_TEST_DETAILS.md first.
**Before the floor map may steer (`--floor-map steer`):** drive the rover slowly, with a hand on the power cut-off, at a real hole and at a low rock (5-10 cm). It must stop by itself both times. The safety stop and the route planner share the same rules for what is a hole or a rock, so one wrong rule would fool both. UNVERIFIED.

First run: `cycles_total: 1`, plenty of space, clear ground, no rocks you mind touching.

**Bring home:** `logs/` (ros.log, motor_lines.txt), `recordings/`, `config/user_overrides.yaml`, also after a bad run.

## 9. The rover does not drive like the simulator yet: what is off, and the order to switch it on

The simulator's trip counts were made with all of this ON and at 0.30 m/s. On the rover it is off, because nobody has tried it there. **All UNVERIFIED on the rover.**

| Setting (under `hardware:` in `config/user_overrides.yaml`) | Simulator | Rover now | What it does |
|---|---|---|---|
| `ekf.tag_heading.enabled` | on | off | the tags correct the heading together with the position. Webots, one run each: 3 trips on both courses with it, 1 and 2 without (a wall touched both times) |
| `odometry.fuse.steer` + `vo.use_for_odometry` | on | off | the camera corrects the wheel distance (slip) |
| `terrain.use.safety`, then `terrain.use.planner` | on | off | the floor map stops the rover / chooses the route. Now it only records |
| `explorer.ladder.stand.enabled` | on | off | notices that the rover pushes against a stone |
| `lanes.enabled` | on | off | prefers ground driven before. No time saved in Webots: last |
| `robot.v_max_mps` | 0.30 in the runs | 0.15 | at 0.2 m/s the simulator got only 2 trips into 600 s, so 0.15 is too slow for 3. Raise it LAST, in small steps |

Order, one supervised session, power cut-off in reach:

1. The DIRECTION CHECK of section 1. On 2026-12-16 the rover turned opposite to every command. **Until this is right nothing below means anything.**
2. One slow cycle with everything as it is, `--record`. Measure by tape where the rover really stands at the end and which way it points: the reference.
3. Switch on ONE row, from the top. The same cycle, the same measurement. Better or equal: keep it. Worse: off again, keep the recording.
4. Any wrong turn, any contact: stop, switch the last row off.

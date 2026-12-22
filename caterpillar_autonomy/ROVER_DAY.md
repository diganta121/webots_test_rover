# Wheels lifted + physical power cut-off within reach + E-STOP and RC CH5 tested


**Only one hour, zone mission (start -> excavation -> dump)? Use `FIELD_TEST.md`.**
## Rover day checklist (first run of the v8 / v9 code, 2026-12-07)

Everything below was tested only in the simulators and with fake boards; this is the first contact with hardware. Order matters: each step
relies on the ones before. Stop at the first step that fails and fix it on the laptop, never on the rover. Every step has **Run** (the
command), **Expect** (what it prints or shows) and **If not** (what to do). All commands run in PowerShell from `caterpillar_autonomy/` with the
venv active (`.\.venv\Scripts\Activate.ps1`).

What each tool does to the rover, so nothing surprises you:

| Command | Opens the boards? | Can it move the rover? |
|---------|-------------------|------------------------|
| `python tools/rover_preflight.py ...` | yes, unless `--no-probe`: opens each COM port (resets an ESP32) and writes only `HELLO,1` | **never**: no DRIVE / STOP / RC / actuator line is written; the tool refuses an identify line whose first word is not HELLO or IDENT? |
| `python main_real.py --stage 0 ...` | yes, the boards it finds (`HELLO,1`, then `STOP,n` heartbeats) | no (stage 0 = `motion` off). The RC receiver still drives the wheels in manual (CH5 > 1500): that is the firmware, not the stack |
| `python main_real.py --stage N` (N >= 1) | yes | only after you press **Start** in the dashboard (do not use `--autostart` today). CH5 > 1500 = manual always wins |

## 0. Before power
- [ ] **Checkpoint (the title of this page):** wheels raised, power cut-off within reach, E-STOP button on the dashboard tested, RC CH5 > 1500 = manual tested.
- [ ] `imu.vel_tau_s` back to the profile value (2.5) if you lowered it to 0.3 as a workaround: the pivot drift is fixed (27ff291).
- [ ] The saved stage: `config/user_overrides.yaml` can hold `stage: N` (the dashboard saves it) and `autonomy.mode`. **Always pass `--stage` and `--mode` explicitly today.**
      `--stage` beats the saved value since this version (before, `--stage 0` silently ran the saved stage 6); without the flag the preflight shows
      a WARN `stage ... comes from config/user_overrides.yaml`. `--mode` beats the saved mode too.
- [ ] **Run:** `python -m unittest tests.test_rover_preflight` -- **Expect:** `Ran 32 tests ... OK` (about 25 s). **If not:** do not trust the preflight; fix on the laptop.

## 0a. Preflight (read-only GO / NO-GO)
- [ ] Plug the boards in (USB), then **Run:** `python tools/rover_preflight.py --stage 1 --mode debug`
      (the same flags as `main_real.py`: add `--motor-port COM9 --lidar COM3` if you set ports by hand, `--camera-source realsense --depth` for the RealSense,
      `--verbose` for every CALIBRATE placeholder, `--no-probe` to list ports without opening any).
- **Expect:** a table, one line per check, `[OK  ] [WARN] [FAIL] [INFO] [YOU ]` (the `[YOU ]` line is this page's title, which the tool cannot test),
  ending in `RESULT: GO  (n warning(s), 0 failure(s))` and exit code 0 (`echo $LASTEXITCODE`). Time: about 3 s per baud tried per port, ports in parallel (a silent port costs up to about 9 s).
  Warnings you may accept on day one: `calibration` (the CALIBRATE placeholders still at their default), `features` (switched by `user_overrides.yaml`),
  `mechanism limits` (LIMITS_CONFIRMED false while the arm is unmeasured), `autonomy.mode` (only if you leave out `--mode debug`), `modules (optional)`.
- **If not:** `RESULT: NO-GO` lists every failure, each with a `->` line saying what to do (exit code 1). Typical: `motor board: not found` = cable / power / driver, close the dashboard or any serial monitor
  that holds the port (a port that "could not open" is held by another program), name the port with `--motor-port`; `camera source` = depth switched on with a webcam (`--camera-source realsense`);
  `config sanity` = a value outside `preflight.limits` in `config/robot.yaml` (this catches a repeat of the 0.80 m wheel radius typo). Do not start the rover on a NO-GO; rerun after every fix.
- Without any hardware the tool reports NO-GO (motor board, and the sensor board for IMU stages, not found): the expected answer on a laptop with nothing plugged in.
- GO means "the software side is consistent and the boards answer". It does not mean safe: the title of this page is yours to check.

## 0b. Dry run, stage 0 (nothing moves)
- [ ] **Run:** `python main_real.py --stage 0 --mode debug`
- **Expect:** a banner, then the lines the stack prints while it connects; the process then keeps running (the dashboard is serving):
  ```
  ==============================================================================
   CATERPILLAR ROVER  profile hardware
    mode      : debug  [DEBUG: a fault stops the rover and waits for you (recommended for first runs)]  (--mode)
    stage     : 0  (0 bench only (no motion))   NOTHING MOVES
    camera    : off (this stage has no camera)
    lidar     : off
    depth     : off   yolo: off   visual odometry: on|off
    token     : CATERPILLAR_TOKEN NOT set
    dashboard : http://127.0.0.1:8765  (bind 127.0.0.1)
    telemetry : off
    start     : the rover does not move until you press Start in the dashboard
    record    : no
    safety    : CH5 > 1500 = manual always wins. Wheels lifted + power cut-off within reach + E-STOP tested, before Start.
  ==============================================================================
  [main] stage 0, profile hardware, features {... 'motion': False ...}
  serial ports: [...]
  [warn] ...        (one line per board not found; with nothing plugged in: motor ESP32 and LiDAR/IMU ESP32)
  [dashboard] open  http://127.0.0.1:8765  in a browser
  ```
  In the dashboard (also `http://127.0.0.1:8765/api/state`): stage 0, mission STOPPED, command v = 0 / w = 0. Measured on the dev laptop with no boards: exactly this; the process stayed up and the command stayed 0.
  End it with **Ctrl+C** (the stack sends STOP, saves its state and exits). `lidar` / `visual odometry` show what `user_overrides.yaml` switched on.
- **If not:** `stage` is not 0 = the flag was left out; `start: --autostart: the mission begins IMMEDIATELY` = you passed `--autostart`: Ctrl+C and rerun without it; port 8765 busy = an earlier run is
  still alive (close that window; do not kill programs by name); a Python traceback = fix on the laptop.

## 1. Motor board (perfboard v2) -- `HARDWARE_V2.md`
- [ ] Flash `firmware/motor_esp32_v2` (arduino-esp32 core 3.x). Boot with the MDD10A connected: GPIO12 is a strapping pin; if the board
      does not boot, move RL DIR to another GPIO and change `DIR_PIN` in the sketch.
- [ ] **Run:** `python tools/rover_preflight.py --stage 1 --mode debug` -- **Expect:** `[OK  ] motor board  COMn: HELLO_ACK ESP32_ROVER at <baud> baud`.
      **If not:** unplug / replug, check the COM number in Device Manager, `--motor-port COMn`; still nothing = the board does not boot (strapping pin above).
- [ ] Each wheel alone at low duty: right direction (fix `INV` in the sketch or swap motor wires). Wheels raised.
- [ ] Self-test **Encoders** (wheels raised): sets `encoders.invert`, then `counts_per_rev` from five hand turns.
- [ ] Self-test **Motor mapping**, **Command watchdog**.
- **Run:** `python main_real.py --stage 1 --mode debug`, open http://127.0.0.1:8765, **Self-test** button in the header. **Expect:** each test ends with a measured value and a verdict.
  **If not:** the test says what it saw; fix the wiring or `hardware.invert_left / invert_right / swap_sides` on the laptop and rerun that test.

## 2. Sensors
- [ ] **Run:** `python tools/rover_preflight.py --stage 5 --mode debug` (add `--camera-source realsense --depth` if the RealSense is the camera). **Expect:** `sensor board` OK (`HELLO_ACK ESP32_SENSOR`),
      `realsense` OK with the device name. **If not:** USB 3 port / cable for the RealSense; the sensor board can also be reached with `--lidar tcp://192.168.4.1:8888`.
- [ ] Connections tab: motor, sensor board / RPLidar (`lidar.kind`, `lidar.mirror: true` for the RPLidar), RealSense; problems list empty.
- [ ] IMU self-tests in order: IMU stream, BNO055 / board, calibration, mounting, turn direction, gyro units, drift.
- [ ] Self-detection mask (rover still, nothing within 1.2 m): LiDAR + depth masks (self-test "Self-detection mask").
- [ ] Depth floor calibration on a flat floor; "Depth marker and field of view" with a tag in view (measure the printed tag first). "Quick check" re-verifies everything in seconds.
- [ ] Turn direction and size; camera focal length with the measured printed tag.
- **Expect:** every self-test shows its measured value and a verdict; accepted values are saved to `config/user_overrides.yaml` (the preflight then stops listing those CALIBRATE placeholders).
  **If not:** a failing test names the cause (wrong sign, wrong units, no motion); do not skip it, the next steps assume it.

## 3. Pattern test (Tools tab)
- [ ] `square`, 1 m, slow. It now refuses to start under manual / hold and pauses while safety holds; read the per-segment table.
- **Run:** `python main_real.py --stage 5 --mode debug`, Tools tab, Pattern test. **Expect:** four segments and a closure error per odometry source (you can enter the tape-measured end offset).
  **If not:** it refuses = CH5 is on manual or a hold is active (the header shows it); a large closure error = go back to the Turn direction / encoder self-tests.

## 4. Garage map -- `MAPPING.md`
- [ ] `world.kind: learned`, LiDAR + depth on. Drive slowly through the garage (Start with waypoints or RC in manual with mapping on), save.
- [ ] Restart, load the map, drive a route: nothing mapped may be touched. Then the same depth-only (the sim's "no path" fault is fixed by
      MAPFIX, `slam.loop_max_sigma_m`; check `slam` stats `loop_degenerate` in the log).
- **Run:** `python main_real.py --stage 5 --mode debug --depth --camera-source realsense --record`. **Expect:** the map grows in the Vision / SLAM tab and reloads after a restart.
  **If not:** a smeared map = LiDAR mirror / IMU yaw sign; fix on the laptop with the recorded run (`python main_replay.py`).

## 5. Mechanism / arm -- `ARM.md`
- [ ] Mechanism ESP32 v2: flash, servo angles measured one by one, then `LIMITS_CONFIRMED = true` and reflash.
- [ ] Current sensors: zero offset with motors off, mV/A from the datasheet, GPIO39 divider; check the Arm tab plot.
- [ ] Arm tab: link lengths / offsets measured, FK drawing matches the real arm, jog slowly, then `arm.enabled: true`.
- **Run:** `python tools/rover_preflight.py --stage 6 --mode debug`. **Expect:** `mechanism board` OK and `mechanism limits` OK (the board's ARM state is not LOCKED).
  **If not:** `LOCKED` = `LIMITS_CONFIRMED` is still false in the flashed firmware (the preflight reads the board's own ARM state when it streams one, else only the source file); the arm NACKs every action until then.

## 6. Missions in debug mode
- [ ] Stage by stage (1 -> 6) with `--record`. Every fault: note it, fix on the laptop.
- **Run:** `python main_real.py --stage N --mode debug --record` (N = 1 ... 6), press **Start** in the dashboard, hand on E-STOP. **Expect:** the banner says `mode: debug`; a fault stops the rover and waits
  for you (Retry in the header); recordings land in `recordings/`. **If not:** the rover moves without Start = E-STOP, cut the power, report it; never use `--autostart` today.

## 7. Competition mode
- [ ] `--mode competition`: provoke a blocked stand-off and a short link loss; recoveries are logged (cat `recovery`), the
      budget is 20 per run (`RECOVERY.md`). E-STOP never clears by itself.
- **Run:** `python main_real.py --stage 6 --mode competition --record` (the "COMPETITION mode" switch in the dashboard does the same live and persists to `user_overrides.yaml`; the flag only sets the start-up value and wins over the saved one).
  **Expect:** the banner says `mode: competition`; recovery rungs appear in the Log tab. **If not:** it keeps faulting instead of recovering = go back to step 6 and read the fault.

## 8. ROS stack, every option on except YOLO (2026-12-16)
Settings for this test are in the `hardware:` block of `config/user_overrides.yaml` (backup of the old file: `config/user_overrides.backup_2026-12-16.yaml`;
copy it back to undo; neither file is committed): YOLO off (too many false positives), depth, VO (used for odometry), SLAM, STVL, terrain map,
tag passes `vision.pass_mode: fallback` (one pass per frame, the extra passes on a miss: measured on this laptop at 1280x720, `all` = 69 ms per frame = ~14 fps,
`fallback` = 12 ms; at 640x480 31 / 8 ms) and the AI advisor (`ai.backend: ground_station`; the model runs in `ai_advisor_node`) on. Recovery mode as saved
(competition recommended). Camera frames to ROS: 30 fps (`ros.link.camera_hz`, was 15).

Before the first run:
- [ ] **RealSense on a USB 3 port (blue) with a USB 3 cable.** The 2026-12-14 log shows colour at 640x480: on USB 2 the D435i cannot give 1280x720 at 30 fps with depth.
  **Expect:** no "RealSense is on USB 2" line in the problems list; the health panel shows `usb` 3.x and `color_size` [1280, 720].
- [ ] Ollama answers from WSL: `wsl -d cac-jazzy -- curl -s -o /dev/null -w "%{http_code}" http://172.29.80.1:11434/api/tags` prints 200. **If not:** the Windows host IP changed after a reboot:
  `wsl -d cac-jazzy -- ip route` (the `default via` address) goes into `ai.ground_station.url`; Ollama must listen beyond 127.0.0.1 (`OLLAMA_HOST=0.0.0.0`).
- [ ] Optional, if tags blur while turning: `depth.realsense.color_exposure: 80` (8 ms, D435 RGB units of 100 us; CHECK the picture is not too dark, raise `color_gain` if it is), reconnect the camera.

Runs (one at a time, wheels lifted for the first, then on the floor; hand on E-STOP; each ends with Ctrl+C and `.\scripts\rover.ps1 down`):

| Run | Command | Watch |
|---|---|---|
| A native | `.\scripts\rover.ps1 up hw -Nav native -Ai ollama:qwen2.5vl:3b` | our A* + follower |
| B nav2 | `.\scripts\rover.ps1 up hw -Nav nav2 -Ai ollama:qwen2.5vl:3b` | Nav2 on our map |
| C explorer | `.\scripts\rover.ps1 up hw -Nav explorer -Ai ollama:qwen2.5vl:3b` | RTAB-Map + Nav2 |

In every run note: camera fps in the health panel (expect ~30, was 15), tags seen (Log tab, cat `vision`: "tag N seen at ..."), recoveries (cat `recovery`,
especially "reverse limit is used up ... driving forward" = the 2026-12-16 fix), "ai hints are arriving and accepted" in the ROS log, and the time the rover
stands still. Logs: `logs/<date>_stage6_hardware.jsonl` per run.
Run A only (our own navigator): blocked in front with no way around now shows the Behaviour node **ESCAPE** (cat `nav`: "escape: ... pivot 45 deg left
(freer side), then creep forward and replan; never reversing"). Expect pivots and short forward creeps, **no reversing**, then AVOID (a way opened) or
NO_PATH after 4 rungs (the recovery takes over). Switch it off with `lidar.escape.enabled: false` if it misbehaves. `terrain.steer` stays off for this test.

## Optional
- [ ] VLM hints from the laptop (`AI_LAN.md`, port 8771): marker task only.
- [ ] Ground station: rover `python main_real.py --telemetry --telemetry-host 0.0.0.0 --no-dashboard`, laptop `python ground_station.py --rover <rover-ip>:8770` (`GUI_SPLIT.md`). Set `CATERPILLAR_TOKEN` on both machines before binding 0.0.0.0 (AUTH; browser: open `/?token=...` once).
  The preflight warns when a listener is on the network without the token and never prints the token value.

## What stays unverified until the rover is on the table
- The preflight and the dry run were run on the dev laptop with no boards (NO-GO as expected; stage 0 stays at command 0) and in tests with fake boards. **Not yet seen with a real ESP32:** the real
  `HELLO_ACK` timing (the probe waits `preflight.probe_reset_wait_s` = 1.8 s after opening the port for the reset and `probe_reply_wait_s` = 1.0 s for the answer; raise them in `config/robot.yaml` if a board answers late),
  the RealSense query with a device plugged in, and whether the mechanism board streams its `ARM,...` state without being asked.
- Opening a COM port can reset the board (DTR): a motor board in RC manual mode stops for about a second. Another program holding the port makes the probe report "could not open".

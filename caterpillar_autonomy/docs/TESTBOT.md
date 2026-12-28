# The small test bot (30 x 15 x 10 cm, 5 cm wheels, 10 cm track)

Temporary bot for trying the software (owner 2026-12-26). Settings: `bots.testbot` in `config/robot.yaml`, on top of `profiles.hardware`. What you save in
the dashboard goes into the block `testbot:` of `config/user_overrides.yaml`, never into the rover's `hardware:`. Room: `config/arena_testbot.yaml`.

| Part | How | State 2026-12-28 |
|---|---|---|
| Motors | ESP32 (CP2102) with `firmware/motor_esp32_test`, 2 channels, no encoders | **over Wi-Fi**, `tcp://192.168.1.28:8888`; owner: it moves. Link-loss stop not tried with wheels |
| LiDAR + IMU | second ESP32 (CH340) with `firmware/lidar_imu_esp32`: Delta2C + BNO055 | **over USB**: 1716 points/s, IMU 50 Hz. Its Wi-Fi was too unsteady (pauses to 10 s) |
| FPV camera | USB grabber "USB Video" (MacroSilicon), found by name | calibrated; drops off the USB now and then, the app reopens it (not tried by unplugging) |

USB ports are found by themselves, whatever number they get. `/dev/ttyS0..31` do not exist on this laptop and are skipped (trying them took 91 s).

## Wi-Fi, firmware, camera calibration
- **Give a board its Wi-Fi** (USB, app stopped; 2.4 GHz only; the password is stored on the board, not in the repo):
  `python3 tools/esp_wifi.py motor /dev/ttyUSB0` or `... sensor /dev/ttyUSB1`. It prints the `motor_port` / `lidar_port` line for `testbot:` in
  `config/user_overrides.yaml`. `auto` = USB again. Addresses come from the router and can change.
- The motor board stops 300 ms after the last command. Over Wi-Fi at most `hardware.wifi_cmd_hz` (10) lines a second. Anyone on the network can drive it.
- **Flash:** the Arduino IDE's `arduino-cli`, `--fqbn esp32:esp32:esp32`; the sensor sketch needs "Adafruit BNO055". The IMU reads only zeros with a
  400 kHz I2C clock or `setExtCrystalUse(true)`.
- **Speed:** slider "Speed limit (m/s)" (0.08). The motors only move at a high PWM, so "Motor pulse pause" (0.3 s) is what really slows it.
- **Camera lens:** `config/camera_calibration_testbot.yaml` (rms 0.74 px, test bot only). Again:
  `python3 tools/calibrate_camera.py --camera 2 --width 1280 --height 720 --square-m 0.025 --out config/camera_calibration_testbot.yaml`
  with `docs/checkerboard_A4_9x6_25mm.pdf` printed at 100 %. The camera number can change. Do **Calibrate tags** again afterwards.

## Start
```
python3 tools/testbot_bench.py                       # 1. bench test: motor battery OFF or wheels in the air. Ends with ALL PASS
python3 main_real.py --bot testbot --mode debug      # 2. one program, page http://127.0.0.1:8765 (add --port 8766 beside a simulator run)
bash scripts/rover.sh up hw --bot testbot            # 3. the same with ROS 2 + Nav2
bash scripts/rover.sh calibrate --bot testbot        # self-tests that move it
```
`Start` runs the zone mission of the course below. The page can also drive it by hand.
`Start` does nothing while the E-STOP is on: press Clear first.

## First time with the battery, in this order
1. Wheels in the air. Drive forward, back, left, right on the page. Wrong way: `invert_left`, `invert_right`, `invert_turn` or `swap_sides` on the page.
2. Turn it left by hand: the heading on the page must go UP. Hold something 0.5 m in front, then left: it must show up there. Wrong: self-test "LiDAR axes"
   (`lidar.mirror`, `lidar.yaw_deg`).
3. Floor, 1 m free all round. Smallest PWM that moves it -> `hardware.pwm_min`. Drive 1 m by tape -> `full_pwm_speed_mps`. Turn 360 deg -> track width.
4. Only then `Start`.

## Course rules in the program (2026-12-27, UNVERIFIED on the bot)
- It stands until two tags agree with `config/arena_testbot.yaml` (5 cm, 25 deg). The message names measured and file distances.
- At the start it turns until **one picture shows two tags**, stops, and takes its position from that picture (no encoders: it slides unnoticed while
  turning, and sightings from different moments do not fit together).
- The course plus 0.3 m is a fence. Believed outside: stop, look for the tags, drive back.
- **Calibrate tags** (dashboard, mission stopped): tape tag 0 (x, y, facing) into the arena file. Press it, then hold the bot still where it sees tag 0
  with tag 1, then where it sees tag 0 with tag 2 (30 frames each; carry it between the spots). Tape one distance, then **Save**: it writes the arena
  file and sets "Flip vertical".
- First moves: `python3 tools/testbot_move.py --raised`, then `--floor`.

## What it cannot do
- The LiDAR sees one flat slice. Anything lower, holes and steps are invisible to it: flat floor only, someone beside it.
- No encoders, no tags: the position comes from matching the LiDAR to the room. A large empty room or a long smooth corridor makes it guess.
- Walls are used here (`competition.no_walls: false`), only for this bot. The rover keeps the rule.
- Guessed: place and angles of LiDAR and camera, camera field of view, PWM values, speed.

## Course in the room (scaled competition, `config/arena_testbot.yaml`)
The tag rows are the first tape plan; the places in use are those **Calibrate tags** wrote into the arena file.
Measured from the start corner; x = towards excavation, y = towards dump. Free floor needed: about 3.5 x 2.5 m.

| Thing | x, y (m) | Faces |
|---|---|---|
| Start zone 1 x 1 m, bot in its middle | 0.5, 0.5 | any |
| Tag 0 | 0.05, 0.25 | excavation |
| Tag 1 | 0.05, 0.75 | excavation |
| Tag 2 | 0.60, 0.05 | dump |
| Excavation point | 3.0, 0.5 | |
| Dump point (2 m in front of tag 2) | 0.6, 2.05 | |

Tags: tag36h11, black square 18 cm (else edit `size_m` and `vision.tag_size_m`), centre 12 cm above the floor, upright.

# One hour with the rover (2026-12-23)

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

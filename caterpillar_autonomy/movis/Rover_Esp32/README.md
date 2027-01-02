# Rover_Esp32: firmware for the two ESP32 boards

Both boards plug into the Jetson by USB and talk to it in plain text lines (115200 baud, each line ends in `\n`).

| Folder | Board | Does |
|---|---|---|
| `ESP32_1_Drive/` | ESP32 #1 (38-pin) | 4 drive motors, 4 wheel encoders (hardware PCNT), FlySky receiver |
| `ESP32_2_Sensors_Servos/` | ESP32 #2 (30-pin) | 4-joint arm + 1 spare servo, 3 current sensors, 1 voltage sensor |
| `ESP32_2_Base_Servo_Test/` | ESP32 #2 (30-pin) | Bench test: base (yaw) servo only, GPIO26; flash `ESP32_2_Sensors_Servos` again afterwards |
| `ESP32_2_Servos_Only/` | ESP32 #2 (30-pin) | 4 arm servos + gate (GPIO27); voltage (GPIO39) shown only; current sensors ignored: **no overload protection** |
| `Motor_controller.ino`, `to_test_encoders/` | | Older firmware, kept for reference. **Different encoder and iBUS pins from the current wiring: do not flash these on the current rover.** |

Wiring sources: `ESP32_Robot_Wiring_Connections.pdf` and `ESP32_Second_Board_Sensor_and_Servo_Connections.pdf`.

> **Status: compiled, not yet run on hardware.** Both sketches build for *ESP32 Dev Module* (Arduino-ESP32 3.2.0). Nothing here has been run on the real rover yet. Follow the bring-up steps below with the wheels off the ground, the servos unloaded and a hand on the E-stop.

---

## Flashing (Arduino IDE)

1. Install the **esp32** board package (Arduino-ESP32 2.x or 3.x both work).
2. Open the `.ino` file of the board you are flashing. The folder name and the file name must match, so keep them as they are.
3. Board: **ESP32 Dev Module**. Pick the port and click Upload. No extra libraries are needed.
4. If upload fails, hold the board's **BOOT** button while it says "Connecting...".

Tell the two boards apart from the Jetson with `python3 Rover_Jetson/esp32_selftest.py probe`. It prints `HELLO_ACK,1,ESP32_ROVER,1` for #1 and `HELLO_ACK,1,ESP32_MECHANISM,2` for #2. Use the stable names in `/dev/serial/by-id/` rather than `/dev/ttyUSB0`, which can swap on reboot. The ROS bridges in `ros2_ws/src/rover_control` do this by themselves (`port:=auto`).

---

## ESP32 #1: drive board (`ESP32_1_Drive`)

Order everywhere is **FL, FR, RL, RR**.

| Wheel | Motor PWM | Motor DIR | Encoder A / B |
|---|---|---|---|
| FL | GPIO 5 | GPIO 17 | 13 / 14 |
| FR | GPIO 4 | GPIO 16 | 27 / 26 |
| RL | GPIO 18 | GPIO 12 | 25 / 23 |
| RR | GPIO 21 | GPIO 22 | 33 / 32 |

FlySky iBUS signal: **GPIO 19**. Left motors (FL, RL) are on driver 1 and right motors (FR, RR) on driver 2. Encoders must be 3.3 V logic. GPIO 12 (RL DIR) is a boot strapping pin and must be LOW at reset.

| Jetson sends | Board replies |
|---|---|
| `HELLO,1` | `HELLO_ACK,1,ESP32_ROVER,1` |
| `DRIVE,seq,left,right` (each -255..255) | `ACK,DRIVE,seq,left,right`, or `ERR,DRIVE_RANGE` / `DRIVE_PARSE` / `DRIVE_FORMAT`. Send at least 4 times a second |
| `STOP,seq` | `ACK,STOP,seq` |
| `PING,seq` | `PONG,seq` |
| `ENC?` | one `ENC` line now |
| `ENCRATE,hz` (0 = off, max 200) | `ACK,ENCRATE,hz` or `ERR,ENCRATE_RANGE` |
| `CAPS?` | `CAPS,hw=v2,enc=1,enc_hz=50,pcnt=4` (`enc=0` means the encoders failed to start) |

The board sends by itself:

| Line | Rate | Meaning |
|---|---|---|
| `ENC,ts_ms,fl,fr,rl,rr` | 50 Hz | Signed x4 quadrature counts since power-up (they cannot be zeroed on the board; the ROS bridge subtracts an offset) |
| `RC,ch5,left,right` | 20 Hz | Receiver switch and stick mix (`RC,0,0,0` if no receiver) |
| `ERR,ENC_INIT` | boot | Encoder hardware failed to start; the motors still work |

**Who controls the motors**, highest first: the RC sticks (receiver valid and CH5 above 1500), then `DRIVE` from the Jetson. With no `DRIVE` in the last 300 ms, all motors stop. `STOP` is always accepted. There is no per-wheel test command any more: use `esp32_selftest.py drive PORT 60 0` (left side only) and `drive PORT 0 60` (right side only).

---

## ESP32 #2: arm and sensors (`ESP32_2_Sensors_Servos`)

| Item | GPIO |
|---|---|
| Current sensors: left drive, right drive, total | 34, 35, 36 |
| Voltage sensor | 39 |
| Servo signal wires: yaw / shoulder / elbow / scoop / spare | 26 / 25 / 14 / 13 / 27 |

| Jetson sends | Board replies |
|---|---|
| `HELLO,1` | `HELLO_ACK,1,ESP32_MECHANISM,2` |
| `PING,seq` | `PONG,seq` |
| `JOINTS,seq,a1,a2,a3,a4,a5` (angles in **tenths of a degree**, 0..2700 for the four 270-degree arm servos, 0..1800 for the spare) | nothing, or `NACKJ,seq,LIMITS_NOT_CONFIRMED` / `FORMAT` / `BAD_ANGLE` |
| `SPEED,seq,dps_x10` (slew limit, clamped 5..120 deg/s) | nothing |
| `HOLD,seq` (freeze where the servos are) | nothing |
| `RELAX,seq` (stop driving the servos: the arm goes limp) | nothing |
| `ACTION,seq,ARM_DOWN\|ARM_UP\|DUMP` (older hosts) | `ACK,ACTION,seq` then `DONE,seq,NAME` or `NACK,seq,CODE` |
| `ABORT,seq` | `ACK,ABORT,seq` |

`JOINTS`, `SPEED`, `HOLD` and `RELAX` share one sequence number. A number not larger than the last accepted one is **silently ignored**. The board reports the last accepted number as the first field of every `ARM` line, and the ROS bridge continues from it.

The board sends by itself:

| Line | Rate | Meaning |
|---|---|---|
| `CUR,ts_ms,left_mA,right_mA,total_mA,mV` | 50 Hz | Drive currents, total current and supply voltage (already scaled) |
| `ARM,jseq,state,a1..a5` | 20 Hz | Last accepted sequence number, state (`LOCKED IDLE MOVING HOLD RELAXED`) and the angles being sent, tenths of a degree |
| `OVL,reason,arm_mA` | on event | The board's own over-current stop; it holds the servos |

### Servo safety rules built into the firmware

- **`LIMITS_CONFIRMED` is `true` in the sketch**, so the arm moves when the host asks. Set it to `false` and flash to lock the arm: every `JOINTS` is then answered `NACKJ,seq,LIMITS_NOT_CONFIRMED` and the state stays `LOCKED`. The tables below are still defaults, not measurements.
- **On the first `JOINTS` the servos attach and are written to the sketch's `HOME_DEG` pose immediately** (not slewed), so put the arm at that pose first.
- Angles are clamped to each servo's `MIN_DEG`/`MAX_DEG` and slewed at 40 deg/s by default (`SPEED` changes it, never above 120).
- Arm current (total - left - right) above `HARD_MA` for `HARD_MS` makes the board hold the servos and send `OVL`.
- **There is no host watchdog on this board:** if the Jetson stops talking, the arm simply keeps holding its last target.
- None of this is an emergency stop: the physical E-stop must cut the servo supply. Power the servos from their own 5-6 V supply with a common ground.

### Things you must still set in `ESP32_2_Sensors_Servos.ino`

| Constant | Now | Why it needs checking |
|---|---|---|
| `MIN_DEG`, `MAX_DEG`, `HOME_DEG` | yaw 45..225, shoulder 16..180, elbow 30..260, scoop 40..250, spare 0..180 / home 154.2, 21.5, 260, 211.1, 90 | As measured on the arm (yaw centre 135 = straight ahead; shoulder 16 = forward, 180 = backward, centre 135; elbow 260 = forward, 30 = backward, centre 200; scoop 250 = forward, 40 = back, centre 135). Home = the folded pose (`Arm_GUI/motions/Home Position.csv`). `ros2_ws/src/rover_control/config/rover.yaml` and `Arm_GUI/arm_config.json` must carry the same numbers (unit tests check this) |
| `SERVO_RANGE_DEG` | 270, 270, 270, 270, 180 | Angle that `US_MAX` corresponds to. The arm servos are 270-degree servos |
| `US_MIN`, `US_MAX` | 500 / 2500 for all | Pulse widths at 0 and at `SERVO_RANGE_DEG` (270 deg for the arm). **Assumed, not checked**: if your servos use another pulse range the angles will be off by a constant factor |
| `ZERO_MV`, `MV_PER_A` | 1650 mV, 100 mV/A | Guesses (ACS712-20A-like). Take them from the sensor's datasheet and confirm with a known load |
| `V_DIVIDER` | 3.2 | Confirm with a multimeter on the battery |
| `HARD_MA` | 4500 | Last-line arm current limit |
| `LIMITS_CONFIRMED` | `true` | Arm can be driven. Set `false` to lock it (e.g. while the rows above are unverified) |

Each sensor output must stay inside 0 to 3.3 V, or it can damage the ESP32.

---

## Bring-up checklist

Do these in order. **Wheels off the ground** for everything on ESP32 #1.

1. **Power and ground.** The ESP32, both motor-driver logic grounds, every encoder and the receiver share one ground. If the two ESP32 boards are linked with a 5V wire while both are on USB, remove it and keep only GND.
2. **Flash and identify.** `python3 Rover_Jetson/esp32_selftest.py probe` should list one `ESP32_ROVER` and one `ESP32_MECHANISM`. The drive board's `CAPS` line must say `enc=1`.
3. **Each side, one at a time** (low PWM):
   ```bash
   python3 Rover_Jetson/esp32_selftest.py drive /dev/serial/by-id/<drive-board> 60 0    # FL and RL
   python3 Rover_Jetson/esp32_selftest.py drive /dev/serial/by-id/<drive-board> 0 60    # FR and RR
   ```
   Each run reports which encoders counted and whether they counted up for a forward command.
4. **Fix directions.** A wheel that spins backwards: set its `INV[i]` to `true` (or swap its two motor wires). An encoder that counts down while the wheel goes forward: set its `ENC_INV[i]` to `true`. Since 2026-12-23 the sketch sets `INV = {true, true, true, false}` and `ENC_INV = {true, true, false, true}` (FL, FR, RL, RR) for the current wiring, so RC and the Jetson agree: positive is forward and the counts go up going forward. The Jetson side must therefore NOT invert anything: `invert_left` / `invert_right` / `swap_sides` false and `encoder_signs` [1, 1, 1, 1] (the defaults). Re-check with step 3 after any re-wiring.
5. **Drive from the keyboard:** `python3 Rover_Jetson/rover_keyboard_bridge.py --port /dev/serial/by-id/<drive-board>` (it accepts the new board's `ACK,DRIVE` as telemetry).
6. **Sensors:** `python3 Rover_Jetson/esp32_selftest.py monitor /dev/serial/by-id/<mechanism-board>` and compare `CUR` with a multimeter and a clamp meter.
7. **Servos, one at a time, mechanism unloaded and at its HOME pose.** Then:
   ```bash
   python3 Rover_Jetson/esp32_selftest.py servo /dev/serial/by-id/<mechanism-board> 1 100 --confirm-home
   ```
8. **Receiver (if fitted):** switch CH5 high and check that the sticks override the Jetson, then switch it off the transmitter and check that the motors stop.

---

## Not done yet

- **Neither sketch has been flashed or run on hardware.** Both compile for *ESP32 Dev Module* (Arduino-ESP32 3.2.0).
- **ROS nodes have not run on real ROS yet.** `ros2_ws/src/rover_control` (`drive_bridge`, `mechanism_bridge`, GUI) was tested with a Python model of both boards and stand-in ROS classes only.
- **Calibration numbers above are defaults**, not measurements.

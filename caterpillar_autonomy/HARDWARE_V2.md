# Hardware v2 (perfboard) and the Jetson sensors

Status: written and tested against fakes only. Nothing here has been flashed, wired or run on the rover.

## 1. Motor ESP32 v2 (`firmware/motor_esp32_v2/motor_esp32_v2.ino`)

38-pin ESP32 DevKit, two Cytron MDD10A (PWM + DIR). Order everywhere: FL, FR, RL, RR. The v1 sketch is untouched.

| Wheel | Driver / channel | PWM | DIR | Encoder A | Encoder B |
|-------|------------------|-----|-----|-----------|-----------|
| FL | 1 (left) M1  | GPIO5  | GPIO17 | 13 | 14 |
| FR | 2 (right) M1 | GPIO4  | GPIO16 | 27 | 26 |
| RL | 1 (left) M2  | GPIO18 | GPIO12 | 25 | 23 |
| RR | 2 (right) M2 | GPIO21 | GPIO22 | 33 | 32 |

iBUS receiver: GPIO19 (UART2 RX), 115200 8N1. USB serial 115200.

Warnings
* GPIO12 (RL DIR) is a strapping pin: HIGH at reset selects 1.8 V flash and the board will not boot. GPIO5 (FL PWM) is also sampled at boot. Do not let the MDD10A input or a pull-up hold GPIO12 high during reset.
* Encoders must be 3.3 V logic. A 5 V encoder needs a level shifter or divider; 5 V on a GPIO damages the ESP32. The sketch enables the internal pull-ups (`ENC_PULLUP`).
* GPIO13/14/25/26/27/32/33/23 are free of boot constraints; 32/33 are input-capable, fine for encoders.

### Protocol
Unchanged: `HELLO,1` -> `HELLO_ACK,1,ESP32_ROVER,1`, `DRIVE,seq,l,r`, `STOP,seq`, `PING,seq`, `RC,ch5,l,r` every 50 ms, CH5 > 1500 = manual, 300 ms host deadman, iBUS parsing.
New (owner request):
* `ENC,ts_ms,fl,fr,rl,rr`: cumulative signed x4 counts since boot (forward positive after the firmware `ENC_INV`), 50 Hz by default, one line on `ENC?`.
* `ENCRATE,hz` -> `ACK,ENCRATE,hz` (0 = off, max 200; `ERR,ENCRATE_RANGE`). The host sends it when the encoders feature is on (stage 3+) and `encoders.rate_hz` > 0. A v1 board answers `ERR,UNKNOWN_COMMAND`, which the host swallows.
* `CAPS?` -> `CAPS,hw=v2,enc=1,enc_hz=50,pcnt=4`.
TX is skipped when the USB buffer is full, so a host that stopped reading cannot freeze the deadman.

### PCNT notes
New driver (`driver/pulse_cnt.h`, arduino-esp32 3.x; the sketch refuses to compile on 2.x). One unit per wheel, two channels per unit (edge on A with level B, edge on B with level A) = x4 decoding. Hardware range +-30000, extended to 32 bit by `accum_count`. Glitch filter 1 us (`ENC_GLITCH_NS`; raise it if a noisy wire counts ghosts, max 12.75 us). Counts per wheel turn = 4 x pulses per motor rev x gear ratio; find it with the self-test.
Compile result: `arduino-cli compile --fqbn esp32:esp32:esp32 firmware/motor_esp32_v2` with esp32 core 3.3.10: OK, 321803 bytes (24 % of flash), 22424 bytes RAM. Not flashed.

### Host side
* `config/robot.yaml` `encoders:` `counts_per_rev` (CALIBRATE, null = no wheel angles), `invert` per wheel, `rate_hz`, `max_age_s`, `source` (motor | sensor | auto).
* Stale feed (no ENC for `max_age_s`): no wheel angles, the command model carries the motion, one event "encoder feed stale". Back again: one event.
* `EncoderHealth` per-wheel checks: a wheel that counts < 15 % of its side partner is "dead", a wheel counting against its partner (and against the command) is "wrong sign". It is left out, its partner carries the side, state DEGRADED with the wheel named.
* Self-test step "Encoders" (wheels raised): fixes `encoders.invert`, names dead / cross-wired wheels, optionally measures `counts_per_rev` from five hand turns of the front-left wheel.
* Fixed (401274e, 2026-12-06): the `hardware` profile had `robot.wheel_radius_m: 0.80`, now 0.08 (160 mm wheels). Odometry from encoders scales with it: measure the real wheel and check distances with the pattern test.

### First power-on checklist
1. Wheels lifted, power cut-off in reach, lowest speed, E-STOP and CH5 working (CLAUDE.md gate 1).
2. Before connecting motors: flash, open the serial monitor, send `HELLO,1`, `CAPS?`, `ENC?`; expect enc=1. Spin each wheel by hand: its count rises when turned forward.
3. Check GPIO12 low at reset (board boots reliably over 10 resets with the MDD10A connected).
4. Connections tab: motor found, `ENC` rate about 50 Hz.
5. Self-test: Motor mapping, then Encoders. Save `encoders.invert` and `encoders.counts_per_rev`.
6. Set `encoders.counts_per_rev`, then stage 3 and check the dashboard for "encoder feed" events with the wheels free.

## 2. RPLidar instead of the Delta2C (`lidar.kind: rplidar`)
`autonomy/rplidar.py`, pyserial only. Set `lidar.kind: rplidar`, `hardware.lidar_port` (a device path such as `/dev/ttyUSB0`, or auto = probe free ports with GET_INFO), and `rplidar:` `baud` (A1/A2M8 115200, A3/S1 256000, C1 460800), `motor` (dtr for the A1 adapter, cmd for A2/A3/S1, none for C1). Angles run clockwise: `lidar.mirror: true`; set `lidar.x_m/y_m/yaw_deg` for the mount. Back to the Delta2C: `lidar.kind: delta2c`. Standard scan is decoded per the published protocol; `mode: express` is unverified against a real unit. Ranges: set `lidar.max_range_m` and `slam.max_match_range_m` to the RPLidar model (the hardware profile has the Delta2C 4 m cap).

## 3. BNO085 on the Jetson I2C (`imu.source: bno085`)
`autonomy/bno085.py`. `pip install adafruit-circuitpython-bno08x adafruit-blinka`, enable I2C on the 40-pin header (pins 3 SDA / 5 SCL, 3.3 V, GND; address 0x4A, or 0x4B with the address pin high; `bno085.i2c_address`). Set `imu.source: bno085`. Game rotation vector only: no magnetometer. If the library, bus or chip is missing, the IMU stays off and the problems list says why. Back to the ESP32 BNO055: `imu.source: bno055`.
The BNO085 reports one accuracy value, used for sys / gyro / accel (`imu.min_gyro_cal` applies; mag = 0). The BNO055 calibration self-steps (IMU_CAL, IMU_SAVE) do not apply. I2C polling rate through Blinka is untested: the dashboard health shows the real rate (`bno085.rate_hz` is only the target). Run the IMU mount calibration again: the mount matrix of the BNO055 does not carry over.

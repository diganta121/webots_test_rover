# ESP32 integration — v2 firmware

## Controller options

- **Separate layout:** motor ESP32 plus mechanism ESP32.
- **Integrated layout:** motor sketch can optionally advertise and execute the mechanism servo protocol from the same ESP32. It is compiled off by default.

The laptop runs Python navigation/mission logic. ESP32 handles PWM, receiver mode priority, watchdog, and servo movement. The ESP32 does not run EKF/SLAM/path planning.

## Motor pins (retained mapping)

| Wheel | PWM | DIR |
|---|---:|---:|
| Front left | GPIO 5 | GPIO 17 |
| Front right | GPIO 16 | GPIO 4 |
| Rear left | GPIO 18 | GPIO 12 |
| Rear right | GPIO 21 | GPIO 22 |
| iBUS RX | — | GPIO 13 |

**GPIO12 warning:** GPIO12 is an ESP32 strapping pin. A high level during reset can select an incompatible flash voltage and prevent boot. Confirm driver input bias during reset. If uncertain, move rear-left DIR to a non-strapping GPIO and update both firmware and wiring. GPIO4 is not the relevant strap concern here. GPIO5 also has strapping behavior; confirm startup levels.

PWM is 20 kHz, 8-bit. `USE_ENCODERS` remains false because no physical encoder pin/CPR contract is available. Do not enable encoders by editing a boolean alone.

## CH5 mode switch (v2)

The new firmware defines a three-position CH5 mode switch:

| CH5 pulse | Mode | Result |
|---|---|---|
| `<=1300` | STOP | All motor outputs zero |
| `1301..1699` | MANUAL | CH1 steering and CH2 throttle drive locally |
| `>=1700` | AUTO | Laptop DRIVE accepted while host watchdog is healthy |
| iBUS invalid/lost | FAILSAFE_STOP | Outputs zero; never fall through to autonomy |

These are example thresholds. Read actual channel values from your transmitter, confirm each detent, then set `CH5_STOP_MAX` / `CH5_AUTO_MIN` in the sketch and `hardware.ch5.stop_max` / `auto_min` in `config/robot.yaml`. Firmware and config must match. Do not assume transmitter channel values.

CH6 is reported in telemetry but is not assigned a dangerous automatic action. CH7 rising edge in CH5 STOP starts a 4-motor test: front-right, rear-right, front-left, rear-left, 2 s each; low PWM is configurable. Hold wheels off the ground and re-arm CH7 by returning it low.

## Host protocol

Laptop to motor board:

```text
HELLO,1\n
PING,seq\n
DRIVE,seq,left_pwm,right_pwm\n    # signed -255..255
STOP,seq\n
```

Motor board replies:

```text
HELLO_ACK,1,ESP32_ROVER,2\n
PONG,seq\n
RC,mode,ch5,steer,throttle,rc_left,rc_right,ch6,ch7\n
```

`mode` is `STOP`, `MANUAL`, `AUTO`, or `FAILSAFE_STOP`. The Python runtime accepts v2 telemetry only. Archived firmware v1's `RC,ch5,left,right` message is marked unsafe because its CH5 interpretation differs and no receiver-loss stop is guaranteed.

The host watchdog is 350 ms by default. The Python loop refreshes commands at camera rate. Test unplugging/closing the host while wheels are raised and measure actual stop latency. The physical emergency stop remains mandatory.

## Mechanism protocol

Laptop to mechanism board:

```text
HELLO,1\n
ACTION,seq,ARM_DOWN\n
ACTION,seq,ARM_UP\n
ACTION,seq,DUMP\n
SERVO,seq,ARM|DUMP,angle_deg,slew_deg_s,dwell_ms\n
CANCEL,seq\n
```

Replies:

```text
HELLO_ACK,1,ESP32_MECHANISM,2
ACK,seq,name
DONE,seq,name
NACK,seq,reason
ERR,seq,reason
```

`SERVO` is used for configurable target angle, slew and dwell. The Python sequencer combines servo steps with bounded chassis drive/wait steps. It stops before each servo operation and continually refreshes the motor watchdog during a drive pulse.

## Servo warnings

- `GPIO25` arm / `GPIO26` dump are placeholders inherited from the previous sketch; confirm wiring.
- Servo angular values in the YAML example are placeholders and must be calibrated against mechanical hard stops.
- `MECHANISM_ENABLED` is false by default in the separate mechanism firmware. Set true only after confirming pins, endpoints and electrical supply.
- For integrated mode, set `INTEGRATED_MECHANISM 1` and `MECH_ENABLED true` in the motor firmware after hardware verification. Keep the mechanism power supply independent and regulated, with common ground.
- No physical feedback is currently read. `DONE` means the servo reached its commanded angle according to the timed software model, not that the linkage was mechanically verified. Add limit/position feedback for a production system.

## Integrated vs separate discovery

A separate mechanism board announces `ESP32_MECHANISM`. An integrated motor board with `INTEGRATED_MECHANISM=1` announces both `ESP32_ROVER` and `ESP32_MECHANISM` on the same serial port. Python's `DeviceManager` allows both roles to share one serial handle and routes telemetry/action replies once.

## Bring-up

1. Flash v2 motor firmware; keep wheels raised and motor power isolated during initial protocol test.
2. Open a serial monitor at 115200 only for inspection. Close it before running Python; a COM port cannot normally be shared by Arduino Serial Monitor and Python.
3. Confirm `HELLO_ACK,...,ESP32_ROVER,2` and fresh `RC` telemetry.
4. Confirm STOP/MANUAL/AUTO CH5 states using measured transmitter channel values.
5. Confirm iBUS loss and host loss both stop the outputs.
6. Test each wheel at low PWM, confirm direction, then calibrate command-to-speed on the real surface.
7. Flash mechanism firmware separately (or enable integrated option) only after servo wiring/supply/endpoints are checked.

## LiDAR + IMU stream

The LiDAR ESP32 original point records remain unchanged. IMU helper `firmware/lidar_imu_esp32/IMURecordEmitter.h` emits:

```text
IMU,timestamp_us,qw,qx,qy,qz,sys,gyro,accel,mag
```

The four final fields are BNO055 calibration levels, not motion vectors. The helper uses the same MCU's `micros()` and emits at 50 Hz. Merge it into the same LiDAR ESP32 sketch that emits the point records; call `imuRecordBegin()` in setup and `imuRecordService()` in the main loop. Validate the BNO055 operating mode and quaternion frame. `IMUPLUS` is suggested to avoid magnetometer-based heading; verify actual heading stability with motors energized.

The original LiDAR record syntax was not included in the files supplied for this build. Python stores/forwards non-IMU raw lines; it deliberately does not decode them as points until the actual grammar is supplied and configured. Measure the UART load from a captured log before increasing output rate.

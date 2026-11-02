# ESP32 integration — two-controller layout

## Hardware split

**ESP32 #1 — drivetrain**
- Four Cytron MDD10A PWM/DIR channels.
- Optional wheel encoders (disabled for now).
- FlySky FS-iA10B iBUS receiver on GPIO13.
- Accepts laptop differential-drive commands.
- Enforces CH5 > 1500 manual priority locally.

**ESP32 #2 — mechanisms**
- One arm/lift servo (bulldozer-style 1-DOF).
- One dump servo.
- Does not control chassis motors.
- Receives ARM_DOWN, ARM_UP and DUMP commands from laptop.

The laptop is the mission coordinator. For excavation it sends ARM_DOWN to ESP32 #2, waits for DONE, moves the chassis 0.30 m through ESP32 #1, stops, sends ARM_UP and waits for DONE. For dumping, it sends DUMP to ESP32 #2 and waits for completion.

## Drivetrain pin map

| Wheel | PWM | DIR |
|---|---:|---:|
| Front left | GPIO 5 | GPIO 17 |
| Front right | GPIO 16 | GPIO 4 |
| Rear left | GPIO 18 | GPIO 12 |
| Rear right | GPIO 21 | GPIO 22 |
| FlySky iBUS RX | GPIO 13 | — |

The included motor firmware uses this exact mapping.

## Encoder switch and open-loop travel estimate

`USE_ENCODERS` in `firmware/motor_esp32/motor_esp32.ino` is `false`.
`physical_drive.encoder_enabled` in `config/robot.yaml` is also `false`.

No encoder pins, CPR, quadrature mode or wheel-side encoder scale have been assumed. When encoders are installed, define those details before enabling closed-loop odometry.

For now the 30 cm excavation advance is timed using:

- Wheel diameter: 0.160 m
- Maximum wheel speed: 50 RPM
- Wheel circumference: pi * 0.160 = 0.50265 m
- Estimated maximum linear speed: 0.50265 * 50 / 60 = 0.4189 m/s

At the configured command fraction 0.35 and load calibration 0.75:
- Estimated speed = 0.4189 * 0.35 * 0.75 = 0.10996 m/s
- 0.30 m travel time = 0.30 / 0.10996 = about 2.73 s

This is an approximation. PWM duty is not guaranteed to map linearly to RPM, and floor friction, battery voltage, load, tyre compression and motor mismatch affect travel. Calibrate `open_loop_rpm_calibration` on the actual field at low speed. Do not treat timed travel as precision positioning.

## Motor ESP32 protocol

Laptop sends:
- `HELLO,1`
- `DRIVE,seq,left_pwm,right_pwm` where each PWM is -255..255
- `STOP,seq`
- `PING,seq`

Motor ESP32 replies:
- `HELLO_ACK,1,ESP32_ROVER,1`
- `RC,ch5,left_pwm,right_pwm`

When a receiver is present and CH5 > 1500, the motor ESP32 drives from FlySky locally. When CH5 <= 1500, laptop commands are accepted. When no valid receiver frames are present, laptop autonomy is accepted. If laptop drive commands stop arriving for 300 ms, motors stop.

The laptop never sends autonomous drive commands while it sees manual override.

## Mechanism ESP32 protocol

Laptop sends:
- `HELLO,1`
- `ACTION,seq,ARM_DOWN`
- `ACTION,seq,ARM_UP`
- `ACTION,seq,DUMP`
- `CANCEL,seq`

ESP32 replies:
- `HELLO_ACK,1,ESP32_MECHANISM,1`
- `ACK,seq,action`
- `DONE,seq,action`
- `NACK,seq,reason`

The mechanism firmware uses `ESP32Servo`. It currently has provisional pins GPIO25/GPIO26 and provisional angle settings. Confirm these against the actual wiring and mechanical endpoints before powering servos. Use an external regulated 5–6 V supply rated for the servos, with common ground to the ESP32. Do not power high-torque servos from the ESP32 board regulator.

`DUMP` moves the dump servo to its open angle, waits, then returns it to its stowed angle. `ARM_DOWN` and `ARM_UP` command the arm servo and report completion after the configured settling time. For production, add physical limit switches or position feedback; elapsed time alone cannot prove a servo linkage reached its endpoint.

## Automatic discovery

Both boards respond to the same `HELLO,1`, but with different role strings:
- Motor board: `HELLO_ACK,1,ESP32_ROVER,1`
- Mechanism board: `HELLO_ACK,1,ESP32_MECHANISM,1`

The laptop probes each serial port and registers the board only if the role matches. An absent mechanism board disables arm/dump actions; it does not prevent marker navigation. An absent motor board inhibits physical driving. The Webots backend remains separate.

## Manual override

- Fresh iBUS CH5 > 1500: MANUAL.
- Fresh iBUS CH5 <= 1500: AUTONOMOUS.
- No valid iBUS frames: AUTONOMOUS, provided laptop commands are fresh.
- RC signal loss while the receiver was previously valid causes the ESP32 to leave manual mode; host autonomy can resume only with fresh host commands. The host-side RC telemetry timeout also prevents stale manual state.

A manual override during an arm sequence cancels the mechanism transaction and stops host drive. Inspect the mechanism before restarting the mission.

## Physical versus Webots wheel geometry

The supplied `.wbt` ROSbot model has 0.04 m wheel radius (80 mm diameter) and a left/right wheel centre spacing around 0.22 m. Those values are used only by the Webots controller.

The real robot's wheel is 160 mm diameter and 50 RPM maximum. Those values are used only by the laptop/physical drivetrain configuration. Do not reuse the ROSbot simulation wheel radius for physical timed movement.

## Wi-Fi status

This revision implements USB serial discovery/handshake. The message protocol is transport-neutral in design, but Wi-Fi/TCP connection code and ESP32 Wi-Fi server configuration are not enabled yet because SSID, password, IP/addressing and network topology have not been supplied. Do not assume the current firmware accepts Wi-Fi commands; use USB serial for this revision.

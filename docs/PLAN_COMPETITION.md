# Plan to the competition bot (2027-01-01)

Owner: final bot has LiDAR + RealSense, front and rear cameras, built 4-DOF arm (one EXCAVATE = 3 scoops, 30 s), Jetson. 10 min run.
Must: 2 full cycles. Want: as many more as fit. No RealSense available until it is on the final bot. Everything else is simulation.

## Time budget (estimate; 16 m driving per cycle, 30 s dig, 12 s dump (guess), 20 s turns and tag checks (guess))
| Speed | Per cycle | Cycles in 600 s, 10 % spare |
|---|---|---|
| 0.15 m/s (field file today) | 169 s | 3 |
| 0.25 m/s | 126 s | 4 |
| 0.30 m/s | 115 s | 4 |
Driving speed is the biggest lever. Faster code does not shorten the run unless code is what limits the speed; measure before rewriting.

## Stages
**1. Evaluate (first).** Finish workers C and F. Run every test file, one by one. Webots with the final sensor set (LiDAR, depth, both cameras),
several seeds. Record per run: time per cycle split into drive / turn / tag stop / dig / dump / standstill, and worst and mean step time per section.
Done: a table of pass / fail and where the seconds go.

**2. Time on the clock.** Work from the table, biggest loss first.
- Rear camera on: already in the code (`camera_rear`, `rear_tags.py`), off by default. Tags correct the position on the way out (rear) and back (front)
  without turning to look. Remove tag stops that become unnecessary.
- Standstills, "collision ahead" aborts, slow-downs on rough ground.
- Speed steps 0.15 -> 0.20 -> 0.25 -> 0.30 in simulation with stop distances checked. On the bot each step needs a stop test first.
- Backing along the rover's own fresh track instead of turning: saves about 16 s per cycle; changes a safety limit (reverse 2 m), owner decides.
- Fourth cycle only when the clock says it fits; never at the cost of cycle 2.

**3. Processing speed.** Profile stage 1 runs on the laptop. Port only measured hot spots to C++ (pybind11, builds on x86 and ARM64 with the
Jetson's own compiler), each with a Python fallback and a same-result test. More parallel work only where a section blocks the control loop.
Python stays for the logic. Rust only if the owner wants it (second toolchain on the Jetson).

**4. Build-ready for the Jetson.** Python 3.10 compile of every file; `colcon build` from a clean copy; ARM64 build in an emulated container if the
machine can run one (compiles, does not test speed or drivers); pinned `requirements-jetson.txt`; one command: install, build, preflight, start
(`rover.sh up hw --comp`). Fails loudly if a camera or the LiDAR is missing.

**5. Transfer to the final bot.** One `bots.final` settings block + field file: two cameras, LiDAR, arm, tag size, speeds. Every number not yet
measured marked CALIBRATE and listed by the preflight. A one-page bring-up order: camera mounts (both), RealSense check, arm dry run, wheel drive
2 m, stop test at each speed, tags from start and from 8 m, one cycle, two cycles.

## Cannot be done in simulation
RealSense on real sand, camera mounts, stop distances, wheel slip, arm and dump timing on the bot, Jetson speed. "Ready to compile" is not "ready to run".

## Safety kept
SafetySupervisor last, E-STOP, CH5, tilt stop, motor protocol, no walls in the competition start, no commit or push unless the owner says.

## Jetson reference: MOVIS-VITC/Caterpillar_2027, branch final-implementation (read 2027-01-01)
Target: Jetson Orin with JetPack 7.2+ (Ubuntu 24.04), ROS 2 Jazzy natively (`deploy/setup_jetson.sh`, `docs/JETSON.md`). Never run on a Jetson there either.
Differences to settle before transfer (ask the owner which is on the final bot):
| Item | That repo | Ours |
|---|---|---|
| Arm | `ACTION,n,EXCAVATE|DUMP` to the MOTOR ESP (`ESP32_ROVER`; actions disabled in the committed sketch) | looks for a second board `ESP32_MECHANISM` |
| Motor sketch | `motor_controller_enc.ino` (sends `ENC,...`) | `firmware/motor_esp32` |
| LiDAR | RPLIDAR, 256000 baud | Delta2C / RPLIDAR support, field file: off |
| Wheel diameter | 0.08 m in rover.env (their docs: unmeasured, 8 / 16 / 17.5 cm) | radius 0.0845 m from CAD |
| Track width | 0.58 m in rover.env (CAD 0.426) | ours from CAD 0.51 overall |
| IMU | RealSense D435i (WSL needs an RSUSB build) | BNO055 on the sensor ESP32 |

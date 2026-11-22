# Caterpillar rover autonomy (staged, ESP32-only)

One shared core, three front ends: **real rover** (default), **Webots**, and a small **kinematic simulator**.
Built around your `motor_esp32.ino` protocol and `catterpillar-rover.wbt` device names.

```
autonomy/        the core: vision, IMU, encoders, 3-state pose filter, LiDAR grid + A*, safety, navigator, mission,
                 dashboard (web/index.html), self-test, Delta2C parser
adapters/        hardware.py (motor/LiDAR/mechanism/camera)   webots_io.py
controllers/caterpillar_controller/   the Webots controller (the world already points at it)
firmware/motor_esp32/       your sketch, unchanged      firmware/mechanism_esp32/   new arm+dump sketch
config/robot.yaml           every knob, commented       config/user_overrides.yaml   written by the dashboard
tools/  tests/  main_real.py  main_sim.py
```

## Run it

```bash
pip install -r requirements.txt

python main_real.py                       # real rover, stage 1 (camera). Dashboard: http://127.0.0.1:8765
python main_real.py --stage 5             # + IMU + encoders + pose filter + LiDAR
python main_real.py --lidar tcp://192.168.4.1:8888 --motor-port COM7 --host 0.0.0.0   # explicit ports, phone access
python main_sim.py --stage 4              # no hardware, no Webots, same dashboard
```

The rover **never moves until you press Start** in the dashboard (or `--autostart`). CH5 to manual (> 1500, as in your
firmware) always wins. First run: lift the wheels, open **Self-test / Calibrate**, run it top to bottom.

### Webots
Put `protos/` and `aprilTags/` from your original Webots project next to `worlds/` (the world references them), open
`worlds/catterpillar-rover.wbt`, press play. It starts at **stage 6 with everything on** (camera, LiDAR, IMU, 4 encoders,
simulated arm/dump) and starts the mission by itself. Keys in the 3D view: `S` start, `X` e-stop, `C` clear, `R` retry.
Env vars: `CATERPILLAR_STAGE=3`, `CATERPILLAR_AUTOSTART=0`, `CATERPILLAR_DASHBOARD=0`.

### Dashboard while Webots runs
The controller starts the web server itself. Open **http://127.0.0.1:8765** in any browser on the same machine
(the Webots console prints the line `[dashboard] open ...`). Only one program can own the port: do not run
`main_real.py` / `main_sim.py` at the same time (or change `dashboard.port`). For a phone, set `dashboard.host: 0.0.0.0`
and browse to `http://<computer-ip>:8765`. There is no password: trusted network only.

## Changing behaviour yourself
Everything lives in `config/robot.yaml`, and the **Tuning panel in the dashboard edits the same values live and saves them**
to `config/user_overrides.yaml` (one block per profile; delete a line to go back to the default).

| I want to... | change |
|---|---|
| search turns that actually move the rover | `search.turn_pwm` (raw PWM for pivots, hardware only) or the slider; the self-test **Search-turn PWM calibration** finds it for you |
| drive commands below the motor deadband | `hardware.pwm_min` |
| look more/less often while searching | `search.dwell_s`, `search.step_fov_fraction` |
| search pattern / recovery strategy | `Navigator._new_sweep` and `Navigator._recover` (`# TUNE` markers) in `autonomy/navigator.py` |
| never give up / give up sooner | `search.max_recoveries` (0 = never) |
| faster/slower approach, braking curve | `approach.v_max_mps`, `approach.decel_mps2` |
| steeper or softer acceleration | `safety.accel_mps2`, `safety.decel_ramp_mps2`, `safety.alpha_*`; wheel level: `hardware.ramp_up_pwm_s/ramp_down_pwm_s` |
| tag order / mission type | dashboard "Tag order" + mode, or `mission.tour`, `mission.mode` |
| stand-off distance/side per tag | `mission.offsets.<id>.distance_m / lateral_m` |

Acceleration and braking are trapezoids at two levels: the core ramps v and w with separate (steep) up/down rates, and
the motor sender ramps each wheel's PWM again (jumping over the motor deadband, then ramping). The approach also plans
a constant-deceleration slow-down into the stand-off point.

## Left/right swapped on the real rover
No firmware change needed. Dashboard "Left / right fixes" toggles apply instantly:
`swap_sides` (what you want if it turns away from the marker), `invert_left`, `invert_right`, `invert_turn`.
Or let the self-test work it out: **Motor mapping** (wheels raised: you tell it which wheels moved for the left/right
slot) and **Search-turn PWM calibration** (on the floor: measures the turn direction with the IMU and toggles
`swap_sides` if a counter-clockwise command turned clockwise).
Mapping order: (v, w) -> per-side PWM -> swap -> invert. `camera.rotate_180` covers an upside-down camera.

## Self-test / calibration (button in the header)
Steps: links, RC/CH5, LiDAR bandwidth, LiDAR rate/coverage, **LiDAR axes** (object in front, then left -> sets
`lidar.yaw_deg` and `lidar.mirror`), IMU stream, **IMU turn direction** (turn by hand CCW -> sets `imu.yaw_sign`),
camera and tag scale (tape measure -> `vision.tag_size_m`), **motor mapping**, **search-turn PWM**, command watchdog,
mechanism board. Each step has **Run / Skip / Disable <sensor>**; fixes apply live and are written only when you press
**Save fixes**. Steps that move motors ask you first and stop on E-STOP.

## Stages (set in the dashboard or `--stage`)
0 bench (no motion) · 1 camera (single-pass detection, fallback passes only on a miss, bearing approach, blind final
approach when the tag leaves the view) · 2 + IMU yaw, zeroed on tag sightings · 3 + encoders with stall/slip checks ·
4 + 3-state EKF (drives to expected tags using the map) · 5 + LiDAR (occupancy grid, speed limit from stopping
distance, A* around obstacles) · 6 + mechanism and cycles. The pose filter also runs below stage 4 but only as a
**search hint** (which way to look, where to move after a failed look-around).

When a look-around fails the rover **keeps going**: it moves toward the expected stand-off point (or spirals if it has no
idea), backs off along the tag normal a little more each time (tags can be too close or too high to see), and only after
`search.max_recoveries` reports "target not found" and waits for **Retry**.

## Hardware notes
* **Motor ESP32** uses exactly your protocol (`HELLO,1`, `DRIVE,seq,l,r`, `STOP,seq`, `RC,ch5,l,r`). The host resends at 20 Hz and has its
  own 0.25 s deadman; your firmware adds its 300 ms timeout. CH5 follows your firmware: **> 1500 = manual**.
  (The old handover text said the opposite; the firmware is the authority.)
  Your README pin table lists front-right PWM/DIR as 4/16; the sketch actually uses PWM 16, DIR 4.
  GPIO12 (rear-left DIR) is a boot strapping pin: if a driver pulls it high at power-up the ESP32 may fail to boot.
* **LiDAR (Delta2C sketch)**: parsed from `SCAN,id,speed` / `P,id,angle,mm,quality,micros` / `STAT` lines, from a serial
  port at **921600** or `tcp://host:8888`. `lidar.mirror: true` (angles run clockwise) and `yaw_deg: 0` are **defaults to be
  verified** by the LiDAR axes step. The sketch caps range at 4.09 m. At ~36 bytes per point a 400-point, 6 Hz scan is
  about 94% of a 921600 link: run `python tools/serial_budget.py`, check the self-test bandwidth step, prefer TCP.
* **IMU**: the supplied sketch sends **no** IMU lines. The parser accepts `IMU,ts_us,qw,qx,qy,qz,sys,gyro,accel,mag` on the LiDAR
  port or `hardware.imu_port`; without it stages 2+ fall back to dead reckoning.
* **Encoders**: your firmware has `USE_ENCODERS = false`, so on hardware they stay unused until you add an encoder feed.
* **Mechanism**: `firmware/mechanism_esp32` will NACK every action until you set the real angles and `LIMITS_CONFIRMED = true`.
* `tools/calibrate_camera.py` writes `config/camera_calibration.yaml`; without it the field of view from `camera.hfov_rad` is used.

## What was and was not verified
Verified here: 44 automated tests (unit, fake-firmware protocol, kinematic-sim missions for stages 1-6, obstacle
avoidance, manual takeover, stalled wheel, hidden-tag recovery, and the real Webots controller script against a mocked
`controller` module). **Not verified**: real Webots, the real ESP32s, your camera, LiDAR and sand. In particular the
tag height in the Webots world is unknown (`markers.*.center_z` is only used by my simulator), and sand slip is not
modelled well, so tune speeds, `pwm_min` and the stopping distances on the real floor. Run the tests with
`python -m unittest discover -s tests`.

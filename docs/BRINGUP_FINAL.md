# Bring-up of the competition bot (settings: robot.yaml `bots.final`)

Nothing here has been tried on this bot. Wheels raised and power cut-off in reach for every step until step 6.

## Start
    bash scripts/setup_final.sh                      # once, on the Jetson (JetPack 7.2)
    bash scripts/rover.sh up hw --comp --bot final   # competition start: walls off, preflight must say GO
`config/user_overrides.yaml` must exist; settings of this bot go in its `final:` block, not `hardware:`.

## Order of checks
1. Flash `firmware/motor_esp32_v2`. Check each wheel's direction; set `hardware.invert_left / invert_right / invert_turn / swap_sides`.
2. E-STOP, CH5 manual, power cut-off.
3. Arm board (own ESP, not the repo sketch): `EXCAVATE` does 3 scoops and answers DONE within 45 s; `DUMP` only opens the gate and answers DONE;
   current readings arrive. Confirm the arm home position before every run, or every arm command is refused.
   Check: unplug the arm board's USB during a run (wheels raised, arm dug out): the rover must stand until the arm is really folded, then drive on
   without digging or dumping; the board must obey `JOINTS` to the home pose (arm.guard.home_deg). Never tried.
4. Sensors: RealSense picture and depth; rear camera; RPLIDAR; both IMUs named in the health panel.
5. Self-tests: camera mount and floor, rear camera, IMU mount, turn direction and size.
6. On the floor: 2 m tape drive; stop test at each speed (0.15, then 0.20, 0.25); stop before a real hole and a low rock.
7. Tags: read all three from the start zone and from 4 - 8 m (185 mm tags).
8. One cycle, then two, then three. Time each (the log ends with "time of cycle N: ...").

## Values to measure
| Setting | Now | How |
|---|---|---|
| robot.wheel_radius_m | 0.08 | 2 m tape drive: new = old x tape / shown |
| robot.track_width_m | 0.45 | self-test "Turn direction and size" |
| encoders.counts_per_rev | 4096 | same 2 m drive |
| lidar_baud, lidar mount (lidar.x_m, yaw_deg, mirror) | 256000 | RPLIDAR data sheet; tape; a wall on a known side |
| realsense_mount z_m, pitch_deg, y_m, x_m then x_verified | 0.60, 20, 0 | tape and floor calibration |
| camera_rear x_m, z_m, pitch_deg, hfov_rad, then verified | 0.18, 0.60, 10, 1.05 | tape; self-test "Rear camera" |
| full_pwm_speed_mps | 0.30 | drive at PWM 255 over a taped distance |
| approach / robot v_max_mps | 0.15 | raise only after its stop test |
| dump time (mission.zones.clock.arm_dump_s) | 30 s | stopwatch |
| mission.zones excavation / dump x_m, y_m; world arena tags | guesses | on the day, tape |
| arena_edge.walls | acrylic | on the day: `solid` if the arena walls are not clear |
| body size robot.length_m, width_m | 0.50, 0.51 | tape, arm stowed |

## Off until proven (settings)
`mission.reverse_dump.enabled` (needs a simulator run), `mission.dump.jerk.enabled` (needs sand).

## Answered by the owner 2027-01-01
- LiDAR: RPLIDAR A2M12 (`hardware.lidar_baud: 256000`, motor `dtr+cmd`). Mount, mirror and `yaw_deg` still to check on the bot.
- IMU: BNO086 on the Jetson I2C pins (header pins 3 SDA, 5 SCL). Check that it answers at 0x4A.
- LiDAR lost mid-run: drive on with the depth camera, slower. **Check:** unplug the LiDAR in a slow run: the rover stands 3 s, drops it,
  goes on at `safety.lidar_lost_v_mps` (CALIBRATE) and does not back up blind. Plug it in again: restored after 5 s. UNVERIFIED.

## Other bot-only TODO items
Every open `[R]` item in `TODO.md` belongs to this list too (search for `[R]`).

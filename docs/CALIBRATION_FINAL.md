# Final bot calibration state (2027-01-02, on the laptop; nothing driven)

Settings are in the `final:` block of `config/user_overrides.yaml` (not in git). Copies: `~/rover_calibration_backup/2027-01-02/`.
Paths below are inside `caterpillar_autonomy/`.

| Item | State |
|---|---|
| Front camera (D435i 239722073562) intrinsics | factory: `config/realsense_factory_d435i_239722073562.json` |
| Rear camera (Lenovo webcam) intrinsics | done, 40 views, rms 0.26 px with board-bend model: `config/camera_calibration_rear.yaml` |
| D435i IMU | readable (udev rule `/etc/udev/rules.d/99-realsense-d435i.rules`); at rest: `config/realsense_imu_d435i_239722073562.json`; no factory motion calibration, gravity reads 9.69 |
| Front camera mount | floor fit: height 0.595 m, pitch 5.34 deg down (was assumed 20); camera leans 4.3 deg sideways (straighten it, then repeat); saved |
| IMU drift | 0.10 deg/min still (D435i only); 0.3 saved |
| Encoders | not used (owner); hand turns showed no counts |
| LiDAR | `mirror: true` settled; `yaw_deg: 6` ROUGH (front box; left box gave -18) |

## Open
- LiDAR yaw: box centred on the bot's centre line, 1.5 m ahead.
- Tape: LiDAR and rear camera positions (`lidar.x_m/y_m`, `camera_rear`), front camera forward / side offset (`realsense_mount.x_m, y_m`).
- Receiver gave no signal (rc_valid false): check the transmitter before any motor test.
- LiDAR self-mask: skipped, not enough clear floor.
- Motor directions, E-STOP, CH5 (wheels raised). `final:` has no inverts yet; the `hardware:` block is not read for this bot.
- IMU mounting direction, turn check (needs floor space). BNO086: only on the Jetson.
- Self-test "Rear camera", 2 m tape drive, stop test.

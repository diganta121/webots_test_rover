# Quick test on the real rover (branch `main`, 2026-12-25)

Not yet driven on the real rover in this version. One person keeps a hand on the power cut-off. **Arm unplugged or folded inside.**

1. **Settings first. Without this the motors run the wrong way round.** `scripts/install_ubuntu.sh` makes the file. By hand, if there is no `config/user_overrides.yaml` yet:
   `cd caterpillar_autonomy && cp -n config/user_overrides.field.yaml config/user_overrides.yaml` (`-n`: never overwrites an existing one)
2. RealSense in a USB 3 port. The IMU needs the udev rule: FIELD_TEST_DETAILS.md, "Tonight".
3. **Wheels raised:** `bash scripts/rover.sh calibrate`, open http://127.0.0.1:8765. Forward on the drive pad = all wheels forward. Left = left wheels backwards, right wheels
   forwards. Wrong: STOP here, Self-test **Motor mapping**, **Save fixes**.
4. Check the camera angle (owner: about 0.60 m high, 20 deg down; not by tape) and that it sees all three tags from the start (FIELD_TEST.md, step 6). On the floor, 1 m free all round, a tag 1.5-3 m ahead: Self-test **Automatic check**. New, so far only tested in the simulator: read what it proposes before you accept.
5. Drive 2 m by hand and compare with a tape. The rover drove about 2.3 x faster than commanded on 2026-12-22.
6. Only then a mission. First one: `bash scripts/rover.sh up hw --floor-map record` (the floor map only watches). Without `--floor-map record` it steers, slows and stops the rover: new on the rover, UNVERIFIED. Put in the measured tag positions and sizes first (`config/arena_2026_zones.yaml`): tags 0 and 1 stood 1.10 m apart, the file said 1.50 m.

All `rover.sh` commands with examples: **ROVER_SH.md**. The full order for one hour: **FIELD_TEST.md** (one page). What to do when it stops: **FIELD_TEST_DETAILS.md**.

**Rear webcam:** off by default. To try it: set `camera_rear: {enabled: true}` in `config/user_overrides.yaml`, restart, and run the self-test `Rear camera` (USAGE.md 6.1): it measures position, tilt and field of view.
It is only believed after it agreed with the front camera.
**Measure the front camera too:** the CAD model has the camera post 0.16 m LEFT of the middle, the setting `camera.y_m` says 0. If it stands there, set `camera.y_m` and `depth.y_m` to 0.16.

**Please bring back** the folders `logs/` and `recordings/`.

**Known problems:** rough ground (medium, hard) is not solved; the large arenas run out of time; the full Webots series has not been run on this version yet.

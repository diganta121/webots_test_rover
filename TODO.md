# TODO

## Plan of 2026-12-28 (owner approved): pose runaway, map, tags, setup modes, picture references (all UNVERIFIED until tried on a bot)
Why: hardware logs `20261228_060320`, `20261228_061219`. Motors stopped moving the bot, commands went on, and the position ran from (2.2, -0.5) to (7.7, -14.8):
distance came from the integrated accelerometer (no encoders), the drift hid the stall detector, LiDAR odometry said "standing" but was not allowed to steer,
and every tag correction wiped the map and SLAM. Dead battery fits the logs but is not proven (no voltage is measured).

**State 2026-12-29** (committed on `nav/realsense-explorer`; run once on the test bot, below; 4 tests red): runaway fix, tag pairs, map keeping, moved by hand, tag checkpoints and the fixes from
an independent review are written. Kinematic simulator, test bot course: position error mean 0.02 m, max 0.07 (no walls 0.09 / 0.30). The drift cause was
`slam.landmarks` (wall beside a tag post taken for the tag), now off for the test bot.

**Test bot run 2026-12-29** (`caterpillar_autonomy/logs/20261229_015145_stage5_hardware.jsonl`, walls on, no arm): two runs of 2 cycles, 3:50 and 3:45.
Dump 4 ended 0.49 m short (two tags, standing still). Found in it:
- [x] `imu.yaw_scale: 0.8096` in `user_overrides.yaml` makes the heading read 19 % short: tag-measured turns fit the IMU x 1.23 (= 1/0.81, median — **obsolete:** yaw_scale 0.8096 is no longer in any config file
      0.8 deg over 96 points). Set 1.0 for the test bot (owner's file). Likely behind the wrong one-tag jumps and "lost" events (not proven).
- [x] map search accepted a place outside the arena (02:01:29, (3.10, -0.18), tags 1.3 m away): reject outside the arena; ask for a clearer peak. — **done 2027-01-01:** test_position_bugs 7 OK (kinematic simulator; the run's log is not on this PC)
- [x] a single near tag moved the position 0.6 m the wrong way while turning (02:02:42): no large one-tag correction while turning. — **done 2027-01-01:** test_position_bugs 7 OK (kinematic simulator; the run's log is not on this PC)
- [x] 0.5 - 0.7 m disagreement with two tags stood for 30 s (02:03:19 - 02:03:47) without being corrected. — **done 2027-01-01:** test_position_bugs 7 OK (kinematic simulator; the run's log is not on this PC)
- [ ] [R] LiDAR silent 1 - 3 s twice in run 1 and > 110 s after run 2; `hardware.full_pwm_speed_mps` 0.30 reads as about 0.46 (measure by tape).

**Open after 2026-12-28**
- [x] 🔴 Wrongly sure and more than 0.5 m off: one far tag still does not put it right (`test_search` wrong_start_pose, `test_sim_missions` does_not_give_up are red for this). Accepting it from several viewpoints was tried and removed — **done 2027-01-01:** test_search OK: doubted position turns for a second tag (simulator)
- [ ] 🔴 `test_learned_map` 2 garage tests red: depth part fixed in `map_keep.py`; still needs the one-line `core._joint` patch (`docs/KNOWN_TEST_FAILURES.md`, 2026-12-31) — **blocked:** the patch is in `core._joint` (2026-12-31 work), the slow garage tests have not been rerun since (PC low on RAM)
- [ ] 🔴 Webots `easy3:9x5|1` FAIL (arm would touch a wall at dig 7): run the old code on the same course to see if it is ours; rerun with the review fixes — **blocked:** needs a simulator run (PC low on RAM, 2027-01-01)
- [x] 🟡 Simulated test bot faulted at the start with `user_overrides.yaml`: cause `imu.yaw_scale: 0.8096` (19 % short heading in the start turn). A wrong setting, no code change
- [x] 🟡 New heading rule (a repeated tag pair overrides our heading) needs a review — **done 2027-01-01:** reviewed; large flips now need several pictures, HeadingFlipTests OK
- [x] 🟡 Dashboard drive buttons do nothing while the bot is held (lost, motors not moving); only Stop / Start or CH5 manual — **obsolete:** owner 2027-01-01: no drive buttons needed
- [ ] 🟡 Replay `recordings/20261228_022300_hardware_stage5` against the new code (plan step 7) — **blocked:** needs a simulator run (PC low on RAM, 2027-01-01)
- [ ] 🟡 With the rover settings the "3 tags before the dump" stop never happened in the one simulated run (no spot showing 2 tags): needs tag 3 mounted, other places or a wider view — **blocked:** needs a simulator run (PC low on RAM, 2027-01-01)

**Found watching the demo (owner 2026-12-28)**
- [x] 🔴 Drifts and draws wrong walls as the mission goes on (fixed in the kinematic simulator only; the one-far-tag case is open above)
- [x] 🔴 Claimed uncertainty far too small (±1.4 cm while 18 cm off): fixed in the simulator; the guard refusing far single-tag fixes is open above
- [x] 🔴 Tag checkpoint before every dump and a tag look every few metres or 3 turns (simulator only; prefers 3 tags, accepts 2)
- [x] 🟡 Turn `ekf.tag_guard` on in the `webots` profile too (it is off there) (done 2026-12-28: on)
- [x] `test_learned_map` smearing case (precision 0.896, limit 0.9): caused by the new no-encoder speed bound on the first tick, not by the map work; fixed, limit unchanged. Its margin is only 0.006
- [x] 🟡 `map_keep` is off outside the `hardware` profile: turn it on in `webots` too (done 2026-12-28: on)
- [ ] 🟡 [R] Standing still on the floor: if the IMU reads above `imu.vib_moving` the bot will say it was carried, and stop. Check first
- [ ] 🟡 [R] Whole-map search time (80 - 190 ms on the laptop) not measured on the Jetson; the depth-only rover has no map search (tags, IMU and the button only)
- [ ] 🟡 [R] Rover vibration while driving is not measured: below 0.12 with no camera / LiDAR motion it would be stopped as "motors not moving" (`imu.quiet_still_s: 0` switches that off)

**Phase 1: odometry and SLAM (now)**
- [x] 🔴 Failing test first: `tests/test_drift_faults.py` (accelerometer bias + dead motors, moved by hand, noisy far tag, pairs a few cm off) — **done 2027-01-01:** test_drift_faults 18 OK
- [x] 🔴 IMU speed bounded by the command without encoders; no vibration = standing; bias learned then; stall not judged from the drifting speed — **done 2027-01-01:** test_drift_faults 18 OK (simulator)
- [x] 🔴 "Motors not moving": stop, say so (battery / motor link / stuck), no mapping — **done 2027-01-01:** test_drift_faults 18 OK (simulator)
- [x] 🔴 LiDAR odometry steers when it is the only measurement (test bot too) — **done 2027-01-01:** test_drift_faults 18 OK (simulator)
- [x] 🔴 Keep the map: small correction = move recent keyframes; changed + sure = overwrite; unsure = draw nothing; bad enough = wipe — **done 2027-01-01:** test_map_keep 16 OK (simulator)
- [x] 🔴 Tags never throw the bot away: two rigid pairs (0+1 to excavation, 2+3 to dump, new tag 3), heading from a pair, noise grows towards the picture edge — **done 2027-01-01:** test_tag_pairs 20 OK (simulator)
- [x] 🔴 Moved by hand / lost: detect, stop, find the position on the kept map (whole-map match) or by two tags; button "I moved the bot" — **done 2027-01-01:** test_map_keep 16 OK (simulator)
- [ ] 🔴 [R] Floor check by the owner: wheels raised and driving (position stays), push 0.5 m (no smear), motor battery unplugged mid-leg (message, no drift)

**Phase 2: motor link and coordinates**
- [ ] 🟡 Motor link USB or Wi-Fi (`--motor usb|wifi`, Connections tab); Wi-Fi for testing only; rover firmware stays USB — **blocked:** code work, small: `tcp://` motor ports already work (46bb804); no `--motor usb|wifi` flag and no switch in the Connections tab
- [ ] 🟡 Dig / dump coordinates: shown from the start corner; "set to where the bot is", click on map, saved — **blocked:** code work, medium: `zones.dig_point` / `dump_point` exist in the config only; no "set to where the bot is" or map click for them

**Phase 3: setup modes and GUI**
- [ ] 🟡 Workshop setup (guided, every step confirmed): connections, E-STOP / CH5, motor directions, LiDAR axes, IMU, camera mounts, PWM / drive, arm — **blocked:** code work, large: no guided workshop setup in the GUI (single self-tests exist)
- [ ] 🟡 Competition setup (from Mission Control, 5 min prelims / 7 finale): connections, depth floor, marker calibration, reference pictures (tags, start area, — **blocked:** code work, large: no competition setup flow in the GUI (`tools/comp_preflight.py` covers only the preflight)
  excavation direction, dump; each skippable, skip = off), orientation + position, initial LiDAR + RealSense map (people kept out), dig / dump points, hands-off
  test (our reading, confirm), force drive (ignores setup errors; E-STOP, CH5, link loss, tilt, live obstacle stop stay)
- [ ] 🟡 Behaviour tab clips out of the frame: size the diagrams from their content, wrap labels, zoom / pan — **blocked:** code work, small: `autonomy/web/app.js` / `index.html` have no label wrap or zoom / pan; then a look in a browser

**Phase 4: reference-picture matching (experiment)**
- [ ] 🟢 DINOv2-small: dump spot on the floor only (top-down warp, reference replaced after every dump); tags / start / excavation as a heading hint; people masked — **blocked:** code work, large: no DINOv2 code; needs real arena pictures to judge it

**Final bot hardware**
- [ ] 🟡 [R] 3 voltage + current sensors (owner 2026-12-28): what each watches and how it is read is open; use them for battery low / motor not drawing current

## Test bot, 2026-12-28 session (all UNVERIFIED on the bot unless said; `caterpillar_autonomy/docs/TESTBOT.md`)
- [ ] 🔴 [R] Start position from one picture with two tags (`start_fix.together`, survey stops): run it on the floor, compare with a tape
- [ ] 🔴 [R] Motor Wi-Fi: wheels raised, cut the Wi-Fi while turning, the wheels must stop. Test E-STOP and CH5 over it
- [ ] 🔴 [R] No encoders: position drifts when no tag is seen. Run one cycle, tape the dig and dump stops, then decide (re-check tags / encoders / visual odometry)
- [ ] 🟡 [R] Camera grabber drops off the USB (05:57 - 06:00): cable, port, power. Restart the app, unplug and replug it: the picture must come back
- [ ] 🟡 [R] Sensor board Wi-Fi unsteady (stays on USB); 14 - 18 deg "tilt" at 05:44: check how the board is mounted
- [x] 🟡 `test_testbot_course`: 1 FAIL, it expects the old tag places (0.89 m) that Calibrate tags replaced in `arena_testbot.yaml` — **done 2027-01-01:** test_testbot_course 19 OK

## PRIORITY: test bot field test 2026-12-27 (main_real and ROS both failed; logs `caterpillar_autonomy/logs/20261227_05*`, `logs/ros_run/ros.log`)
- [ ] 🔴 [R] **2026-12-28: stuck 1 cm off a tag** (log `20261228_010035`): cable behind now ignored (173 deg) and stop distance 0.2 m for the testbot. UNVERIFIED.
  Still open: told 0.06 m/s it moved ~0.4; motors pulsed 0.08 / 0.12 s at `pwm_min: 175` now, check on the bot
- [ ] 🔴 [R] **2026-12-28 (owner): bot moved by hand = map fills with smear.** The position on the map does not follow a manual move, so new scans are drawn at the old place. Open: detect the move (IMU, scan no longer fits) or a button; then stop mapping and find the position again
  Also (owner): place the walls by how sure the position is (weaker or not at all when unsure), or they spread out. Today it is only a cut-off (`lidar.map_max_std_m`); not weighted. The start survey's replayed scans are drawn at full weight
Changes of 2026-12-27 are on only for `--bot testbot`, tested in the kinematic simulator (`tests/test_testbot_course.py`), **UNVERIFIED on the bot**, not tried in Nav2.
- [ ] 🔴 [R] **1. Drives out of the course**: fence 0.3 m round the course (planners, safety, stop + re-find tags, drive back; `keepin.py`); dump goal was 1 m outside the course with the flip (`dump_point`). Why it looked like "left" is not proven. Open: floor test, main and ROS
- [ ] 🔴 [R] **2. Sets off without a trustworthy position**: two tags within 5 cm / 10 deg or it stands and names measured vs file; Start and Retry look again. Open: floor test
- [ ] 🔴 [R] **3. False "obstacle too close" / "pivot blocked"**: a return fixed to the bot at -8 deg, 0.21 m (recording; not in the standing scan of the evening) is masked (`lidar.self_sectors`). Open: is it the camera pole (turn the bot), remove the mask if the part is gone
- [ ] 🔴 [R] Arena file does not match the room (0-1 about 0.64 m, file 0.50; 1-2 0.60, file 0.89; recording: tags 0 and 1 not parallel): run **Calibrate tags** (dashboard), tape one distance, Save. It also sets the flip
- [ ] [R] 🟡 `data_testbot/self_mask.npz` masks 3 bins out to 1.2 m at sensor angles -176, -132, -130 deg: probably room objects, not the bot. Delete it or run the self-mask test in open space

## Now: next 3 tasks from the 36 baseline runs (983a025: 2 PASS; table and causes: last section of `caterpillar_autonomy/EXPLORER.md`; order: `docs/agents/GOAL_NEXT.md`)
- [x] Auto-tuner (Tools tab) Turn PID said pass when every gain failed: now an error that proposes nothing if no gain settles; Ready dialog removed, Run starts at once and the dashboard shows what it is doing (uncommitted, `caterpillar_autonomy/autonomy/autotune.py`, `tests/test_tools.py`)
- [x] Baseline complete: 36 valid runs, easy + easy2 three trips in 14 of 18, easy3 + medium 0 of 18
- [ ] 🔴 **1. Heading steps in turns** (fail reason in 25 of 36 runs, the only one in 5): late IMU readings step it 8 - 19 deg and back within a second. `imu.py` guards only steps above 20 deg; catch smaller ones with the wheels — **blocked:** needs a simulator run (PC low on RAM, 2027-01-01)
- [ ] 🔴 **2. Position at the dig** (13 of 80 digs 0.51 - 0.88 m off, believed 0.17 - 0.29 m): correct it with a tag on the way out (at the dig the rear camera looks at the side wall: the rover stands along the strip), honest error estimate, scorer 0.5 m and 1.0 m with the arm's reach checked — **blocked:** needs a simulator run (PC low on RAM, 2027-01-01)
- [ ] 🔴 **3. Bad ground and getting stuck** (easy3, medium; up to 324 s at one spot): the 8 cm step seen and forgotten, 603 of 624 Nav2 aborts are "collision ahead" in mid-route, rough-ground speed limit costs up to 94 s (easy3), learn gyro drift while stuck — **blocked:** needs a simulator run (PC low on RAM, 2027-01-01)

## State 2026-12-26 10:40 (af6671f, 12 valid runs, details `docs/agents/GOAL_NEXT.md`)
easy2 L2 3 of 3 PASS, easy L3 2 of 3, easy3 L1 0 of 3 (one with all 3 trips), medium L3 0 of 3. Nav2 controller killed 3 times in one run: PASS, own driver after 3 s, Nav2 back in mid-leg.
- [x] FIXED c8321a0, killed twice in Webots, 3 trips. RTAB-Map dies = the launch file ended the whole run (`explorer.launch.py`), on the rover too: restart it and drive on (`work/native`)
- [ ] 🔴 (causes found: turning too tight on slopes a71b758, false drop-offs closed the way 0f4fb93; in Webots now) Medium L3: one dig, then stuck on the way home at (5.6, 2.0): 3 - 9 times on lethal ground, 8 - 11 jams (`work/ground`) — **blocked:** needs a simulator run (PC low on RAM, 2027-01-01)
- [ ] 🔴 (fix 05e0a1e in Webots now: easy2 L3 digs 0.20 / 0.08 / 0.55 m, easy L2 PASS) Heading stayed 7 - 10 deg wrong for minutes although tags are near (easy2 L3: digs 1.14 and 1.08 m off); the rover is too sure of its position (easy L2: 3 trips, failed only by that) (`work/heading`) — **blocked:** needs a simulator run (PC low on RAM, 2027-01-01)
- [ ] 🔴 [R] Owner: tape the RealSense sideways: `realsense_mount.y_m` is 0, CAD says 0.16 m left. An error goes straight into the rear camera values
- [ ] 🟡 Without walls (`--no-walls`) the rover brushed a wall twice (easy3 L2 2 mm, medium L2 7 mm): compare with walls on (`tools/run_analysis/cac_walls.json`) — **blocked:** needs a simulator run (PC low on RAM, 2027-01-01)
- [ ] 🔴 Distance 5 - 12 % too long on hills (wheels slip 13 - 21 %): fix 0c8ee13, replays only. Position jumps: side motion that did not happen, false landmarks from the depth scan (`work/ground`) — **blocked:** needs a simulator run (PC low on RAM, 2027-01-01)
- [ ] 🟡 KNOWN RED: `test_drift_is_learned_from_tags_when_the_rover_never_stands` 0.706, limit 0.70, since 05e0a1e. Limit not changed — **blocked:** needs a run of `tests/test_tag_heading.py`: not known whether it is still red (`docs/TESTS_PENDING.md` does not list it)
- [ ] 🔴 easy3 L1: 1 mm from a rock once; trip 2 takes 105 - 126 s instead of 60 — **blocked:** needs a simulator run (PC low on RAM, 2027-01-01)
- [x] Last 0.5 m before each goal took 6.5 s (Nav2 slows from 1.0 m on): `explorer.pursuit_slow_m` 0.45 (`work/native`, Webots pending)
- [ ] 🟡 "Rough ground" speed cap 0.18 m/s: 14 - 31 s of every way home on easy L3 — **blocked:** needs a simulator run (PC low on RAM, 2027-01-01)
- [ ] 🟡 Position jumps while turning to the dig: 5 - 10 s each, 4 of 53 arrivals — **blocked:** needs a simulator run (PC low on RAM, 2027-01-01)

## Two range sensors, test bot (owner 2026-12-26)
- [ ] 🔴 [R] **LiDAR and RealSense must give the same distance for the same point.** Self-test at a flat wall, 1 / 2 / 3 m away, square to it, then turned about 30 deg: fit a line to
  the LiDAR points and to the depth points at the LiDAR's height, compare distance and angle. Difference that stays the same = place on the rover (`x_m`, `y_m`), one that grows with the
  distance = depth scale, angle = `lidar.yaw_deg`. One tape measurement decides which of the two is right. Target: 2 cm and 1 deg. Warn while driving when they disagree
- [ ] 🔴 Reliable with EITHER sensor alone: depth dies -> goes on with the LiDAR at 0.15 m/s (is so); LiDAR dies -> the rover stands for ever although the RealSense works (`lidar.required`). Being fixed (`work/onesensor`) — **blocked:** owner decides: going on without the LiDAR changes what stops the rover (`lidar.required`). No `work/onesensor` branch is on this PC
- [x] Both sensors are in one map: LiDAR hits are added to the depth floor map, for our route (`core._route_update`) and for Nav2 (`/terrain/costs`). Real LiDAR map checked on the test bot (LiDAR only)
- [ ] 🟡 [R] Test bot (`caterpillar_autonomy/docs/TESTBOT.md`): boards, map, Nav2 start and drive commands tested without motor battery. Open: FPV camera, directions with wheels in the air, LiDAR mirror / yaw, PWM, speed

## Later (owner, 2026-12-25: noted, do not start yet)
- [x] (started on the owner's word 2026-12-25, see "Lanes" below) **Proven lanes:** a better travel path from the ways already driven: mark ground the rover crossed without trouble as safe, put waypoints along it and drive it
  faster on the next trips. Start points: `terrain/route.py own_track`, `terrain/safe_memory.py` (proven ground), speed table `terrain.speed_factor`. Keep: a
  thing that appears on the lane later must still stop the rover (live depth and safety outrank "proven")
- [ ] 🟢 Skills: a subagent adapts the Antigravity skills for Claude, and writes one skill for working efficiently on this project with Webots (start, watch, score, replay, sync the simulator copy) — **blocked:** code work, small: no project skill for Webots work in `.CLAUDE/skill/`
- [ ] 🟢 Gazebo: a separate agent tries everything built so far in Gazebo as a second simulator — **blocked:** code work, large, then a simulator run: Gazebo has no rover model or bridge (`gazebo/README.md`)

## Audit of 2026-12-25 (another agent, commit ec93f4f; checked against the code the same evening)
Full text: `docs/archive/AUDIT_2026-12-25.md`. Its verdict: no more features; close the gap between simulator and rover. Working prompt: `docs/agents/GOAL_AUDIT.md`.
Only points that were not in this file, or are wider than what is here. **[R]** = needs the real rover and the owner.

**P0, before the rover drives by itself**
- [ ] 🔴 [R] Direction check, each encoder alone, 2 m tape drive in both directions and under load (`counts_per_rev` 4096, speed was 2.3 x the command)
- [ ] 🔴 [R] Camera bracket stiff, then height, pitch, roll, x, y by tape; put it back once and measure again; tags readable from the start zone and from 4 - 8 m
- [ ] 🔴 [R] Rear camera: run the self-test 'Rear camera' (USAGE.md 6.1; first measure the front camera), check forward / sideways / height by tape, save, restart, then it is on (`camera_rear.verified`)
- [ ] 🔴 [R] IMU: units of the accelerometer, six resting positions, a known tilt, age of the samples at picture time
- [ ] 🔴 [R] E-STOP, CH5, power cut-off, USB pulled out, board reset, each tried once with raised wheels
- [ ] 🔴 [R] Stop test at a real hole and a low rock, with `--floor-map record` until it is passed
- [ ] 🔴 [R] Arm stays off: overload hold keeps pushing, RELAX lets it fall, joint limits and current sensors are not the built arm's (`ARM_FIRMWARE_NOTES.md`, 8 findings, 9 questions for the owner)

**P1, before anybody says "ready for the competition"**
- [ ] 🔴 3 trips in 600 s with 60 s digs, all rover errors, 3 layouts x 3 runs per course. First table with real 60 s digs (633e644) on 91fbe1e: 0 of 12 PASS, 3 of 12 with 3 trips (EXPLORER.md) — **blocked:** needs a simulator run (PC low on RAM, 2027-01-01)
- [ ] 🔴 `medium` with all errors: no lethal ground, no crater (91fbe1e: 22, 20 and 2 entries in layouts 1 - 3) — **blocked:** needs a simulator run (PC low on RAM, 2027-01-01)
- [x] 🟡 No-walls proof: passed on 91fbe1e, rover settings and `cac.json` settings, with a 60 s drive. Open: a log line of every source that may move the position or the map (the switches exist: `arena_edge.walls_allowed`) — **done** 2027-01-01: one start line, `core._sources_line`; `tests/test_start_lines.py` 2 of 2 OK
- [x] Map only from this run (7c37127): nothing saved is loaded in any profile, Start and Stop + Start begin empty; `tests/test_fresh_map.py` plants an old map and layout
- [x] Whole test suite on one exact commit (91fbe1e): 175 of 177 files pass, no crash, both failures explained (`docs/KNOWN_TEST_FAILURES.md`, Group I)
- [x] `test_telemetry` stvl: the test waits for a message with voxels, passes
- [ ] 🟡 Rocks: found / missed / invented and place error, by size and distance, separately for depth obstacles, YOLO and the Nav2 costmap (`zone_eval.detection_report` reads the brain's `learned` list only) — **blocked:** needs a simulator run (PC low on RAM, 2027-01-01)

**Found by the runs of 2026-12-25 on 91fbe1e: state after the evening (frozen commit 983a025, proof = series in EXPLORER.md)**
- [ ] 🔴 [R] **Which tags does the real camera see at 20 deg down?** At 1280x720 with hfov 1.05 rad (our config) none from 2 m on; with 69 deg (D435i data sheet) up to 6 m, 2 deg to spare. Read a tag from 3 m; if not: tilt 18 deg or less. Measure the field of view
- [x] `zone_run.first_tag` (real rover, 1280x720, 20 deg): FIXED 2026-12-26, the whole tag must lie between the lower and the upper edge of the picture, seen from the lens; before, no start tag was looked for at any distance. Now 0.7 to about 1.7 m for an 18 cm tag (`test_real_log_faults.FirstLook`); beyond that it really is cut off. UNVERIFIED on the rover: pitch and field of view are not measured
- [ ] 🔴 Medium 1 + 2: first bad ground is an 8 cm STEP the rover had seen; its safety points went from 84 to 17 in a turn on the spot and it drove on. Suspect, not proven: `terrain/runtime.py _tilt_doubt` may excuse up to 11 cm. Log the local map there with `tilt_doubt_k` 0 and 1 first — **blocked:** needs a simulator run (PC low on RAM, 2027-01-01)
- [x] A heading jump is held 1.2 s and put back when it was a late reading (ee2fc3c). Replay with the simulator's delays: 14 of 440 still dropped wrongly (30 with slip, 65 without wheels)
- [ ] 🟡 Medium 1 stands on a 30 deg slope for the rest of the run (series 983a025, 230 s): the tilt rules rightly allow no move; it got there with the position 0.5 m off. The way there must be avoided, not the rule — **blocked:** needs a simulator run (PC low on RAM, 2027-01-01)
- [x] Stuck: the map starts again after 60 s without moving when small corrections add up to 0.15 m (2a252be, `ekf.redraw_stuck_s`, also on the rover). Owner's choice, not merged: 03e0506 (map points inside the rover's own fresh track are no stop), `retrace` reversing in the ladder
- [x] Third trip is tried while there is hope (df37972). Open: seconds lost to "Nav2 aborted" at the dig point and on the way back
- [x] IMU drift is also learned from tags (53b9359, `ekf.tag_heading.drift_from_tags`, also on the rover); medium 2 drifted 2.07 deg/min unnoticed for 366 s. Open: why no rear tag was read from 174 to 296 s
- [x] Depth scale too long is found after 0.4 m on level ground (74fbdef). Too short, or on slopes: still about 2 m
- [x] `test_sim_missions` seed 4: FIXED 2026-12-26. Not the distance: tag 2 came into the picture with two ranges 0.2 m too short, and these two were the whole first group of the check (6.29, then 6.50 -> 6.21 m while driving). All pictures in between must now say "stands still" too (`camera_stall_check`); a rover that is really stuck is found as before. Seeds 1 - 4 DONE, 0.25 / 0.18 / 0.10 / 0.06 m
- [x] `test_filters fuse_lies_between`: claim replaced 2026-12-26 by two true ones: the fused pose has the smallest weighted distance to all members, and no direction is more certain than the most certain direction of any member (6 filter seeds each run, 48 of 48 good)
- [ ] 🟡 Fuzz case 30: driving by hand (CH5) the laptop cannot stop the rover before a rock it knows; only the motor firmware could. Owner decides — **blocked:** needs a simulator run (PC low on RAM, 2027-01-01)
- [ ] 🔴 [R] How old is the real IMU heading in a turn (`sim_real.lag.imu_s` is partly a guess)? One recording with fast turns

**P2, reliability**
- [x] Every run says what it was (806a1db, `autonomy/runinfo.py`): commit, dirty or not, config hash, overrides, seed / layout, world. Not in it: Webots version, build time
- [x] 🟡 The rover start prints every setting that `user_overrides.yaml` changes (done, 806a1db); a warning when it is older than the defaults is open. Real case 2026-12-25: old camera values (0.583 m, 14 deg UP) won over 0.60 m / 20 deg down without a word — **done** 2027-01-01: note when the file is older than robot.yaml and changes something (`config.py`); `tests/test_start_lines.py` 2 of 2 OK
- [x] Fault table again: done 2026-12-26, see "Fault tests" below
- [ ] 🟡 Every recovery (back-off, look round, retry, skip, Nav2 restart): fault injected, share that worked, false alarms, longest time, no new contact — **blocked:** needs a simulator run (PC low on RAM, 2027-01-01)
- [ ] 🟡 Time and memory: worst control cycle, age of the sensor data, memory per node, route planner killed in mid-run; here and on the Jetson — **blocked:** needs a simulator run (PC low on RAM, 2027-01-01)
- [ ] 🟡 Route, safety and Nav2 agree about the same ground after a position correction: one test over all three maps — **blocked:** code work, medium: one test comparing route, safety and Nav2 costs after a position correction
- [ ] 🟢 Tests on every push (CI): there is none; first the files without simulator — **blocked:** code work, small: no CI workflow in the repo; it runs only once pushed (owner)

**P3, later**
- [ ] 🟢 One table "which mode uses which planner and which map"; the same acceptance tests for `native` and `explorer` — **blocked:** code work, medium: the table, and the same acceptance tests for `native` and `explorer`
- [ ] 🟢 One status page; old result pages carry the commit they were made with; dead links found by a script — **blocked:** code work, small: `docs/CURRENT-STATUS.md` is from 2026-12-25; no dead-link script
- [ ] [R] Sand: volume per scoop, dig and dump time, how far it spreads, pile size, arm reach

**Already done when the audit was written:** an old ROS build is refused (`rover.sh up`), route planner in its own process, stuck check by camera, crater memory kept over big corrections (written, not driven in Webots).

## Paused by the owner, 2026-12-25 evening: start here
`main` is the current code (2026-12-25). Work goes on in Ubuntu. **Read `docs/HANDOVER.md` first.**
- [x] 🔴 Camera 20 deg down: can it still see the tags? (calculated: only just, not with the nose down; `docs/HANDOVER.md`). Simulator camera looks 12 deg down: make a run with 20 -> **closed 2026-12-26:** double of the [R] entry "Which tags does the real camera see at 20 deg down?"; the simulator camera looks 20 deg down since 567df2c
- [x] (7c37127, points 1 - 4; point 5 `/mesh` not checked) **Owner: the 3D floor map must hold ONLY what the rover measured itself in this run.** In the competition nothing is known beforehand, so the fastest route may not come from a map of
  an earlier run or of the arena file. Found so far (settings read only, not tested): the rover profile has `competition.no_walls: true`, which skips the saved maps (`core.py`, "saved maps not
  loaded"; so did the cac10 Webots runs). The plain simulator profile has it off and DOES load `terrain.npz`, the saved grid and the saved layout. To do: (1) never load by default, in every
  profile, with its own switch and not tied to the walls; (2) no rocks / craters of the arena file or a saved layout in the route; (3) empty map at Start, also after Stop and Start;
  (4) a test: a planted old map and layout must change neither map nor route; (5) check `/mesh`: is "3D map (saved)" what was seen?
- [x] 🔴 **A dig takes about 60 s on the real rover (owner), not 24 s: +108 s for 3 trips.** The all-errors runs with 3 trips took 423 - 505 s, so 531 - 613 s with real digs. The setting is changed -> **closed 2026-12-26:** setting and simulated digs are 60 s (633e644), the 36 baseline runs were made with it; the time itself is in "3 trips in 600 s"
  (`arm_dig_s: 60`), no Webots run was made with it. Time has to come from somewhere: speed, fewer stops, a quicker dig
- [ ] [R] 🔴 Camera now 0.60 m high and about 20 deg down (owner; entered, not by tape; sideways tilt unknown). Run 'Depth camera floor calibration' before driving. Simulators still use their own camera
- [ ] 🔴 Position drift while turning on slopes: 0.27 m in 8 s let the rover drive into a remembered crater (medium), 0.3 m in one hard turn (easy3 layout 2) — **blocked:** needs a simulator run (PC low on RAM, 2027-01-01)
- [x] Stuck check (17057fb), easy3 layout 2, all errors: FAIL, 2 trips in 487 s, no rock touched, 6 jams (34 s)
- [ ] 🟡 Webots runs not made: stuck check on easy3 layout 3; crater memory (ef409cc) on medium and easy2; sand pile `easy3:9x5:pile:real`, seed 1 — **blocked:** needs a simulator run (PC low on RAM, 2027-01-01)
- [x] Full test suite with the new rover defaults: done on 91fbe1e
- [x] `rover.sh fix-opencv` takes the package for the computer it runs on (2026-12-25; UNVERIFIED on a Jetson)
- [x] RealSense build fails on the Jetson (pushed alone as `jetson/realsense-fix`, ff0690d): `rover.sh fix-realsense` (ready-made package), fallback `--build` (no kernel driver), JETSON.md
- [ ] 🔴 [R] Jetson: run `fix-realsense` with the camera plugged in; colour, depth and IMU must all be reported
- [x] Dig `timeout_s` 60 -> 90 s (633e644)
- [ ] 🟡 Sand pile: no problem in the kinematic simulator with 1.10 m reach (0.37 m free). With 0.60 m reach the rover touches the foot of its own pile: measure the reach — **blocked:** needs a simulator run (PC low on RAM, 2027-01-01)

## Next session: go on here
- [x] Clear walls, wall fix off, 3 cycles / 600 s (2026-12-25): easy 355 s, easy3 352 s, easy2 297 s, medium 417 s, all PASS, one run each; virtual walls still on, up to 0.35 m/s, perfect sensors
- [x] `nw_*` runs: clear walls, wall fix and virtual walls off, but scan matching STILL ON (it can lock onto walls): not a no-wall proof
- [x] 🔴 The same with `competition.no_walls: true` (virtual walls off too), then `:real`, then 0.15 / 0.20 / 0.25 m/s, 3 layouts each -> **closed 2026-12-26:** replaced by the 36 baseline runs (no walls, all errors, 3 layouts x 3)
- [x] 🟡 Nav2 watch (`autonomy/explorer.py NavWatch`, `brain_node._tick_navwatch`): Nav2 that failed to start is started again, the rover stands until then; check in Webots (`explorer.nav2_start_s / nav2_restart_s` still have to be committed in `config/robot.yaml`, defaults are in the code) -> **closed 2026-12-26:** `explorer.nav2_start_s / nav2_restart_s` are in `config/robot.yaml`; the restart itself, tried in Webots, is part of "Every recovery ... fault injected" (P2)
- [x] 🟡 Agents were at work when the session ended, their files may be half done and are NOT committed: dump on the berm (`mission.py`, `zone_run.py`, `tools/berm_score.py`), no walls (`arena_edge.py`, `wall_fix.py`, `tools/no_wall_proof.py`), realistic simulator (`tools/zone_eval.py`, `sim_real:`), real recordings (`tools/replay_*.py`, `docs/REAL_DATA_*.md`), fault tables, `perf/terrain-step` -> **closed 2026-12-26:** all of it is merged (baseline 983a025)
- [x] 🟡 Full test suite on the final code, then push (nothing of 2026-12-24/25 is pushed) -> **closed 2026-12-26:** suite on 91fbe1e and 983a025; 983a025 is on origin

## Competition runs in Webots (2026-12-25, table in `caterpillar_autonomy/EXPLORER.md`)
- [x] First run with berm dump, 600 s clock and no walls: easy3 3 trips in 377 s, all on the berm (01afd3e)
- [x] With all measured rover errors on easy3: 3 trips in 547 s on the berm, but digs 0.75 m off and a rock missed by only 6 mm: not a pass
- [x] 🔴 Medium with all errors: 0 trips. Drove onto a slope it could not see (30 deg), then a deadlock. Hidden ground is avoided now (c03de2c, d9dd988: offline 14.7 deg largest tilt instead of 22.9); Webots run queued -> **closed 2026-12-26:** double of "`medium` with all errors" (P1) and task 3 at the top
- [ ] 🟡 A 4 cm dune crest can read 5.1 - 5.5 cm and count as an obstacle (limit 5 cm, `terrain/classes.py`): stops on easy ground, not changed — **blocked:** needs a simulator run (PC low on RAM, 2027-01-01)
- [x] Heading confirms itself: closed 2026-12-26. Zone missions with an IMU no longer use `core._tag_angle_misread` but `ekf.tag_heading` (on in the simulators and on the rover). 28 min of modelled shuttle drives per case, real tag code, 6 seeds, drift 2.27 deg/min: heading 95 % below 1.4 deg (old 4.1), position 0.20 m (old 0.33), and never worse than claimed (old 8 % of the time; with a start heading 8 deg off 24 - 35 %). Not better: with a wrong start heading and no tag yet both are up to 0.87 m off, the new code says so. The old way is still used without an IMU and outside zone missions
- [ ] 🟡 Wheel slip fix (4a8ed47): the wheels counted 17 - 21 % too much, the depth camera is now followed when it measured clearly less. Offline: way error +13.5 -> +3.3 % (easy3, all errors). Slightly worse with exact wheels. First Webots run (one layout): the way of the position is right to +1.8 % (old code +5.9 %). The 19 % came from the metre counter `dist_total`, which added every small correction as way: fixed in ff5a4d4, to be confirmed in the next run — **blocked:** needs a simulator run (PC low on RAM, 2027-01-01)
- [ ] 🟢 Later: `odometry.fuse.late_imu` (off, not driven); distance scale learned too quickly from the first tag (`pose_error.py`) — **blocked:** needs a simulator run for `late_imu`; then the scale learning in `autonomy/pose_error.py` `tag_fix` / `_learn`
- [ ] 🟡 Cut the team appendix from `docs/NO_WALLS.md` before the judges get it (owner) — **blocked:** owner decides: cut the team appendix from `docs/NO_WALLS.md` now, or only when the page is handed to the judges?
- [x] 🔴 Position drift 0.3 - 0.85 m with all errors (being worked on, `perf/terrain-step`) -> **closed 2026-12-26:** double of task 2 at the top; the branch is merged
- [x] 🟡 Repeat every course with 3 layouts on the merged code (`mrg_*` runs started 11:13) -> **closed 2026-12-26:** done as the 36 baseline runs
  - [x] easy3 layout 2, all errors, 167dea7: FAIL, 2 trips, first dig 0.94 m off, heading up to 23 deg off
  - [x] easy2 layout 1, all errors, 167dea7: 3 trips on the berm in 517 s, but FAIL: heading up to 25 deg off, distance 9.9 %
  - [x] easy layout 2, all errors, 167dea7: 3 trips on the berm in 433 s, but FAIL: distance 13.1 % off
  - [x] easy3 layout 2, all errors, 3bfb42e (heading + slip fix): 3 trips on the berm in 478 s (old code 2), but FAIL: digs 0.68 / 0.66 m off, heading 16 deg, distance 18 %
  - [x] easy2 layout 1, all errors, 3bfb42e: 3 trips on the berm in 441 s (old code 517 s), but FAIL: dig 3 0.57 m off, distance 10 %, heading 11 deg
  - [x] easy3 layout 2, same code, heading fix OFF: FAIL, 1 trip in 600 s, dig 1.45 m off, touched a wall and a rock, heading 24.5 deg (fix ON: 3 trips, nothing touched). One run each
  - [x] easy2 layout 1, heading fix OFF: FAIL, 2 trips, touched a wall, dig 0.83 m off (fix ON: 3 trips, nothing touched). The fix stays on in the simulators
  - [x] medium layout 1, all errors, ff5a4d4 (hidden slopes avoided): FAIL, 0 trips. It avoided the hill, then slid into the crater at (6.05, 1.50) at 347 s and stayed wedged; 0.8 m wrong although it stood with up to 3 tags in view
  - [x] Why it stayed 0.8 m wrong: tags beyond 6 m were thrown away, only 1 of 3 was used. Now 8 m for the new heading method (1fed032): 0.58 -> 0.29 m typical in the replay without wheel motion. Webots run to come
  - [x] Second half of it: spinning wheels counted 11 m of driving while the rover was wedged. The picture itself now tells standstill (b33d76d, `vo.still_check`): recording B 94 % recognised, 0 of 2620 wrong. Not in Webots yet
  - [x] Why it drove onto the rim: a 1.55 m tag correction dropped the crater from the route map, the safety map forgets after 10 s. A measured crater is now remembered 60 s for safety (6ab9d42). Not in Webots yet
  - [ ] 🟡 The route map still loses craters when the position is corrected by more than 1 m — **blocked:** needs a simulator run (PC low on RAM, 2027-01-01)
  - [x] easy3 layout 3, all errors, ff5a4d4: FAIL, 2 trips on the berm, touched a rock, 4 min blocked by false "steep terrain" (12 500 forbidden cells, about 6000 on layout 2)
  - [x] medium layout 1, no errors, ff5a4d4: 3 trips on the berm in 456 s (516 before), no forbidden ground touched; FAIL only by the metre counter (5.2 %, limit 5)
  - [x] medium layout 1, all errors, 6ab9d42: FAIL, 0 trips, the same crater again: a 1.18 m correction dropped it from the route map. The route map must keep it (being fixed)
  - [x] easy3 layout 3, all errors, 6ab9d42: FAIL, 2 trips on the berm in 422 s, then no time for a third by its own clock
  - [x] Running: easy3 layout 3 without hidden ground (`nohid`), easy3 layout 2 and easy2 layout 1 with all fixes (`all2`), then the same with lanes (`lane`); full test suite -> **closed 2026-12-26:** replaced by the 36 baseline runs
- [x] **Lanes** (owner 2026-12-25): ground driven before is preferred and faster, reversing up to 2 m on the own track (`autonomy/lanes.py`, `perf/terrain-step`). 25 new tests. On in the simulators, off on the rover. Webots runs queued
- [x] 🔴 **Sand pile:** no simulator leaves sand after a dump; the rover may take its own pile for a rock at dumps 2 and 3 (being built) -> **closed 2026-12-26:** both simulators leave a pile (ae45540); what is left is the entry "Sand pile ... measure the reach" above
  - [x] easy3 layout 1, no errors, merged code 167dea7: PASS, 3 trips in 369 s, all on the berm (377 s before the merge)
- [x] Owner decision 2026-12-25: reversing up to 1 - 2 m, only on ground already travelled (replaces the 0.3 m question)
- [x] 🟡 Merge `perf/terrain-step` (167dea7: floor map 2x cheaper, attitude gate, one camera mount) into `nav/realsense-explorer` after the Webots runs -> **closed 2026-12-26:** merged before 983a025

## Fault tests (2026-12-25, `caterpillar_autonomy/reports/FUZZ_RESULTS.md` sections 5, 6)
- [x] A rock that leaves the picture under the camera is remembered (`stop_memory.py`): fuzz case 30 no longer touches it
- [x] Depth camera blind for 20 s without a fresh LiDAR: the mission ends with a plain reason instead of waiting for ever
- [ ] 🟡 Fuzz case 39 (camera only, no range sensor): no contact on this code (2026-12-26, one replay), but nothing was fixed for it: the path is another one. A rock the camera never detects can still be touched without depth and LiDAR. The rover has a depth camera — **obsolete:** the competition rover has LiDAR and depth (`bots.final`), so the camera-only case does not apply
- [ ] 🟢 `depth_dropout_90` WITH a LiDAR: the rover does not wait, it creeps (about 2 m/min) round the stop row of the blind camera and says why every 5 s. The table stops at 150 s; with more time seed 1 is DONE at 180 s, seed 3 at 473 s, no contact. Faster only with less stop, so left. 10 % noise and scale 0.7: fixed before by `sensor_guard.py`, 3 of 3 seeds DONE each — **obsolete:** left on purpose (see the text): no contact, and faster only with less stop

## Found in the real rover recordings (2026-12-25; `caterpillar_autonomy/docs/REAL_DATA_ODOMETRY.md`, `REAL_DATA_FLOOR_MAP.md`)
- [ ] [R] 🟡 (owner 2026-12-25: yes, all motors were rewired after that day; still do the check) **At the rover: turn direction.** 2026-12-16 it turned opposite to every command; check with raised wheels (FIELD_TEST.md, direction check) and ask who rewired the motors since
- [ ] [R] 🔴 Owner: camera bracket is loose (about 2 deg between days); stiffen, then measure height, pitch, roll and the sideways place (lens looks 0.24 m left of the turning centre)
- [ ] [R] 🔴 Owner: record raw wheel counts and a 2 m tape drive with a tag ahead: no recording holds usable encoder data, `counts_per_rev` is unproven; speed was 2.3 x the command
- [x] 🟡 Being fixed on `perf/terrain-step`: broken accelerometer believed (g/4 read, 42 deg false roll), gravity clock on the ROS path, attitude at picture time, one camera mount -> **closed 2026-12-26:** merged (`terrain/attitude.py`, `realsense_mount`)
- [ ] 🟡 After that merge: camera odometry drops to the floor model when the IMU is 0.1 s late (84 % of real pictures); `creep_mps` 0.05 and `quality_overrule` 0.4 only after the smooth-wall case passes in Webots — **blocked:** needs a simulator run (smooth-wall case in Webots)

## Competition rules against the code (2026-12-25, found in the review)
- [ ] 🔴 **Walls may not be used** (CAC 2027): `ekf.wall_fix`, `arena_edge.virtual_walls` and walls in the maps. Make the rover pass with both off and `:acrylic`; write the proof for the judges — **blocked:** needs a simulator run: the switch, `tools/no_wall_proof.py` and `docs/NO_WALLS.md` (draft) exist, but no-wall Webots runs do not pass reliably (baseline)
- [x] 🔴 **3 full cycles inside 600 s** (owner 2026-12-25) at a speed the real rover can drive (field setting today: 0.15 m/s), with arm times counted -> **closed 2026-12-26:** double of "3 trips in 600 s" (P1)
- [ ] 🔴 `medium`: still drives into the small crater in some runs (fin2 layout 1, 2026-12-25): -30 each in the competition — **blocked:** needs a simulator run (PC low on RAM, 2027-01-01)

## Nav2 on the 3D floor map is the default (2026-12-25; branch `nav/realsense-explorer`, results in `caterpillar_autonomy/EXPLORER.md`)
- [x] `--nav explorer` is the default start (`rover.sh`, `rover.ps1`, `bringup.launch.py`); Smac 2D + Regulated Pure Pursuit; floor map steers in the simulators, records only on `hw` — aec770e
- [x] One ladder for a blocked way, routes that always have a next move (`full / steep / tight / partial`), own route process, `brain_fast` thread for IMU and state, camera odometry fusion, crater ring, quality of every camera answer — aec770e, c7bcdd8
- [x] Webots `final` code: easy, easy2, easy3 x seeds 1-3: 9 of 9 PASS, 337-414 s, no rock or wall touches (`EXPLORER.md`)
- [ ] 🟡 `medium` on the final code: not run. Last results (earlier code): 1 FAIL (728 s, 4 jams, 1 lethal entry), 1 PASS (852 s) — **blocked:** needs a simulator run (PC low on RAM, 2027-01-01)
- [ ] 🟡 Webots runs of the new `clutterN` courses (`tools/zone_eval.py --case easy3:9x5:clutter8`): written and unit-tested only — **blocked:** needs a simulator run (PC low on RAM, 2027-01-01)
- [ ] 🟡 Unexplained: `q10_easy_3` (dig 8 was 0.526 m off), `q1_easy3_1` (563 s); later runs of the same cases passed — **blocked:** needs a simulator run (PC low on RAM, 2027-01-01)
- [x] `nav/realsense-explorer` into `main` (owner's order, 2026-12-25, fast-forward); `update-main-2026-12-24` is not needed any more
- [ ] [R] 🔴 Real rover: everything of this section is UNVERIFIED (Smac + Pure Pursuit, floor map, ladder, odometry fusion, `brain_fast`)
- [ ] 🟢 Old references left on purpose: `TASKS_v7.json` and `PROMPT_v7_AUTONOMOUS.md` still name `V7_PROGRESS.md` / `V7_RESULTS.md` (now in `reports/`); code comments name `PLAN_v5..v9.md` without a path (now in `docs/archive/`) — **obsolete:** cosmetic old names left on purpose; earns no points

## Floor-map mesh viewer and repo clean-up (2026-12-25; /mesh page, `caterpillar_autonomy/autonomy/web/mesh.*`, `autonomy/terrain/mesh*.py`)
- [x] 🟡 `tests/test_terrain_restart.py` (4 tests, pass): classes after a restart, route over a loaded map, 0.3 m tag correction after a restart
- [ ] 🟡 Run `tests/test_mesh_terrain.py` (written, never run) and the other mesh / terrain tests after the `mesh.py` change (blocked while `SIM_RUNNING` exists) — **blocked:** needs a simulator run (PC low on RAM, 2027-01-01)
- [ ] 🟡 Fill the easy3 and medium floor maps (`meshrun.py` in the scratch folder), screenshot `/mesh`, look at it, fix, save `docs/img/mesh_floor_easy3.png` and `mesh_floor_medium.png` — **blocked:** needs a simulator run (PC low on RAM, 2027-01-01)
- [ ] 🟢 Viewer: hover / click readout (class, height), follow-rover, rover pose as a small overlay request (no full rebuild per 0.1 m), route lengths and times in the legend, smoother class borders, walls as a thin rim — **blocked:** code work, small: hover, follow, route times and the wall rim are in `autonomy/web/mesh.js`; open: rover pose without a full rebuild, smoother class borders
- [ ] 🟢 `main_sim.py` flags for terrain / route / sim preset (replaces the scratch script); "too steep" own colour in `terrain/classes.py`; profile the sim depth render (100 sim s per 3 min with depth + terrain) — **blocked:** code work, small: no terrain / route / preset flags in `main_sim.py`, "too steep" is still red (`terrain/classes.py:27`); the profiling needs a simulator run
- [ ] 🟢 Move the remaining reports into `caterpillar_autonomy/reports/` (`AI_RESULTS`, `CALIB_CROSSCHECK`, `CALIB_REVIEW`, `FINDINGS_FUZZ`, `V8_REGR_NOTES`, `SELFFIX_WEBOTS.*`, `ODOMETRY_AUDIT`, `EASY3_REAL_FOOTPRINT_ANALYSIS`): needs ~12 reference edits in `core.py`, `selftest.py`, `robot.yaml`, `index.html`, `tools/webots_selffix.py` and tests; do it when no other agent edits them — **blocked:** code work, small: the reports and their ~12 references are still where they were
- [x] Eight finished reports moved to `caterpillar_autonomy/reports/` (links fixed in TODO, EXPLORER, README, docs/README, PLAN_v7)

## Floor map cost on the control loop (2026-12-25; branch `perf/terrain-step`)
- [x] Terrain section 2x cheaper with equal results; whole-map judge in a worker process; `/mesh` layers fixed
- [ ] Measure the `terrain` section in WSL + Webots and on the Jetson; check that status `worker` is true and `classes_t` stays under about 0.7 s old — **blocked:** needs a simulator run (PC low on RAM, 2027-01-01)

## New navigation on the floor map (2026-12-24; branch `nav/realsense-explorer`, `caterpillar_autonomy/docs/PLAN_NAV.md`)
- [x] Floor map drives Nav2 (Smac 2D + Regulated Pure Pursuit); height drift, false obstacles and the two-judges problem fixed — e158215
- [x] Webots table: easy3 / easy2 / easy, 3 layouts each: 9 of 9 PASS on the final code; `explorer.controller: pursuit` is the default (2026-12-25). Medium: see the section above
- [ ] 🟡 10-30 s lost on hill crests per run: the local safety map still sees "steep terrain" where the floor map does not — **blocked:** needs a simulator run (PC low on RAM, 2027-01-01)
- [ ] 🟢 Webots fault batch (`tools/webots_faults.py`, 8 runs), sensor fault table with 3 seeds, 40 fuzz cases again with the fixed harness — **blocked:** needs a simulator run (PC low on RAM, 2027-01-01)
- [ ] 🟡 Fuzz case 30: camera + YOLO only (no range sensor) drives into a rock at 0.3 m/s (`caterpillar_autonomy/reports/FUZZ_RESULTS.md`) — **blocked:** needs a simulator run (PC low on RAM, 2027-01-01)
- [ ] 🟢 Map survives restart and a real tag correction, shown in Webots; `/mesh` pictures in `docs/img/` — **blocked:** needs a simulator run (PC low on RAM, 2027-01-01)
- [ ] 🟢 Hardware start with a simulated source: `rover.sh up sim --nav explorer --floor-map steer`; rover: everything UNVERIFIED — **blocked:** needs a simulator run (ROS in WSL)
- [ ] [R] 🔴 Before the first mission without `--floor-map record` on the rover: stop test at a real hole and a low rock (safety and planner share the rules)

## Field-test readiness goal (2026-12-24; branch `nav/realsense-explorer`; Tracks A/B/C, see `caterpillar_autonomy/EXPLORER.md`)
- [ ] 🟡 [R] Pattern tests (owner, 2026-12-24): one fault found and FIXED 2026-12-26 in the kinematic simulator: the IMU track ended the straight legs and it adds up the accelerometer (reads 16 % too much; a 0.8 m leg was 0.75 m although the wheels were right). Legs now end by the odometry the rover drives with (`pattern.py`, `test_a_leg_is_as_long_as_asked`). A straight leg is still too short when the wheels slip and no camera corrects them (0.67 of 0.8 m at 20 % slip). What failed on the rover was never written down: run it once there and keep `logs/pattern_*.json`
- [ ] 🟡 [R] Self tuning (owner, 2026-12-24): not reproduced 2026-12-26: turn_sweep, heading_pid, ramps, approach, cmd_model and latency all end "done" in the kinematic simulator with the 20 deg camera, without and with 15 % slip (gain found 0.847 for 0.85). `deadband` and `straight` exist only on the rover. What failed there was never written down: run each once and keep the log
- [x] 🟡 Self-tune the EKF and the UKF to compensate for drift: use the per-source drift measured between tag fixes (`pose_error`, `odomwatch.drift_rel`, `FilterCalibrator` NIS) to propose `ekf.q_ds_rel`, `ekf.q_th_rel`, `ekf.noise_scale.<ukf|ekf>` and `odometry.drift_rel.*`. PROPOSE only, never apply silently. (owner, 2026-12-24) — **done 2027-01-01:** `autonomy/ekf_tune.py` (proposes `ekf.q_ds_rel`, `q_th_rel`, `noise_scale.<kind>`, `odometry.drift_rel.*`, applies nothing), `tools/ekf_tune.py`, `tests/test_ekf_tune.py` (file seen, not run here); UNVERIFIED on the rover
- [x] ai_advisor_node finds Ollama (`autonomy/ai/discovery.py`); pupil vs ArUco compared (`docs/TAG_BACKEND_COMPARE.md`); sensor error models + fault table (`docs/SENSOR_FAULT_TABLE.md`); drift table (`docs/ODOMETRY_DRIFT.md`); `tests/test_pose_guard.py`
- [ ] 🟡 Still open from the goal: RViz dropouts (static analysis + lighter `rover.rviz` done, `caterpillar_autonomy/reports/RVIZ_DROPOUTS.md`; needs a visible RViz run; open: brain_node stamps markers / map / plan with `get_clock().now()` while TF uses source time + `epoch_offset`, check on hardware), literals to config (audit), fuzz gen 3 case 1 (known wall livelock), Webots acceptance runs (easy, easy2, easy3, zone mission; need 4 GB free RAM and the owner's go), Jetson / Linux checks (UNVERIFIED) — **blocked:** needs a simulator run (visible RViz, Webots acceptance); Jetson check needs the Jetson; `brain_node.py` still stamps markers with `get_clock().now()`
- [x] 765 deg MOVE_TURN pivot (fuzz gen 3 case 2) fixed: `search.spin_unmeasured_gain` (1.15 CALIBRATE, guess)
- [x] 🟡 easy3 zone run 2026-12-24 FAIL (2 of 8 digs, rock touched): proposed config fixes in `EXPLORER.md` (the native_fallback + blind_to_grid pair was TRIED and made it worse: no DONE, 31.8 % distance error; not validated) / `caterpillar_autonomy/reports/EASY3_RUN_ANALYSIS_2026-12-24.md` (native_fallback, inflation_margin_m, depth stride / blind_to_grid); detection score must read the costmap, not YOLO-only `learned` -> **closed 2026-12-26:** old code; replaced by the baseline table
- [x] 🟡 easy3 with the real-footprint planner (owner decisions 2026-12-24 implemented: `lidar.footprint_mode: real`, hall-floor spectators, `lidar.escape.mark_blind: false`): DONE 1754 s, 6/8 digs, 5.3 % distance, but 11 lethal entries + wall + rock touched (EXPLORER.md); open: test_learned_map `..saved_map_never_collides` (map precision 0.832 < 0.85) -> **closed 2026-12-26:** old code; replaced by the baseline table
- [x] 🟡 easy3 with native_fallback alone (2026-12-24): NOT DONE, 12 lethal entries, 4/8 digs: native_fallback does not help here (0 of 2 tries) -> **closed 2026-12-26:** result only, nothing to do
- [x] 🟡 easy3 after the code fixes: DONE 1721 s but 4/8 digs, wall + rock touched, 6 lethal entries (see EXPLORER.md); analyse the log before the field test -> **closed 2026-12-26:** old code; replaced by the baseline table
- [x] Webots drift run with the wheel encoders removed 2026-12-24 (easy, seed 1): DONE 679 s, 8/8 digs, distance 7.9 % off (1.3 % with encoders); IMU-only without camera and commanded-only NOT run in Webots
- [x] Webots zone runs 2026-12-24 (visible, brain world ok): easy DONE 549 s, easy2 DONE 757 s, easy3 DONE 1172 s; none a full pass (see EXPLORER.md)
- [x] Group A of the known failures FIXED 2026-12-24 (test_units, test_potential, test_start_margin, test_camera_model, test_selfmask, test_perception; details `caterpillar_autonomy/docs/KNOWN_TEST_FAILURES.md`): most tests carried numbers for the old rover (CAD rover 0.47 x 0.51 m, camera 0.6 m high, `depth.crater_min_depth` 0.20); ONE REAL BUG fixed in `lidar_proc.astar` (the start-clearing window erased a thin wall next to the start; raw occupied cells are re-blocked when the start is inside the margin)
- [x] Group B of the known failures: 4 FIXED (all stale tests: test_avoid_hold x2, test_telemetry slow client, test_tools depth floor, test_selftest_v8 drift; test_selftest_full small_motions is a load flake, passes alone), details in `KNOWN_TEST_FAILURES.md`
- [x] 🔴 OPEN, needs the owner: `test_arena_edge` spectators: 9 'person' obstacles end up INSIDE the arena (people behind a 0.6 m platform project onto the floor at about half the range, beyond `people_band_m`); real fix = project people onto the hall floor and drop those outside the walls (a design change, safety-adjacent) -> **closed 2026-12-26:** owner decided, `arena_edge.hall_floor_people` (Group F), test passes
- [x] Group C FIXED 2026-12-24: (a) `Traversability._shadow` treated a rock as the lip of a hidden drop and made ~1300 cells behind it lethal (`autonomy/terrain/traversability.py`); (b) STVL planner layer used noise voxels with `decay_s 0`: new `stvl.confirm_frames` (10; safety points still use every voxel). STILL OPEN: `test_learned_map` GarageRunTests x2 (depth-only run 2, 1.1 m passage: ESCAPE stop marks close the passage; options in `KNOWN_TEST_FAILURES.md`, owner decision) -- was: depth-derived lethal cells (occlusion shadow behind a rock, STVL voxel layer, learned-map garage runs) close routes: `test_terrain_runtime` rock, `test_stvl` garage, `test_learned_map` x2; probably also behind the easy3 NO_PATH. `test_arena` / `test_recovery` ArenaAcceptance not looked at
- [x] Group D FIXED 2026-12-24 (test_arena x3, test_recovery ArenaAcceptance): the full rulebook-style clutter (13 rocks + 6 craters) is UNPASSABLE for the CAD rover under the planner's lethal radius 0.5 m (circumscribed circle + margin 0.12): gaps under ~1.1 m are closed; tests now use `cad_clutter()` (tests/harness.py), assertions not weakened
- [x] 🔴 OWNER DECISION: if the real arena can have gaps of about 1 m between rocks, either accept it (no recovery can fix a closed arena) or let the planner use the rover's real footprint when not pivoting (invariant 16) -> **closed 2026-12-26:** owner decided, `lidar.footprint_mode: real` (Group E)
- [x] 🟡 KNOWN FAILURES of the suite after the full re-run 2026-12-24 (A-G fixed): ONLY `test_learned_map.GarageRunTests.test_depth_only_run2_with_the_saved_map_never_collides` (run-1 precision 0.832 < 0.85, depth-only mapping accuracy); `test_auth` / `test_gui_split` are load flakes (pass alone) (2026-12-24, kinsim, 132 files; ALL also fail on a clean copy of HEAD, so none comes from the readiness work): test_arena (depth_and_yolo_find_unknown_craters, full_cycle_with_mechanism_in_cluttered_arena, slam_crosses_the_arena), test_arena_edge (spectators_outside_the_platform), test_avoid_hold (link_loss / tilt_stop while avoiding, debug mode), test_camera_model (focal_length_fit), test_learned_map (2 garage runs), test_perception (5), test_potential (narrow gap), test_recovery (cluttered full cycle), test_selfmask (depth mask), test_selftest_full (depth tag pivot), test_selftest_v8 (quick check drift), test_start_margin, test_stvl (garage run), test_telemetry (slow client), test_terrain_runtime (rock), test_tools (depth_floor_and_cam_lidar), test_units (stops_for_obstacle). test_hostinfo FIXED 2026-12-24 (the Python 3.10 syntax test now skips colcon `build/` `install/` and `.venv*` dirs; all code incl. tonight's new files passes the 3.10 grammar check). Not yet investigated one by one. -> **closed 2026-12-26:** all of these pass in the suite on 983a025 (`docs/KNOWN_TEST_FAILURES.md`, Group J)
- [x] `encoders.counts_per_rev: 4096` set from the owner (UNVERIFIED on the rover: check with a 2 m tape drive)
- [x] Odometry watch `autonomy/odomwatch.py` wired into `core._step` (source switch event, health line, honest drift noise, slip, pose jump, counts_per_rev proposal); `tests/test_odometry_fallback.py`

## Navigation robustness (2026-12-16; plan `docs/NAV_ROBUSTNESS_PLAN.md`)
- [x] Phase 3 profile (easy RX4, 825 s before the run was killed for low RAM): driving 41 %, pivots 21 %, RECOVER/NO_PATH 26 %; fixed: back-off held by "reverse limit" waited 22-34 s (`autonomy.reverse_veto_s`); Nav2 inflation margin 0.15 -> 0.25 m; [ ] re-run easy to confirm (close apps first: Webots + WSL need > 4 GB free)
- [x] Camera to ROS 15 -> 30 fps (`ros.link.camera_hz`); RealSense USB 2 problem line + optional manual colour exposure (`depth.realsense.color_exposure`); [ ] check on the rover (USB 3 port)
- [ ] [R] 🟡 Rover test, every option except YOLO: `ROVER_DAY.md` step 8 (runs A native / B nav2 / C explorer, AI advisor on)
- [x] 🟡 (Windows / WSL only; on the Linux laptop 127.0.0.1 works) AI advisor in WSL reaches Ollama only through the Windows host IP (set in `user_overrides.yaml` for the test; changes on reboot): make `ai_advisor_node` find the host itself — **done 2027-01-01:** `autonomy/ai/discovery.py:59 find_ollama`, called by `ai_advisor_node.py:59-60`; `tests/test_ai_discovery.py` (not run here)
- [ ] 🟢 [R] `pupil_apriltags` missing in WSL `cac-jazzy` (and on the Linux laptop, checked 2026-12-23): the brain uses the ArUco fallback; install it and compare on rover frames
- [x] Phase 2: rescan explores forward toward the markers between laps, pivot see-saw dither, tilt keep-out TTL (`tests/test_recovery_phase2.py`); [ ] breadcrumb / RTAB-Map fallback; [ ] visible Webots check
- [x] IMU mount calibration 10.13 -> 3.14 deg in the simulator (bias removal + speed-up-phase axis fit, straightness warning); [ ] verify on the rover
- [x] Easy variants `easy2`, `easy3` (presets, worlds, scenarios, test); [ ] visible Webots run on each (`tools/terrain_eval.py --webots --show --worlds easy2 easy3 --configs RX4 --seeds 1 --cycles 4 --zones tools/zones_v7_terrain.json`)
- [x] Phase 1: renewable recovery budget, link blips, no blind reverse, re-queue instead of FAULT, self-test skip / resume
- [x] 🟡 Phase 2: rescan loop + retrace fallback, no marker search in zone mode, yaw-flip dither counter — **done 2027-01-01:** rescan laps + drive forward `recovery.py:1284-1312`, breadcrumb retrace `navigator.py:1249-1256`, zone mission goes to its tags / does not spin where none can be seen `recovery.py:205, 1012`, pivot see-saw dither; `tests/test_recovery_phase2.py` (not run here)
- [ ] 🟡 Phase 3: literals to config. Done: stand-still profile (above), `terrain.planner.plan` wired (cbd7839, off by default), tilt keep-out expiry (50ff19c) — **blocked:** code work, medium: per-cycle deadline and the literals left in `navigator.py`
- [ ] 🟡 Easy-map variant (start marker only + zone positions); IMU mount estimator quality; visible Webots run on easy only (owner: no medium / hard) — **blocked:** needs a simulator run (visible Webots on easy); easy variants and the simulated IMU mount fit are done

Legend: 🔴 bug / rule violation · 🟡 incomplete feature · 🟢 not started

## Motor link flapping on ROS hw (2026-12-14)
- [ ] [R] Read `logs/ros_run/io_server.log` after the next rover run (slow cycles?), find the real stall (host loop vs WSL forwarding vs a node), fix it and restore `ros.link.state_timeout_s` 0.5 / stream timeouts 0.3 / 0.35 / 0.5 (raised to 2.0 / 1.0 / 1.0 / 1.5 as a TEMP workaround).
- [x] `--log-file`, slow-cycle timing, async `io.health()` in the host loop; tests `HostCycleTests`.

## RealSense explorer (2026-12-14; branch `nav/realsense-explorer`; rtabmap_ros + Nav2 drive, our mission decides)
- [x] Phase 0: branch, `tools/terrain_eval.py` from `rescue/2026-12-10-sim`, gates logged; rtabmap_ros 0.23.13 installed in `cac-jazzy`
- [x] Webots baseline D0 / D3 on v7_terrain easy / medium / hard (`EXPLORER.md`, phase 0)
- [x] Explorer mode code (026810e): `autonomy/explorer.py`, navigator seam, core wiring, brain_node `nav:=explorer`, launch + templates, tests
- [x] Phase 1 spike + map-alignment check (rtabmap vs core vs truth) (`EXPLORER.md`, phase 1)
- [ ] 🟡 RX comparison runs + `caterpillar_autonomy/reports/EXPLORER_COMPARISON.md` (2026-12-24: document written from the logged results, PARTIAL; the fair full matrix needs Webots alone, 4 GB free) — **blocked:** needs a simulator run (PC low on RAM, 2027-01-01)
- [ ] 🟡 (proposal written 2026-12-24: `docs/DECISION_TREE_PROPOSAL.md`, nothing implemented) AFTER the comparison (owner, 2026-12-14): reconsider the navigator / mission state machine and design a clearer decision tree that guides the autonomy (what to do next and why), using what the explorer comparison shows — **blocked:** owner decides: implement `docs/DECISION_TREE_PROPOSAL.md` before the competition, or drop it?

## Navigation overhaul v11 (2026-12-12; plan `docs/NAVIGATION_V11_PLAN.md`; PLAN ONLY, waits for owner's go)
- [x] 🟡 Phase 0 reproduce in kinematic sim (`tests/test_nav_overhaul.py`, wrong-start harness option) — **obsolete:** superseded by Nav2 on the floor map (default since 2026-12-25)
- [x] 🟡 Phase 1 global localisation (`localize.py`, LOCALIZE state, rebuild keeps pose) — **obsolete:** superseded by Nav2 on the floor map (default since 2026-12-25)
- [ ] 🟡 Phase 2 slope-aware LiDAR map (`lidar.slope_aware`; invariant 16 exception needs owner approval) — **blocked:** owner decides: may the LiDAR map become slope-aware (exception to invariant 16), or is the floor map enough?
- [x] 🟡 Phase 3 AVOID / NO_PATH rewrite: ESCAPE ladder (forwards only) + block marks + spec in code (2026-12-16, `tests/test_escape.py`; fuzz case 28 ends in a FAULT at 71.7 s instead of cycling); [ ] full regression re-run after the `_blocked_cycle` fix (killed for low memory); [ ] fuzz case 28 alone (I7 timing); [ ] visible Webots run; [ ] owner OK for the widened `test_fault_wrap` blocked-stand-off expectation — **obsolete:** superseded by Nav2 on the floor map (default since 2026-12-25)
- [x] 🟡 Phase 4 terrain planner steers: `terrain.steer` + `Navigator._plan_route` with A* fallback / leg hysteresis in code (off by default); [ ] Webots run with steer on; Phase 2 (slope-aware grid) still needs the owner's approval — **obsolete:** superseded by Nav2 on the floor map (default since 2026-12-25)
- [x] 🟡 Replace 2D occupancy-grid navigation with 3D terrain/voxel-map planning; classify floor, walls, slopes, and craters using height geometry. — **done 2027-01-01:** the floor map drives the planner (e158215; `robot.yaml` `profiles.hardware.terrain.use.planner` and `route`), `terrain/classes.py` judges slope, step and hole by height; walls are only "obstacle", and the 2D grid still carries the LiDAR safety
- [x] 🟡 Phase 5 Webots acceptance + visual confirmation of marker 1 (debt item 12) — **obsolete:** superseded by Nav2 on the floor map (default since 2026-12-25)

## Motor link recovery + encoders (2026-12-12, emergency fix; uncommitted)
- [x] Motor serial link reopens itself on the remembered port (`HardwareIO.supervise_motor`, backoff, re-handshake, `ENCRATE` again, fresh encoder baseline); `tests/test_motor_reconnect.py` (8) + ROS encoder passthrough test in `tests/test_roslink.py`.
- [ ] [R] 🟡 On the rover (wheels raised, cut-off reachable): unplug / replug the motor USB and confirm Windows gives the same COM number; send the last `io_server` log or `--tap-file` from a real disconnect.
- [ ] [R] 🟡 Measure `encoders.counts_per_rev` (still `null`, CALIBRATE); confirm v2 firmware is flashed; stage >= 3 on host AND brain.

## ROS 2 node-based stack (2026-12-11; design `docs/ROS2_DESIGN.md`; owner goal, branch `integration/2026-12-10`)
- [ ] [R] 🔴 Under ROS, RViz on this laptop makes the sensor streams drop out and stop the rover (use `-NoRviz`); try RViz on a second machine or a lighter RViz config.
- [ ] [R] 🟡 Wheels-raised motion test on hardware (Start, drive pad, `probe check` / `probe kill`); needs the owner at the rover.
- [x] T1-T4 gates, ROS_LAB submodule, STVL installed in `cac-jazzy`, design doc (fdba2c2).
- [x] T7 + `adapters/ros_io.py`: hardware host (`io_server.py`), motor gate, link protocol; mission through the sockets passes in `tests/test_roslink.py` (c1e45de).
- [x] T5 colcon packages (interfaces, description from MOVIS CAD, nodes), `colcon build` + `colcon test`, RViz model + TF.
- [x] T8-T11 `up sim` through ROS: mission DONE, GUI topics (scripted operator `tools/ros_probe.py`), kill tests (imu 0.35 s, lidar 0.26 s, camera 0.58 s, brain 0.07 s, base 0.02 s).
- [x] T12 Webots through ROS (`rover.ps1 up webots`): full 3-cycle arena mission DONE (386 s sim), `rover.ps1 down` leaves no processes. Webots must run `--realtime`.
- [x] T13-T15 depth cloud, hazards, Nav2 + STVL: `--nav nav2` on sim reaches all 3 tag goals (DONE, 60 s), STVL voxels 10 Hz and visible in RViz (`logs/ros_verify/rviz_nav2.png`).
- [x] T16-T17 `scripts/rover.ps1` / `rover.sh`: Ctrl+C and `down` leave no process on Windows or WSL (`logs/ros_verify/ctrlc.txt`).
- [x] T18-T20 real devices, motor power OFF, PWM capped 51: IMU 201 Hz, LiDAR 12.4 Hz, colour/depth 15 Hz, drive checks pass, STOP ACKed by the board after killing brain 0.02 s, imu 0.38 s, lidar 0.55 s, camera 0.65 s, base 0.00 s.
- [x] T10 (GUI window) + T21: real `ros/gui.py` buttons verified (Start, Stop, drive pad, E-STOP, release); `up monitor --ai <model>`; advisor hints accepted by the brain (mock model, no Ollama on this laptop).
- [ ] 🟡 Brain in WSL has no `ultralytics`: `setup-yolo` now installs an isolated CPU runtime for `brain_node`; the PyTorch wheel download stalled at 19 MB on 2026-12-12, so installation remains unverified. — **blocked:** needs `bash scripts/rover.sh setup-yolo` in WSL (large download) and a ROS run
- [x] T22-T23 `ROS_HOWTO.md` + READMEs; full suite 2026-12-11: 1207 tests, 7 failures, none new (6 reproduced identically on 4328342, `test_arena` depth_and_yolo is on the known list); `colcon test` 28/28.
- [x] T24 merge `integration/2026-12-10` into `main` and push (owner's choice 2026-12-11).
- [x] Fixed pre-existing compatibility issues: `DepthProcessor` accepts minimal configs without `floor_fit`; preflight tests now reflect RPLIDAR hardware needing only the motor board at stage 5.
- [ ] [R] 🔴 **Before any floor driving:** measure the rover with a tape. Set from the CAD model on 2026-12-23: width 0.51, wheel radius 0.0845 (b72e076, 461f913); length 0.50 (CAD 0.47 without the arm). The safety stops use them.
- [ ] [R] 🟡 ROS 2 on the rover, wheels raised: motor direction / speed scale; then driving on the floor.
- [x] RViz camera display: `/camera/image_raw/compressed` renders a live AprilTag image in `caterpillar_autonomy/logs/ros_verify/rviz_nav2.png`.
- [ ] 🔴 (2026-12-11, paused) `rover.sh up webots`: starts and stops Webots from WSL, RViz shows everything, but the last full mission STALLED about 230 s in (camera stream silent, rover held "link lost"). Cause unknown: force-killing RViz 4 times did not reproduce it. Earlier full mission via `rover.ps1` completed. — **blocked:** needs a simulator run (PC low on RAM, 2027-01-01)
- [ ] 🟡 (paused) Sensor-node death now stops the motors on socket close (unit test passes); stop times not re-measured on sim or hardware. — **blocked:** needs a simulator run (PC low on RAM, 2027-01-01)
- [ ] [R] 🟡 (paused) GUI buttons on the real hardware: needs the owner to confirm motor power / wheels first. On `integration/2026-12-10` only, not merged into `main`.
- [x] Calibration website under ROS (owner 2026-12-11): brain node serves it on :8765; `up hw` shares `data/` with main_real.py; motion / reconnect routines are refused. Checked on sim only.
- [ ] [R] 🟡 Check the ROS calibration website on the real rover (quick check, depth floor step, Setup save then restart).
- [x] Device-node socket threads join before node destruction; regression-tested with an active callback and `rover.sh up sim`/`down` completed without an rclpy context traceback.
- [x] Milestone (later, not now): ROS 2 Humble on the Jetson (Ubuntu 22.04); STVL may need a source build. — **obsolete:** JetPack 7.2 runs Jazzy

## 2026-12-10 integration (plan: `docs/archive/PLAN_2026-12-10.md`; branch `integration/2026-12-10`)
- [x] Base on the v9 line + owner's `klm-work` ROS route; both ROS routes documented (`caterpillar_autonomy/ROS_ROUTES.md`); personal state untracked; branch inventory (`docs/BRANCHES.md`).
- [x] Port: depth floor fit + crater cap, first-360 scan + pivot override, margin 0.08, tag size 0.18 (hardware profile); reverse only over seen-free floor; pattern preflight; duplicate-YAML-key test.
- [ ] 🟡 GUI agent (`v10/gui`): reset/clear arena on the home page, inline self-test detail, hands-free quick full self-test. — **blocked:** needs a simulator run (PC low on RAM, 2027-01-01)
- [ ] 🟡 HW agent (`v10/hw`): RPLIDAR A2M12 as hardware default, `imu.source: fused`, STVL on + temporary obstacles clear (simulator proof). — **obsolete:** RPLIDAR default, `imu.source: fused` and obstacle clearing are in (`robot.yaml` `profiles.hardware`, `tests/test_ghost_clearing.py`); STVL is left off on hardware on purpose (see "v10 HW" T3)
- [x] AI agent (`briefs/ai.md`) on `v10/ai`: visible AI panel (history, thumbnails, outcomes), editable server address with validation, live apply, Test connection; `AI_LAN.md` two-machine steps. Not verified on a second computer or a browser.
- [ ] [R] 🔴 Rover (owner): power-cycle the sensor board (LiDAR streams 0 scans), measure the real rover length / width and `robot.wheel_radius_m` / `track_width_m`, then the supervised scan-turn test.
- [ ] 🟡 Decide: move the remaining rover-specific values out of the base of `robot.yaml` (v9 base is clean); `ros/` defaults to Jazzy but the owner's 2026-12-04 decision says Humble. — **blocked:** owner decides: move the remaining rover-specific values out of the base of `robot.yaml`? (The distro question is settled: Jazzy.)
- [x] Merge `integration/2026-12-10` into `main` (contained since 2026-12-25); copy local `user_overrides.yaml` / `data/` away first.

## v10 HW (branch `v10/hw`, 2026-12-10)
- [x] **T1 RPLIDAR A2M12**: protocol defects fixed (0xF0 motor opcode, probe never writes to text boards, port closed on failed start, bad packets counted), hardware default `kind: rplidar` 256000 baud, device health in `lidar.rplidar`. Tests `tests/test_rplidar.py`. Rover check pending (mirror, yaw_deg, express unverified).
- [x] **T2 IMU fused on the hardware profile** (RealSense + BNO055): `imu.source: fused` default on hardware, health lines + driver + problems per IMU, both-silent hold via the watchdog. Tests `tests/test_imu_fused_health.py`. Rover check pending (timestamps, D435i mount, gyro units).
- [x] **T3 temporary obstacles clear from the map**: grid and STVL clearing fixed, simulator proof `tests/test_ghost_clearing.py`. STVL stays OFF on hardware (p95 tick 20 ms at the 50 Hz budget; MAPPING.md 6). Next: cut STVL cost, re-measure.
- [ ] [R] **T1 rover check**: A2M12 with `motor: dtr+cmd` and spin-up 1.0 s; express unverified; mirror / yaw_deg.

## v9 (2026-12-07, owner goal: 6 hours): ROS on this machine, Webots bridge, RViz + STVL, self-fix proof, GUI split, rover readiness
Plan in full (goal, steps, files, success, risks per part): `docs/archive/PLAN_v9.md`. Sonnet agents write the code (max 4 at a time, worktrees `v7wt/v9<name>`, branches `v9/<name>` from `v7-realsense-3d` d696b98); I review each design note and diff, a stronger model debugs when an agent goes the wrong way. Push / PR only with the owner's OK.
- [x] **P1 ENV**: ROS 2 on this laptop. WSL2 CANNOT start (HCS_E_HYPERV_NOT_INSTALLED: Virtual Machine Platform off + BIOS virtualization off; needs admin + reboot = owner). Path 1 native Windows ROS 2 Humble via pixi/RoboStack (no admin, real RViz window); path 2 separate WSL1 distro; path 3 `scripts/setup_ros_wsl.sh` for WSL2 later. Done when: `ros2 topic hz` on the bridge topics + RViz screenshot + `ROS_SETUP.md`. — **obsolete:** WSL2 works since 2026-12-10
- [x] **P2 WEB** (done on `v9/web`, not merged): Webots (R2025a, headless) streams telemetry (env `CATERPILLAR_TELEMETRY`), `tools/webots_run.py`, bridge sees pose / scan / grid at the right rates. Replaces `webots_ros2` (stretch only). Branch `v9/web`: design note `WEBOTS_ROS.md` (373794f); step 1 done = controller env switches (`adapters/webots_env.py`: CATERPILLAR_TELEMETRY / _HOST / _PORT, CATERPILLAR_MAX_SIM_S clean quit), `tools/webots_launch.py` shared helper (calib check uses it), `webots_run:` block in robot.yaml; step 2 = `tools/webots_run.py` runner (`--secs`, `--telemetry`, `--overrides`, `--env KEY=VAL`, `--json`; ends by itself via CATERPILLAR_MAX_SIM_S, exit 0 = clean); step 3 = `tests/test_webots_launch.py` (27 tests, one real 60 s headless run, 43 s; skips without Webots), docs in ROS_BRIDGE.md "Webots" + TELEMETRY.md with the measured rates (every channel at 0.99 of its configured rate, pose vs truth mean 0.08 m). Not done: `python -m ros_bridge.node` against Webots (needs ROS from P1), offline first run of the world (EXTERNPROTO downloads), a Linux / Jetson run.
- [x] **P4 FAULT** (done on `v9/fault`, not merged): `adapters/fault_wrap.py` (`faults:` in robot.yaml, default `[]` = I/O untouched; 8 kinds: lidar_silence, imu_silence, link_loss, tilt, camera_blackout, turn_overshoot, estop, blocked_standoff), `tools/webots_selffix.py` (22 headless Webots runs, 11 scenarios x competition / debug, one Webots at a time), `SELFFIX_WEBOTS.md` + `.json` (table, raw log excerpts, findings). 20 of 22 runs as expected; E-STOP stays latched in both modes (and an operator Clear does not restart the mission). **FINDING:** in debug mode a ~4 s stop at about (2.95, 2.20) m ends in `NO_PATH` after 12 s (`link_loss_early`, `tilt_early`; reproduced 3x, identical to the centisecond); competition mode recovers it; the planner does not (rocks (3.0,2.8) and (2.4,1.7), crater (4.0,2.1) nearby): to investigate in `navigator.py` / `core.py`, not the fault injector. Also: debug mode only holds (no mission FAULT) for link loss / tilt / camera blackout; LiDAR 'obstacle ahead' clearance 0.09 m once while LiDAR was dropped; slow-arc rung stays on ~30 s after a transient wrong-way turn on the kinematic sim. Tests: `test_fault_wrap` (16), `test_webots_selffix` (10), `test_webots_mock` (+1).
- [x] **DBG no-path after a stop** (branch `v9/dbg-nopath`, P4 finding 1): root cause = the AVOID deadlock breaker (`lidar.avoid_stuck_s`) counted a safety hold (link lost / tilt) as "no progress", grew the inflation 0.30 -> 0.40 m, the rock / crater gap closed, A* no path, FAULT 12 s later. Fix: safety `info["held"]` -> `ctx.held` -> the stuck window restarts (`tests/test_avoid_hold.py`, 5 tests, 4 failed before). Webots: link_loss_early / tilt_early debug now DONE (were FAULT). Second place, same cause: `_pivot_watch` counted a held pivot as stalled (turn budget used up, 15 s creep on arcs); now ignores held cycles too. Webots after both: 4/4, fault -> DONE 28.9-30.2 s debug, 29.7 / 40.4 s competition (baseline 25.8 s). Details: `SELFFIX_WEBOTS.md` finding 1.
- [x] Pivot-stall detection now runs after spin-guard pivot-to-arc conversion, so it compares IMU yaw against the command actually sent; regression test in `tests/test_avoid_hold.py`.
- [ ] 🟡 A tripped spin guard in AVOID still creeps 0.8 m at 0.05 m/s (15-25 s); evaluate a safe faster arc (`SELFFIX_WEBOTS.md` finding 1). — **blocked:** needs a simulator run (PC low on RAM, 2027-01-01)
- [x] 🔴 3 tests fail on v9/int 7cb912c (also without the DBG fixes): `test_fault_wrap` blocked_standoff ('GOTO' != 'DONE'), `test_recovery` cluttered_full_cycle (0 recoveries, expected >= 1) and forced_turn_overshoot. Not investigated. -> **closed 2026-12-26:** all three pass in the suite on 983a025 (`docs/KNOWN_TEST_FAILURES.md`, Group J)
- [ ] **P3 VIZ** (`v9/viz` merged in 2a839c5; open: the steps after "Next"): STVL voxels (PointCloud2 by age), terrain mesh, path, obstacles, status in telemetry + ROS + two RViz configs; screenshots. Step 1 done: opt-in telemetry channels `stvl` / `terrain` / `path` / `obstacles` (TELEMETRY.md "Map layers", sizes measured). Next: ROS conversions + node, RViz configs, screenshots, voxel growth / decay numbers. — **blocked:** needs a simulator run (PC low on RAM, 2027-01-01)
- [x] **P5 SPLIT** (agent SPLIT, branch `v9/split`, 10 commits, NOT merged): measured (`tools/bench_gui_split.py`, GUI_SPLIT.md "After the second split step"), streamer encodes only wanted channels, `/api/world` + `/api/series*` built on the ground station, overlay time alignment (img_t / t_img + frame ring), `dashboard.render: lazy|off` + shared render cache, `--headless-rover`, VLM advisor on the ground station (`ai.backend: ground_station`, `hint` command). Numbers: view-only CPU in the rover with a ground-station browser 27 -> 0 ms/s, streamer for a client that wants nothing 27 -> 2 ms/s, headless stream 278 -> 138 kB/s; tick time: no change with free cores, with the rover on ONE core the rover-dashboard browser makes the tick +31 % / +107 % (p95 389 ms) and the same browser on the ground station 0 %. Open: Jetson / real RealSense / Wi-Fi not measured, `/api/fsm` + `/api/run*` still rpc, VLM tested with a mock model only.
- [x] **P6 SW** (merged in 79c2a86; REGR-B / D / E stay open below): `TERRAIN.md`, requirements (matplotlib + major pins), REGR-F hardening (blind stop row -> grid), REGR-B/D/E notes, terrain planner -> navigator behind `terrain.steer: false`, `user_overrides.example.yaml` (not applied).
- [~] **P7 ROVER (today)** (branch `v9/rover`, not merged): code and docs done, **hardware not yet exercised**. `tools/rover_preflight.py` (read-only, GO / NO-GO, exit 0 / 1; the only line written to a board is `HELLO,1`), `main_real.py --mode debug|competition` + startup banner, `--stage` now beats a saved `stage:` in `user_overrides.yaml` (found: `--stage 0` ran stage 6), `preflight:` block in `robot.yaml`, `tests/test_rover_preflight.py` (32 tests, fake boards), `ROVER_DAY.md` rewritten from the code (Run / Expect / If not per step). Dry run `python main_real.py --stage 0 --mode debug` on the dev laptop with no boards: banner, "[warn] ... not found" x2, dashboard up, mission STOPPED, command 0.
  - Tonight's checklist (owner, at the rover; details in `ROVER_DAY.md`):
    - [ ] [R] Checkpoint: wheels lifted + power cut-off within reach + E-STOP and RC CH5 tested.
    - [ ] [R] `python -m unittest tests.test_rover_preflight` -> OK (32 tests).
    - [ ] [R] `python tools/rover_preflight.py --stage 1 --mode debug` with the boards plugged in -> `RESULT: GO`; note which WARNs appeared.
    - [ ] [R] `python main_real.py --stage 0 --mode debug` with the boards plugged in (wheels lifted): dashboard shows command 0, no wheel turns.
    - [ ] [R] Steps 1-3 of `ROVER_DAY.md` (motor board, sensors, pattern test) in `--mode debug`; step 4-7 only if time allows.
    - [ ] [R] Report back what differed from `ROVER_DAY.md` "Expect" lines (real `HELLO_ACK` timing, RealSense query, mechanism `ARM,` stream).
- [ ] **P8 integration**: Webots -> telemetry -> ROS -> RViz + STVL end to end, per-file suite, merge in dependency order, report. REGR-C (pose overconfident after tag re-init, strong-model investigation) runs in wave 3. — **blocked:** needs a simulator run (PC low on RAM, 2027-01-01)
- [x] OWNER (cannot be done by me): enable WSL2 = admin PowerShell `wsl --install --no-distribution`, BIOS Intel Virtualization on, reboot. — **obsolete:** WSL2 works since 2026-12-10

## In Progress (2026-12-06, branch `v7-realsense-3d`, plan `docs/archive/PLAN_v8.md`; agents on Sonnet, max 4 at a time, in worktrees `C:/Users/dutta/projects/v7wt/v8*`; PAUSED 2026-12-06 afternoon by the owner; usage limit until 14:10)
- [x] **GUI v10 (1)** Arena card on the home page (clear map / reset everything), branch `v10/gui`, log 2026-12-10.
- [x] **GUI v10 (2)** self-test detail panel directly under the clicked row (`autonomy/selftest_detail.py`), log 2026-12-10 (2).
- [x] **GUI v10 (3)** quick full self-test without hands (button on self-test page and home page, checkbox 'allow small motions'), log 2026-12-10 (3). Open: the depth-tag pivot is the only small motion; browser check pending.
- [ ] 🟡 REGR (branch `v8/regr`, 7 commits after the pushed tip, NOT pushed; plan `v7wt/REGR_PLAN.md`): fixed `_prune` (fcf9fa3, SLAM crossing), the camera-stall false alarm (5c65370), the start-inside-the-margin A* case (87545e1, `lidar.start_keepout_m`) and made the two chaotic sim tests multi-seed (57b4104); a goal check (ff61c6d) was tried and REVERTED (e2ddf68): depth_yolo 5/8 before, 7/8 with only the margin fix, 5/8 with both. Open: full suite on v8/regr (NOT done: the 70-min run timed out, the per-file run was reaped for low memory; needs free RAM, run file by file, 1 process), seed 8 of depth_yolo (REGR-C), merge into `v7-realsense-3d`, push, PR to main. — **blocked:** needs a simulator run (PC low on RAM, 2027-01-01)
- [x] REGR-F (2026-12-07, diagnosed + test fidelity fixed): the depth-only garage collisions were mostly a SIMULATOR artefact: the webots profile gives the sim depth camera `depth.min_range_m: 0.6` (Astra RangeFinder; the RealSense default / hardware is 0.3) and a 60 deg FOV, so a pallet face 0.3-0.5 m beside the rover is never seen, A* trusts the unknown cells and pure pursuit cuts the corner (seeds 1, 4; seed 3 passes because a pivot happened to put 200-590 pixels on the face). Fix: `tools/map_eval.py GARAGE_DEPTH_ONLY_MIN_RANGE_M = 0.3` for `lidar=False` garage runs; seeds 1-4 all collision-free, `test_learned_map` + `test_stvl` 22 OK. OPEN hardening (real rover too): the depth-blind stop row (`near_memory.py` ~82-98) is transient and is not written to the grid, so after a back-off the same corner path is replanned: `grid.integrate` the blind stop row (core.py `_depth` ~960) or keep `blind_pts` for `depth.memory_s`. Also run the garage with the D435i's real FOV (87 deg) and a 0.5 x 0.45 m robot. Evidence: scratchpad diagF*.py.
- [ ] 🟢 REGR-B: a stand-off goal outside the arena (one far-tag sighting, e.g. (1.2, 5.3) with the north wall at y=5) should not start the 12 s no-path clock; tried in ff61c6d (plan to the map stand-off instead), net loss while the pose drifts (REGR-C) because the map stand-off is then cut off from the rover. Retry after REGR-C. Evidence: `v7wt/regr_results/AB_depth_yolo_*.jsonl`, `depth_yolo_Aonly_*.jsonl`. — **blocked:** needs a simulator run (PC low on RAM, 2027-01-01)
- [ ] 🟡 REGR-C (found by REGR, NOT fixed): after the tag-2 stand-off in the east pocket (x~7.8, y~2.5, next to the east wall + crater at (8.45, 2.28)) the pose estimate goes 8-10 deg / 0.3-0.46 m wrong while pos_std stays 0.01-0.03 (depth_yolo seeds 1, 3, 5; passing seed 2 stays within 1.6 deg). Logs: 'pose re-initialised from tag 2' (core.py ~690) flips heading error +13.8/-12.3 deg; tag fixes rejected by the gate (0.16-0.29 m); loop closure against keyframe 18 repeats every 1.7 s with corrections of 0.3-0.9 m and 5-7 deg. Result: second copies of the arena walls 0.3-0.5 m inside the real ones. Needs its own investigation (SLAM + filter + tag gate); an overconfident std after a re-init / loop closure is the real hazard for the rover. Evidence: `v7wt/regr_results/dy_diag/` (diag*.py, d*_seed*.txt, PNGs). — **blocked:** needs a simulator run (PC low on RAM, 2027-01-01)
- [ ] 🟢 REGR-D: YOLO crater centres are projected 0.16-0.30 m too close to the rover (`GroundProjector.project_disc`, autonomy/yolo.py ~119: ground point at 65 % of the box height); depth rim points stamped as r=0.15 crater items (core.py ~969). Debias (~+0.2 m along the ray) after measuring on the real camera. — **blocked:** needs a simulator run (PC low on RAM, 2027-01-01)
- [ ] 🟢 REGR-E: runs are not bit-repeatable when several run at once (seed 5 of depth_yolo sometimes DONE, seed 3 faulted at 73.9 s / 95.9 s): the vision thread's timing depends on CPU load. Final checks run one process at a time; consider making the sim deterministic (vision stepped in the control tick) for tests. — **blocked:** needs a simulator run (PC low on RAM, 2027-01-01)
- [x] PR `v7-realsense-3d` -> `main` (is contained in `origin/main`, checked 2026-12-23): https://github.com/diganta121/webots_test_rover/pull/new/v7-realsense-3d

## Done
- [x] Pushed `v7-realsense-3d` to GitHub (2026-12-06, owner: "yes push it"; remote tip 2f307a9 verified with `git ls-remote`). It contains `rules-2026` and `calib-lab` (those two names are still local-only branches; their commits are on GitHub through this branch).
- [x] CAL merged (2713daa): `selfmask.py` (LiDAR + depth self-detection masks, live watch), `tagdepth.py` (tag range vs depth: tag size / focal length / depth scale, live check), self-test rework (proposals + Discard, read-only quick check 3.9 s, guided order with blocking, shared capture windows: 7 passive steps 44.8 -> 30.5 s), calibration report, new self-test GUI, `CALIB_REVIEW.md`. 133 tests OK after merge.
- [x] MAPFIX merged (3c24b9b): depth-only run 2 on a reloaded garage map faulted "no path" because SLAM accepted 16 false loop closures (a single wall fragment in the 87 deg depth view matches anywhere along the wall), pose error 2.9 m. `slam.loop_max_sigma_m: 0.5` skips flat matches. Same run: DONE, precision 0.976 / recall 0.942. Only seed 1 tested.
- [x] AUTH merged (db735b1): optional shared token (`security.token_env`, default env var CATERPILLAR_TOKEN, `.env.example`) for dashboard, telemetry, ground-station web and VLM server; unset = no auth + one WARN when bound beyond loopback. Token is plaintext over HTTP/TCP (keeps casual clients out, not a sniffer).
- [x] ROS merged (7977dc4): `ros_bridge/` (odom / tf / scan / map / camera / depth / imu / static TFs from the telemetry stream, e-stop Trigger service, no cmd_vel), launch + RViz config, `ROS_BRIDGE.md`. 23 tests without rclpy. The rclpy node itself is unverified until WSL2 works.
- [x] IMU mount calibration could never save (30a606e): `check_value` refused a list for a null-default key (`imu.mount_matrix`). Found by the full suite after GUI (674 tests, 4 F / 0 E; the other 3 are the friend's known-flaky tests).
- [x] GUI merged (d9cc59d): telemetry stream (`autonomy/telemetry.py`, TCP port 8770, off by default, `--telemetry`, `--no-dashboard`) + `ground_station.py` serving the same web UI and drawing pictures locally; SSE push with polling fallback. Sim stage 5 at 20 Hz: rover tick time unchanged within noise (p50 13-19 ms in every mode); rover -> ground station p50 1 ms; ~244 kB/s per client. Conflict: mesh + arm endpoints moved into the shared `api_get` / `api_post`. 96 tests OK after merge.
- [x] FUSE merged (b1a1a12): `imu.source: fused` (RealSense + BNO055/BNO085 gyro fusion, still-bias learning, one-IMU failover, no magnetometer), dual-IMU sim, "IMU comparison" self-test, `IMU_FUSION.md`. Sim heading RMS 300 s: 7.9 / 13.0 / 2.3 deg (BNO055 / D435i / fused; guessed sim parameters). VIO measured: better dead reckoning, no pose-filter gain -> `vio.use_for_odometry` stays off. 85 tests OK after merge.
- [x] MAP merged (f8b63ac): `world.kind: learned` garage map saved / reloaded + map safety points, STVL voxel layer (off by default, 3.3 ms / 424x240 frame), 3D mesh (PLY/OBJ) + WebGL viewer `/mesh`, `MAPPING.md`. Garage sim: LiDAR + depth 0 collisions, map precision 1.00.
- [x] ARM merged (722adbe): 4-DOF arm FK/IK from config, excavation machine, current monitor (left / right / total + voltage) with overload back-off and shallower retry, mechanism ESP32 v2 firmware (compiles; LIMITS_CONFIRMED false), "Arm" tab, `ARM.md`. `arm.enabled` false by default.
- [x] LEAD2 merged (1526e70): pattern test closed loop (fixes "square went straight"); `autonomy.mode: competition | debug` with recovery ladders (`RECOVERY.md`); arena seed-4 "no path" case now DONE in competition.
- [x] AI merged (9572fd3): VLM hint server on the laptop + remote backend (`AI_LAN.md`), port 8771. qwen2.5vl:3b: 1.5 s p50; marker task usable, hazard task not.
- [x] HW workstream merged (b524c6f): motor ESP32 v2 firmware (compiles, esp32 core 3.3.10; not flashed), ENC parsing + encoder health, "Encoders" self-test, RPLidar adapter, BNO085 adapter (Blinka only), `caterpillar_autonomy/HARDWARE_V2.md`. 78 tests OK after merge. Hardware wheel radius typo 0.80 -> 0.08 fixed.
- [x] Stuck forward/back at a blocked stand-off (tag visible + obstacle) — 89e69c9: `Navigator._blocked_cycle`, ARRIVED short / NO_PATH after 3 cycles.
- [x] Depth-only collisions (rock inside the camera's minimum range) — 89e69c9: `autonomy/near_memory.py`.
- [x] "Turn went too far" faults on the rover (2026-12-02) — 27ff291: IMU speed estimate no longer integrates the pivot's centripetal acceleration.
- [x] Pattern "square went straight" — root cause found (safety held pivots; clock-driven pattern skipped them) — fix in LEAD2.
- [x] `rules-2026` and `calib-lab` are in this clone (local branches, NOT on GitHub), contained in `v7-realsense-3d`.
## In Progress
- [ ] **ROS 2 wrapper GUI, route A (chosen 2026-12-04):** wrap and update `caterpillar_autonomy/`; plan and phases in `docs/ROS_GUI_PLAN.md`. Phase 0 first: get `rules-2026` + `calib-lab` merged, and answer the open questions there. GUI laptop OS: **dual boot Ubuntu (decided 2026-12-04)**; **distro changed 2026-12-07 to Ubuntu 24.04 + ROS 2 Jazzy** (was 22.04 + Humble). **Phases 1-2 code written 2026-12-07** in `caterpillar_autonomy/ros/` (pure logic tested on Windows; node, GUI, install script **not yet run**). — **obsolete:** the node-based stack (`ros2_ws/`, `scripts/rover.sh`) replaced this as the way to run ROS (`ROS_ROUTES.md` note of 2026-12-11)
- [ ] **Owner on Ubuntu 24.04:** dual boot, run `bash ros/setup/install_ubuntu.sh --dry-run` then `--role both`, work through the first-run checklist in `caterpillar_autonomy/ros/README.md` section 6, report what breaks. Also run the stack's own tests on Ubuntu (`python3 -m unittest discover -s tests`) to find Windows-only assumptions. — **obsolete:** the final bot starts with `scripts/setup_final.sh` and `rover.sh` (`docs/BRINGUP_FINAL.md`), not the `ros/` wrapper; the tests have since run on Ubuntu (`docs/KNOWN_TEST_FAILURES.md`)
- [ ] **Owner on Ubuntu:** work through `caterpillar_autonomy/gazebo/README.md` section 5 (`gz sdf --check`, textures, tag not mirrored, craters are holes) and report what breaks. Then: rover model (1.5 x 0.75 x 0.75 m skid steer, LiDAR, depth camera, IMU) + `ros_gz_bridge` to the wrapper; a stand-in for excavate/dump since Gazebo has no sand physics. — **blocked:** needs the owner with Gazebo on Ubuntu; after that code work, large (rover model, bridge)
- [x] **Decide the Jetson OS:** JetPack 6 = Ubuntu 22.04 has no Jazzy. Options in `ros/README.md` section 4 (24.04 image, Docker `ros:jazzy`, or Humble on both). Open question 3 in the plan. — **done 2027-01-01:** decided: JetPack 7.2 (Ubuntu 24.04), ROS 2 Jazzy

## Done
- [x] CAC 2027 arena for Gazebo Harmonic: `caterpillar_autonomy/gazebo/` (`arena_2027.yaml`, generated world + terrain mesh + textures, launch file) and `tools/make_gazebo_world.py` (rule checks, `--seed` random layouts), 28 tests, `--with-gazebo` in the install script — 2026-12-07 (not yet opened in Gazebo).
- [x] ROS 2 Jazzy wrapper + GUI code (phases 1-2 of `docs/ROS_GUI_PLAN.md`): `ros/` package, `ros:` config block, 5 test files (96 tests, pass on Windows without ROS), `ros/setup/install_ubuntu.sh` (dry-run checked only) — 2026-12-07 (commit in the next log entry).
- [x] CAC 2027 rules + build gap analysis (`docs/CAC2027_BUILD_ANALYSIS.md`, rules PDF, arena image) — a412098, 2026-12-04.
- [x] Add `KL-Mithunvel/ROS_LAB` as a reference git submodule (`reference/ROS_LAB`) and write `docs/ROS_GUI_PLAN.md` — 2026-12-04 (commit in the next log entry).

- [x] Reconcile small doc drifts in `caterpillar_autonomy/` (CALIBRATION.md listed twice in README; 282/283 vs ~300 tests) — 2026-12-06.
- [x] Add Matplotlib to the laptop requirements and verify run-log PNG generation — 2026-12-06.
- [x] Merge the friend's branches into `main` via PR #1 (`merge-all-branches` → `main`) — e64b2c8, 2026-12-03.
- [x] Add the Claude rules library (`.CLAUDE/`, `tools/`, `.gitignore`, `LICENSE`, `VERSION`) — 81137d2.
- [x] Untrack 197 committed `__pycache__/*.pyc` files — 0d9bdbd.
- [x] Merge `ai-vlm` (which already contains `cac-autonomy-v3` and `cac-autonomy-v4`) — 1b8462a. One conflict (`.gitignore`), resolved.
- [x] Record `cac-aoto-v2` as merged (`-s ours`) and archive its two docs in `docs/archive/` — ddb8f45.
- [x] Write `docs/BRANCHES.md` (branch map and merge record) and `docs/README.md` (documentation index); rewrite `.CLAUDE/CLAUDE.md`, `README.md`, this file and the log for the merged stack.

- [x] **v9 P9 CALIB cross-check (owner request 2026-12-07):** check every calibration / self-test works as intended, deliberately mis-set the camera (position / height / pitch / yaw / focal length) and review how well each calibration recovers the truth, in the kinematic sim (`tools/sim_calib_check.py`) and Webots (`tools/webots_calib_check.py`, `tools/calib_lab.py`); write `CALIB_CROSSCHECK.md` (table: injected error, recovered value, error, pass/fail, what to do on the real rover). Agent CALIB, branch `v9/calib`. — **done 2027-01-01:** `caterpillar_autonomy/CALIB_CROSSCHECK.md` sections 1-7, `tools/calib_sweep.py`, `tests/test_calib_sweep.py`; what it found is F3-F7 below
  - Progress (v9/calib): sim truth checks re-run (14 / 15 PASS, imu_mount 9.7 deg known); new `tools/calib_sweep.py` (+ `calib_sweep.yaml`, `tests/test_calib_sweep.py`): 41 mis-set-camera cases, results in `calib_lab_out/sweep_baseline.{md,json}`; `CALIB_CROSSCHECK.md` written (results, trust table, rover procedure, findings, migration plan). Fixed (test first): YOLO ground projector ignored `camera.yaw_deg`; `cam_focal` now says when the tag size was not measured. Webots re-run done (webots_calib_check 4 PASS, all-steps unchanged, calib_lab clean + lens_tilt as documented): CALIB_CROSSCHECK.md section 2.

- [ ] **v9 RESUME POINT (owner stopped work 2026-12-07 ~15:00 IST):** `v9/int` (worktree `C:/Users/dutta/projects/v7wt/v9int`) holds merged ENV, WEB, SW, ROVER, FAULT, CALIB, SPLIT and the NO_PATH fix (`v9/dbg-nopath`). NOT merged: **VIZ** (`v9/viz` in `v7wt/v9viz`: 2 commits + 7 uncommitted files incl. `stvl.rviz`, `capture_window.py`, 3 screenshots in `docs/img/`; agent stopped mid-run, review before committing). Then: merge `v9/viz`, tidy duplicate P-lines in this file, merge `v9/int` into `v7-realsense-3d`, re-run `tools/webots_selffix.py` (about 25 min) to refresh SELFFIX_WEBOTS.md after the held-cycle fix, per-file test suite (one process at a time), integration check (Webots -> telemetry -> ROS -> RViz + ground station). Nothing pushed; push / PR need the owner's OK. — **obsolete:** `v9/viz` is merged (P3 VIZ), v7 is in `main`, the suite ran on 91fbe1e; what is left is P8

## Not Started
- [ ] Rebuild resets the EKF to the layout start pose with high confidence (found 2026-12-12 in Webots): keep the last pose / widen the std — **blocked:** needs a simulator run (PC low on RAM, 2027-01-01)
- [ ] LiDAR map treats a hill/slope as a wall (soft-lock at start in Webots): slope-aware filtering — **blocked:** needs a simulator run (PC low on RAM, 2027-01-01)
- [x] Look-around recovery for stuck near obstacle / lost pose (2026-12-12, simulator only, uncommitted)

### 🟡 Calibration cross-check findings (v9 P9, `CALIB_CROSSCHECK.md` section 6)
- [x] **F3** `cam_mount` cannot separate camera pitch / height / forward offset (sim +-0.3 deg / 8 mm; a 10 deg tilted camera: +1.3 deg, +4 cm, -4 cm). Let `depth_floor` / the tape supply z and pitch, make `cam_mount` warn when it disagrees (> 1.5 cm, > 0.7 deg), optionally fit with z fixed. `depth_floor` is exact in the sim (0 mm, 0.01 deg). — **done** 2027-01-01 (cf2c460, `selftest.py` t_cam_mount / t_cam_yaw / t_depth_floor); `tests/test_cam_mount_checks.py` written, NOT run; UNVERIFIED on the rover
- [x] **F4** (needs F3 first: the forward position it measures was 4 cm wrong with a tilted camera) `cam_mount` measures `camera.x_m` / `y_m` (4 mm in the sim) but only reports them: propose them (with Discard) so a 5 cm forward error is not left in. — **done** 2027-01-01 (cf2c460, `selftest.py` t_cam_mount / t_cam_yaw / t_depth_floor); `tests/test_cam_mount_checks.py` written, NOT run; UNVERIFIED on the rover (x_m only when `realsense_mount.x_verified`)
- [x] **F5** (fixed 2026-12-23, `calibration.vo_max_z_change`, `tests/test_vo_scale_limit.py`) `vo_scale` proposes `camera.z_m` for every ratio error, including pitch errors (3 deg pitch -> "z = 1.19 m"); its +-5 % band is below the simulated VO's own 20 % offset. Refuse z beyond +-30 %, name the pitch when `cam_mount` / `depth_floor` exist.
- [ ] [R] **F6** (now a setting, `calibration.principal_max_frac`, still 3 %; open: how tight) `cam_intrinsics` principal-point warning is a literal 3 % of the image size (19 px): a 10 px cy shift (1.5 %) gave 80 % floor-distance error at 5 m. Move to `calibration.*` in robot.yaml and tighten (or check cy against the pitch).
- [x] **F7** `depth.yaw_deg` is read by the depth cloud but no step writes it; `cam_yaw` / `cam_mount` write `camera.yaw_deg` only (same mount on a RealSense). — **done** 2027-01-01 (cf2c460, `selftest.py` t_cam_mount / t_cam_yaw / t_depth_floor); `tests/test_cam_mount_checks.py` written, NOT run; UNVERIFIED on the rover
- [x] **Adopt-depth-mount helper:** after `depth_floor`, offer `camera.z_m` / `camera.pitch_deg` = `depth.z_m` / `depth.pitch_deg` (RealSense colour stream) as a proposal with Discard. — **done** 2027-01-01 (cf2c460, `selftest.py` t_cam_mount / t_cam_yaw / t_depth_floor); `tests/test_cam_mount_checks.py` written, NOT run; UNVERIFIED on the rover
- [ ] [R] Rover day: run the sweep's procedure (`CALIB_CROSSCHECK.md` section 5) and compare tape / `depth_floor` / `cam_mount` numbers; the sweep numbers are simulator best cases.

### 🟢 Migrate the calibration tools to a separate repository (planned, NOT started; owner decision 2026-12-07)
- [ ] Move `tools/calibrate_camera.py`, `sim_calib_check.py`, `calib_sweep.py` (+ yaml), `calib_lab.py`, `webots_calib_check.py`, `webots_launch.py`, `autonomy/extrinsics.py`, the calibration docs and tests into a new repo behind one coupling module; file list, stack interface, config keys and a package layout are in `CALIB_CROSSCHECK.md` ("Migrating the calibration tools"). First step: make `tests/apprun.py` + `tests/harness.py` importable as a small testkit. Do not delete the originals until the new repo's tests pass. — **blocked:** owner decides: still move the calibration tools to their own repository, and before or after the competition?

### 🔴 Must do before relying on `main`
- [x] Merge `v7-realsense-3d` (+ the v8 workstreams) into `main` (contained in `origin/main`, checked 2026-12-23). `nav/realsense-explorer` followed on 2026-12-25.
- [x] **Stop tracking personal state:** `caterpillar_autonomy/config/user_overrides.yaml` and `caterpillar_autonomy/data/*` are committed, but CONTEXT.md says never commit/reset them. Gitignore + untrack, add `user_overrides.example.yaml`. (Needs the friend's agreement — it changes what they see after pulling.) — **done 2027-01-01:** git ls-files shows no user_overrides.yaml and only data/.keep
- [x] Rechecked historical triage on Python 3.13.17 (2026-12-12): `matplotlib` is declared in `requirements.txt`; `test_runlog` passes (3 tests), and the previously listed `test_vo_scale_flags_a_wrong_camera_height` and `test_stage1_reaches_standoff_from_several_starts` both pass.
- [x] Investigate `test_imu_mount_calibration_on_a_rotated_imu`: reproduced 10.13° matrix error against the 8° limit on Python 3.13.17 (2026-12-12); do not loosen the tolerance without improving calibration accuracy. -> **closed 2026-12-26:** passes in the suite on 983a025 (`docs/KNOWN_TEST_FAILURES.md`, Group J) on Ubuntu

### 🟡 First rover run of the merged code (friend's "next steps", `CONTEXT.md` §6)
- [ ] [R] `python main_real.py` → Connections tab: motor (COM9 last seen), sensor (COM3), camera RealSense; problems list must be empty.
- [ ] [R] Depth switch on; self-test "Depth floor calibration" on a flat floor (depth mount must equal the camera mount).
- [ ] [R] Self-tests "Turn direction and size" and "Camera focal length" (measure the printed tag first; `vision.tag_size_m` 0.2683 is probably a FOV compensation).
- [ ] [R] Measure `camera.pitch_deg` (never measured; -10° is the profile value).
- [ ] [R] 2026 arena: set `arena_edge.walls: acrylic` (from `calib-lab`, now in `v7-realsense-3d`).
- [ ] [R] Record runs with `--record` for tuning.

### 🟡 Incomplete / unverified (from the friend's open items)
- [ ] [R] Compile and test both new ESP32 sketches (`lidar_imu_esp32`, `mechanism_esp32`); set real servo angles and `LIMITS_CONFIRMED`.
- [ ] [R] Rover: flash `motor_esp32_v2`, check GPIO12 boot with the MDD10A connected, run the "Encoders" self-test (sets `encoders.invert`, `counts_per_rev`); RPLidar: `lidar.mirror` true, raise the Delta2C 4 m range caps.
- [ ] [R] Set real tag positions in `config/arena.yaml` (placeholders).
- [ ] Back-off livelock next to a wall (`tools/fuzz_core.py --gen 2 --replay 28`, in `v7-realsense-3d` via calib-lab); Stage 1 is not wall-safe. (`NO_PATH` now reaches the mission: LEAD2 recovery in competition mode.) — **blocked:** needs a replay of `tools/fuzz_core.py --gen 2 --replay 28` (kinematic): the ESCAPE ladder is said to end it in a FAULT ("Navigation overhaul v11", phase 3), `FINDINGS_FUZZ.md` still says open
- [ ] [R] Jetson path (TensorRT, V4L2/GStreamer) untested on a Jetson.
- [ ] [R] Pothole YOLO weights were trained on road photos — fine-tune on sand before trusting.

### 🟡 Open from the merged workstreams
- [ ] [R] CAL: owner: is the LiDAR plane ever at arm / bucket height? Was the printed tag measured with a ruler (decides whether the depth check blames focal length or tag size)? `calibration:` thresholds, mask bin 2 deg / cell 8 px are first guesses; `autotune.py` not reviewed; self-test GUI not seen in a browser.
- [ ] [R] MAP: owner: is the garage passage >= 1.0 m for the 0.5 x 0.45 m rover? (depth-only "no path" fixed by MAPFIX; other seeds / real RealSense untested)
- [ ] [R] ARM: every arm value is a CALIBRATE placeholder (links, servo zero / sign / limits, current sensor mV/A + zero, GPIO39 divider); firmware hold check uses arm current (total - left - right), not raw total.
- [x] AI: hazard prompt is worse than chance on sim scenes (rework or keep off). LAN authentication: done by AUTH (set CATERPILLAR_TOKEN before binding 0.0.0.0). — **done 2027-01-01:** kept off: `ai.every_s.hazard: 0.0` (= never) in `config/robot.yaml:2159`; LAN token by AUTH
- [ ] LEAD2: owner decisions: skip an unreachable target and return once, or keep retrying until the time budget? Behaviour-tab position of the RECOVER node unchecked. — **blocked:** needs a look in a browser at the RECOVER node; the skip question is settled: a failed target is queued again (`mission.py:443`, owner directive)
- [x] FUSE: owner: primary IMU (`imu.fusion.primary`, default bno055)? Hardware path untested (clock of both IMUs, D435i mount); run "IMU comparison" on the rover. — **done 2027-01-01:** owner 2027-01-01: RealSense IMU + BNO086 fused; board IMU is the primary
- [ ] GUI: owner: telemetry on by default on the rover? Lower `state_hz` / trimmed state (54 % of bandwidth)? SSE 10 Hz adds ~25 ms to the state age (raise with `--sse-hz`)? Untested: LAN / Wi-Fi, Jetson, real depth channel, several ground stations, phone browser. — **blocked:** owner decides: telemetry on by default on the rover, and at what `state_hz`? (LAN / Wi-Fi, Jetson and phone stay untested)
- [ ] Mesh viewer (`/mesh`) not seen rendering: blank in headless Chrome without GPU (no errors); open it once in a normal browser. Other tabs + ground station checked in headless Chrome 2026-12-06 (Runs / Log startup error fixed). — **blocked:** needs a run of `/mesh` in a normal browser with a GPU

### 🟢 Owner's 2026-12-06 list, not started yet
- [ ] ROS 2 on WSL2: run `ros_bridge/node.py` (code merged, `ROS_BRIDGE.md`); verify rclpy start, QoS with RViz, launch file, roll/pitch signs, depth registration. Blocked: WSL2 needs "Virtual Machine Platform" (admin) + BIOS virtualization + reboot (HCS_E_HYPERV_NOT_INSTALLED). — **obsolete:** WSL2 works since 2026-12-10 and the `ros2_ws` stack replaced this bridge for running the rover
- [x] Terrain planner output -> navigator (planner exists, not yet steering). — **obsolete:** the floor map steers since 2026-12-25
- [ ] [R] Physical rover (2026-12-07): follow `caterpillar_autonomy/ROVER_DAY.md` (debug mode first).

### 🔴 Full suite 2026-12-06 (511 tests, 1053 s): 6 failures, 2 errors
- [x] `test_review_fixes.ImuHeartbeatTests` ×2 (test fake missing `_imu_src`) and `test_hostinfo` (3.12-only f-string in `tools/make_terrain_world.py`) — fixed.
- [x] `test_arena.test_full_cycle_with_mechanism_in_cluttered_arena`: now runs in competition mode and reaches DONE (recovery); debug mode still faults as before.
- [x] Original `test_imu_mount_calibration_on_a_rotated_imu` save failure was fixed in 30a606e; current accuracy miss (10.13° vs 8° on Python 3.13.17) is tracked in the test triage above.
- [x] `test_slam_crosses_the_arena_and_back_with_known_obstacles` (0.32 m vs 0.2), `test_does_not_give_up_and_sit_when_the_tag_is_hidden_then_visible_again` (0.381 vs 0.35), `test_depth_and_yolo_find_unknown_craters` ("no path"): the friend called them flaky, but they fail identically in every run on this branch -> REGR (In Progress). Full suite after GUI: 674 tests, these 3 failures + the fixed one, 0 errors. -> **closed 2026-12-26:** pass in the suite on 983a025 (`docs/KNOWN_TEST_FAILURES.md`, Group J); the hidden-tag one see seed 4 above

### 🟢 Housekeeping
- [ ] Write `caterpillar_autonomy/TERRAIN.md` (planned in PLAN_v7, never written): how the 3D terrain layer works, every key (`terrain:` in robot.yaml + `autonomy/terrain/__init__.py` DEFAULTS), how to set the risk / hard limits. Also `REALSENSE.md` (v7 numbers are in `caterpillar_autonomy/reports/V7_RESULTS.md` / `V7_PROGRESS.md`). — **blocked:** code work, small (document only): `TERRAIN.md` is written, `REALSENSE.md` is not
- [x] Fix the known failing/flaky tests (list in `.CLAUDE/CLAUDE.md`). -> **closed 2026-12-26:** the list is `docs/KNOWN_TEST_FAILURES.md` now
- [x] Reconcile doc drifts (2026-12-06 on `v7-realsense-3d`): stack README doc list (duplicate CALIBRATION.md, 7 missing docs), module tree (v7 / v8 modules), test counts (674), `docs/README.md` + `.CLAUDE/CLAUDE_INDEX.md` index every v7 / v8 doc, `docs/BRANCHES.md` 2026-12-06 status, USAGE.md section 20 (v8), three doc lines contradicted by the code (wheel radius, telemetry auth, terrain block).
- [x] Pin or constrain `requirements.txt` (all unpinned). — **done 2027-01-01:** `caterpillar_autonomy/requirements.txt` has lower and upper bounds for every required package
- [ ] Decide the fate of `rover-waypoints-code/` and `esp-ARM-dump-automation/` (superseded/experimental, undocumented, hardcoded config). — **blocked:** owner decides: archive or delete `rover-waypoints-code/` and `esp-ARM-dump-automation/`, or keep them?
- [ ] `webots-sim1..4` and `components/` are duplicates — **do not modify (owner)**; decide later whether to archive. — **blocked:** owner decides: archive `webots-sim1..4` and `components/`, or keep them as they are?
- [ ] Root `VERSION` (0.1) and `LICENSE` come from the Claude template; set real values for the rover. — **blocked:** owner decides: what version number and licence text for the rover (now 0.1 and MIT)?
- [x] Log file location: `CLAUDE-COMMON.md` says root `Claude_log.md`; this repo uses `.CLAUDE/CLAUDE-LOG.md` (recorded as a project override). — **done 2027-01-01:** recorded as a project override in `docs/agents/PROJECT_DETAILS.md:425`; nothing else open
- [ ] Consider migrating to `uv` (planned per `PROJ_STARTER.md`). — **blocked:** owner decides: move to `uv`, or stay with pip and venv for the competition?

- [ ] 4 cycles within 1800 s on medium and hard (best so far: easy 4/4 in 1728 s; hard 2/4, medium 1/4) — goal paused 2026-12-14 — **blocked:** needs a simulator run (PC low on RAM, 2027-01-01)
- [ ] Owner approval for the tilt-escape safety exception (recovery.tilt_escape) — **blocked:** owner decides: approve the tilt escape (reverse only while tilted)? It is ON by default (`recovery.tilt_stuck_s: 8.0`); 0 switches it off

- [ ] Zone mission (2026-12-14): Webots 4-cycle runs on easy/medium/hard with `--zones tools/zones_v7_terrain.json`; replace placeholder offsets with real ones. Implemented and unit-tested (`tests/test_zone_mission.py`). — **blocked:** needs a simulator run (PC low on RAM, 2027-01-01)

- [x] Straight reverse limit 0.5 m (2 m while excavating / dumping) in `SafetySupervisor` (2026-12-15, `tests/test_safety_reverse.py`) — verify in a visible Webots run (`tools/terrain_eval.py --webots --show`) that back-off / recovery still gets unstuck.

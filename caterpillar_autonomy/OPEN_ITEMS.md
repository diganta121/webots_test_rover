# Not done yet (2026-12-22, 11:45)

Nothing here has run on the real rover. Nothing is committed. "Latest code" = with the rock-memory fixes of 09:15.

## 1. Before the real rover moves
- [ ] This laptop: user is not in `dialout`; no RealSense udev rule; no serial board or RealSense was plugged in (checked 11:43). Steps: FIELD_TEST.md, "Tonight".
- [ ] `config/user_overrides.field.yaml` and `config/arena_2026_zones.yaml`: the EDIT lines are examples (zones, dump, walls, wheel radius, tag size, arena, tags).
- [ ] `config/user_overrides.yaml` does not exist: the field file still has to be copied there.
- [ ] `encoders.counts_per_rev` is null: wheel encoders never calibrated.
- [ ] Preflight has never given GO with the real boards and camera.

## 2. Known faults
- [ ] Stuck case: blocks are still touched now and then. Map obstacles now also stop the rover (`autonomy/core.py`, 2026-12-22 12:00). Webots, every run:
      built-in 2 of 3 clean (before: 0 of 2), one contact of 2.6 cm; Nav2 2 of 3 clean (before: 3 of 3), one contact of 0.4 cm.
      Too few runs to say whether the change made Nav2 worse. The Webots camera is blind closer than 0.6 m.
- [ ] Flat, 3 cycles, Nav2, seed 2: heading 11.4 deg off (limit 10). It starts 7.7 deg off, the error put into the start heading, and no tag corrects it in the first 24 s.
- [ ] Rough ground: easy3 skips most digs, medium fails (fast simulator).
- [ ] Wheels spinning on a slope or against a block: position runs ahead and the error ellipse does not show it.
- [ ] Reversing in recovery: stops only for rocks still remembered; there is no rear sensor.
- [ ] Self-test "Pose filter calibration" sets the tag error to 1 cm when the rover stands still: skip that step.

## 3. Not run in Webots on the latest code
- [x] flat 9x5, 3 cycles, built-in planner: 3 of 3 (digs within 0.27 m, dumps within 0.09 m)
- [ ] flat 9x5, 3 cycles, Nav2: all seeds with the map stop
- [ ] easy, easy2, easy3, medium, hard at 9x5
- [ ] 18x10 and no walls in range, flat (passed before the rock fixes: 3/3 and 1/1)
- [ ] rover's saved settings with Nav2 (passed 3/3 before the rock fixes)
- [ ] calibration (before the rock fixes, 3 passes: each 8 pass, 5 warn, 2 fail, 17 skipped; 3 of the skips have no real reason)

## 4. Never run
- [ ] 36x20; arena size not told to the rover (18x10, 36x20, no walls)
- [ ] 18x10, 36x20 and no walls on easy; 18x10 on medium
- [ ] v7_terrain_easy and v7_terrain_medium with `tools/terrain_eval.py`
- [ ] A test that moves the rocks and checks that map and path change
- [ ] Operator checks 3 times after today's changes
- [ ] The error ellipse in RViz, looked at by eye (the operator window was checked)

## 5. Unit tests and documents
- [ ] Last full run: 10 of 116 test files fail. `test_tools` passes alone. `test_arena` is new since the wheel radius was corrected.
      `test_near_memory` (40 s limit) and the rest fail on the original code too, `test_depth_slam` on another seed (1 of 6 in both versions).
- [ ] ROS package tests (28/28) not repeated on the latest code.
- [ ] EXPLORER.md: the results table is older than the rock fixes.
- [ ] FIELD_TEST.md says "built-in planner first": only on ground clear of obstacles, until the first fault in section 2 is fixed.
- [ ] The cause of the earlier field failure is likely (distance), not proven: there are no logs from that day.

## 6. Arm firmware pasted by the user (270 deg servos), checked on the PC only, firmware not changed
The repo still holds the older version (180 deg tables, locked). Do not flash that one by mistake. Do not run the arm from the rover software until 1-5 are settled.
- [ ] 1. Overload hold keeps the ordered angle, not the real one: a blocked servo keeps pushing, and JOINTS (also the retreat) is ignored while the current is high. Only RELAX frees it; the host never sends RELAX.
- [ ] 2. Overload, HOLD or RELAX during ARM_DOWN / ARM_UP / DUMP leaves it busy; after an overload, ABORT + a new ACTION never finishes (a JOINTS clears it).
- [ ] 3. ARM_DOWN / DUMP poses are for the old arm: yaw 90 = 45 deg to the side.
- [ ] 4. `robot.yaml` arm.joints: 180 deg servos, other limits and home. Angles are clamped without a message.
- [ ] 5. Current sensors: ZERO_MV / MV_PER_A not measured. Pins at 0 V = 16.5 A read, arm never moves; zero at 2.5 V = an 8 A overload is missed.
- [ ] 6. First JOINTS after power-up or RELAX jumps at full servo speed.
- [ ] 7. Host restart without a board reset: lower JOINTS / HOLD / RELAX numbers are ignored; a repeated ACTION number answers DONE without moving.
- [ ] 8. ARM reports the ordered angles (no feedback), no checksum, no stop when USB is lost, no E-stop input, GPIO14 (elbow) can pulse at power-up.

GOAL: carry out docs/agents/PLAN_NEXT.md (approved by the owner, "start"): make the failing Webots runs pass honestly, then prove it on one frozen commit. The plan file has the details; this text wins where they differ.

BASELINE: 983a025, 36 runs (easy, easy2, easy3, medium x layouts 1-3 x 3), logs in caterpillar_autonomy/logs/series_983a025. 35 valid: 2 PASS. easy + easy2 make 3 trips in 13 of 17; easy3 and medium never. Repeat easy2 layout 2 round 3 (was SLOW) first.

Rules: AGENTS.md, caterpillar_autonomy/CLAUDE.md. You decide, review and merge into nav/realsense-explorer; read every diff and log yourself. Each fix: cause from the logs, small fix, a unit test that fails without it, then 3 runs on 2 affected layouts.

ORDER
0. Write the 36-run table, top 3 causes, next 3 tasks into EXPLORER.md, TODO.md, HANDOVER.md. Commit.
0b. Webots at 1.5x, 2x, 3x and 4 at once. Use the fastest that gives the same trips and errors as 1x with no link losses; else stay at 1x and say so.
1. HEADING. Late IMU readings (up to 0.8 s old) step the heading back 14-26 deg in turns; imu.py only guards steps above 20 deg. Catch smaller ones with the wheels. A loose board must still be caught. Turning speed stays.
2. DIG. Owner: a dig may be 1.0 m off if rover AND arm touch no wall or obstacle and the rover enters no crater. Scorer checks the arm's reach first; report 0.5 m and 1.0 m. Rear camera corrects the position at the dig. The rover's error estimate becomes honest.
2b. Self-test that calibrates the rear camera: offset, direction, field of view, distance scale. No Ready button.
3. THIRD TRIP + FALLBACK. Fix "Nav2 aborted" at the dig. Nav2 fails: our planner takes over at once on the same floor map; healthy again: back to Nav2, also in mid-leg, no flipping. Same for RTAB-Map. Prove by killing each during a run. Fallback on in the scorer too.
4. BAD GROUND. The 8 cm step seen and forgotten (medium); stay off slopes and rocks; no better way: cross at an angle, tilt shared by both axes; back out at 22-23 deg on the own track, choose another way. Learn gyro drift while stuck.
5. LIDAR at camera height: extra stops only, "sees nothing" is never free ground, arm masked in every position = not seen, not used for position.
5b. GAZEBO simulator (Godot later) as one more adapter: raw wheel ticks, IMU, pictures, depth, LiDAR only. Truth goes to the scorer only; a test proves it.
5c. RL driver as a yardstick in simulation only, never on the rover. Stop if a short training run is not near ours.
6. FREEZE: whole test suite, no-wall proof (rover and cac.json settings), 36 runs, table against the baseline.

LIMITS: at most 3 attempts per item, then write down the cause and go on. A fix that makes another course worse comes out. 5b and 5c must not delay 0-4.

DONE MEANS: 0-5c done, or written down with cause and proof; every test failure on the frozen commit explained; no-wall proof passes; 36 valid runs in a table with trips, contacts, longest standstill. Targets, not conditions: easy and easy2 7 of 9 each, easy3 3 trips, medium no bad ground.

NEVER: motor commands to a real port; weaken SafetySupervisor, E-STOP, CH5, the 25 deg tilt stop or reverse rules; use arena walls; give the rover rock, crater or true positions; loosen a test or limit other than the 1.0 m above; push or touch main unless the owner says so; delete branches or data; commit user_overrides.yaml, logs or recordings. Stop only processes you started.

TRUTH: PASS only from zone_eval. SLOW, killed or overloaded runs and link losses do not count: repeat. All UNVERIFIED on the rover.

REPORT after each item, at most 6 lines: result with numbers, commit, what is open.

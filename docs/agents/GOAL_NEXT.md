GOAL: fix what the 12 runs on 91fbe1e exposed, then measure it honestly: one frozen commit, whole test suite explained, a Webots table of 36 runs. No new features.

You are the orchestrator: decide, review, merge. Subagents do the work, at most 2 at a time, own worktree, own files. Read every diff and log yourself before merging into nav/realsense-explorer. Rules: AGENTS.md, caterpillar_autonomy/CLAUDE.md. Facts: docs/HANDOVER.md, last section of EXPLORER.md, TODO.md "Found by the runs of 2026-12-25".

ORDER (each: cause from the logs first, then a small fix, a unit test that fails without it, then Webots)
1. HEADING JUMP. imu.py update_frame drops a jump > 20 deg for good. Hold it about 1 s: cancel it with the opposite step, take it when gyro or wheels confirm the turn. A loose board must still be caught. Rerun easy3 1 + 3, medium 1. Done: after a jump the heading is not > 10 deg off for more than 5 s.
2. CAMERA. Simulator camera 20 deg down, 0.60 m high, like the rover (now 12). Check which tags are read from the start zone and from 1-8 m. If tags are lost: report it, do not hide it with other settings. All later runs use 20 deg.
3. STUCK. easy3 1 + 2: what stops the turn, and is it really there? A rover that has not moved for 60 s needs another safe way out. Done: no run stands still > 90 s outside digs and dumps, no new contact.
4. TIME. Compare the runs with 3 trips (525-551 s) with easy 3 and easy2 1 + 3: where is the time lost? Take the largest loss only.
5. MEDIUM. Position up to 3.4 m off, lethal ground entered in all 3 layouts; medium 2 heading > 10 deg off for 247 s without a jump. Find the cause; fix it if the fix is small, else write it down.
6. LEFTOVERS. test_telemetry stvl (wait until the map has filled), seed for test_filters, depth scale error that starts in a picture gap.
7. FREEZE: merge, build ROS, whole test suite on that commit (no Webots beside it), tools/no_wall_proof.py with rover and cac.json settings. No code changes after it.
8. SERIES on a clean worktree of the frozen commit: easy, easy2, easy3, medium x layouts 1-3 x 3 repeats, ":9x5:real:real-v0.3", 3 cycles, 600 s, 60 s digs, tools/run_analysis/cac.json, sim_queue --max 3. All layouts once, then again, so that a cut-off is still fair.
9. WRAP UP: EXPLORER.md, TODO.md with commits, HANDOVER.md, commit.

LIMITS: at most 3 fix attempts per item, then write the cause down and go on. A fix that makes another course worse is taken out. Compare with 3 runs, not with one.

DONE MEANS: items 1-6 fixed or written down with cause and proof; every test file run on the frozen commit, each failure explained; no-wall proof passes; table with all 36 runs, passed or not, and trips, contacts and longest standstill per course. A pass rate is reported, not required.

NOT PART OF THIS (owner, real rover): Jetson camera, IMU recording in fast turns, tape measurements, wheels-raised checks, stop test, speed, arm. If the owner brings an IMU recording: compare its delay with sim_real imu_s before anything else.

NEVER: motor commands to a real port; weaken SafetySupervisor, E-STOP, CH5, tilt or reverse rules; use arena walls; give the rover rock or crater positions; loosen a test, limit or scorer; switch the arm on; push or touch main unless the owner says so; delete branches or data; commit user_overrides.yaml, logs or recordings. Stop only processes you started.

TRUTH: PASS only from zone_eval. Killed, SLOW or overloaded runs and runs with link losses do not count: repeat them. Everything is UNVERIFIED on the rover.

REPORT after each item in at most 6 lines: result with numbers, commit, what is open. At the end: the table, top 3 causes of failure, next 3 tasks.

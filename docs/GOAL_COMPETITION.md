# Goal script (paste the block after `/goal`)

```
Make the rover competition ready on branch work/competition-ready. Read AGENTS.md, docs/PLAN_COMPETITION.md, TODO.md (open items only) and the
final bot facts in robot.yaml bots.final. Target: CAC 2027, 10 min, at least 2 full dig-dump cycles, more if they fit, no wall, rock or crater.

DONE only when all are true, each shown with command output:
1. Every tests/test_*.py run one at a time (resumable, results in a file); no failure that the untouched nav/realsense-explorer code does not
   have, and each remaining failure listed with its cause.
2. Webots with the bots.final sensors (LiDAR, depth, front and rear camera, IMU, 30 s dig, 30 s dump), --no-walls: at least 3 seeds each of
   easy, easy2, easy3 with 2+ cycles in 600 s and no contact. medium reported as it is.
3. ROS workspace builds from a clean copy; Python 3.10 compiles every file; an ARM64 build tried, or said why it cannot be done here.
4. python tools/comp_preflight.py says GO with CATERPILLAR_BOT=final.
5. docs/BRINGUP_FINAL.md: the order of checks on the real bot, and every CALIBRATE value with how to measure it.
6. TODO.md cleared: every open item is either done with its proof, marked [R] (needs the bot) and put in BRINGUP_FINAL.md, or marked obsolete
   with the reason. Nothing is ticked without proof, nothing is silently deleted.

Order of work: reliability of 2 cycles > run time (measure where the seconds go first) > rear camera and backwards driving to save turns >
dump jerk > processing speed (profile first; C++ only for measured hot spots, with a Python fallback).

Limits: no motor commands to real ports; never weaken SafetySupervisor, E-STOP, CH5, tilt stop or arm protection beyond what I approved; motor
protocol unchanged; no loosened tests or scorers; do not edit my user_overrides.yaml; no push, no merge into another branch without my yes.
This PC ran out of memory: one heavy job at a time, at most 2 agents. Commit on the branch after each proven step. Say UNVERIFIED for anything
not tried on the bot. If a question only I can answer blocks a step, write it in docs/BRINGUP_FINAL.md, carry on with the rest, and report.
```

## Low-RAM version (no heavy sims; use while the PC is busy)

```
Branch work/competition-ready. Read AGENTS.md, docs/PLAN_COMPETITION.md, the open items of TODO.md and robot.yaml bots.final. The PC is low on
RAM: no Webots, no colcon build, no full test suite, no slow mission tests. Run only small unit test files, one at a time, and py_compile. No agents.
Write code, in this order, each with a small fast test and its own commit:
1. rear camera used for tag fixes on the way out and back, so fewer stops and turns to look;
2. drive backwards to the dump over ground the floor map measured as good (planner and mission, behind a setting, off until a sim proves it);
3. dump jerk: short back-and-forth while the gate is open (setting, off until tried);
4. timing log per cycle: seconds driving, turning, tag stops, dig, dump, standing;
5. preflight checks for both cameras, both IMUs, the LiDAR, and every value still marked CALIBRATE;
6. docs/BRINGUP_FINAL.md and a Jetson setup script for bots.final, from the Caterpillar_2027 deploy scripts;
7. software items in TODO.md; mark bot-only ones [R]; tick nothing without proof.
Keep a list in docs/TESTS_PENDING.md of every test and sim still to run for each change. No motor commands, no weakened safety or tests, no edits
to user_overrides.yaml, no push or merge without my yes. Say UNVERIFIED for anything not run.
```

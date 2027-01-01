# Handover, 2027-01-01 (Windows to Ubuntu)

- **Branch `work/competition-ready`** (from `c1474ef`, the code proven on the test bot). Not merged. Nothing newer has driven, in Webots or on the rover.
- **Next:** run every `caterpillar_autonomy/tests/test_*.py` one at a time and compare failures with `c1474ef`. On Windows only 7 of 214 ran; `test_ai` failed there, not yet compared.
  Earlier known failures on `c1474ef`: `test_search` 1, `test_sim_missions` 1, `test_learned_map` 2, `test_testbot_course` 1.
- Then: Webots with the `bots.final` sensors and `--no-walls` (`docs/TESTS_PENDING.md`), ROS clean build, Python 3.10, then `docs/BRINGUP_FINAL.md` on the bot.
- The arm is being done by someone else: home angles disagree (`arm.joints.*.home_deg` vs `arm.guard.home_deg`), theirs to set.
- Goal text: `docs/GOAL_COMPETITION.md`, plan: `docs/PLAN_COMPETITION.md`. Owner decisions: end of `DECISIONS.md`.

---

# Handover, 2026-12-25 night (native Ubuntu)

What a new session needs that is not obvious from the code. Task list: top of `/TODO.md`. Results: `caterpillar_autonomy/EXPLORER.md`. Decisions: `DECISIONS.md`.
Made on Windows + WSL until 2026-12-25, since then on native Ubuntu 24.04, with Webots. **Nothing of December 24/25 has been driven on the real rover.**

## Where things are
- **`nav/realsense-explorer` is the current code (pushed 2026-12-25 night).** `main` is the same (owner's order, 2026-12-25 night). `jetson/realsense-fix` (only the RealSense fix on the older main ec93f4f) is in it and not needed any more. `perf/terrain-step` is still ec93f4f: old, can crash in the tag detector. `update-main-2026-12-24` is not needed any more.
- Only on the Windows PC, not in git: recordings of the real rover, `config/user_overrides.yaml`, all run logs (`webots_floor/caterpillar_autonomy/logs/eval`), pictures from the recordings (they show
  the lab: they stay local). `mechanism_esp32_v2.ino` has a spacing change there that is not ours: not committed.
- Native Ubuntu works: build, check, simulators, Webots, tests. `scripts/install_ubuntu.sh` was only run with `--dry-run`. Jetson: RealSense by `rover.sh fix-realsense` (JETSON.md), never tried there.

## Goal and score
3 full dig-dump trips in 600 s, no rock / crater / wall touched, dig within 0.5 m, sand on the berm, no use of the walls. A run counts only when `zone_eval` says PASS; aborted runs are not passes.
A command: `python tools/sim_queue.py --label NAME --cycles 3 --sim-limit 600 --overrides @tools/run_analysis/cac.json --cases "easy3:9x5:real:real-v0.3|2"` (`|2` = layout 2,
`:real` = all measured rover errors, `:real-v0.3` = 0.3 m/s, `:pile` = sand after each dump). Results: `logs/results_NAME.txt`. A run takes about 8 - 12 min and needs 2.5 - 3 GB of free memory.
Analysis scripts: `caterpillar_autonomy/tools/run_analysis/README.md`.

## Work in progress, night of 2026-12-26 (local branches, nothing pushed since 501c5b5)
Plan: `docs/agents/GOAL_NEXT.md`, `PLAN_NEXT.md`. Branches, worktrees `/home/dig/.claude/jobs/ca0c7f94/tmp/wt-<name>`:
- `work/integ` = speed option (`--speed-factor`, only 1x checked, 2 runs) + dig scorer 1.0 m with arm check + dim tags. Webots runs `dig1..3` (easy 3, easy2 2) going from 02:17: `wt-integ/caterpillar_autonomy/logs/results_dig*.txt`. Do not change that worktree before they end.
- `work/heading` ac112e1: late IMU readings (`autonomy/imu_late.py`), unit-tested, NOT reviewed, NOT in Webots. Next: review, merge into `work/integ`, easy + easy2 x 3. Weak spots: 2 s jam, loose board 13 of 150 against 9 before.
- `work/ground`: 60 s memory of steps, gyro drift while wedged, slope cost: not reviewed. `work/native`: our driver takes over from Nav2 (plan reviewed, S1-S4). `work/rearcal`: rear camera calibration.
- Not started: LiDAR, Gazebo (Godot later), RL yardstick, 2x trial, freeze and 36 runs. Open: one dig 1.24 m off (run `sp1x` easy 1), cause not looked at.

## Newest: frozen commit 983a025, 36 runs (2026-12-26) = the baseline
**2 of 36 valid Webots runs PASS.** Easy + easy2: three trips in 14 of 18; easy3 + medium: 0 of 18. Causes: (1) late IMU readings step the heading in turns, (2) digs 0.51 - 0.88 m off while the rover
believes about 0.2 m, (3) bad ground and getting stuck, up to 324 s at one spot. Table: last section of `EXPLORER.md`; next tasks: top of `TODO.md`; goal and plan: `docs/agents/GOAL_NEXT.md`.
173 of 177 test files pass, no-wall proof passes; failures: Group J in `KNOWN_TEST_FAILURES.md`.
On on the real rover too (owner 2026-12-26), UNVERIFIED there: `ekf.redraw_stuck_s`, `ekf.tag_heading.drift_from_tags`. **Real camera at 20 deg down: may read no tag beyond 1.5 m, check first.**

## Before that: frozen commit 91fbe1e, all rover errors, digs of 60 s, one run each
**0 of 12 PASS; 3 of 12 make three trips.** Details and causes: last section of `EXPLORER.md`.

| Course | Layout | Trips | Time | Why it is a FAIL (`zone_eval`) |
|---|---|---|---|---|
| easy | 1 | **3** | 551 s | way measured 6.2 % off; heading up to 11 deg off |
| easy | 2 | **3** | 532 s | heading up to 12 deg off |
| easy | 3 | 2 | 416 s | no time for trip 3 by its own clock; heading up to 12 deg off |
| easy2 | 1 | 2 | 423 s | no time for trip 3 by its own clock |
| easy2 | 2 | **3** | 525 s | heading up to 13 deg off |
| easy2 | 3 | 2 | 459 s | no time for trip 3 by its own clock |
| easy3 | 1 | 0 | 600 s | stood still 465 s; dig 0.66 m off; way 10.2 % off; heading up to 37 deg off |
| easy3 | 2 | 1 | 600 s | stood still 247 s; wall touched; way 6.4 % off; heading up to 13 deg off |
| easy3 | 3 | 1 | 464 s | rock touched; into lethal ground once; dig 0.72 m off; way 6.9 % off; heading up to 26 deg off; position less sure than believed |
| medium | 1 | 0 | 588 s | FAULT (depth camera blind 20 s); wall touched; 22 x lethal ground; heading up to 39 deg off; position less sure than believed |
| medium | 2 | 0 | 600 s | dig 1.03 m off, bucket beyond the wall; wall touched; 20 x lethal ground; way 9.6 % off; heading up to 14 deg off |
| medium | 3 | 1 | 486 s | no time for trip 2 by its own clock; 2 x lethal ground; way 6.1 % off; position less sure than believed |

The same course gives 1, 2 or 3 trips from run to run: **one run proves nothing, compare at least 3.** Next steps: `TODO.md`, "Found by the runs of 2026-12-25".

## What we learned (do not find it out again)
- **Root cause of most failures: position drift while turning on slopes or slipping.** 0.3 m in one hard turn (easy3 layout 2, 58 s), 0.27 m in 8 s (medium, 286 - 294 s: the crater was
  remembered, but seemed 0.69 m away when it was 0.04 m). Ideas not tried: slower turns on slopes, less trust in the wheels while turning, a look at the tags more often.
- **Heading fix** (`ekf.tag_heading`): with it 3 trips on two courses, without it 1 and 2 and a wall touched. On on the rover since 2026-12-25.
- **Lanes** save no time: they only lift the ground speed limit, which costs 1 - 7 m of driving per run. Time is lost in bends, at goals, by slip and by getting stuck.
- **Stuck check:** Nav2 needs 15 s to notice a standstill, the camera 5 s. Tuned on the same 29 runs it was checked on. The older `jam.py` detector stays off (2 of 6 found, 3 false).
- **A big tag correction** (> 1 m) threw away the freshly measured map with the crater in it. Dangerous cells are now moved and kept (`terrain.anchor.keep_grow_m`); not driven in Webots.
- **Sand pile:** the simulators left none. Kinematic simulator: no trouble with 1.10 m arm reach, body touches the pile's foot with 0.60 m. Pile size and reach are guesses.
- **0.2 m/s is too slow** for 3 trips (2 trips); the rover is set to 0.15.
- An old "3 trips" record without `cac10` is worth little: 67 of 142 dumps before it missed the berm because of the heading.

- **IMU:** a heading jump over 20 deg is dropped for good (`imu.py`); with a late IMU the heading then stays wrong until a tag is seen. Behind three of the worst runs. Not fixed yet.
- **Tag detector:** the package `pupil_apriltags` crashes the whole program now and then; always use `autonomy/pupil_safe.py`.
- **Sensor guard:** on a hill the floor ahead looks 1.4 x too deep. That is a doubt (slow), not a fault.

## Real rover: said by the owner on 2026-12-25
- All motors were rewired after 2026-12-16 (then it turned opposite to every command). `invert_forward` + `invert_turn` in `user_overrides.field.yaml` fit the recording of 2026-12-22.
- Camera about 60 cm high, about 20 deg down. Sideways tilt, forward and sideways place: not known. Tape measurements come later.
- A dig takes about a minute. Dump time (12 s) and arm reach (1.10 m) are still guesses.
- Measured before: drove 2.3 x the commanded speed; no recording holds usable wheel counts.
- **Risk, calculated only:** 20 deg down leaves the upper picture edge just 1.6 deg above level. On flat ground it sees up to 0.63 m high at 1 m and 0.71 m at 4 m. Our tags (centre 0.45 m, top 0.54 m) just
  fit; with the nose 5 deg down, or tags hung higher, they are cut off. The simulator camera looks 12 deg down, so no run shows this. Check at the rover: does it read all three tags from the
  start zone and from 4 - 8 m? If not: less tilt.

## Rules that stay
- No motor command to a real port before the owner confirms wheels raised and cut-off in reach. The motor protocol is the owner's. SafetySupervisor last, never weakened.
- No LiDAR in the explorer, no reversing blind (only on the own fresh track, 2 m at most), never give up a target, never tell the rover where rocks and craters are.
- **The floor map holds only what the rover measured in this run** (owner 2026-12-25; in every profile since 7c37127, `tests/test_fresh_map.py`).
- The rover starts with what the good Webots runs used (owner 2026-12-25; list and how to switch back: `FIELD_TEST.md` section 9). Anything newer stays off in `profiles.hardware` until Webots proves it. Settings only in `config/robot.yaml`. Python 3.10.
- Push to `main` only when the owner says so (done once, 2026-12-25), no force push. At most two agents at a time, small tasks.

## Working notes
- Never copy a work tree with unfinished edits into the simulator copy: runs then test nobody's code. Sync one exact commit (`git archive <commit>`).
- The full test suite takes long; `test_recovery` alone 15 min. `test_rates.test_run_forever_reaches_the_rate` fails on a busy computer.
- Git Bash on Windows: `MSYS_NO_PATHCONV=1` for `wsl` paths, but then `git -C /c/...` fails: write `C:/...`.

## Questions for the judges
May the rover keep to a boundary calculated from its own position? May the camera use patterns behind the clear walls? Cut the team appendix from `NO_WALLS.md` before they get it.

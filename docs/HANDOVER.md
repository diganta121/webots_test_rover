# Handover, 2026-12-25 evening (work paused by the owner)

What a new session needs that is not obvious from the code. Task list: top of `/TODO.md`. Results: `caterpillar_autonomy/EXPLORER.md`. Decisions: `DECISIONS.md`.
Everything was made on Windows + WSL and Webots. **Nothing of December 24/25 has been driven on the real rover.**

## Where things are
- **`main`** on GitHub is the current code (owner's order, 2026-12-25). `nav/realsense-explorer` and `perf/terrain-step` are the same. `update-main-2026-12-24` is not needed any more.
- Only on the Windows PC, not in git: recordings of the real rover, `config/user_overrides.yaml`, all run logs (`webots_floor/caterpillar_autonomy/logs/eval`), pictures from the recordings (they show
  the lab: they stay local). `mechanism_esp32_v2.ino` has a spacing change there that is not ours: not committed.
- The Ubuntu path (`scripts/install_ubuntu.sh`, `rover.sh` without WSL) was never run on a real Ubuntu machine by us; only syntax-checked and used inside WSL.

## Goal and score
3 full dig-dump trips in 600 s, no rock / crater / wall touched, dig within 0.5 m, sand on the berm, no use of the walls. A run counts only when `zone_eval` says PASS; aborted runs are not passes.
A command: `python tools/sim_queue.py --label NAME --cycles 3 --sim-limit 600 --overrides @tools/run_analysis/cac.json --cases "easy3:9x5:real:real-v0.3|2"` (`|2` = layout 2,
`:real` = all measured rover errors, `:real-v0.3` = 0.3 m/s, `:pile` = sand after each dump). Results: `logs/results_NAME.txt`. A run takes about 8 - 12 min and needs 2.5 - 3 GB of free memory.
Analysis scripts: `caterpillar_autonomy/tools/run_analysis/README.md`.

## Where it stands: all rover errors on, one run each, none passes
| Course | Best on recent code | What is wrong |
|---|---|---|
| easy2 layout 1 | 3 trips, 423 s | heading up to 17 deg off |
| easy3 layout 2 | 3 trips, 505 s; the two later runs 1 and 2 trips | a dig 0.56 m off; stuck against stones |
| easy3 layout 3 | 2 trips, about 420 s | no time for a third by its own clock |
| medium layout 1 | 0 trips (without errors: 3 trips, 456 s) | drives into the crater at (6.05, 1.50) |

The same course gives 1, 2 or 3 trips from run to run: **one run proves nothing, compare at least 3.** These times count a dig as 24 s; the owner says about 60 s, which adds 108 s.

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
- **The floor map holds only what the rover measured in this run** (owner 2026-12-25; not guaranteed in every profile yet: first item in `TODO.md`).
- The rover starts with what the good Webots runs used (owner 2026-12-25; list and how to switch back: `FIELD_TEST.md` section 9). Anything newer stays off in `profiles.hardware` until Webots proves it. Settings only in `config/robot.yaml`. Python 3.10.
- Push to `main` only when the owner says so (done once, 2026-12-25), no force push. At most two agents at a time, small tasks.

## Working notes
- Never copy a work tree with unfinished edits into the simulator copy: runs then test nobody's code. Sync one exact commit (`git archive <commit>`).
- The full test suite takes long; `test_recovery` alone 15 min. `test_rates.test_run_forever_reaches_the_rate` fails on a busy computer.
- Git Bash on Windows: `MSYS_NO_PATHCONV=1` for `wsl` paths, but then `git -C /c/...` fails: write `C:/...`.

## Questions for the judges
May the rover keep to a boundary calculated from its own position? May the camera use patterns behind the clear walls? Cut the team appendix from `NO_WALLS.md` before they get it.

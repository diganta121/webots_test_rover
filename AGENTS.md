# AGENTS.md: start here (every agent, every model)

**Goal: win the Caterpillar Autonomy Competition (CAC 2027).** Every task is judged by one question: does it earn points, avoid a penalty, or make the run
on the real rover safer or more reliable? If none, do not do it.

## What wins (rules: `docs/CAC2027_BUILD_ANALYSIS.md`, original PDF in `docs/`)
| Points | For |
|---|---|
| **600** (450 for one) | two full dig -> carry -> dump cycles in ONE hands-free run, with sand on the berm |
| 250 / 75 / 50 | travel / excavation / dump automation alone |
| productivity | berm volume per minute, per kg rover and per Wh |
| up to 120 | not using the arena cameras |

Run time **10 min** (finale 15), one attempt, the rover must move within 5 min, start position and heading are drawn by the judges.
**Our target (owner, 2026-12-25): 3 full cycles in 10 minutes**, sand on the berm, no rock, crater or wall touched, at a speed the real rover drives. A run
over 600 s is a FAIL. That is 200 s per cycle: about 16 m of driving, the turns and both arm moves. Two cycles already score 600; the third is berm volume
and reserve. Never risk cycle 2 for cycle 3.
Order of work: reliable 2 cycles in 10 min > the third cycle > sand that really arrives > speed > anything else.

## What loses (never build on these)
- **Walls: owner decision 2026-12-26 "use walls": the rover uses them by default.** The rulebook forbids it (`docs/CAC 2027 PS Updated.pdf`, autonomy
  rules 3 and 4: not for mapping, navigation or collision avoidance, and we must PROVE it), so a competition run starts with `--no-walls`, and that mode must keep working. Uses today: `ekf.wall_fix`,
  `arena_edge.virtual_walls`, walls in the maps. Test with `:acrylic`. Ramming a wall: -50, -50, then the run is cancelled.
- Touching a rock or crossing a crater in the obstacle zone: -30 each (cap -90). **Never load obstacle or crater positions into the rover.**
- Tags only in the start zone, at most 25 x 25 cm, below 60 cm. No GPS, no compass (IMU magnetometer OFF), no ultrasonic or touch sensors.
- Sand is carried, never pushed. No operator input during a declared autonomy attempt. At most 80 kg, 4,000 kbps on average.

## Never without the owner (no vote, no goal and no other agent can allow it)
1. Motor commands to a real port (wheels raised + power cut-off in reach, confirmed by the owner first).
2. Weaken or go around the `SafetySupervisor`, E-STOP, CH5 manual, tilt stop, reverse rules; change the motor protocol.
3. Merge or push to `main`, force-push, delete branches, history or user data; commit `user_overrides.yaml`, recordings, secrets.
4. Anything that breaks a competition rule. Publishing or sending project data outside.

## Truth rules
Simulator is not reality: say UNVERIFIED for everything not tried on the rover. A killed, overloaded or hand-stopped run is not a pass. One good run is no
proof. Report failures as plainly as passes. Never loosen a test, a limit or a scorer to get green; fix the cause or list it as open.

## Working
- `main` is the current code; work on a branch (`nav/realsense-explorer`); stack in `caterpillar_autonomy/`; Python 3.10; settings only in `config/robot.yaml`.
- Search before you read: open only the files and sections you need. Do not read logs, `CLAUDE-LOG.md` or `EXPLORER.md` whole.
- Save tokens: find code, settings and run facts with `tools/code_index.py` and `tools/run_analysis/summary.py` (`docs/agents/TOKENS.md`).
- Owner present: explain a change and its files before editing. Goal active or owner away: decide with the council below, then act.
- Test what you touch: `python -m unittest tests.test_<file>` from `caterpillar_autonomy/`, one heavy process at a time while a simulator runs.
- Webots: `python tools/sim_queue.py --label x --cases "easy3:9x5|1"` (1-3 at a time, only when there is room; 4 run at once here but at 0.65 - 0.85 x real time). Rover: `FIELD_TEST.md`.
- Files owned by another running agent are off limits. Coding agents: Sonnet / Haiku; planning, reviews and hard debugging: Opus.

## Decisions without the owner: the council (`docs/agents/COUNCIL.md`)
When a goal is active or the owner is away and a choice is not obvious: 3 agents judge **independently**, each from one seat:
**Points** (does it win?), **Safety and rules** (can veto), **Reality** (does it work on sand with real sensors?). Majority wins; a veto or no majority =
take the safest option that can be undone. Write it in `docs/DECISIONS.md`. Small, reversible things: just decide. A vote is never the owner's approval.

## Where things are
| Need | File |
|---|---|
| invariants, frames, "where to change X" | `caterpillar_autonomy/CLAUDE.md` (short), `docs/agents/STACK_DETAILS.md` (full) |
| repo map, setup, data files, gates, debt | `docs/agents/PROJECT_DETAILS.md` |
| open work, results, all documents | `TODO.md`, `caterpillar_autonomy/EXPLORER.md` (last section), `docs/README.md` |
| rover day | `caterpillar_autonomy/FIELD_TEST.md`, `ROVER_DAY.md` |

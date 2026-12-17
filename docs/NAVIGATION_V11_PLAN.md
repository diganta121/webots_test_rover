# Navigation overhaul (v11): plan, requirements and how-to

Status: **PLAN ONLY. No code has been written for it.** Written 2026-12-12. Owner approved the scope; implementation starts only on the owner's "go".
Branch base: `integration/2026-12-10` (the look-around recovery, `recovery.py` kind `stuck`, is already done there, uncommitted).

## 1. Why (what the logs showed)

Webots stage-6 runs `20261212_135933` and `142348`:

| Symptom | Count / evidence | Root cause |
|---|---|---|
| Rover soft-locked in the start area; moved only after the LiDAR was switched off | hill read as a wall | The 2-D LiDAR cannot tell a slope from a vertical wall. The terrain layer that could explain it is off (`terrain.enabled: false`) and its planner is not wired to the navigator. |
| Lost its global position, then drove forward and back at a wall | `pose doubtful` x19 | The pose filter starts at the layout start pose with ±0.15 m confidence (`core.py:237-241`). `App.rebuild` does it again. The rover was about 1 m / 40° off and sure of itself. |
| `avoid: blocked, reversing would be blind: giving up (NO_PATH)` | x16 | AVOID livelock (known open item): AVOID reverses, "obstacle behind" stops it, MAP drives forward again. |
| 18 GOTO→RECOVER cycles, `pivot blocked` x29 | | Consequence of the three above. |

## 2. Scope, and what is kept

In scope (owner's choice): slope-aware LiDAR map, AVOID / back-off livelock rework, terrain planner steers the navigator, the rover **finds out where it is and which way it points** instead of trusting the start pose, and a depth fix ("keep what works, rewrite what is broken").

**Kept unchanged:** Mission, SafetySupervisor (always last), Recovery ladders, turn guards and spin cap (720°), the Navigator approach PID and search states, FSM spec / timeline mechanism, pose filters (UKF / bank), SLAM, adapters, motor firmware protocol.

**Simulators:** the kinematic sim (fast regression, already has terrain) plus headless Webots stage 6 (acceptance). Nothing runs on the rover until the owner confirms wheels raised and a power cut-off in reach.

## 3. Phase map

| Phase | Goal | Depends on | Exit test |
|---|---|---|---|
| 0 | Reproduce the failures in the fast sim | none | `tests/test_nav_overhaul.py` fails today (baseline) |
| 1 | Global localisation | 0 | wrong-start tests pass; LOCALIZE state |
| 2 | Slope-aware map | 0 | hill scenes: hill is soft cost, wall stays lethal |
| 3 | AVOID / NO_PATH rewrite | 0 | no livelock in the forced-wall scene |
| 4 | Terrain planner steers | 2, 3 | medium / hard terrain tour completes with `terrain.steer` |
| 5 | Webots acceptance + marker-1 visual confirmation | 1-4 | metrics table below |

Phases 1, 2 and 3 are independent of each other after Phase 0 and can be done in any order. Recommended order: 0, 3, 1, 2, 4, 5 (3 is the smallest and removes the most visible symptom).

---

## Phase 0: reproduce in the fast sim

**Requires**
- A Python venv in `caterpillar_autonomy/` (none exists; use `py -3.10` to stay at the compatibility floor, `pip install -r requirements.txt`).
- The kinematic sim terrain already exists: `autonomy/sim/terrain.py` (presets easy / medium / hard, `world_overrides(name)`, `LAYOUT_START`), `kinsim` terrain hooks (`_lidar_scan_terrain`, `_render_depth_terrain`, `_terrain_grip`, `_terrain_contact`). Nothing new is needed in the sim itself.
- Harness: `tests/harness.py` (`run_mission`, `test_overrides`, `front_of_cfg`), `tests/terrain_scenes.py`, `tests.IsolatedTest` (invariant 18).

**How**
1. Create the venv and run `tests.test_recovery` once to prove the setup.
2. Add `tests/test_nav_overhaul.py` (derive from `IsolatedTest`). Scenes:
   - *Hill at the start*: stage 5 and 6 tag tour inside `world_overrides("medium")` and `("hard")` from the layout start. Asserts: mission reaches DONE, no collision, no `tip_over` / `fall` sim events, recoveries below the budget. This is the **baseline and is expected to fail** if the soft-lock reproduces. Record the failure text in the log.
   - *Wall behind and wall ahead*: a forced scene for the AVOID livelock (used by Phase 3).
   - *Wrong start pose*: used by Phase 1.
3. Extend the harness with a start-pose offset option: the sim is built at the true pose, the core is told a different one (or none). It must not touch `user_overrides.yaml` or `data/` (invariant 5).
4. Find where the Webots hill comes from (`worlds/lunar_arena.wbt` vs `v7_terrain_*.wbt`; `tools/make_world.py`, `tools/make_terrain_world.py`) and note it, so Phase 5 uses the matching world.

**Done when:** the baseline tests exist, run in under a few minutes each, and the failures are written down.
**Invariants touched:** 5, 18. **Hardware impact:** none.

---

## Phase 1: find out where it is and which way it points

### Requires
- Inputs: the first LiDAR scans (robot frame), the layout walls (`cfg["_world"]`, `sim.arena`), tag detections from vision, IMU heading (arbitrary zero, magnetometer **off** per the rulebook), encoders when present.
- Existing pieces to reuse: `zones.PoseCheck` (LiDAR vs arena walls), `slam` scan matcher, `ekf.pair_fix` / `tag_fix_with_yaw`, `recovery._look_around`, `memory.load_pose`, the `SEARCH_SCAN` full pivot.
- New: `autonomy/localize.py` (`Localizer`), a `LOCALIZE` mission state, a `localize:` block in `config/robot.yaml`.
- Hard fact: the 9 × 5 m arena is symmetric, so pure LiDAR wall matching has up to four equal hypotheses (180° flips, mirror). Tags or the asymmetric obstacle layout must break ties. If they cannot, the rover stays in LOCALIZE and reports it. **It never guesses.**

### How
1. **Hypothesis search.** Coarse grid over x, y, yaw inside the arena. Score each pose by how well the scan points fall on the layout walls (distance-to-wall transform, built once from the arena). Refine the best few with a fine local search. Reuse the `PoseCheck` scoring rather than writing a second one.
2. **Acceptance rule.** Accept the best hypothesis only if its score beats the second-best by a margin (`localize.margin`) **and** the absolute fit is good (`localize.min_fit`). Otherwise keep collecting scans.
3. **Tie-breaking.** Tag sighting during the pivot: expected-vs-seen tag bearing/range under each hypothesis (the same check `PoseCheck` does). Two tags, or one tag plus the wall fit, normally decides. Obstacles from the layout may be added as extra evidence later; not in the first version.
4. **Data gathering.** LOCALIZE state holds the wheels still except for one guarded full pivot (the `SEARCH_SCAN` pattern: spin cap respected, turn guards used, `DriveCommand.pivot_clear` only where invariant 1 already allows it). Scans taken while spinning fast are smeared, so use only scans under `lidar.map_max_wz_rad_s` or short windows between turn segments.
5. **Modes** (`localize.mode`):
   - `known`: today's behaviour (start pose trusted, tests unchanged). Default for the kinematic sim and tests.
   - `verify`: trust the start pose, but compare it with the first scan(s) and the first tag. On disagreement, mark the pose doubtful (`core.plaus["doubtful"]`), widen the filter, and run the global search. Default for Webots and hardware.
   - `global`: start the filter with a very wide sigma (`ekf.init_pose` with large std) and enter LOCALIZE; no driving until it is accepted.
6. **Core wiring (`core.py`).** At the start-pose block (lines 237-250) pick the sigma from the mode. Feed the accepted pose to `ekf.init_pose` or `apply_correction` with honest sigmas, record the event, and then release the mission. Mission gets a LOCALIZE state in front of the first step; the recovery ladder gets a kind for "could not localise" that ends in a fault with a plain message (competition mode may retry after a short reposition).
7. **Rebuild fix.** `App.rebuild` and `core.apply_filter_config` must carry over `ekf.x` and `P` (the pattern already exists near `core.py:400`) rather than re-initialising at the layout start. If the rover was moved while rebuilding is not detectable, widen P.
8. **Resume.** `memory.resume_pose` stays, but its std is never allowed to be tighter than the age of the file justifies.
9. **Config and docs.** All thresholds in `robot.yaml` with comments; `CALIBRATE` marker where a value is a guess. Document in `NAVIGATION_V11.md` and `USAGE.md`.

### Tests
- Wrong start (0.8 m / 25° and 1.0 m / 40° off, and a 180° flip): `global` and `verify` end with a pose within tolerance and the tour completes.
- Symmetric ambiguity: with no tag visible, the Localizer must **not** accept (assert it stays in LOCALIZE and reports why).
- A correct start in `verify` mode must not be demoted (no false alarm).
- Rebuild keeps the pose (new test in `test_arena_reset` style).
- Invariant 15 (pose filter API parity) and `test_filters` still pass; Python 3.10 syntax.

### Risks
- The spin-and-scan takes time in the competition clock: keep `verify` fast on the happy path (no spin when the first scan already agrees).
- A wrong acceptance is worse than a slow one: the margin must favour waiting.

---

## Phase 2: slope-aware obstacle map

### Requires
- Terrain stack: `autonomy/terrain/` (`traversability`, `planner.TerrainPlanner`, `runtime.TerrainRuntime`, `elevation`). Today `terrain.enabled: false`; the webots profile needs depth on and terrain on.
- Hook points: `core._lidar` (about line 951) and the `grid.integrate` calls (about lines 814, 1037, 1087, 1104); the terrain call in `_depth` (lines 1088-1093: `terrain.step`, `grid.set_terrain(planner_mask)`).
- Map side: `lidar_proc.OccupancyGrid` (`set_terrain`, `inflated()`, `field()`), `potential.PotentialField.cost_map`, `lidar_proc.astar` (multiplies the step cost with the cost map).
- Invariant 16 constrains this phase (see below).

### How
1. **With depth (main path).** Classify each LiDAR hit cell with the traversability layer. Slope under the hard limit: write it as SOFT cost (it goes through `cost_map`), not as a lethal cell. Slope over the limit, a step, or a crater: stays lethal. Unknown (no depth coverage): stays lethal (fail safe).
2. **Persistence.** The slope classification must be part of the grid evidence so `grid.rev` is bumped (`_dirty()`); otherwise the potential field is stale (invariant 16).
3. **LiDAR-only fallback.** A hit cell on a slope shows a signature a vertical wall does not: the apparent surface moves as the rover approaches, and the range to it changes less than the rover's own motion suggests. Downgrade such cells to "suspect slope": soft cost plus a requirement that the safety supervisor's own corridor still stops the rover on a real contact. Keep this conservative and gated by evidence over several scans.
4. **Safety stays last.** The supervisor does not use this classification; it keeps its own corridor from raw LiDAR/depth. A mis-classified wall still stops the rover at the corridor, never reaches a collision through the planner alone.
5. **Switch.** `lidar.slope_aware: false` restores the old behaviour exactly (default for the kinematic regression suite so old tests stay valid; default true for the webots profile only after Phase 5).
6. **Invariant 16 exception.** The rule "lethal set never smaller than the old inflation" is relaxed **only for cells classified traversable slope**, and only while `slope_aware` is on. Record this in the stack `CLAUDE.md` in the same commit, with the owner's explicit approval.

### Tests
- Terrain scene with a gentle hill across the route: A* finds a path over/around it, rover reaches the tag, no `tip_over`.
- Steep hill and a wall: remain lethal; the rover does not try them.
- Flip `slope_aware` off: the old behaviour is reproduced (regression guard).
- `tests/test_terrain_planner.py` and the potential-field tests still pass (cost_map equivalence on random grids).

### Risks
- Calibration of the slope limit (`CALIBRATE`): never measured on the real rover; keep the first value conservative.
- Depth noise on real sand (unverified); a false "traversable" is the dangerous direction, hence fail-safe defaults.

---

## Phase 3: rewrite the AVOID / NO_PATH behaviour

### Requires
- Code: `navigator.py` `_plan_avoid`, `_avoid`, `_may_reverse`, `_blocked_cycle`, `_nopath_expired` (about lines 545-790), the trigger block that goes into AVOID (lines 556-574).
- `fsm_spec.py` nodes and edges, `Navigator.node()` if a search sub-state is added, annotation through `_go` / `_sub` (a change nobody annotated fails `tests/test_fsm.py`).
- Config under `lidar.*` (`avoid_trigger_s`, `avoid_backoff_after_s`, `avoid_backoff_m`, `avoid_backoff_needs_known`, `avoid_timeout_s`, `avoid_stuck_s`, `avoid_extra_*`) and `approach.blocked_cycles`, `blocked_arrive_m`.
- Reuse: `turnguard.guarded_turn` / `_turn_bad` / `_pivot_watch`, `SpinGuard` (spin cap), `recovery` kind `no_path` and `stuck`.

### How
1. **Name the failure.** The livelock is a three-way loop: AVOID reverses, `c.blocked` ("obstacle behind") stops the back-off, MAP sees the straight way and drives forward into the same blocked cell. Fix the cause (no memory of the blocked cell), not the symptom.
2. **Cooldown.** After any back-off, for `lidar.avoid_cooldown_s` forbid MAP/VISUAL from driving toward the cell that blocked. During the cooldown the navigator may only plan around it or turn.
3. **Escape ladder** replacing "reverse blindly or give up":
   1. guarded pivot toward the side with free space (uses the grid and the LiDAR sectors; inside the spin cap, turn guards on);
   2. short arc out (forward or back, only if `_may_reverse` is satisfied);
   3. re-plan; with the terrain planner when Phase 4 is on;
   4. hand NO_PATH to the mission (recovery ladders handle it, including the look-around).
   Every rung writes its own `why` through `_go` / `_sub`.
4. **Blocked-cell memory.** Add the blocked cell to `block_spots` and let `_blocked_cycle` count by cell, not just by robot position, so a pivot does not reset the count.
5. **Do not widen what works.** `_may_reverse` stays (never reverse onto floor not seen free); `avoid_backoff_needs_known` stays on. The NO_PATH time-outs stay as the last rung.
6. **FSM spec.** New nodes / edges for the pivot and arc rungs, with `desc` and coordinates; run `tests/test_fsm.py` until `SpecCompletenessTests` and `TimelineSimTests` pass.
7. **Docs.** Remove the "back-off livelock" item from the stack `CLAUDE.md` open items and TODO debt item 4 only after the test below passes in both sims.

### Tests
- Forced scene: wall ahead and wall behind: the rover must reach NO_PATH or escape within a bounded time; it must **not** alternate AVOID/MAP more than N times (assert on the timeline).
- `tools/fuzz_core.py --gen 2 --replay 28` (the original reproduction) passes.
- `tests/test_avoid_hold.py`, `tests/test_fsm.py`, `tests/test_recovery.py` still pass.

### Risks
- Pivoting inside the spin cap near a wall can still hit the corner: the safety corridor must remain the arbiter; `pivot_clear` is not extended (invariant 1).

### Status (2026-12-16, in code, not committed)
- New navigator mode **`ESCAPE`** (`navigator.py` `_start_escape` / `_escape` / `_escape_replan` / `_next_rung` / `_free_side`), config `lidar.escape.*` (on by default; `enabled: false` = the old back-off / hold).
- It replaces the back-off in both places: the approach trigger (blocked `avoid_backoff_after_s` with no A* path) and `_avoid` (blocked at close range while following a path).
- **Deviation from step 3.2 (owner directive 2026-12-16, never reverse blind):** the ladder never reverses. Each rung pivots toward the freer side, then creeps forward `forward_m` if the corridor allows, then replans. The sides alternate and the pivot grows (+a, -a, +2a, -2a from the starting heading). After `rungs` rungs it goes to NO_PATH, and the mission's recovery takes over.
- A path after a rung hands over to AVOID. The straight way free hands back to the approach. The no-path clock is paused while the ladder runs (the rungs bound its time).
- **Blocked-spot memory, in place of step 4's per-cell `_blocked_cycle`:** the spot where the corridor stopped the rover becomes a disc in a new grid layer, `OccupancyGrid.marks` (`set_marks`, ORed into `occupied()`, bumps `rev`), for `escape.cooldown_s`. A* and `line_free` route around it, so MAP / VISUAL do not drive straight back in.
- `_blocked_cycle` now also counts the AVOID→ESCAPE hand-over. Without it, a stand-off inside a rock's margin always "has" a path (A* treats the goal disc as free), and the rover cycled AVOID→ESCAPE→AVOID at one spot for 80 s (`test_livelock.BlockedStandoffTests`). It now ends after 3 tries: ARRIVED (arrived_by blocked) within `blocked_arrive_m`, else NO_PATH. The spec has edges AVOID→ARRIVED(blocked) and AVOID→NO_PATH(cycle).
- FSM: node ESCAPE, with edges approach→ESCAPE, AVOID→ESCAPE, search→ESCAPE, ESCAPE→AVOID / VISUAL / NO_PATH / TURN_FAULT, and the lost edges. The escape thresholds are in `NAV_PARAMS` (Behaviour tab), and there is an `escape` gauge in `Navigator.live()`.
- Also wired: the recovery stuck detector (counts AVOID / ESCAPE entries as one family), `narrate`, `runlog`, `web/app.js`.
- Tests: `tests/test_escape.py` (scripted world: a wall across the grid → ESCAPE, no reverse command, both sides tried, NO_PATH within the bounded time, every change an edge; the free-side choice; marks expire; a gap opening → AVOID; switch off).
- Not done: the visible Webots check.

---

## Phase 4: the terrain planner steers the navigator

### Requires
- `TerrainPlanner.plan` (returns a path with terrain costs), `TerrainRuntime`, `PathFollower` (consumes a path), `lidar_proc.astar` (stays as the fallback).
- Phase 2 (classification) and Phase 3 (escape ladder calling the planner).
- Config `terrain.steer` (new), default false.

### How
1. In the Navigator's global-route step (where `astar` is called for MAP and AVOID), call the terrain planner first when `terrain.steer` is on and the terrain runtime is healthy. Hand the result to `follower.set_path`.
2. Fall back to A* on any failure, timeout, empty path, or a path that crosses a lethal cell (never trust the planner over the safety corridor).
3. Rate-limit like A* (5 Hz) and keep the call off the control-loop critical path if it is slow (budget through `core._tic/_toc`, `timing.BUDGET_SHARE`).
4. Log which planner produced each path (`core.log`, category `nav`), shown in the Behaviour tab narrative.

### Tests
- Medium and hard terrain tour completes with `terrain.steer: true`; the same tour with it off still behaves as before.
- A planner failure injected: A* takes over, no stop.

### Risks
- Two planners disagreeing near the hill edge produce chatter: add a hysteresis (keep the planner chosen for the current leg).

### Status (2026-12-16, in code, not committed)
- `terrain.steer` (default false).
- `Navigator._plan_route` is used by `_plan_avoid` (AVOID and the escape replans) and by the look-around spot route. It calls `terrain.planner.plan` with the core's `TerrainRuntime.trav` (handed in as `ctx.trav` by `core._steer_trav` only when steer is on).
- It falls back to A* on an exception, an empty path, or a waypoint inside an occupied cell. A* then keeps the rest of that leg (hysteresis: `_steer_off_leg`; a new `begin()` tries the terrain planner again). The planner used is logged (category `nav`) once per change and kept in `nav.planner_used`.
- The 5 Hz rate limit is the existing one of the avoid trigger.
- **Phase 2 is not done** (slope-aware grid, invariant 16 exception, needs the owner's approval), so the terrain planner uses its own soft costs and heading limits on top of today's grid.
- Tests: `tests/test_escape.py::TerrainSteerTests`.
- Not done: the "medium / hard tour with steer on" exit test (owner 2026-12-16: easy only for now) and a visible Webots run with `terrain.steer: true`.

---

## Phase 5: Webots verification and the visual-confirmation fix

### Requires
- Headless Webots runner pattern from `tools/rules2026_webots.py`; worlds `worlds/lunar_arena.wbt` and `worlds/v7_terrain_easy|medium|hard.wbt` (untracked `.wbproj` files appear beside them; do not commit those).
- The run-log reader `tools/plot_run.py` / `runlog.py` for metrics.

### How
1. Run each world headless, stage 6, `verify` mode, with phases 1-4 switched on; repeat with a deliberately wrong start pose.
2. **Marker-1 fix (TODO debt item 12).** The mission counts a marker-tour step as complete when the map stand-off is reached, even if the tag was never seen. Require a visual confirmation (a tag fix for that id within the arrival window) before the step counts; otherwise run a short guarded search at the stand-off. Config `mission.require_visual_arrival` (default true in competition mode).
3. Collect the metrics below; compare with the two failing logs above.

| Metric | Baseline (logs 135933 / 142348) | Target |
|---|---|---|
| Time to localise | not measured (pose assumed) | measured, under a configured limit |
| Recoveries used | 18 GOTO→RECOVER | well under `autonomy.max_recoveries` |
| AVOID entries per minute | high (livelock) | low, and zero loops |
| `pose doubtful` events | 19 | few, each followed by a resolution |
| `NO_PATH` "reversing would be blind" | 16 | 0 on open terrain |
| Tag 1 visually seen before step done | no | yes |

Webots craters are visual only and its render is dim; do not tune real-rover numbers from it (stack CLAUDE.md).

---

## Cross-cutting

**Config.** Every new tunable goes into `config/robot.yaml` with a comment (`localize:`, `lidar.slope_aware`, `lidar.avoid_cooldown_s`, `terrain.steer`, `mission.require_visual_arrival`), and into `app.PARAMS` / `TOGGLES` where a live slider helps. Nothing is hardcoded.

**Invariants.** Safety last; any core exception stops the rover; spin cap 720°; guarded turns; pose-filter API parity (15); the exception to 16 is documented and owner-approved; tests isolated (5, 18); Python 3.10 syntax; motor protocol untouched.

**Docs in the same commits.** `RECOVERY.md`, the stack `CLAUDE.md` (invariant note, open-items cleanup), a new `NAVIGATION_V11.md` (design + keys, written when the first phase lands), `docs/README.md` index, root `TODO.md`, `.CLAUDE/CLAUDE-LOG.md`, `.CLAUDE/CLAUDE_INDEX.md`.

**Commits.** One branch cut from the current line, one commit per phase, each with `Co-authored-by: kl mithunvel <klm@smtw.in>` and the session attribution line. No push to `main`; PR only.

**Test run order per phase.** The phase's own new test file, then `tests.test_recovery tests.test_fsm tests.test_filters tests.test_arena_reset tests.test_hostinfo`, then the full suite once at the end (about 28 minutes; 3 known failures in `TODO.md` → REGR).

**Hardware split (Deployment Model).**
- Pure logic, verifiable on the laptop: Localizer, map classification, navigator state machine, planner wiring.
- Touches hardware behaviour, needs the rover and owner sign-off: pivot during LOCALIZE (real wheel motion), the slope limit and depth noise on sand, real LiDAR-vs-wall fit. Rover day follows `ROVER_DAY.md` (debug mode first).

## Open points

- Which "simulation" the owner means by "getting it working" was not answered. This plan assumes Webots stage 6 plus the kinematic sim.
- Symmetric arena: whether the real arena gives enough asymmetry (tags, obstacles) to localise by LiDAR alone is unknown until measured.
- Depth: the owner asked to fix diagnosed depth failures and keep what works. The concrete depth failure list is not yet written down; Phase 2 starts by listing it from the logs.
- The look-around recovery (kind `stuck`) is verified in the kinematic sim only.

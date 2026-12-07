# V8 REGR notes (open items)

Sections are appended per session. Evidence files of the REGR work (v8/regr branch) live outside the repo in `C:/Users/dutta/projects/v7wt/regr_results/`
(`AB_depth_yolo_*.jsonl`, `dy_diag/`); the TODO.md entries REGR-B / C / D / E / F are the summary.

## 2026-12-07 (v9 SW): REGR-B, REGR-D, REGR-E, notes only unless stated

### REGR-B: a stand-off goal outside the arena starts the 12 s no-path clock

* **Known.** One far-tag sighting can put the tag's stand-off point outside the arena (example: (1.2, 5.3) with the north wall at y = 5, so the stand-off sits
  0.3 m behind the wall). The occupancy grid marks that goal as blocked (wall prior + inflation); `Navigator._plan_avoid` (`autonomy/navigator.py` ~619)
  gets `astar(...) is None`, sets `nopath_t0` and, after `lidar.avoid_timeout_s` (12 s), `_nopath_expired` ends in NO_PATH although the tag is reachable
  from the arena side. A fix was tried in ff61c6d (plan to the map stand-off instead of the sighted one) and REVERTED in e2ddf68: depth_yolo 5/8 before,
  7/8 with only the start-keepout fix (87545e1), 5/8 with both. While the pose drifts (REGR-C) the map stand-off is itself cut off from the rover.
* **Smallest test that would show it.** A `Navigator` unit test (grid with the arena wall prior, rover at (4, 2.5), goal (1.2, 5.3)): `astar` returns None
  and `nopath_t0` is set at the first call, NO_PATH after 12 s of `c.t`. No simulator needed; the failure is the planner's answer for a goal in the wall
  band. (Not run in this session: only checked that on an EMPTY grid `astar` finds a path to (1.2, 5.3) and returns None for (1.2, 7.0), outside the grid;
  with the prior the first one must fail.)
* **Proposed fix.** In `_plan_avoid`, when the goal is blocked by the PRIOR (a wall) and not by learned evidence, project it to the nearest free in-arena cell
  inside the stand-off tolerance (or fall back to the map stand-off of the tag from `arena.yaml`) before starting the clock; log it once. Never when the blocked
  cells are learned obstacles (a rock beside the tag must still count).
* **Blocked on.** REGR-C (pose overconfident after the tag re-init, drifting 8-10 deg / 0.3-0.46 m): re-test the fix on the 8-seed depth_yolo set only after the pose
  holds; otherwise the result is again a net loss. Run with `tools/regr_sweep.py`, several seeds, one process at a time.

### REGR-D: YOLO crater centres projected 0.16-0.30 m too close

* **Known.** `GroundProjector.project_disc` (`autonomy/yolo.py` 104-125): for crater / unknown kinds the ground point is taken at 65 % of the box height
  (`y1 + 0.65 * (y2 - y1)`), which for a pothole seen at a shallow angle is the near half of the bowl, so the centre lands short of the true centre by
  0.16-0.30 m in the simulator; the depth rim points are stamped as r = 0.15 crater items in `core._depth` (~969, `obstacles.observe("crater", ..., 0.15, ...)`).
  Rocks and obstacles use the box bottom plus one nominal radius along the ray and are not affected.
* **Smallest test.** A synthetic projector test (`tests/test_yolo*.py` pattern): put a crater of radius r at distance D in the sim camera, render the box
  from the simulator ground truth, assert `project_disc` is within 0.1 m of D. It fails today by the bias above (that is the evidence, no code change).
* **Proposed fix.** Move the centre `bias_m` farther along the ray (about +0.2 m, or a fraction of the apparent radius) for crater-class detections only,
  behind a config key `yolo.crater_bias_m` (default 0.0 until measured), commented in robot.yaml.
* **Blocked on.** REAL camera data: the simulator's box and the real pothole network's box differ (the real network boxes the visible rim, not the
  bowl; the weights were trained on road photos). Measure on the rover (or a recording with a measured crater) before choosing the number.

### REGR-E: runs are not bit-repeatable when several run at once (IMPLEMENTED, behind `runtime.deterministic`)

* **Finding (differs from the TODO text).** The vision worker is NOT a thread in the simulator: `runtime.vision_worker: auto` is `inline` for every profile but
  `hardware` (`core.py` ~160), the simulated YOLO backend (`SimRunner`) and VIO are inline too, so vision already runs synchronously inside the control
  tick. The wall-clock dependencies found by reading the code for `perf_counter` / threads inside the tick:
  1. `slam.loop_budget_ms` (60 ms, `Slam.find_loop`): the loop-closure search stops trying candidates when the wall-clock budget is spent, so under load a
     closure is found one keyframe later or not at all (counter `slam.stats["loop_budget_cut"]`; REGR-C shows loop closure is exactly where the pose goes wrong).
  2. `Slam.rebuild_async`: after a loop closure the grid is rebuilt on a thread and swapped in (`take_rebuilt`) at whatever tick it finishes.
  3. `vision.budget_ms` (`core._vision_job`): over budget the visual odometry runs on every 2nd frame. Only the hardware profile sets it (30);
     the base value is 0 = off, so it is not a simulator cause, but a replay on the laptop with the hardware profile has it.
* **Done.** `runtime.deterministic: false` (robot.yaml): true forces the inline vision worker, ignores the vision budget, gives the loop-closure search no
  deadline and runs the map rebuild synchronously (16 changed lines in `core.py`, `slam.py`, robot.yaml). Never for the rover (slower ticks).
* **Evidence.** `tests/test_deterministic.py` (4 tests, 118 s): rebuild synchronous, no loop deadline, vision inline, and a 45 s stage-5 tour with 2 loop
  closures run once idle and once with two bursty busy threads: identical end pose (9 decimals), state, accepted matches, loops and optimisations. The same
  scenario WITHOUT the switch (scratch script): idle pose (0.749152, 3.332784, -1.652154), `loop_budget_cut` 0; loaded (0.748887, 3.332587, -1.651993),
  `loop_budget_cut` 1: different. The size of the difference here is small (0.3 mm); on a long chaotic run (depth_yolo) it can decide DONE or FAULT.
* **Green after the change.** tests.test_rates (5), tests.test_vision_models (35), tests.test_slam (12), tests.test_depth_slam (5).
* **Not done / next.** Use it in the multi-seed regression tests (`tools/regr_sweep.py`: add `--deterministic`, or put it into `tests/harness.test_overrides`
  for the chaotic tests) once the lead agrees: a deterministic run hides a load-dependent failure instead of showing it, so keep one non-deterministic
  pass in the final per-file run. It does not fix REGR-C.

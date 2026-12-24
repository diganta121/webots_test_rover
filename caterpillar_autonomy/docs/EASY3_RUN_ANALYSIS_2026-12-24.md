# easy3:9x5 seed 1, Explorer, 4 cycles: log analysis (2026-12-24, read-only, no new run)

Data: `logs/eval/z_easy3_1224/runs.jsonl`, `zeval_97altip8/{ros.log, rows.jsonl, rover_overrides.json, layout.yaml}`, the PNG, `autonomy/zone_run.py`.
Times below are SIM seconds from `rows.jsonl`. ROS stamps in `ros.log` are WALL time (stamp - 1798070402; the sim ran at about 0.66x), so convert before comparing.
`ros.log` holds only Nav2 / RTAB-Map lines and the 1 Hz ALIGN line. The brain's own events (safety limit reasons, mission notes) are NOT in it, so some causes below are inferred and marked so.

## Timeline (rows.jsonl)
- Cycle 1: t 16-135 s the rover stays inside a 0.6 x 0.5 m patch at (2.0-2.2, 4.1-4.6), 6.3 m from the dig point (8.25, 3.0). Loop: GOTO/MAP with limit "obstacle ahead" or "blind ahead" -> RECOVER/MAP (turns north to y 4.57) -> RECOVER/NO_PATH -> GOTO. No dig; dump at t 159.
- Cycle 2: the only good one. Start -> dump (t 159) -> dig at t 238 and 244 (err 0.43 / 0.15 m) -> back to the dump only at t 848 (600 s on the return, 580 s of it wandering the east half and the centre).
- Cycle 3: t 852-1022: loops at (3.4, 0.5), (2.5, 2.2), (1.1, 1.6); TURN_FAULT at 864; ends "excavation point is blocked (no_path failed 2 times)".
- Cycle 4: t 1025-1168: bottom strip y 0.3-0.8; NO_PATH at the same pose (3.78, 0.31) at t 1084, 1110, 1124, 1137 (4.5 m from the dig at best); the 60 s far-stall rule ends the leg (`zone_run.py:261`).

## (1) Why cycles 1 and 3 never dug (and 4)
1. Cycle 1 is NOT a planner failure. Nav2 never failed to plan while the rover sat at the start: the first "Failed to create plan" is `ros.log` line 1523 (stamp 647 = sim ~162 s, right after the dump). Between stamps 431-615 bt_navigator was re-sent the goal (8.48, 2.98) and cancelled again and again, controller_server kept "Passing new path", while the rover's cmd was v=0 (rows 22-133: v 0.0, limit "obstacle ahead" 180 rows, "blind ahead" 102 rows). So OUR safety held Nav2's velocity (`explorer.blocked_s` 4 s -> new goal, `max_fails` 3 -> NO_PATH), and `native_fallback` is false in this eval (`rover_overrides.json`, set by `tools/zone_eval.py:331`), so nothing took over. The safety stop source is inferred: depth stop points / near-memory from rock 4 (2.26, 3.65, r 0.09, 0.2 m from the body, truth) or sloping sand, and the "blind ahead" stop row written to the grid (`depth.blind_to_grid: true`) after the recovery turned the rover to face the north wall (y 4.57 + 0.235 = 4.8 of 5.0). Not confirmed: needs the brain log.
2. Cycle 2 return (600 s) and cycles 3 / 4: Nav2 planner failures. 38 "Failed to create plan with tolerance of 0.3" lines, almost all for goals (1.00, 1.80) from x 3.7-7.7 and for (7.92, 3.11) from (2.4, 3.2) / (2.7, 1.8). The failures cluster where the route crosses x 3.5-6 (centre hill 0.3-0.5 m + rocks at (3.87,2.0), (4.61,0.93), (4.84,2.33), (4.52,3.59)). The only free route is the bottom strip y 0.3-0.8, and from there the planner fails with the START cell at (3.67-3.68, 0.16-0.17) (lines 9401-9497, stamps 2103-2112: 8 failures in 9 s): the rover stands inside the inflated / lethal band of the bottom wall (inflation radius = pivot-veto radius + `explorer.inflation_margin_m` 0.25 = about 0.6 m, rover 0.47 x 0.51). It is the same pattern as the "never reaches the east half" finding in EXPLORER.md (line 165).
3. RECOVER 289 s = NO_PATH 169 s + MAP 100 s + TURN_FAULT 16 s (rows). "still" 400 s = GOTO rows with no truth motion: mostly the safety hold above ("obstacle ahead" in GOTO: about 40 s in cycle 1, 28 s in cycle 3, 82 s in cycle 4) plus Nav2 waiting for goals (stamps show goal preemption every 6-7 s, `retry_s` 2 s, `goal_resend_m`). 4 "Failed to make progress" from controller_server (lines 4353, 6361, 8089, 9053), 0 Nav2 recoveries counted (`recoveries: 0`).
4. Pose drift is NOT the cause: pose error max 0.55 m, ALIGN mean 0.22 m, pose_err at digs 0.03 / 0.045 m. The dig error 0.43 m is the heading/position stand-off, not the filter.

## (2) Rock touch and lethal ground
- Rock touch: t 680-681, rock 6 (5.73, 1.94, r 0.08), rover (6.05, 2.15) yaw -1.59, state GOTO/MAP, limit EMPTY, clearance -0.011 m (my footprint 0.47 x 0.51; run says -0.016). A second -0.003 m at t 809 with rock 1 (4.61, 0.93) at (4.27, 1.20). Neither stop was triggered by safety, i.e. the rock was not in the stop corridor; the planner routed past it with 0 cm to spare because a rock only gets cost from inflation (not lethal at 0.6 m radius) and the rover swings its corners while turning.
- Which layer knew the rock? Unknown. The core's `ObstacleMap` (what `learned` reports) never held a rock (YOLO off). The depth stop points / near memory, the RTAB-Map grid and the Nav2 depth obstacle layer are the only candidates; none is logged. The depth image in this run is tiny: RTAB-Map warns "depth=53x30" (212x120 RangeFinder after `depth.stride: 4` in `adapters/webots_io.py:138`), about 1.6 deg per pixel, so an 0.18 m high, 0.17 m wide rock at 2 m is 3 pixels and at 4 m (RTAB `range_max_m` 4.0) one pixel.
- The 2 lethal entries: cannot be located from the logs (the lethal layer is regenerated from the seed in `tools/zone_eval.py`; the PNG shows no red/yellow lethal patch on the track). Likely the bottom strip / hill foot; open: regenerate `layers` with `make_run` and intersect with `rows.jsonl` (cheap, offline).

## (3) Why 0 of 8 rocks learned: a measuring artefact plus a real gap
- `detection_report` reads `/api/world learned` = `AutonomyCore.obstacles.confirmed()` (`autonomy/worldview.py:24`). That ObstacleMap is filled by YOLO (and crater detection) only. Depth obstacles go to `safety.set_extra("depth")` (`core.py:1490`), near-memory stop points and the grid, never to `obstacles`. With `yolo.enabled: false` (overrides) and LiDAR off (`features.lidar: false`), `learned` is empty BY CONSTRUCTION. So "0 of 8" does not tell whether depth mapped rocks.
- Depth IS on: `autonomy/ros_profile.py:13` sets `depth.enabled: true` for webots/sim (robot.yaml base is false; `rover_overrides.json` does not touch it, the ROS profile does). `use_for_safety` and `use_for_map` are true. RTAB-Map's grid and the depth cloud for Nav2 are separate paths and are not scored at all.
- Real gap: the metric needs a source that can be scored (RTAB grid / Nav2 costmap occupancy at the rock positions), otherwise it will always read 0 in this configuration.

## (4) 7.6 % odometry distance error
`dist_odo` = `core.dist_total` (sum of |ds| of the core's odometry, `core.py:1915`), `dist_true` = sum of truth steps. By state (rows): GOTO truth 86.8 m vs odo 81.4 m (-6.2 %), RECOVER truth 12.0 vs 10.0 m (-17 %). So the shortfall is mostly in many small pivots / back-offs of RECOVER and GOTO where the truth centre moves (skid-steer pivot drift 0.5-0.6 m track) while |ds| counts only the commanded / measured forward motion, plus a small straight-line scale error. It is the path-length metric, not pose accuracy: pose error max 0.55 m, yaw max 5.5 deg. Source not isolated (no per-source log: encoder vs VO vs cmd); low priority.

## Ranked root causes
1. native_fallback false + our own safety holding Nav2 near rocks/walls: 120 s lost at the start, no dig in cycle 1 (high confidence for the mechanism, medium for the exact stop source).
2. Planner cannot plan from / through the bottom strip and the rock-hill band (inflation about 0.6 m around a 0.47 x 0.51 rover in a 5 m wide arena): cycle 2 return 600 s, cycles 3 and 4 (high).
3. Rocks only reach Nav2 / RTAB as 1-3 pixel blobs of a 53x30 depth image (medium; no grid dump to prove it).
4. Metric `learned` is YOLO-only (certain), odometry metric is path length, not pose (high).

## Minimal config-first fixes (not implemented)
- `explorer.native_fallback: true` in the eval (as the rover runs it, robot.yaml) or `explorer.max_fails` 5-6; compare.
- `explorer.inflation_margin_m` 0.25 -> 0.10-0.15 and check `rover_overrides` start cell is not inside the inflated wall band; `depth.blind_to_grid: false` for the zone profile.
- `depth.stride` 4 -> 2 in `profiles.webots.depth` (106x60 image for RTAB / Nav2); `explorer.rtabmap.range_max_m` 4 -> 3.
- Log the brain's safety reason per second in `ros.log` (or save `status.limit`/`trace`) so the next analysis does not need inference; add the Nav2 global costmap occupancy at truth rock cells to `detection_report`.

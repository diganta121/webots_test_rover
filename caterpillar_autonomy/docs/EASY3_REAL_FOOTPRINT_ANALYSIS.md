# easy3:9x5 seed 1, Explorer, real-footprint defaults: log analysis (read-only, one seed)

Data: `logs/eval/z_easy3_real_1224/{runs.jsonl, zeval_ck48q2u5/{rows.jsonl, ros.log, rover_overrides.json}}`. Earlier: `reports/EASY3_RUN_ANALYSIS_2026-12-24.md`, `reports/EASY3_AFTER_FIXES_ANALYSIS.md`.
Method as before: truth layers rebuilt with `zone_eval.make_run`, rows re-scored (footprint 0.47 x 0.51), sim time from rows; ros.log wall time mapped via ALIGN truth poses. Rocks: #3 (4.52,3.59) #4 (2.26,3.65) #5 (5.58,4.13) #6 (5.73,1.94); #4 and #6 were never learned (detect: 3 of 8 found).

## Who drove: Nav2 every time
`rover_overrides.json`: `explorer.native_fallback: false`, `features.lidar: false`, `yolo.enabled: false`. All 11 lethal entries and all rock touches are `GOTO/MAP` (= `Navigator._external`: Nav2 FollowPath, our safety last); our planner never drove a leg. Wall touches are `RECOVER/NO_PATH` (our mission pivots) plus `GOTO/MAP` standing against "obstacle ahead".

## Events (sim s; pose x, y, yaw deg; v, w = brain command; clearance = footprint edge to rock, negative = overlap)
| t | pose | state/nav, limit | v / w | what |
|---|---|---|---|---|
| 322.6 | 5.22 3.80 175 | GOTO/MAP, none | .27 / .44 | lethal, rock #5 +0.017; planner fails to (1.0,1.8) at 323 |
| 745.4 | 5.91 2.31 -162 | GOTO/MAP, "speed reduced for clearance" | .16-.24 / -1.1 | rock #6 -0.013 (new Nav2 goal 744, 746) |
| 849.6-857.5 | 6.1 1.8-2.0 | GOTO/MAP, none | .14-.27 / +-0.5..1.0 | 3 entries, rock #6 -0.001..-0.021; deepest of the run -0.056 at 851 (v .08, w 1.0); plan fail 846 |
| 870.9-888.1 | 5.6-5.9 3.7-3.8 | GOTO/MAP (RECOVER/MAP back-off 875) | .23-.29 / +-0.7 | 4 entries, rock #5 -0.008..-0.026; Nav2 goal cancelled 883.5 |
| 1311.2 | 5.36 1.88 69 | GOTO/MAP, none | .25-.32 / .27 | rock #6 -0.007 at near full speed |
| 1347.5 | 4.91 3.81 -98 | GOTO/MAP, none | .24 / 1.07 | rock #3 +0.004 (lethal layer only) |
| 1514.1 | 2.52 3.29 172 | GOTO/MAP, "obstacle ahead" then none | 0 / -0.16..-0.27 | rock #4 -0.005, a pivot beside an unlearned rock |
| 1370-1489 | 4.9-5.0 4.67-4.77 | RECOVER/NO_PATH pivots w +-0.4/0.48, back-off -0.1; GOTO/MAP "obstacle ahead" | 0 | WALL, -0.000..-0.003 m, 14 contacts in 120 s, same trap as the last two runs (x 5, y 4.7, wall + rock #5) |
So 11 entries = 6 episodes (849-857: 3, 871-888: 4); the earlier "6" were also ~6 episodes. Contacts are 1-5 cm overlaps at 0.0-0.3 m/s, mostly pivots (w ~1) with the rock beside the corner; safety limit was empty (a rock of r 0.08-0.12 is not in its stop corridor, a pivot is not an "ahead" case).

## Does the footprint change explain 2 -> 6 -> 11? No (high confidence)
- `lidar.footprint_mode` is read only in `LidarGrid.body_radius_m` (`autonomy/lidar_proc.py:364`), used by `grid.inflated()`, `potential.py`, `terrain/planner.py`: OUR grid, A* and potential field. Nothing in `ros2_ws/.../params.py`, `nav2_explorer.yaml` or the explorer reads it.
- Nav2 inflation = `hypot(0.235,0.255) + 0.5 x safety.margin_m 0.12 + explorer.inflation_margin_m 0.25` = 0.657 m (params.py:105), footprint polygon 0.47 x 0.51 from `robot.*`; planner NavFn (`use_astar: false`, `allow_unknown: true`), DWB with BaseObstacle.scale 0.02, resolution 0.05. All unchanged by `real` vs `circumscribed`; with the lidar feature off our grid is not on the driving path at all.
- The 11 are the 12-24 pattern (Nav2 over small rocks, safety silent) plus run-to-run variance (path luck, one wobble of 7 re-entries at two rocks). The world did differ (hall-floor spectators), so it is not a clean A/B; one seed cannot rank 2 vs 6 vs 11.
- Mechanism (inf, from Nav2 defaults): NavFn treats cost >= INSCRIBED as blocked, so the centre may be as close as the inscribed radius 0.235 m, less than the half width 0.255 and far less than the corner radius 0.346. A rock cell at 0.24 m from the centre is a legal path and the body overlaps by 2-3 cm, more at corners or in a pivot (rock #6 -0.056). Unlearned rocks (#4, #6) have no cell at all.

## Minimal config-first fixes (not implemented)
1. Test the footprint change where it acts: `explorer.native_fallback: true` (as the rover runs it), same seed, A/B `footprint_mode` real vs circumscribed.
2. Give Nav2 real padding: footprint polygon + 0.08-0.10 m (template token `__FOOTPRINT__` / Nav2 `footprint_padding`), or a `robot` safety radius for the costmap. Safe margin: body edge to any obstacle >= 0.10 m = deepest overlap 0.056 + 0.04 slack; inscribed radius then >= 0.33.
3. `depth.stride` 4 -> 2 and a lower `explorer` rock height threshold so r 0.08-0.12 rocks reach the costmap (5 of 8 missed); `controller` max speed 0.35 -> 0.2 within 1.0 m of an obstacle.
4. Wall trap (x 5, y 4.7): our NO_PATH pivots there touch the wall; add a back-off before pivoting when wall clearance < half diagonal 0.35 (`safety.margin_m` governs the pivot veto, only fired once, "pivot blocked" at 1372).

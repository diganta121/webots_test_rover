# Known test failures

## Group A (units, potential, start margin, camera model, self mask, perception)

Cause common to most: the Webots profile changed to the owner's CAD rover (0.47 x 0.51 m, camera at x 0.2 / y 0.16 / z 0.6 m, pitch 12 deg down), `depth.crater_min_depth` is 0.20 m, and the planner lethal radius is now ~0.5 m. The old tests carried numbers written for the 1.5 m rover and a 0.2 m level camera. All were green after the fix below (each file rerun; `test_fsm`, `test_terrain_planner` also green).

| Test | Root cause | Test or code | Files |
|---|---|---|---|
| test_units `test_stops_for_obstacle_and_limits_speed` | Obstacles placed at fixed x (0.2, 0.36, 1.6) from the old 1.5 m body; the corridor is measured from the leading edge (length/2 = 0.235 m now), so x = 0.2 is inside the body. Safety code is correct (0.36 m = 0.125 m clear is rightly a stop) | TEST (distances now relative to `robot.length_m / 2`) | tests/test_units.py |
| test_start_margin `test_never_plans_through_occupied_cells...` | REAL BUG: `astar` clears a square (`start_keepout_m`) around the start and `_free_start_window` un-blocks inflated cells out to the lethal radius; with the larger lethal radius (0.5 m) this erased a thin wall 0.1 m from the start and the cells behind it, and a path through the wall was planned. Docstring promised "never plans through occupied cells" | CODE (raw occupied cells are re-blocked after the start clearing, only when the start is inside the margin; the start cell stays free; starts outside the margin are bit-for-bit unchanged) | autonomy/lidar_proc.py |
| test_potential `test_paths_keep_clearance...` | Fixed 1.0 m / 0.5 m gaps were written for a ~0.3 m lethal radius; it is ~0.5 m now (circumscribed circle of the CAD rover + margin), so 1.0 m is correctly impassable | TEST (gaps derived from `field().rad`) | tests/test_potential.py |
| test_camera_model `test_focal_length_fit_recovers_the_rendered_fov` | (1) test placed the robot origin at the typed distance but the step asks for the distance from the LENS, camera now 0.2 m forward (fit saw -15 cm offset); (2) camera 0.15 m above the tag and pitched 12 deg biases fx by ~2 % (geometry) | TEST (origin placed `camera.x_m` behind the lens; camera pinned to z 0.45 m, pitch 0) | tests/test_camera_model.py |
| test_selfmask `test_depth_mask_covers_the_part_and_never_the_floor` | The simulated arm part (x 0.45, z 0.08-0.30) is below the field of view of the 0.6 m high camera, so there was nothing to mask (mask size 0); the "arm" set also used `abs(diff)` which caught render noise; the naive-vs-floor-model comparison is vacuous because the nearest visible floor is beyond `selfmask.depth_max_m` | TEST (part moved into view, arm = nearer than the view without it, naive mask only required not smaller) | tests/test_selfmask.py |
| test_perception `test_crater_found_and_lidar_blind_to_it`, `test_a_real_pit_is_still_found_with_the_fit_on` | Pit depth 0.10 m is below `depth.crater_min_depth` 0.20 m (deliberate); the test pinned a 0.2 m level camera that sees no pit | TEST (pit 0.30 m deep; depth mount pinned to the Webots 0.6 m / 12 deg camera) | tests/test_perception.py |
| test_perception `test_a_tilt_error_without_the_fit_shows_craters_on_flat_floor` | A 4.5 deg tilt error is only ~0.2 m at the 2.5 m crater range cap, below the 0.20 m threshold: no false craters any more (safe direction) | TEST (`TILT_ERROR_DEG` 9) | tests/test_perception.py |
| test_perception `test_manager_end_to_end_with_sim_backend`, `test_projection_puts_rock_and_crater_on_the_map` | With the 0.6 m camera a rock 1 m away has its floor contact below the image: the box is cut and placed by its width (~0.16 m off, by design in `_project_cut`) | TEST (camera pinned to a low level mount; the cut case is a different path) | tests/test_perception.py |

Note: the rover-side consequence of the start-margin fix is that the planner can no longer cross a thin wall when it stands closer than the lethal radius to it; a start that is boxed in by occupied cells (not just inflation) gets no path instead of a path through them.

## Group B (avoid_hold, arena_edge, telemetry, tools, selftest, terrain, stvl, learned_map) - 2026-12-24

| Test | Root cause | Test or code | Files | Result |
|------|-----------|--------------|-------|--------|
| test_avoid_hold `..._carries_on_in_debug_mode` (link loss, tilt) | The run FAULTs 'no path around obstacle' at 15.8 s with NO fault injected: the layout crater (3.3, 3.5) is on the straight route, the depth memory stops the rover at 9.4 s (VISUAL), the never-reverse ESCAPE ladder (owner directive 2026-12-16) ends in NO_PATH, debug mode has no recovery. AVOID is no longer entered, so the old 'DONE' cannot be expected. The hold-in-AVOID property is still covered by `HoldIsNotStuck` / `HoldIsNotAPivotStall` | TEST (compares the faulted run with a no-fault baseline: same end state / reason, no collision) | tests/test_avoid_hold.py | fixed, 8/8 OK |
| test_telemetry `test_a_client_that_reads_nothing...` | The hand-built `_Client` lacked `greeted` (added later: no data channel may overtake hello). Not Windows-only | TEST (`c.greeted = True`) | tests/test_telemetry.py | fixed |
| test_tools `test_depth_floor_and_cam_lidar` | Webots profile camera is now 0.6 m up: the lower image rows see floor only to ~1.4 m, the wall 2 m ahead filled them and the step correctly refused a wall plane | TEST (start 3.6 m from the wall, beyond the 3 m fit range) | tests/test_tools.py | fixed |
| test_selftest_v8 `test_quick_check_reports_a_setting_that_drifted...` | The simulator renders depth from `cfg["depth"]` unless `sim.depth_true` is set; `set_param` changes that same dict, so the "real mount" followed the drifted setting (step passed with 0.35 m) | TEST (pin `sim.depth_true.z_m` to the real mount) | tests/test_selftest_v8.py | fixed |
| test_selftest_full `test_small_motions_on_allow_the_depth_tag_pivot` | Does not reproduce: passes alone and in the whole file (13 tests, 211 s). Timing flake under load (tag-view pivot needs the sim to keep up) | none | - | not reproducible, left |
| test_arena_edge `test_spectators_outside_the_platform_are_not_mapped` | NOT FIXED. Spectators behind a 0.6 m platform project onto the floor plane far too NEAR (webots camera 0.6 m up: about half the range; in this run 9 'person' obstacles at x 4-8 m, y 1.3-3.7 m, well beyond `arena_edge.people_band_m` 1.0). The band only catches persons seen from far enough that the error is under 1 m. Pinning `camera.z_m` 0.199 makes it worse (13), so it is not the camera height alone; the old pass was route / geometry luck. A real fix is a design change (project person boxes onto the hall floor `-platform_h_m` and drop those that land outside the walls) and needs the owner: a person really inside would be moved. Open safety-adjacent risk: spectators become obstacles in the arena | needs owner decision (code) | autonomy/core.py `_yolo_poll`, config `arena_edge` | open |
| test_terrain_runtime `test_rock_shows_as_terrain_and_is_avoided` | NOT FIXED. The terrain layer marks the area BEHIND the rock (occlusion shadow, about 2.4 m long in the viewing direction, x 4.2-6.5 m) as lethal; the goal (6, 2.5) lies inside it, so the planner reports NO_PATH after `lidar.avoid_timeout_s` and debug mode FAULTs. Suspects: terrain / ground-following commits 1ea20ac, a14914c (height measured from the ground the object stands on) | CODE (terrain mapper shadow handling), another agent's area | autonomy/terrain*.py | open |
| test_stvl garage run | NOT FIXED. Same run with `stvl.enabled: false` is DONE (36.5 s); with the voxel layer (decay 0) the planner layer closes the route east (wall line at x~4.4 m seen as closed) and NO_PATH after 12 s | CODE (STVL planner layer + inflation closes a gap) | autonomy/stvl.py, lidar_proc | open |
| test_learned_map `test_depth_only_run2_with_slam_on_finishes_without_smearing_the_map`, `..._with_the_saved_map_never_collides` | NOT FIXED. Both end FAULT 'no path around obstacle' in depth-only garage runs (the first also reports false loop closures moving the pose 0.9-2.9 m). Same NO_PATH family as the two rows above (depth-derived lethal cells); the other 8 tests in the file pass | CODE | autonomy/slam.py, terrain / depth mapping | open |
| test_arena / test_recovery ArenaAcceptance | Not looked at (minutes each, known flaky) | - | - | skipped |

Common thread of the four open rows: in debug mode a NO_PATH is a FAULT (recovery is off), and depth-derived lethal cells (occlusion shadows, voxel layer) now close routes that were open before. A single test of "a rock beside the goal shadow" would pin it.

## Group C (terrain shadow, STVL, learned_map garage) - 2026-12-24

The four open Group B rows were NOT one root cause. Two real, separate causes were found and fixed; the third (learned_map) is a different mechanism and is open.

| Test | Root cause | Test or code | Files | Result |
|------|-----------|--------------|-------|--------|
| test_terrain_runtime `test_rock_shows_as_terrain_and_is_avoided` | `Traversability._shadow` treated a ROCK as the lip of a hidden drop: (1) `lipcells = step_c \| drop_c` includes both sides of the jump onto a rock (dilated 5x5, the unseen ground beside it became "shadow"), (2) `_gap` saw rock top -> unseen ground behind as a hidden down-ledge (end heights differ by the rock height). The whole occlusion shadow behind the rock (about 1300 cells, x 3.55-6.9, y -0.15-5.15) became lethal DROP, the goal (6, 2.5) was inside it, NO_PATH. Not commits 1ea20ac / a14914c | CODE | autonomy/terrain/traversability.py `_shadow` (new `obst` argument) | fixed: bumps (`obst_c`, rocks standing on the ground) and the ground touching them are no lip and no end of a gap. Real drops (`drop_c`, ledges whose top is the ground) are unchanged |
| test_stvl garage run (voxel layer, decay 0) | NOT occlusion. The passage in the garage is 1.1 m, the lethal width 0.93 m (rover 0.47 x 0.51 + margin 0.12). With `decay_s 0` every noise voxel ever marked stays: one 5 cm voxel column beside each wall face (seen in only median 4 frames, max 11, against 96+ for the wall) narrowed the passage to 1.0 m and closed it | CODE + config | autonomy/stvl.py (`Stvl.n` = frames per voxel, `band_cells(min_frames)`, `layer_mask`), config `stvl.confirm_frames` (default 10) in robot.yaml | fixed: the PLANNER layer only uses voxels marked in >= `confirm_frames` frames. The safety stop points (`near_points`) still use every voxel (safety is not weakened). test_stvl 16/16 incl. a new test |
| test_learned_map `GarageRunTests` x2 (depth-only run 2) | NOT FIXED, a third mechanism. terrain and stvl are OFF in these runs. Depth-only run 1 already FAULTs at 35.8 s (the test does not assert on it). Sequence: the rover approaches the 1.1 m passage at an angle, the safety corridor holds it for 7.8 s (clearance 0.15-0.29 m, `depth.blind_to_grid` stop row written because the depth camera is blind closer than `depth.min_range_m`), the never-reverse ESCAPE ladder tries 4 rungs, every pivot is blocked by the corridor, and `grid.marks` (the ESCAPE stop memory, 29 cells in the passage centre at x 4.2-4.5, y 3.1-3.35) closes the passage itself. Debug mode has no recovery, so NO_PATH is a FAULT | needs owner decision | autonomy/lidar_proc.py `marks`, navigator ESCAPE, `depth.blind_to_grid`, `GARAGE_DEPTH_ONLY_MIN_RANGE_M` in tools/map_eval.py | open |

Decision needed for the open row: either (a) do not put a stop mark into the grid when the stop was caused by the blind stop row / the rover's own approach angle (marks should not close a passage that is the only route), or (b) let the ESCAPE ladder re-approach the passage centreline after the first blocked pivot, or (c) accept that a 1.1 m passage is too tight for depth-only with a blind range and widen the garage test passage. Not decided here (rover behaviour).

## Group D (test_arena x3, test_recovery ArenaAcceptance) - 2026-12-24

One root cause for all four, and it is neither flaky nor a code bug: **the rulebook layout (`sim.obstacles` 13 rocks + `sim.craters` 6) has no route for the CAD rover.** The planner's lethal radius is 0.5 m (half the 0.47 x 0.51 m diagonal 0.347 + `safety.margin_m` 0.12, rounded up to whole 5 cm cells), so every gap narrower than about 1.1 m between two things is closed. Measured on the grid at t = 0 (distance transform, seed 1): the start zone and the east pocket are separate free components at 0.5 m clearance; they join only at 0.35 m. The tag 2 stand-off (7.9, 2.5) is 0.25 m from the edge of the crater at (8.45, 2.28), so no free cell lies within A*'s 0.2 m goal disc. An exhaustive search over subsets of the 19 items found that no removal of 1-3 items connects start, tag 2 stand-off and tag 1 stand-off at 0.55 m clearance; 4 removals do (5 such sets). The same layout was passable for the earlier, smaller planner radius, which is why the tests used to pass (same family as Group A: tests written for the old rover).

Symptom in every failing run: `nav` drives straight (VISUAL/MAP), `_plan_avoid` fails every 0.2 s, the safety corridor stops the rover about 0.5 m before a rock, the never-reverse ESCAPE ladder ends in NO_PATH, debug mode FAULTs `no path around obstacle` (seed 1 of the SLAM test at 20 s, and it also drove through the crater at (3.3, 3.5): `craters 1`). In competition mode the recovery ladder got to the tag 2 stand-off at 329 s but never to the tag 1 stand-off: 1000 s run, 75 `no_path` recoveries, no dump.

| Test | Root cause | Test or code | Files | Result |
|------|-----------|--------------|-------|--------|
| test_arena `test_slam_crosses_the_arena_and_back_with_known_obstacles` (4 seeds) | Layout closed for the CAD rover (above). Seed 1 FAULTed at 20 s. NOT the chaotic pose error of CLAUDE.md "Testing": the run never got that far | TEST: `sim` = `cad_clutter()` (layout minus 4 items) | tests/harness.py (`cad_clutter`, `CAD_LAYOUT_DROP`), tests/test_arena.py | fixed, 2 runs of the file, 4/4 OK both times (139 s, 137 s); seeds 1-4 DONE, the median / worst pose-error limits (0.2 / 0.34) unchanged and met |
| test_arena `test_depth_and_yolo_find_unknown_craters` | Same (seed 3, FAULT 'no path around obstacle'). The assertions (no collision, no crater fall, a learned crater exists) are unchanged | TEST: `cad_clutter()` | tests/test_arena.py | fixed (DONE 59 s) |
| test_arena `test_full_cycle_with_mechanism_in_cluttered_arena` | Same: competition mode ended in RECOVER after 400 s (the tag 1 leg never found a path) | TEST: `cad_clutter()`; collision / mechanism order assertions unchanged | tests/test_arena.py | fixed (DONE 79 s: ARM_DOWN, ARM_UP, DUMP) |
| test_recovery `ArenaAcceptance.test_cluttered_full_cycle_finishes_in_competition_and_faults_in_debug` | Its premise "the layout makes the plain run fault, recovery rescues it" no longer holds: on the full layout neither mode finishes (1000 s run, see above); on `cad_clutter()` both modes finish with no recovery. Re-built to test what it is for | TEST: `cad_clutter()` plus ONE rock on the tag 2 stand-off point (from `standoff_world`, r 0.15): debug FAULTs (no path, 19 s, no recoveries), competition recovers with another stand-off (2 x `no_path`) and finishes (DONE 153 s) | tests/test_recovery.py | fixed (1 test, 58 s) |

Not weakened: collision, crater-fall and mechanism-order assertions; the pose-error limits; debug still FAULTs where it must. No navigator / planner / safety code was touched (so `test_fsm` was not re-run).

Control left as it was: `test_without_depth_or_yolo_unknown_craters_are_hit` (full layout, passes: the straight drive still falls into a crater).

Open question for the owner (not a test matter): with the CAD rover the full rulebook-style clutter (gaps ~1 m) is unpassable under the circumscribed-circle lethal radius. If the real arena can have gaps like that, either accept it (the recovery ladder cannot fix a closed arena) or let the planner use the rover's real footprint when it is not pivoting (invariant 16, owner decision).


## Group E footprint (2026-12-24): planner uses the real footprint (`lidar.footprint_mode`)

Owner decision on the open question of Group D. `lidar.footprint_mode: real` (new default) makes the planner's lethal radius half the rover WIDTH + `safety.margin_m` (+ avoidance extra), in whole cells: 0.255 + 0.12 = 0.375 m, rounded up to 0.40 m (was 0.50 m, half diagonal). `circumscribed` restores the old radius. One function, `OccupancyGrid.body_radius_m()` (lidar_proc.py), feeds `PotentialField.ensure` (and its cache key), the binary dilation and `terrain.planner.inflation_radius`; the potential-field cost term is unchanged, so paths still prefer clearance. Start-inside-the-margin handling is unchanged (it reads `field.rad`). Safety supervisor NOT changed: its pivot-clearance veto (half diagonal + margin/2) still stops a pivot in a gap; invariant 16 text in CLAUDE.md updated.

Effect: a 0.9 m opening (0.82 m of free floor between 0.04 m obstacle cells) is passable in `real` and closed in `circumscribed` (tests/test_footprint_mode.py, 7 tests); a gap of width + 2 x margin - 0.2 m stays closed; the planned path keeps >= half width + margin (less one 5 cm cell) from every obstacle. Rounding to whole cells costs 2.5 cm per side, so a gap under about 0.85 m is still closed.

Risks: (1) a pivot (search, turn-in-place at a waypoint, ESCAPE) inside a gap the rover just drove through is now vetoed by safety instead of never being reached: expect stop / hold in narrow gaps, not collisions; (2) corners swing wider than the half-width on a skid-steer arc, covered only by the margin; (3) test layouts tuned for the circumscribed radius (cad_clutter drops 4 items) are now less constrained, not more. UNVERIFIED on the rover; the effect on Webots needs a run (owner's task).

Test results (Python 3.13, one process): tests.test_potential + test_start_margin + test_terrain_planner + test_fsm + test_units + test_perception + test_footprint_mode: 94 tests OK (805 s); tests.test_arena: 4 tests OK (136 s, cad_clutter layout, no collision / crater-fall assertion failed). No existing test needed a change. test_recovery / test_sim_missions were not re-run.

## Group F (spectators, ESCAPE stop marks) - 2026-12-24

| Test | Root cause | Test or code | Files | Result |
|------|-----------|--------------|-------|--------|
| test_arena_edge `test_spectators_outside_the_platform_are_not_mapped` | Owner decision: a person's feet stand on the HALL floor (`platform_h_m` below the arena floor), so the arena-floor projection put spectators at about half the range, inside the walls. Now a detected person (`arena_edge.people_labels`) is also projected with the floor lowered by the platform height (`GroundProjector.ground_point(drop=)`, `YoloManager._hall_point`, `disc["hall"]`); `core._yolo_poll` drops it when that hall point is outside the walls. A person whose hall point is inside the walls keeps its arena-floor position (dynamic, expires after `yolo.dynamic_ttl_s`) | CODE + config `arena_edge.hall_floor_people` (true), `arena_edge.platform_h_m` (null = `sim.platform_h_m`) | autonomy/yolo.py, autonomy/core.py, config/robot.yaml | fixed, tests.test_arena_edge 9/9 OK (+1 new: a person inside the arena stays mapped, dynamic, expires) |
| test_learned_map `..._with_slam_on_finishes_without_smearing_the_map` | The blind stop row (camera blind closer than `depth.min_range_m`) held the rover in the 1.1 m passage and the ESCAPE stop mark (`grid.marks`) then closed the passage. Now the blind row is its own safety source `depth_blind` and the navigator writes no mark for a stop from it (`lidar.escape.mark_blind`, false). The row still stops the rover (safety unchanged) and is still written to the grid by `depth.blind_to_grid` | CODE + config | autonomy/near_memory.py (`blind_points`, `points(with_blind=)`), core.py, navigator.py (`_mark_block`, ctx `stop_source`), safety.py (SOURCES), config/robot.yaml | fixed (passes) |
| test_learned_map `..._with_the_saved_map_never_collides` | NOT FIXED, but no longer NO_PATH: it now fails in its FIRST assertion on RUN 1 (depth-only, no collision asserted OK): map precision 0.832 vs 0.85 required. Run 2 was not reached. Not the stop-mark mechanism; run 1 now lives longer, so more false occupied cells (depth-only mapping accuracy). Not verified whether run 1 scored higher before only because it FAULTed early | open (mapping accuracy, depth / grid) | tests/test_learned_map.py line 141 | open |

Risks: (1) a person standing INSIDE the arena whose hall-floor point (about twice the range with a 0.6 m platform and a 0.6 m camera) lands beyond a wall is dropped from the map; the raw LiDAR / depth corridor still stops for them. (2) a person cut by the image bottom is not hall-projected (range from box width). (3) the real `platform_h_m` is unmeasured.

## Group G Nav2 padding - 2026-12-24

Cause (docs/EASY3_REAL_FOOTPRINT_ANALYSIS.md): every easy3 lethal entry / rock touch is Nav2 driving. Its costmap lets the rover centre come as close as the inscribed radius (0.235 m) to a rock cell, less than the half width 0.255 and far less than the corner radius 0.346, so rocks were overlapped by 1-6 cm (deepest 5.6 cm).

Change (config + params only, safety supervisor untouched): new `explorer.footprint_padding_m` (0.10, robot.yaml). `params.padded_footprint_points` grows the 0.47 x 0.51 box by it on every side; the token `__FOOTPRINT_EXPLORER__` is used by BOTH costmaps of `nav2_explorer.yaml` only (native `nav2_params.yaml`, `costmap_viz.yaml`, collision monitor keep the plain box). A polygon was chosen over Nav2's `footprint_padding` so local and global get identical numbers and `published_footprint` shows them. Inflation: `params.explorer_inflation_m` = max(veto radius + 0.5 x safety.margin_m + inflation_margin_m, half width + padding). The total (0.657 m on the real rover) does NOT grow, because the veto radius belongs to the real body and a bigger total would fill the 1.1 m passages with cost; the padding only moves the lethal / inscribed boundary out to 0.355 m. Padding 0.0 reproduces the old polygon and radius exactly.

Tests: 3 new in `ros2_ws/src/caterpillar_ros/test/test_smoke.py` (padding 0 = old polygon and radius; 0.10 = grown polygon, unchanged total, floor, negative refused; explorer template carries the padded polygon in both costmaps). pytest / rclpy are not installed on this Windows Python, so the three were run with a stand-in harness against the real `params.py`: 3 OK. `tests.test_roslink` + `tests.test_hostinfo`: 34 tests OK. The existing `test_templates_fill_to_valid_yaml` fails on Windows only (the RTAB database path `C:\...` breaks a YAML double-quoted string; it runs in WSL). UNVERIFIED in Webots / on the rover: needs an easy3 run.

Risks: a 0.57 x 0.61 Nav2 footprint (inscribed 0.355 m) leaves 0.39 m clearance per side in a 1.1 m passage, but the global costmap inflation (0.657 m) already overlaps there, so the cost gradient is unchanged; the lethal zone is what grows, and a rock 0.35 m beside a passage centreline can now make Nav2 refuse or detour (NO_PATH / max_fails / native fallback). Watch the top-wall corridor and start cell: a start pose within 0.355 m of a wall is inside lethal cost. If legs fail, lower the padding to 0.05.

## Group H native Ubuntu, full run on b14df1c - 2026-12-25

| Test | Root cause | Test or code | Result |
|---|---|---|---|
| segmentation faults (rc 139 / 134) in test_arena_reset, ai_panel, record_replay, search, tagdepth, vision_models, recovery | two memory errors of the package pupil_apriltags 1.0.4.post11: the destructor frees the tag family before the detector reads it; the first search of a detector with threads reads a task list that is still growing | CODE `autonomy/pupil_safe.py` | fixed |
| test_rates rc 134 | Python ended while the vision thread was inside OpenCV (program end only) | CODE `autonomy/workers.py` | fixed |
| test_rates `..._reaches_the_rate`, `..._is_cheap...` | time limits; fail on a loaded machine (also on ec93f4f), pass alone | none | load dependent |
| test_fuzz_stop_memory case 30, first rock | a rock box cut off by the picture replaced the exact earlier reading by one up to 0.2 m too far: the rover stopped with its nose beside the rock | CODE `autonomy/stop_memory.py`; new test `test_case_30_first_rock_only` | fixed |
| test_fuzz_stop_memory `test_case_30_rover_stops_before_the_rock_it_saw` | contact in the third burst of manual driving, see below | none | **open, fails** |
| test_arena known crater | written for the 0.50 m planner radius; with `lidar.footprint_mode: real` there is a way round | TEST (mode pinned) | fixed |
| test_arena unknown craters | `passable_layout()` has no crater on the way driven | TEST (full layout again) | fixed |
| test_perception real pit | `depth.target_rows` overrides the `stride: 1` of the test | TEST | fixed |
| test_camera_model tag size | the tape is measured from the lens since 4c57de7 | TEST | fixed |
| test_tools depth floor | `sim.depth_true` was lost in a merge | TEST | fixed |
| test_imu_fused_health x2, test_real_log_faults `which_tag` | the camera looks 20 deg down since 60c4338 | TEST | fixed |
| test_real_log_faults faster than commanded / detour | odometry fusion needs time stamps on the camera motion; the time bank is on (ec93f4f) | TEST | fixed |
| test_sim_missions stage 1 stand-off, hidden tag | (also on ec93f4f) without encoders two answers of tracking noise on a plain floor set the slip factor to 0.03 and stopped the position for 1.5 m | CODE `autonomy/odomfuse.py` | fixed (9 of 9) |
| test_filters `test_fuse_lies_between...` | random: the particle filter has no seed (3 of 40 on b14df1c) and a weighted mean of correlated estimates need not lie between them on each axis | none | open |

Open: with `pitch_deg: 20`, `z_m: 0.60` and `hfov_rad: 1.05` the top edge of the picture looks 2 deg DOWN, so the top of a start tag (centre 0.45 m, 0.18-0.2 m wide) is cut off beyond about 1.5-1.8 m (by calculation) and
`ZoneRun.first_tag` always returns None on the hardware profile. Measure pitch and field of view on the rover.

**Case 30, third burst of manual driving (57.2 - 62.9 s), open.** The simulated person reverses at 0.21 m/s while turning and touches the rock at (6.61, 2.13) at 58.5 s. It
is the same rock the rover stopped for at 11 s. It was seen (0.1 - 8.8 s) and is still remembered: just before the burst the rover stands with the rock 0.37 m behind its middle
and refuses to turn ("pivot blocked", source `yolo:rocks`). No rule on the laptop can stop this: in manual the supervisor answers zero and the radio drives the motors
through the ESP32 (`motor_esp32.ino`: CH5 > 1500 = `drive(rcL, rcR)`); the harness copies that. So the reverse limit (0.5 m) and the remembered rocks do not act.
b14df1c does the same and comes closer in this burst (0.04 m from the middle to the rock's surface, now 0.15 m); its report names only the first contact, at 13.4 s. A stop would
mean limiting manual driving in the motor firmware: the owner's decision.

## Group I full run on the frozen commit 91fbe1e - 2026-12-25, native Ubuntu
177 files, 2415 tests, 6 at a time after the Webots runs: **175 files pass, no crash.** Both failures repeated alone, with the same result:

| Test | Root cause | Test or code | Result |
|---|---|---|---|
| test_fuzz_stop_memory `test_case_30_rover_stops_before_the_rock_it_saw` | a person reverses into the rock by hand (Group H) | none | open, owner decides |
| test_telemetry `..._gets_stvl_voxels_...` | stale: Start empties the map since 7c37127 (owner's order), the test takes the first message after Start, which rightly holds 0 voxels. Proof: passes with `memory.clear_at_start: false` | TEST: wait for a message that holds voxels | open, not changed after the freeze |

`test_filters` `fuse_lies_between` (random) and `test_rates` (load) passed in this run.

## Group J full run on the frozen commit 983a025 - 2026-12-25, native Ubuntu
177 files, 8 at a time, no Webots beside it: **173 files pass, no crash.**

| Test | Root cause | Test or code | Result |
|---|---|---|---|
| test_fuzz_stop_memory `test_case_30_...` | a person reverses into the rock by hand (Group H) | none | open, owner decides |
| test_sim_missions `test_does_not_give_up_and_sit_...` seed 4 | false "not moving" stop on a tag 6.3 m away. DONE on 91fbe1e, dfeed36 and bad7cda, FAULT since the merge of the 20 deg simulator camera (567df2c). The guard against far tags in `core._camera_stall` is for zone missions only | code | open |
| test_review_fixes `test_changing_yaw_scale_back_to_one_does_not_jump` | its made-up IMU sample has no `gyro` field, `imu._judge` reads it since ee2fc3c; `ImuSample` always has it | test | open, harmless |
| test_auth `test_wrong_token_is_closed_...` | time limit on a loaded machine | none | passes alone, 3 of 3 |

`test_filters` `fuse_lies_between` passed here, but fails for 6 of 40 seeds (at most 0.64 mm): weighting with full matrices need not stay between the members on each axis. The claim needs other words, not a seed.

## Group K what was left, checked on work/broken - 2026-12-26

| Test | Root cause | Test or code | Result |
|---|---|---|---|
| test_sim_missions seed 4 | a tag that came into the picture had two ranges 0.2 m too short, and these two were the whole first group of the "not moving" check | CODE `core.camera_stall_check`: the pictures in between must agree | fixed, seeds 1 - 4 DONE |
| test_filters `fuse_lies_between` | the claim was wrong for correlated x and y; so was "trace never below the best member's" | TEST: smallest weighted distance to all members, no direction more certain than any member's most certain one | fixed |
| test_learned_map `..._with_slam_on_...` | passed on 983a025, 0.879 of 0.9 on a loaded machine: loop closure has a time budget | TEST: `runtime.deterministic`; limits unchanged, seeds 1 - 3 pass | fixed |
| test_review_fixes yaw scale, test_telemetry stvl, test_auth | - | - | pass |
| test_fuzz_stop_memory `test_case_30_...` | a person reverses into the rock by hand (Group H) | none | open, owner decides |

## 2026-12-31: learned_map garage (0.755 / 0.713), testbot tag distances, test bot start fault
- Two causes of the garage failures, both from c1474ef switching things on in `profiles.webots`: (1) `map_keep.draw_args` (trust, overwrite limit)
  applied to the depth camera's pseudo-scan: fixed, LiDAR only now. (2) `core._joint` uses the joint tag / heading mode while idle whenever
  `ekf.tag_guard` is on, also in a world with no tags: **open** (patch for `core.py`: `... or (guard_cfg(self.cfg)["enabled"] and self.cfg["markers"])`).
  With (1) alone 2 tests stay red (run 2 FAULT 'target not found'; 0.829 of 0.9). With (1) + (2), patched in memory, all 3 GarageRunTests pass.
- testbot_course: the test still expected the old tag places (tags 1-2: 0.89 m, now 1.17 m). 19 tests OK.
- Test bot start fault 'tags do not stand as the arena file says': `imu.yaw_scale: 0.8096` on the (exact) simulated IMU, reproduced; without it the
  start works. A wrong setting, not a code bug. The owner's file in this checkout no longer has it.

# MAPPING.md: learned map, STVL voxel layer, 3-D mesh (v8, workstream MAP)

Everything here is verified in the kinematic simulator only (no rover, no real garage). Numbers are in the last section.

## 1. Modes and switches

| Switch (config/robot.yaml) | What it does | Default |
|---|---|---|
| `world.kind: learned` | An unknown room (the garage). The layout's walls, rocks and tag poles are NOT in the map (`slam.use_prior_map`, `arena_edge.virtual_walls`, `plausibility.lidar_walls`, `yolo.use_layout_prior` are forced off). The occupancy map is learned from the LiDAR AND the depth camera (pseudo-scan with free space, plus obstacle hits), saved and loaded between runs. | `arena` |
| `world.learned.box: [x0, y0, w, h]` | Map extent in the internal frame (m). `null` = the extent of the saved map (`data/<arena folder>/grid.npz`) if there is one, else `lidar.grid_origin / grid_size_m`. | `null` |
| `world.learned.map_safety` (+ `_radius_m`, `_max_std_m`, `_min_L`, `_max_pts`) | Mapped obstacle cells within 1.2 m of the rover become safety stop points (extra `map`) even when no sensor sees them now (a shelf behind the camera, a box below the depth minimum range). Only while the pose std is below 0.35 m. | on |
| `memory.load_map / autosave / map_load_scale` | Load the saved map at start; autosave every 15 s (`memory.autosave_s`); 0.5 = a reloaded map is half as confident (old drift is overwritten faster). | on / on / 1.0 |
| `stvl.enabled` | The spatio-temporal voxel layer (section 3). | off |
| `slam.range_source` | `auto` = LiDAR when its feature is on, else depth. Depth-only mapping works (see numbers). | auto |

A corrupt `grid.npz`, `meta.json` or `obstacles.json`, a map of another grid, non-finite values: logged and ignored, the rover starts with an empty map (tests: `tests.test_learned_map.StructureTests`).

## 2. Map the garage tomorrow (checklist)

1. Wheels lifted, power cut-off in reach, dashboard E-STOP and CH5 working (Preflight Gate 1). Lowest speed.
2. Copy `config/arena_garage.yaml`, edit `arena` (room width/height, m), `start_pose` (where you put the rover, facing), delete `boxes:` (simulator furniture), set `tasks:` to map points you want to visit (or drive with the RC in manual: the map is built while you push it around, CH5 > 1500).
3. Set in the dashboard Setup / `user_overrides.yaml`: `world.arena_file: config/arena_garage.yaml`, `world.kind: learned`, `world.learned.box: [-0.5, -0.5, W + 1, H + 1]` (a box a bit bigger than the room, start corner at about (0, 0)). Stage 5 or 6, LiDAR on and the RealSense depth on (`depth.enabled: true`; the depth mount `depth.x_m/z_m/pitch_deg` must equal the camera mount). Optional: `stvl.enabled: true`, `terrain.enabled: true` for the elevation mesh (`terrain:` block in robot.yaml, added 2026-12-06 so the dashboard can switch it; the other terrain defaults are in `autonomy/terrain/__init__.py`).
4. Run 1 (map): `python main_real.py --stage 5` (add `--lidar tcp://...` / `--motor-port COMx` as usual). Press Start, drive/let it tour. Watch Vision/SLAM tab: the map must close its loops and walls stay straight. `memory.autosave` writes `grid.npz` every 15 s; stop the run normally so the final save happens.
5. Run 2 (use the map): start from the SAME spot and heading (the start pose is the localisation prior). The log says "occupancy map loaded". If the first scan matches look wrong (pose jumps), lower `memory.map_load_scale` to 0.5 or re-map.
6. To forget the map: dashboard Tools > Memory > clear map, or delete the folder `data/arena_arena_garage/`.
7. Mesh: open `http://127.0.0.1:8765/mesh` (choices: learned map, voxel layer, elevation), or `python tools/export_mesh.py --grid data/arena_arena_garage --out garage` for PLY + OBJ files.

Known limits: the start pose is trusted (sigma 0.1 m, 5 deg in the garage file); there is no global re-localisation, so a wrong start spot gives a wrong map. Depth-only localisation against a loaded map is weak (numbers). Hardware profile robot is 0.5 x 0.45 m, inflation about 0.46 m + field: passages narrower than about 1.0 m are not planned through.

## 3. STVL (`autonomy/stvl.py`)

Sparse voxels (sorted int64 key array + time array, `np.searchsorted`; no Python loop per voxel). Marking: the gravity-aligned depth cloud (points above `mark_min_z_m` + `sigma_k` x the D435 height noise, at least `min_pts` per voxel per frame) and the LiDAR ring at `stvl.lidar.z_m`. Clearing: frustum ray-casting, up to `clear.rays` rays per depth frame, stopping `margin_m` short of the hit, a frame never clears what it marked itself. Decay: a voxel not marked for `decay_s` expires (0 = persistent), `max_voxels` cap (oldest first). Read-outs: the height band `band_m` projected to a 2-D layer (`grid.stvl`, part of `grid.occupied()`, so A* and the potential field see it; `rev` bumped only on change) and robot-frame stop points within `safety.radius_m` (safety extra `stvl`). The voxel set is not saved between runs (the occupancy grid is). Live: dashboard `status.stvl`.

## 4. Mesh (`autonomy/terrain/mesh.py`)

`heightfield_mesh(ElevationMap)`: vertices at measured cells, two triangles per fully measured 2x2 block, unmeasured cells stay holes, area-weighted vertex normals, colour by height / slope / sigma. `voxel_mesh(centres, res)`: only exposed faces, flat shaded. `grid_mesh(grid)`: the learned 2-D map extruded (default 0.5 m). Writers: binary little-endian PLY (xyz, normal, rgb, triangles), OBJ (`v x y z r g b`, `vn`, `f a//a`). Tools: `tools/export_mesh.py` (`--elevation`, `--grid`, `--sim-garage`), dashboard `/mesh` (hand-written WebGL, no external JS, drag = rotate, wheel = zoom, shift/right drag = pan) loading `/api/mesh.ply?kind=map|voxels|elevation`; `/api/mesh/status`. The dashboard builds on a worker thread from a snapshot copy of the map (`terrain/mesh_service.py`), cached per map revision; the control loop never builds a mesh. The viewer page was NOT opened in a browser here (only its HTTP endpoints and the PLY parser's byte layout are tested): open it once and check.

## 5. Tests and numbers

`python tools/map_eval.py` (garage, run 1 maps, run 2 loads; truth = the simulator's walls and boxes; precision/recall within 10 cm), `python tools/bench_stvl.py`, tests `tests.test_learned_map`, `tests.test_stvl`, `tests.test_mesh`. Measured on this laptop (simulator, webots-profile robot 0.24 x 0.20 m, garage 8 x 6 m with a 1.1 m passage, 5 cm cells, 1 tour of ~100 s):

| run | result | precision / recall of occupied cells vs truth (10 cm) |
|---|---|---|
| LiDAR + depth, run 1 (maps) | DONE, 0 collisions, min distance 0.40 m | 1.00 / 0.99 |
| LiDAR + depth, run 2 (loads) | DONE, 0 collisions | 1.00 / 0.99 |
| depth only, run 1 | DONE, 0 collisions | 0.93 / 0.94 |
| depth only, run 2, SLAM on | was FAULT "no path around obstacle" (root cause below); after the MAPFIX fix DONE, 0 collisions | was 0.69 / 0.85, now 0.98 / 0.94 |
| depth only, run 2, `slam.enabled: false` | DONE, 0 collisions | 0.78 / 0.96 |

The simulator has no pose noise on the start pose, so these are best cases. STVL (`tools/bench_stvl.py`, one depth frame -> clear + mark + decay, cloud building excluded, laptop busy): 424x240 3.3 ms p50 / 4.8 p95 (17.5k cloud points), 848x480 9.6 ms p50 / 12.5 p95 (70k points); 2-D layer 0.3 ms. Mesh: voxel surface 16k triangles 5-8 ms (1.1 MB PLY); heightfield of a fully measured 9 x 5 m map at 5 cm 7 ms / 35k triangles / 0.95 MB PLY (+1 ms to serialise). Garage tour with STVL on: DONE, no collision (`tests.test_stvl.CoreWiringTests`).

## Root cause of the depth-only run 2 FAULT (MAPFIX, measured)
Not the scan matcher against the loaded map (its pose error stayed 0.03-0.09 m until t = 75 s) and not stale map cells: **false LOOP CLOSURES** (`Slam.find_loop`). The depth pseudo-scan covers only the 87 deg view, so a keyframe often holds a single straight wall fragment. Such a fragment fits at any offset along the wall with score about 1.0, and the matcher knows it (it reports sigma 1.0 on the flat axis), but `find_loop` ignored sigma and only checked `score >= loop_min_score`. In the failing run (garage, depth-only, run 2, seed 1) 16 loops were accepted (run 1 got 11), the first at t = 76 s while the rover spun on the spot at (2.05, 4.07); pose error went 0.08 m -> 0.31 -> 0.61 -> 1.01 m within 3 s, one pose-graph optimisation applied (-1.00, +0.72 m, -6.4 deg), the error reached 2.9 m, walls were smeared into the passage (map precision 0.69, 354 false cells) and A* found no path. Fix: `slam.loop_max_sigma_m` (0.5): a loop candidate whose match is flat along x or y is skipped and counted in `slam.stats['loop_degenerate']` (174 of them in the fixed run). Afterwards the same run is DONE at t = 98.7 s, precision 0.976 / recall 0.942, 0 collisions. The check applies to LiDAR runs as well (a degenerate loop is wrong for any sensor); the LiDAR garage test and `tests.test_slam` still pass. Regression tests: `tests.test_slam.LoopClosureTests.test_flat_wall_fragment_is_not_a_loop_closure` (fails with `loop_max_sigma_m` large, see the second test) and `tests.test_learned_map.GarageRunTests.test_depth_only_run2_with_slam_on_finishes_without_smearing_the_map`. Not measured: other seeds / garage layouts, a real RealSense. If a NO_PATH does still occur, `recovery` (RECOVERY.md `no_path`: back off, other stand-offs, skip) handles it; that path was not exercised for this case.

## 6. Temporary obstacles clear from the map (v10 T3, tests/test_ghost_clearing.py)

A box mapped while the rover stands still and then removed (the rover never moves; simulator, webots profile, arena start (1.0, 1.5)).
What keeps the ghost, and what clears it now:

| layer | cause found | fix | how fast (simulator) |
|---|---|---|---|
| occupancy grid (LiDAR log-odds, planner inflation) | a beam whose return is beyond `lidar.grid_max_ray_m` was DROPPED before its free space was integrated (`OccupancyGrid.integrate`): in an arena with walls 6-8 m away nothing cleared the box cells, and they stayed at the clamp (6.0) for ever | beams beyond the range clear free space up to `grid_max_ray_m`; a hit is written only inside it | log-odds 6.0 -> below threshold in ~6 s of sensing; before: never |
| STVL voxels (height band -> planner layer, safety stop points) | (a) depth points beyond `stvl.max_range_m` and the no-return pixels (no depth: the floor behind the box is beyond range) cleared nothing; (b) the LiDAR ring clears only its own height slab; (c) the ray subset and the sample grid were FIXED, so a voxel that a ray only grazes was never cleared while the view stayed the same | far points clear their ray up to max range (never marked); no-return pixels (`terrain.cloud.no_return_endpoints`, every `stvl.clear.free_stride` pixel) clear up to max range; each call uses a rotated, evenly spread ray subset and a shifted sample grid (golden-ratio offset) | the test's residue of a removed box: 0 voxels, layer and stop points empty within 5 s |
| static obstacle out of view | not affected: clearing runs only along rays that pass through a cell | (kept) | `test_static_obstacle_that_stays_...` and `GridLongBeamTests.test_a_beam_that_does_not_cross_...` |

Decay is unchanged: `stvl.decay_s` (30 s on the rover) still expires voxels nobody sees again; the ray clearing is what removes a removed obstacle quickly.
The ObstacleMap (learned YOLO / depth obstacles, `yolo.dynamic_ttl_s`) was empty in this scenario and was not changed.

Enabling STVL on the hardware profile (measured, flat floor, simulator, hardware profile, 120 s, seeds 1-3, the same mission):

| run | core tick mean / p50 / p95 (ms) | phantom stop-point ticks | collisions | mission at 120 s |
|---|---|---|---|---|
| STVL off, seeds 1 / 2 / 3 | 5.0 / 5.3 / 4.9 (p50 1.8-1.9, p95 11.8-12.3) | 0 | none | GOTO (not finished) |
| STVL on, seeds 1 / 2 / 3 | 7.6 / 7.4 / 7.8 (p50 2.0-2.2, p95 19.5-20.2) | 0 | none | GOTO (not finished) |

STVL itself: ~3.4-3.9 ms per depth frame (the depth frame arrives on every third tick here). The p95 of ~20 ms is the whole 50 Hz control period on the rover, so the budget
is NOT met with margin: `stvl.enabled` stays OFF on the hardware profile. Next step on the laptop: lower the STVL cost (fewer rays per frame: `stvl.clear.rays`; the
no-return stride) and re-measure; enable on the rover only after that and a rover run without phantom stops.

### STVL on the rover: cheaper settings tried 2026-12-10 (decision: still OFF)
Per depth frame (`tools/bench_stvl.py`-style, 320x180, laptop busy): current `rays 300 / free_stride 2 / every 1` p50 3.4 ms, p95 15.6; `rays 100 / free_stride 4` p50 2.1, p95 2.8;
`rays 100 / free_stride 4 / every 2` p50 1.3, p95 2.4. BUT on the flat-floor phantom test (stationary rover at the arena centre, every wall > 2 m away, so ANY STVL stop point is a phantom;
3 seeds x 25 s, hardware profile) the phantom stop-point ticks in seed 2 were: current 1, `rays 150 / every 1 / stride 4` 6, `rays 100 / every 2 / stride 4` 17 (0 in seeds 3 and 4 for all).
Fewer clearing rays = more noise voxels survive. Whole-tick timings on this laptop (p50 5 ms, p95 50-70 ms even with STVL off) are dominated by other programs and the simulator's depth rendering, so the
3.4 -> 2 ms saving is not measurable here. Decision: `stvl.enabled` stays OFF on the hardware profile. The temporary-obstacle problem is fixed in the 2-D grid (beams beyond `lidar.grid_max_ray_m` clear space; `tests/test_ghost_clearing.py`),
which does not need STVL. Next step needs the ROVER: measure the real tick time with STVL on at the current settings, and look for phantom stops in a real run.

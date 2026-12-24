# Plan: a persistent 3D map (2026-12-24)

Status: PLAN, nothing implemented. Line numbers are those of the working copy of `nav/realsense-explorer` (cb31bc3 plus uncommitted edits
in core, lidar_proc, stvl, safety, robot.yaml, ...) and will move. Paths are relative to `caterpillar_autonomy/`.

## 1. What exists today

**There is no persistent 3D map.** Three modules build 3D data, none of them saves it, and what is built is thrown away many times per run.

| Part | What it does | Kept? | Evidence |
|---|---|---|---|
| RTAB-Map | Only with `--nav explorer`. Mapping mode, external odometry, 2D grid for Nav2 | Database `~/.ros/rtabmap.db`, **deleted at every start** (`-d`) and reset again when the start position is found | `ros2_ws/src/caterpillar_ros/launch/explorer.launch.py:40`; `config/rtabmap_explorer.yaml:40-41`; `caterpillar_ros/params.py` `rtab_database_path`; `brain_node.py:371-396` |
| RTAB-Map localisation mode | Not configured, no switch | - | `rtabmap_explorer.yaml:40` (`Mem/IncrementalMemory "true"`), no `Mem/InitWMWithAllNodes` |
| `autonomy/stvl.py` | 5 cm voxels in the arena frame, planner layer + stop points | No save / load at all. Voxels expire after 30 s | `stvl.py` (no such method), `robot.yaml:540`. Field settings switch it on (`user_overrides.field.yaml`, `stvl.enabled: true`) |
| `autonomy/terrain/elevation.py` | 2.5D height map, arena frame | `save` / `load` exist and are tested, but **nothing in the running stack calls them** | `elevation.py` `ElevationMap.save/load`; `terrain/runtime.py` has neither; `memory.py:77-98` does not know it |
| Terrain layer switch | Off by default, not switched on in the field settings | - | `robot.yaml:497`, `user_overrides.field.yaml` |
| `autonomy/terrain/safe_memory.py` | Driven / bad ground, has `save` / `load` | Not built by the core | the core only builds `TerrainRuntime`, `Stvl`, `NearMemory` (`core.py:126-150`) |
| `autonomy/memory.py` | Saves the **2D** grid, learned rocks / craters, tags, last pose | Yes, per arena, every 15 s | `memory.py:77-98`, `config.py:102-128` |
| ... in the field | The saved map is **not loaded** ("a room full of ghosts") | `load_map: false` | `user_overrides.field.yaml:19` |
| `autonomy/near_memory.py` | Obstacle points beside / under the camera, safety only | Seconds to 120 s, never saved | `near_memory.py` `points()` |
| `tools/render_map3d.py` | Offline PNG of a PLY exported from an RTAB-Map database | Viewer only | file header |
| `/mesh` page | Browser 3D view of the grid, voxels or elevation, live data only | - | `terrain/mesh_service.py:14`, `web/mesh.html:12` |
| `App.arena_reset` | Clears grid, learned obstacles, voxels, terrain, coverage, trail, and deletes `grid.npz` + `obstacles.json`; "all" also tags and pose | - | `app.py:975-1001`, `core.py:452-481` |
| `tools/zone_eval.py` | `load_map: false, autosave: false`, new RTAB-Map database per run: **persistence has never been evaluated in these runs** | - | `zone_eval.py:122`, `:316` |
| ROS simulator runs | Same: `autosave: false, load_map: false` (`hw` keeps the normal memory) | - | `ros_profile.py:12` |

### Why switching `load_map` on would not be enough
1. **The start position fix wipes a loaded map.** `take_start_fix` calls `clear_arena_memory("map")` (`core.py:428`), and every zone mission
   starts with it (`recovery.py:414` `forget_pose` -> tags -> `take_start_fix`).
2. **Every pose correction of 0.15 m or more wipes it again.** `_redraw_map` (`core.py:436-450`) starts grid, learned obstacles, SLAM, voxels
   and terrain from zero, on a tag fix (`core.py:1077`) or a wall fix (`core.py:1331`). The logs of 2026-12-24 show **up to 65 map restarts in one log**
   (65, 53, 46, 28, 24, ...). So the map does not survive a mission cycle either, let alone a restart.
3. The 2D `grid.npz` is written straight to its final name (`lidar_proc.py:229`): a power cut while saving leaves a corrupt file (it is ignored
   on load, but the map is lost). The autosave runs inside the control tick (`app.py:417`).

### Which stack will run in the field is contradictory
`FIELD_TEST.md:25` runs `main_real.py` (our own planner, **no RTAB-Map, no ROS**); `docs/FIELD_TEST_TOMORROW.md:23` runs `rover.sh up hw --nav explorer`
(RTAB-Map + Nav2). The map must therefore live in our core, which runs in both.

**Missing:** a 3D store that is saved; anchoring so that a pose correction moves the map instead of deleting it; a rule for old and wrong
entries; a safe way to plan with it; a view of it after a restart; any test that runs twice on the same arena.

## 2. Designs compared

| | A. RTAB-Map database, relocalise in it | B. Own map in the arena frame, anchored by the tags | C. Hybrid: B for the rover, RTAB-Map database kept for viewing / its own relocalisation |
|---|---|---|---|
| Pose drift | Best in principle: the pose graph bends the map. In practice loop closure rarely fired in Webots and its map followed raw odometry, 1-1.6 m off (`EXPLORER.md:72`); sand has few features | Tag fixes in the start zone correct the pieces driven since the last fix. Does not remove a pure distance-scale error (section 3) | As B |
| Restart | Needs a visual match at the start; with none it opens a separate map | The start tags give the same frame every time, already required by the mission | As B |
| Memory / CPU, 8 GB Jetson | JETSON.md:75 estimates 1.5-2.5 GB for ROS + Nav2 + RTAB-Map (unverified). The database grows with images | About 1 MB for 57,000 voxels, 2.5 MB for a dense 18 x 10 m height map (measured, section 3) | A + B |
| Rocks of radius 0.08-0.12 m | Current settings call flat tops under 0.40 m ground (`robot.yaml:529`); only steep faces count, 5 cm cells | Uses `GroundModel` heights: above 0.06 m = obstacle. 3-5 cells wide | As B |
| Works with `main_real.py` | No | Yes | Map yes, viewing part no |
| Testable here | Poorly: Webots gives it a 53 x 30 grey picture made from depth, not real texture | Fully, in unit tests, the kinematic simulator and Webots | B part yes |
| Decay / re-observation | Not per obstacle; needs graph editing | Ours to define | As B |
| Size of the work | Small edits, then a long open-ended tuning on real images | One module of a few hundred lines plus hooks | B, then A later |

**Recommendation: B.** It runs in both field procedures, needs no visual match, fits the memory budget, handles small rocks with code that is
already tested, and is the only one that can be proven before the field test. Leave RTAB-Map as it is (Nav2's live grid). Do not remove `-d` now:
an old database in the current mapping mode would mix old and new frames in Nav2's map.

## 3. Numbers measured for this plan (laptop, scratch scripts; not on a Jetson)

- Height map 9 x 5 m: save 15 ms, load 22 ms, 90 KB. 18 x 10 m: 25 ms, 28 ms, 307 KB. Mesh for the browser: 21 / 73 ms.
- 57,000 voxels: 1.1 MB in RAM, save 46 ms, 144 KB. **Too long for a 50 Hz control tick: writing must run on its own thread.**
- `DepthProcessor.above_ground` on a synthetic floor, 848 x 480, stride 4: 2.6 ms median (27 ms the first time). `process()` already computes the
  same thing, so reusing its result costs nothing.
- Spreading a tag correction over the leg (toy model: 7 m out and back, assumed noise):

| Error source | Far-end map error before, median / p95 | After |
|---|---|---|
| Heading drift | 0.12 / 0.35 m | 0.01 / 0.03 m |
| Random walk | 0.13 / 0.33 m | 0.10 / 0.25 m |
| **Distance scale 5 %** | 0.22 / 0.64 m | **0.22 / 0.64 m (no gain: it cancels on the way back)** |
| Mix with 2 % scale | 0.23 / 0.45 m | 0.16 / 0.32 m |

Consequence: near the dig zone a remembered rock can be 0.2-0.5 m off. **A map from an earlier run may make a route more expensive and the rover
slower; it must never forbid a route or stop the rover by itself.**

## 4. Design

New module `autonomy/map3d.py`. Frame: internal arena frame (x right, y up, metres).

- **Tile** (short piece of map): opened every `tile_m` of travel or `tile_deg` of turning. Obstacle points (x, y, height above local ground) and ground
  heights are kept relative to the tile, whose pose is stored in the odometry frame (`core.hist`, which never jumps). A pose correction therefore
  moves tiles; nothing is redrawn.
- **Anchor**: an accepted tag or wall fix. World pose of a tile = its pose under the previous anchor and under the new one, blended by distance
  travelled. The tiles are then **committed** to the store. Without an anchor (run ends at the far side) they are saved with their larger sigma.
- **Store**: sparse obstacle voxels (`key, n_frames, sessions, last_session, last_wall, sigma_m`) + a dense ground height layer.
- **Confidence** of a voxel: `min(1, n_frames / confirm_frames) x session_decay ^ (sessions since seen) x 0.5 ^ (age_h / half_life_h)`. Below `min_conf` it is
  deleted. Negative age (Jetson without a clock battery) counts as 0; the session count still works.
- **Re-observation**: a stored voxel whose column is seen as bare ground in `forget_frames` frames, within `free_range_m`, is deleted. New obstacle points
  within `clamp(2 sigma, 0.15, 0.5)` m of it **replace** it (same rock, better position), so ghosts do not pile up. Cells hidden behind something are not "free".
- **Use**: planner = soft cost only, widened by sigma. Safety = speed cap when an old voxel is in the corridor. Optional stop points only from voxels
  seen in THIS run (`safety.stop`, default false, because `near_memory` and STVL already cover 20-120 s). Live sensors stay the only hard blockers.
- **Never blocks for ever**: a finite cost always leaves a route. If `stop` is on and only this map holds the rover for `challenge_s`, those voxels become
  soft for the rest of the run. *Owner decision: this trades a deadlock against touching a rock the camera cannot see.*
- **Trust gate**: written and used only while the position is known: `core.pose_found` in zone missions, else an initialised filter, and `pos_std <= use_max_std_m`.
- **Storage**: `<memory.dir>/map3d.npz`, so per arena (`data/arena_arena_2026_zones/`). Written to a temporary file, then `os.replace`. The previous session is
  kept as `map3d.prev.npz`. Header: version, resolution, arena size, flips, tag positions. A tag moved by more than `sig_tag_tol_m` = another frame = file ignored.
- **Hidden truth**: input is depth only. Nothing is read from `sim.*` or the layout's obstacles.

### Config (all added by task 1, `config/robot.yaml`)
```yaml
map3d:
  enabled: false            # field settings switch it on (task 4)
  load: true                # own switches: memory.load_map (2D grid) can stay false
  save: true                # written with memory.autosave
  res_m: 0.05
  hz: 5.0                   # depth frames used per second
  max_range_m: 3.0
  min_h_m: 0.06             # height above the local ground
  max_h_m: 0.60
  min_pts: 2                # points per voxel and frame
  tile_m: 0.5
  tile_deg: 30.0
  max_wz_rad_s: 0.5         # not while spinning faster
  max_voxels: 200000
  confirm_frames: 5
  forget_frames: 5
  free_range_m: 2.5
  half_life_h: 24.0         # UNVERIFIED
  session_decay: 0.8        # UNVERIFIED
  min_conf: 0.1
  use_max_std_m: 0.5        # UNVERIFIED: must be above the claimed std at the dig zone
  sig_tag_tol_m: 0.15
  planner: {enabled: true, gain: 4.0, hz: 1.0}
  safety: {slow: true, slow_mps: 0.10, slow_radius_m: 1.2, stop: false, stop_radius_m: 1.2, challenge_s: 8.0}
```

## 5. Tasks (files do not overlap)

**Before task 1: commit the open work.** `core.py`, `lidar_proc.py`, `safety.py`, `potential.py`, `robot.yaml`, `params.py`, `nav2_explorer.yaml`, `rover.rviz`,
`test_smoke.py` and `zone_eval.py` have uncommitted edits. Order: 1, then 2 and 3 in parallel, then 4.

### Task 1: build, save, reload, show (first useful version)
Files: `autonomy/map3d.py` (new), `autonomy/core.py`, `autonomy/depth.py`, `autonomy/memory.py`, `autonomy/app.py`, `autonomy/terrain/mesh_service.py`,
`autonomy/web/mesh.html`, `config/robot.yaml`, `tests/test_map3d.py` (new), `tests/test_arena_reset.py`.

```python
class Map3D:
    def __init__(self, cfg, log=None)
    def add(self, pts, ground, odo_pose, world_pose, pos_std, dist, t)   # pts (N,3) robot frame x, y, height above ground; ground (M,3) x, y, floor z
    def anchor(self, odo_pose, world_pose, pos_std, dist, t)             # accepted tag / wall fix: blend, commit
    def restart(self, commit)                                            # pose lost or rover carried: commit or drop the open tiles, keep the store
    def clear(self)                                                      # the operator only
    def cost_layer(self, grid, now_wall) -> np.ndarray                   # float32 (ny, nx), 0..1
    def slow_points(self, pose) -> np.ndarray                            # (N,2) robot frame, earlier runs
    def stop_points(self, pose, odo_pose) -> np.ndarray                  # (N,2) robot frame, this run
    def challenge(self, t, info)                                         # info = safety.info; demotes after challenge_s
    def voxel_centres(self) -> np.ndarray                                # (N,3) for viewers, open tiles included
    def save(self, path, sig, wait=False); def load(self, path, sig) -> bool   # never raise; load waits for a running write of the same path
    def status(self) -> dict                                             # voxels, from_file, this_run, sessions, open_tiles, dropped, ms, saved_age_s
    rev: int
```
- `depth.py`: `DepthResult.points` = `(x, y, above, level)` from the arrays `process()` already has. **Do not call `above_ground()` a second time**: it also updates the
  live floor fit.
- `core.py`: build when `map3d.enabled` and depth is on; feed after `_depth`; `anchor` after an accepted tag fix, wall fix and `take_start_fix`;
  `restart(commit=False)` in `forget_pose`. **`take_start_fix` and `_redraw_map` must not clear it.** Any exception: logged once, map off, rover goes on.
  Call `grid.set_soft` and `safety.set_slow` only when they exist (task 2). Add `status["map3d"]`.
- `memory.py`: save / load `map3d.npz` through its own switches, independent of `meta.json` and `load_map`; add to `clear` ("map", "all") and `info`. The control tick only copies
  arrays; packing and writing run on a thread.
- `app.py`: `arena_reset` clears store and file, keeps one `map3d.prev.npz`; `rebuild` and `shutdown` save with `wait=True`.
- `mesh_service.py` / `mesh.html`: kind `map3d` ("3D map (saved)"), first in the list.

Tests: rock kept to within one cell over save / load; corrupt, truncated, wrong-version, wrong-arena file ignored and startup continues; moved tag ignores the file;
`take_start_fix` and a 0.3 m tag correction keep the map; a known heading drift is blended out; removed rock forgotten; rock shifted 0.2 m gives one rock, not two;
age and session decay, clock going backwards; `arena_reset` clears; no layout or `sim.obstacles` position appears without depth; `enabled: false` builds nothing.

Accept: run, stop, start again: the map is there **before the rover moves** and visible in `/mesh`; still there after Start and the first tag fix.
Extra tick time at p95 <= 3 ms on the laptop, no file write in the tick.

### Task 2: planning and safety
Files: `autonomy/lidar_proc.py`, `autonomy/potential.py`, `autonomy/safety.py`, `tests/test_map3d_planning.py` (new).

- `OccupancyGrid.set_soft(layer, gain)`: float layer; `_dirty()` only when it changed. **Not** part of `occupied()` or `inflated()`.
- `PotentialField.cost_map()`: multiplied by `1 + gain x soft`. A* and `_prune` both use it already. `map_mode: binary` ignores the layer (document it).
- `SafetySupervisor.set_slow(t, pts, v_mps)`: caps |v| while a fresh point is in the corridor; limit text "slow: remembered obstacle". It never zeroes a speed. Add `"map3d"` to `SOURCES`.

Tests: A* goes round a remembered rock when there is room; **a wall of remembered voxels across the arena still gives a route**; lethal mask and `inflated()` unchanged; the cap never
stops the rover; e-stop, manual, link loss and live obstacles win as before; old layer points expire with `extra_max_age_s`.
Accept: the new tests and `test_potential`, `test_start_margin`, `test_terrain_planner`, `test_units` pass; without the layer paths are identical.

### Task 3: ROS view
Files: `ros2_ws/src/caterpillar_ros/caterpillar_ros/brain_node.py`, `ros2_ws/src/caterpillar_description/rviz/rover.rviz`, `ros2_ws/src/caterpillar_ros/test/test_smoke.py`.

- Topic `/map3d/points` (PointCloud2 x, y, z, intensity = confidence, latched, <= 1 Hz, only when `rev` changed). Explorer mode: `base_link` at the current pose or `odom` when
  `odom_source: fused`, because RTAB-Map owns `map`.
- Stop points reach Nav2 without extra work: `/hazards` forwards every source starting with "map" (`EXPLORER_EXTRA_PREFIXES`), when `safety.stop` is on.
- **Limit: in explorer mode Nav2 does not plan with maps of earlier runs.** Its obstacle layers mark cells as lethal, which breaks the "never blocks" rule. A graded cost layer
  (keepout filter mask or a non-trinary static layer) is a separate spike; how it combines with the RTAB-Map layer is unverified.

Accept: the points appear in RViz after a restart before driving; the smoke tests pass; removing the map file gives an empty cloud and no error.

### Task 4: proof over two runs, field settings
Files: `tools/map3d_eval.py` (new), `tools/zone_eval.py`, `config/user_overrides.field.yaml`, `tests/test_map3d_eval.py` (new), `FIELD_TEST.md`, `MAPPING.md`, `docs/README.md`.

- `map3d_eval.py`: kinematic simulator, run 1 empty, run 2 with the saved map, run 3 with one rock removed and one moved. Reports rocks found / missed (r 0.08-0.12 m), position error,
  false voxels, ghosts left, share of data dropped by the trust gate, collisions, time and path length.
- `zone_eval.py --keep-map DIR`: same folder for several runs with map3d on. Default unchanged.
- Field settings: `map3d.enabled: true`, `safety.stop: false`; `memory.load_map` stays false. One line in FIELD_TEST.md: where to see it, how to clear it.

Accept: run 2 has no more collisions or lethal entries than run 1 and finishes; the removed rock is gone after it was looked at; no run ends in "no path" because of the map. Proposed
targets, to be confirmed with the first results: >= 80 % of the rocks passed within 2.5 m are found, median position error <= 0.20 m. Then one Webots easy2 pair. **If this
does not pass before the field test, switch `planner.enabled` and `safety.slow` off and keep building, saving and showing the map.**

## 6. Not verified / risks

- Nothing was measured on a Jetson, with a real D435i, or on sand. No Webots or ROS was started for this plan.
- The filter may claim a large pose std far from the tags; if it is above `use_max_std_m` at the dig zone, that area is not mapped. Task 4 reports it; tune then.
- Distance-scale errors stay in the map. Encoder calibration (2 m tape drive) matters more for map quality than any code here.
- Wrong tag positions in the arena file shift the whole map. FIELD_TEST.md already notes tags 0 and 1 at 1.10 m instead of 1.50 m.
- Digging changes the ground. The ground layer is for viewing; it is not used for planning in this plan.
- That RTAB-Map's `/reset` empties the database file, and its behaviour in localisation mode, were not checked in its source.
- Craters are not in this store; they stay in `obstacles.json`, which is still wiped as described in section 1.
- Decay values, cost gain and slow speed are first guesses.

## 7. Owner decisions
1. Which stack drives in the field: `main_real.py` or `--nav explorer`? Only the first plans with the saved map.
2. Agree that a map from an earlier run may slow and divert the rover but never stop it?
3. "Clear map" on the dashboard also clears the saved 3D map (one backup kept)?

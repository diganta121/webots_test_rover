# TERRAIN.md: the 3D terrain layer (depth camera -> elevation map -> traversability -> stop points / planner mask -> mesh)

Written 2026-12-07 (it was planned in PLAN_v7 and never written). Every statement below was checked against the code named next to it.
Code: `autonomy/terrain/` (`cloud.py`, `elevation.py`, `traversability.py`, `runtime.py`, `planner.py`, `safe_memory.py`, `scan.py`, `mesh.py`,
`mesh_service.py`, `synth.py`), glue in `autonomy/core.py` (`AutonomyCore.__init__` ~117, `_depth` ~974), the grid hook `OccupancyGrid.set_terrain`
(`autonomy/lidar_proc.py`). Tests: `tests/test_terrain_*.py`, `tests/test_traversability.py`, `tests/test_sim_terrain.py`, `tests/test_mesh.py`.

## 1. What it is, and what it is not

The 2-D depth path (`depth.py`) assumes a flat floor at fixed camera extrinsics: an uphill floor reads as an obstacle, a downhill floor as a
crater, a step lower than the obstacle band is invisible. The terrain layer instead builds a **height map of the ground** from the depth
camera and decides, cell by cell, whether the rover may drive there and why not.

It is a layer ON TOP of the 2-D stack, never a replacement. It only ADDS evidence:

* extra **safety stop points** (`safety.set_extra("terrain", ...)`): the safety supervisor stays the last step before the motors (invariant 1);
* extra **lethal cells** in the occupancy grid (`grid.set_terrain(mask)`): they join `grid.occupied()` and are inflated by the rover radius like any
  occupancy, so A* and the potential field plan around them (`lidar_proc.py` line ~246: `L > thresh | prior | blind | terrain | stvl`);
* a **3-D mesh** for the eye (`/mesh`).

Not wired into the running core (code and tests exist, nothing calls them in a mission):

* `TerrainPlanner` (`planner.py`: A* with a soft terrain cost and a per-step heading-vs-slope check). The core calls plain `lidar_proc.astar` on the
  grid, so only the lethal mask steers today; the soft cost, the heading check and the "why" text do not. (Design note for hooking it in behind `terrain.steer: false`: section 9.)
* `SafeMemory` (`safe_memory.py`: ground the wheels already crossed is cheaper, ground where slip / stall / tilt / bump happened costs more). Nothing
  in the core instantiates it. Consequently `Traversability.update(..., driven=None)` in the runtime: the rover's start spot, which the camera
  never saw, can be "unknown".
* `scan.cloud_to_scan` (terrain-aware pseudo-LiDAR): used by `tools/terrain_debug_png.py` and tests only. The depth pseudo-scan that feeds SLAM when
  the LiDAR is off is still `depth.py`'s flat-floor one.
* Persistence: `ElevationMap.save / load` exist, the core never calls them. The map starts empty at every run.

## 2. Data flow (one depth frame)

```
frame.depth  --(AutonomyCore._depth, only when features.depth AND terrain.enabled)-->  TerrainRuntime.step(fr, frame, core, t)
  1. cloud_for_frame (cloud.py): depth image -> points in the ROBOT frame (stride, range gate, optional voxel filter; the camera mount is depth.x_m
     y_m z_m pitch_deg and optional roll_deg / yaw_deg), then ALIGNED TO GRAVITY with the best attitude:
        RealSense IMU (frame.aux["cam_gravity"]) -> BNO055 (core.imu roll / pitch) -> RANSAC floor plane on the near rows -> static (0, 0).
        Sources that disagree by more than terrain.attitude.disagree_deg are logged once ("terrain: attitude sources disagree ...").
  2. LocalMap.add   robot-centric, ODOMETRY frame (core.hist poses only, no tag fixes / SLAM jumps), a square of +-local.half_m that scrolls with the
     rover, cells forgotten after local.keep_s.  -> FEEDS SAFETY.
  3. ElevationMap.integrate  world frame, arena sized (lidar.grid_origin / grid_size_m), cell terrain.res_m; capture-time pose = current pose
     moved back with core.hist; Kalman height per cell, obstacle-appeared replaces at once, obstacle-left after a few low frames, ray clearing.
     -> FEEDS PLANNING.
  4. Traversability.update (every 1 / terrain.trav_hz s): per cell cost 0..1, lethal flag, reason code (slope, side_slope, step, rough, drop,
     unknown, obstacle). Run twice: on the GLOBAL elevation map (planner mask) and, with unknown = allowed_near_known, on a crop of the LOCAL map
     (safety).
  5. outputs: safety points = lethal, SEEN, non-"unknown" cells of the local map within terrain.safety_half_m of the rover (robot frame);
     planner mask = lethal cells of the global map resampled onto the occupancy grid (grid.set_terrain).
```

Design rule (runtime.py docstring): the LOCAL map (no world pose) feeds safety, so a drifting pose estimate can never smear a rock under the
bumper; the GLOBAL map feeds planning. Unknown ground is a planning COST, never a stop reason (a safety stop only for ground that was seen to be bad).
Every `ElevationMap` change bumps `rev` (caches: traversability recompute, mesh).

### How cells become lethal (traversability.py docstring, all vectorised OpenCV)

* ground = grey opening/closing of the height map with a disc of `ground_win_m`: removes features narrower than the disc, keeps ramps and plateaus.
* obstacle: height above that ground > `max_step_m` + a slope allowance; drop (hole / crater): below it by more than `max_drop_m` + allowance;
  step: 4-neighbour jump > `max_step_m`.
* slope / roughness: least-squares plane over a `window_m` square on clean cells (needs `min_fit_frac` of the window known).
  Lethal slope only if even the best heading exceeds its limit: `theta > max(max_slope_deg, max_side_slope_deg)`. Between the two limits the cell is
  not lethal but "side_slope" (a soft cost, and the planner would have to check each step's heading: that check is in `planner.py`, see section 1).
* unknown (never seen, or height std above `max_std_m`): policy `terrain.limits.unknown`: `lethal`, `cost` (default) or `allowed_near_known`.
* shadow: unknown cells that are probably hidden DROPS (behind a lip, inside a hole, a gap whose two ends do not line up) are lethal "drop" whatever
  the unknown policy.

## 3. Switching it on

```yaml
# e.g. in config/user_overrides.yaml (the core tests features, not the stage number)
depth:   {enabled: true}      # the camera must be on (a RealSense on the rover; the simulator has its own)
terrain: {enabled: true}
```

`terrain.enabled` is read once when the core is built (`core.py` ~117: needs `features.depth` too). Off = no object, zero cost (`core.terrain is None`;
`tests/test_terrain_runtime.py::SwitchTests`). Changing any `terrain.*` value needs a restart / controller rebuild: `TerrainRuntime` reads `risk`,
`limits`, `trav_hz`, `safety_half_m` at construction and there is no `app.PARAMS` / `TOGGLES` entry for the terrain layer (no live slider; the
"risk slider" of PLAN_v7 is the config key `terrain.risk`).

Simulator: `python main_sim.py` with `terrain: {enabled: true}` and `sim: {terrain: {enabled: true, preset or features: [...]}}` (see the docstring of
`autonomy/sim/terrain.py`; `tools/make_terrain_world.py` writes the same ground into a Webots world). Look at it: section 6.

Status: the core status dict key `terrain` (`core.py` ~1581; `None` when off) carries `ms` (time of the last terrain step), `att` (attitude source), `cells` (seen cells),
`lethal`, `pts` (cloud points), `safety_pts`, `rev`, `limits`, `risk`.

## 4. How bad a surface may the rover go on: the limits and the risk

Two different things; do not mix them up.

**Hard limits** (`terrain.limits.*`): a cell beyond ANY of them is lethal at every risk setting. They are the answer to "what may it drive on at all".

| key | default | meaning |
|---|---|---|
| `max_slope_deg` | 18 | head-on climb / descent. tilt_stop is 25 deg: the margin is for ~5 deg of pitch transient on sand + map error. CALIBRATE: drive a measured ramp |
| `max_side_slope_deg` | 12 | across the slope (a skid steer slides before it rolls). = `imu.tilt_warn_deg`. CALIBRATE |
| `max_step_m` | 0.05 | a vertical edge up or down; ~0.6 of the 0.08 m wheel radius. Below the 2-D depth band (`depth.obstacle_min_h` 0.06) so terrain lethal is a superset of the old depth obstacles on flat floor |
| `max_roughness_m` | 0.03 | RMS of the ground about its plane under the footprint (~10 cm peak to valley = the GUESSED ground clearance). CALIBRATE |
| `max_drop_m` | 0.08 | a hole / crater deeper than about a wheel radius |
| `unknown` | `cost` | `lethal` / `cost` / `allowed_near_known` (see above) |

**Risk** (`terrain.risk`, 0.3; clamped to 0..1): 0 = cautious, 1 = only the hard limits. It bends and scales the SOFT costs only and never moves a
hard limit: each term is `t = clip(value / limit, 0, 1) ** (1 + 2 risk)`, soft cost = `max(t) + 0.2 (sum(t) - max(t))`, capped at 0.95, times
`(1 - 0.7 risk)`. Today the soft cost only decides the colour of the mesh and the numbers in the status; because the planner hook is not wired
(section 1), risk does not yet change a route. The practical knob is therefore the hard limits.

To make the rover more willing to cross rough ground: raise `terrain.limits.max_step_m` / `max_roughness_m` (and `imu.tilt_*` stays the final
guard). To make it more careful: lower them. Example:

```yaml
terrain:
  enabled: true
  limits: {max_slope_deg: 12, max_side_slope_deg: 8, max_step_m: 0.04}
```

Check the effect without the rover: `python tools/terrain_debug_png.py` / `tools/plan_debug_png.py` (pictures), or `Traversability.explain(x, y)` in a Python shell.

## 5. Every config key (defaults live in code; only `enabled`, `risk`, `trav_hz`, `safety_half_m` are written out in robot.yaml)

`terrain:` is merged OVER `autonomy/terrain/__init__.py DEFAULTS` by `terrain_cfg(cfg)`; `Traversability` takes its keys from `traversability.DEFAULTS`
through `merged()`, the planner from `planner.DEFAULTS`, safe memory from `terrain.safe_memory`. One namespace, no key clashes.

### In robot.yaml
| key | default | meaning |
|---|---|---|
| `enabled` | false | build the layer (needs depth) |
| `risk` | 0.3 | section 4 |
| `trav_hz` | 2.0 | traversability update rate (Hz); between updates the cached result is used |
| `safety_half_m` | 1.5 | half size of the square around the rover whose lethal local cells become safety points (m) |

### Depth to map (`__init__.py DEFAULTS`)
| key | default | meaning |
|---|---|---|
| `res_m` | 0.05 | elevation cell size (same as `lidar.grid_res_m`, so cells line up with the 2-D grid; `planner_mask` resamples otherwise) |
| `voxel_m` | 0.0 | cloud voxel downsample, 0 = off (0.03 costs ~4 ms) |
| `stride` | 2 | pixel stride on the depth image (848x480 -> 424x240) |
| `min_range_m` / `max_range_m` | 0.3 / 4.0 | z-depth gate of the cloud (D435 sees nothing closer than ~0.3 m; far points are noisy) |
| `noise.a`, `noise.b` | 0.001, 0.0055 | depth sigma(z) = a + b z^2 (m) along the ray. MEASURED on the D435i 2026-12-01 (plane RMS 1.9 mm at 0.5 m, 35 mm at 2.5 m) |
| `att_sigma_deg` | 0.3 | attitude error: height error grows with horizontal distance |
| `attitude.max_age_s` | 0.5 | an IMU attitude older than this is not used |
| `attitude.disagree_deg` | 3.0 | sources that differ by more are reported |
| `attitude.plane` | true | fall back to a RANSAC floor plane when no IMU attitude |
| `attitude.plane_max_deg` / `plane_rng` | 20 / [0.4, 2.0] | a plane tilted more than this is not believed; near rows only (forward distance, m) |
| `fuse.gate` | 3.0 | Mahalanobis gate (sigma): above it the cell is replaced at once |
| `fuse.low_frames` | 2 | consecutive clearly LOWER frames before a cell is replaced (obstacle left) |
| `fuse.split_m` | 0.04 | a cell whose points spread more than this + 3 sigma holds an edge: its measurement is the top |
| `fuse.min_pts_new` | 2 | points a never-seen cell needs in one frame |
| `fuse.n_cap` | 4 | points in one cell are correlated: at most this many count as independent |
| `fuse.var_min` | 1e-5 | variance floor (m^2) |
| `fuse.q_per_s` | 0.0 | process noise (m^2/s) so an old cell follows new readings; 0 = off |
| `fuse.z_match`, `z_match_min_cells`, `z_match_max_step_m` | true, 40, 0.05 | find the robot's own ground height by matching a frame against the map (limited per frame) |
| `clear.every` / `rays` / `margin_m` | 3 / 800 / 0.05 | ray clearing: every N frames, at most `rays` rays, a ray must pass this far below the stored top |
| `local.half_m` / `keep_s` / `res_m` | 3.0 / 10.0 / 0.05 | the local (safety) map: square half size, how long unseen cells are kept, cell size |
| `scan.*` | band [0.06, 0.5], az_bin_deg 1, sigma_k 2.5, max_points 30000, min_pts 2, max_range_m 4, ground_res_m 0.10, ground_window_m 0.7 | parameters of `scan.cloud_to_scan` (NOT used by the core, section 1) |

### Traversability (`traversability.DEFAULTS`)
| key | default | meaning |
|---|---|---|
| `limits.*` | section 4 | hard limits |
| `window_m` | 0.45 | plane-fit window (about rover width) |
| `ground_win_m` | 0.5 | features narrower than this are obstacles / drops; wider ones are plateaus / basins whose edges are steps or slopes |
| `min_fit_frac` | 0.3 | share of the window that must be known for slope / roughness |
| `max_std_m` | 0.05 | a cell whose height std is above this counts as unknown |
| `unknown_cost` | 0.6 | soft cost of an unknown cell (policy cost / allowed_near_known) |
| `near_known_m` | 0.3 | allowed_near_known: unknown within this of a known good cell is a cost, farther is lethal |
| `shadow_gap_m` / `shadow_gap_tol` | 1.5 / 0.02 | an unseen gap up to this long whose ends do not line up (tolerance max_drop + tol x gap) is a hidden drop |
| `shadow_min_area_m2` / `shadow_max_area_m2` | 0.02 / 0.3 | an unseen blob ENCLOSED by seen ground in this size range is a likely hole bottom |

### Planner (`planner.DEFAULTS`; only used by `TerrainPlanner`, tools and tests)
`w_terrain` 4.0 (step cost x (1 + w x soft cost)); `plan.heading_check` true; `plan.goal_tol_m` 0.2; `plan.why` true (on failure, a second A* without
terrain names the blocking cells).

### Safe memory (`terrain.safe_memory.*`, `safe_memory.DEFAULTS`; not instantiated by the core)
`enabled`, `discount` 0.5, `discount_n` 3, `bad_penalty` {slip .5, stall .6, tilt .8, bump .8}, `bad_decay_s` 0, `penalty_radius_m` 0.22, `lag_s` 1.0,
`min_speed_mps` 0.02, `max_pose_std_m` 0.3, `retreat_min_m` 0.3, `soft_speed_scale` 0.7, `rough_speed_min` 0.5.

### Related keys elsewhere
`depth.x_m / y_m / z_m / pitch_deg` (and optional `roll_deg`, `yaw_deg`): the camera mount; **the terrain map is only as good as these** (z_m 0.199
and pitch 0 are first values; use the self-tests "Depth floor calibration" and "Camera focal length"). `depth.min_range_m` is the sensor limit the
terrain gate (`terrain.min_range_m`) sits on. `lidar.grid_origin / grid_size_m` size the map. `imu.tilt_warn_deg` / `tilt_stop_deg` (12 / 25) are
the numbers the default slope limits were derived from. `stvl.*` (voxel layer) is separate and shares only the cloud (`TerrainRuntime.last_cloud`).

## 6. Seeing it

* `/mesh` page of the dashboard (`autonomy/web/mesh.html`, hand-written WebGL, no external JS): kinds `elevation` (needs `terrain.enabled`), `voxels`
  (needs `stvl.enabled`), `map` (the occupancy grid extruded). `/api/mesh/status` says which kinds exist and the build time; `/api/mesh.ply?kind=elevation`
  downloads the PLY. Built on a worker thread from snapshots, cached per map revision (`mesh_service.py`): the control loop never waits. Colour by
  height / slope / uncertainty. Unmeasured cells are holes, never invented. Open it in a normal browser: it was blank in headless Chrome without a GPU (TODO).
* Offline, no rover: `python tools/export_mesh.py --elevation <saved ElevationMap .npz> --out name` (PLY and OBJ), `--grid <data/arena_...>` (learned
  map extruded), `--sim-garage` (maps the simulated garage and exports the voxel surface + map). A saved elevation map comes from
  `ElevationMap.save(path)`; the core does not write one, so use a short script around a recorded or simulated run.
* Pictures: `tools/terrain_debug_png.py` (cloud, elevation, traversability), `tools/plan_debug_png.py` (planner routes over the cost map).

## 7. Measured versus placeholder

Measured (the numbers exist in the repo or in the 2026-12-01 hardware log): the D435i depth noise model (`noise.a/b`); tests on synthetic
height-fields and the simulator terrain (`tests/test_terrain_*`, `test_sim_terrain`): flat floor gives no phantom stop points, a rock gives stop
points and the mission still reaches the goal, a 20 cm step blocks, 10 deg ramp pitch is read as 10 deg.

NOT measured on the rover (all are first guesses, CALIBRATE): every hard limit (slope 18 / side 12 / step 0.05 / roughness 0.03 / drop 0.08),
the GROUND CLEARANCE (guessed 0.10 m, not in the config), the camera mount (`depth.z_m`, `pitch_deg`), `att_sigma_deg`, the attitude source
priority on a real RealSense (`cam_gravity` signs: also a TODO for the ROS bridge), the shadow-drop heuristics on real sand, sunlight / sand for the
D435i, the cost of one terrain step on the Jetson (`status.terrain.ms` shows it; look at it on first use). Wheel radius: the hardware profile had a
10x typo (0.80, fixed to 0.08); the limits were derived with 0.08.

## 8. Invariants this layer keeps (CLAUDE.md)

Terrain never bypasses the safety supervisor and never lowers a stop; `terrain.enabled: false` costs nothing; any exception in the step is caught
by the core (the rover stops, invariant 2); no hard-coded numbers (the limits above are config); tests are isolated (no `data/`, no
`user_overrides.yaml`).

## 9. Design note (no code yet): terrain planner output -> navigator behind `terrain.steer: false`

Status 2026-12-07: designed, not implemented. Today the terrain layer steers only through the lethal mask in the occupancy grid (section 1). The
soft cost (risk), the per-step slope heading check and the "why" text of `TerrainPlanner.plan` never reach a route.

**Where A* is called.** Only the navigator plans: `Navigator._plan_avoid` (`navigator.py` ~619: `astar(c.grid, pose, S_w)`, the avoid / approach path to the
stand-off) and the recovery spot in the search (~1095: `astar(c.grid, pose, (x, y))`). Both then call `self.follower.set_path(path)`; the pure-pursuit
follower (`follower.step(pose, v, c.grid)`) only checks the grid. (`line_free` at ~529 is a straight-line grid check, not a plan.)

**What the navigator needs.** A way to plan with the terrain layers without importing the terrain package: the navigator gets its inputs from the
per-tick context `c` (`make_ctx`, `navigator.py` 74; built in `core.py` ~1377). Add one optional field, `plan`, default `None`: a callable
`plan(start, goal) -> (path or None, why)`.

**Smallest hook (about 25 lines).**
1. `config/robot.yaml`: `terrain.steer: false  # route with TerrainPlanner (soft cost, slope-vs-heading check) instead of plain A*; needs terrain.enabled`.
2. `core.py`: when `self.terrain is not None and terrain.steer`, build a `TerrainPlanner(cfg, self._event)` once and pass `plan=self._terrain_plan` into
   `make_ctx`; `_terrain_plan(start, goal)` calls `planner.plan(self.grid, self.terrain.trav, safe=None, start, goal)` and returns
   `(path or None, why)` (the planner returns `[]` for "none", astar returns `None`: convert, the navigator tests `is None`).
   `trav` is the GLOBAL `Traversability`, already updated at `terrain.trav_hz`; `TerrainPlanner.layers` resamples it onto the grid when the shapes differ.
3. `navigator.py`: one helper `_route(c, a, b)`: `c.plan(a, b)` when `c.plan` is set, else `astar(c.grid, a, b)`; use it at the two call sites. On a
   `None` result keep the existing no-path clock; log `why` once ("blocked by step / drop cells") with `_event_once`-style rate limiting.
4. Default off means the `plan` field is `None` and both call sites run the exact old code: no behaviour change by default (invariant: terrain
   lethal stays a superset of the old inflation, so even `steer: true` never plans through a cell the old planner refused: `layers["block"]` is ORed in).

**Not part of the hook.** The safety supervisor stays the last step (a plan is a request, never a command); `SafeMemory` stays out (needs the
slip / stall / tilt feed first: `safe=None`); no change to the follower (it does not need to know slopes; the planner already prunes with `seg_ok`).

**Tests (write first).**
* `tests/test_terrain_planner.py` already compares `astar` with the planner when the terrain layers are empty (bit for bit): keep it.
* New `tests/test_terrain_steer.py`: (a) `steer: false` with terrain on: `c.plan is None` and the route equals plain `astar` (patch `astar` and count calls);
  (b) a unit scenario on a synthetic elevation map (`terrain/synth.py`) with a ridge whose slope is between the side limit and the head-on limit: plain A*
  runs along the contour, the steered route crosses it head-on (`TerrainPlanner.plan` vs `astar`, the planner test file has such a ridge);
  (c) kinematic simulator with `sim.terrain` (hill with a side slope): the mission reaches the goal with `steer: true` and the max roll stays under
  `imu.tilt_warn_deg`, with `steer: false` it may exceed it (judge with several seeds); (d) NO_PATH text contains "step" / "drop" when terrain blocks.
* `tests.test_terrain_runtime`, `tests.test_sim_terrain`, `tests.test_navigator*` unchanged and green.

**Open questions.** Plan cost: `status.terrain.ms` is the terrain step, the planner adds `TerrainPlanner.last["ms"]` per plan (measure on the Jetson
before enabling on the rover). Because risk only bends soft costs, `terrain.risk` starts to matter the moment `steer` is on: re-check the default 0.3.

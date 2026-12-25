# PLAN v7: RealSense D435i as the range sensor: 3D terrain map, depth SLAM, VIO odometry, terrain navigation

Started 2026-12-01 02:08 (lead session, owner away; owner allows 12+ h). Branch `v7-realsense-3d` (from calib-lab 43ce06b + the
livelock fix). Schedule: `TASKS_v7.json`. Progress log: `caterpillar_autonomy/reports/V7_PROGRESS.md`. Results: `caterpillar_autonomy/reports/V7_RESULTS.md` (end).

## 0. What the owner asked (in their words, collected)

* "get physical realsense d435i working with code and use for creating 3d depthmap and use that for slam + navigation"
* "lidar will probably come off in final but have option to keep"
* "use realsense imu (better) and optical flow along with vio for better odom"
* "split into subtasks and do using multi agents and review whatever you are doing"
* PROMPT_v7_AUTONOMOUS.md Part B (sand, 2.5D elevation map, traversability limits + risk slider, safe-region memory, arc planner,
  WebGL Terrain tab, Webots terrain worlds, D0 / D3 / L comparison). Followed, with the additions above (RS IMU, VIO, depth SLAM).

**Design rule that follows from "LiDAR off, option to keep":** every new piece works with LiDAR OFF and degrades nothing with LiDAR ON.
The LiDAR stays a first-class source (`features.lidar`); where both exist, the LiDAR scan wins for SLAM matching and the depth map adds
what a 2D LiDAR cannot see (steps, drops, slopes, low rocks).

## 1. Why (the failures this answers)

| # | Failure today (measured / read in code) | Answered by |
|---|---|---|
| F1 | With LiDAR off: `core.grid` exists only for mono depth, `Slam` needs `f["lidar"]`, so **no SLAM, no map, no A* avoidance**; the RealSense only stops the rover (safety extra). | W3 depth SLAM, W5 planner, INT |
| F2 | `depth.py` is 2D: flat-floor band at fixed extrinsics. Pitch / roll on sand = uphill floor reads as obstacle, downhill as crater; steps below the band invisible; nothing remembered outside the 87 deg view or the 0.3 m blind zone (AI_RESULTS 3c: loops while avoiding). | W2 cloud + gravity + elevation, W4 traversability |
| F3 | Odometry without encoders is the command model or the BNO055-integrated speed (drifts). Ground VO assumes a flat floor at a fixed camera height (wrong on slopes). | W1 RS IMU, W6 RGB-D VIO |
| F4 | Webots / kinsim worlds are flat; craters are visual only. Nothing tests terrain. | W7 sim |
| F5 | The owner cannot see the 3D map. | W8 viz |

## 2. Frames, units, time (frozen)

* Robot frame: x forward, y left, **z up**. World = internal frame (x right, y up, yaw CCW), z up. Metres, radians in code; config keys
  ending `_deg` are degrees.
* Camera optical frame (RealSense / OpenCV): x right, y down, z forward. D435i IMU axes = the depth (IR1) optical frame axes
  (librealsense convention; accel at rest reads **+9.81 along the UP direction expressed in that frame**, e.g. camera level ->
  acc ~ (0, -9.81, 0)). Measured on the desk 2026-12-01: acc = (1.92, -1.20, 9.33): the camera was pointing up at ~0.64 m (ceiling / shelf);
  plane normal vs accel = 1.9 deg (consistent).
* Camera mount on the robot: `depth.x_m, y_m, z_m, pitch_deg (+ down), roll_deg (new, default 0), yaw_deg (new, default 0)`.
* Times: hardware = `time.monotonic()` of capture (RealSense global-time domain ms -> host monotonic via an offset estimated once
  and re-estimated on restart); sim time in simulators. Late results move to now with `core.hist` (CLAUDE.md "Multi-rate").

## 3. Workstreams, contracts, gates

### W1 realsense (agent `realsense`): device, filters, D435i IMU, IR/gray, recordings

Owns `adapters/realsense.py`, `adapters/hardware.py` (IMU-source switch only), `tools/rs_*.py`, `REALSENSE.md`,
`tests/test_realsense.py`. The ONLY agent that opens the device.

* Depth at its native 848x480 with its own intrinsics (no colour alignment for mapping), post-processing chain from config
  (`depth.realsense.filters`: decimation 2, threshold, disparity, spatial, temporal; hole filling OFF), `visual_preset`, `emitter`,
  `laser_power`. Defaults chosen by measurement (ms, valid fraction, plane RMS).
* **D435i IMU** (accel 100/200 Hz, gyro 200/400 Hz; 63 Hz accel is NOT offered by fw 5.17.0.10, measured) on its own pipeline with a
  callback (polling at the depth rate drops samples: measured 32 Hz delivered). Gyro bias from a still period at start and whenever
  still (ZUPT); Mahony / complementary filter (no magnetometer: rulebook) -> quaternion.
* Output contract to the core (no core change needed for the IMU path):
  ```python
  frame.imu = ImuSample(t, q=(w,x,y,z) sensor->world, gyro=(rad/s xyz, sensor frame), acc=(m/s^2, +g up), cal=(3,3,3,0))
  frame.imu_batch = [ImuSample, ...]          # every sample since the last frame, oldest first, ~200 Hz
  frame.aux["imu_src"] = "realsense" | "bno055"
  frame.aux["cam_gravity"] = (t, gx, gy, gz)  # unit gravity (DOWN) in the camera optical frame, low-pass, for MAP-02
  frame.aux["rs_gray"] = (t, gray_uint8 HxW, intr(w,h,fx,fy,cx,cy), "ir1" | "color")   # the VIO image, REGISTERED to frame.depth
  ```
  `imu.source: auto | realsense | bno055` (auto = realsense when its IMU streams, else BNO055). The sensor-frame -> robot-frame rotation
  for the RealSense IMU is DERIVED from the depth mount (pitch / roll / yaw) unless `imu.rs_mount_matrix` is set; the BNO055 keeps
  `imu.mount_matrix`. The BNO055 stays available (option to keep).
* VIO image: IR1 is pixel-registered to the depth (no alignment cost) but carries the emitter dot pattern (dots move WITH the camera =
  zero-motion features); options: colour (rolling shutter, needs alignment), IR1 with `emitter_on_off` interleave, IR1 with emitter off.
  Measure and pick; record the reasoning in REALSENSE.md.
* Recordings: `tools/rs_record.py` -> `data_v7/rec/<name>/` (npz per frame: depth uint16 + gray + t; imu.jsonl; meta.json with
  intrinsics, depth scale, filters). `autonomy/terrain/rsrec.py:RsRecording` reader yields `SensorFrame`s (used by W2 / W6 / HW-05).
* Gates: tests green with the fake device (extended fake pyrealsense2: motion frames, callbacks, filters); on the device: static
  attitude std < 0.3 deg, gyro bias after ZUPT < 0.05 deg/s, depth 848x480 >= 28 Hz with filters, numbers in REALSENSE.md.

### W2 mapper: point cloud, gravity alignment, elevation map, blind zone, pseudo-scan

Owns `autonomy/terrain/__init__.py`, `cloud.py`, `elevation.py`, `scan.py`, their tests.

```python
# autonomy/terrain/cloud.py
@dataclass
class Cloud:
    pts: np.ndarray      # float32 (N, 3) robot frame, z up; gravity-aligned when aligned=True (then z = height above the robot's
                         # ground contact plane, gravity-vertical)
    rng: np.ndarray      # float32 (N,) sensor range (m) for the noise model
    t: float; src: str; aligned: bool; att_src: str     # att_src: realsense | bno055 | plane | static
def depth_to_cloud(fr: DepthFrame, mount: dict, voxel_m: float, rng_lim: tuple, stride: int = 1) -> Cloud
def align_gravity(c: Cloud, roll: float, pitch: float, src: str) -> Cloud       # robot roll/pitch (rad, robot frame)
def attitude_for(frame, core) -> tuple            # (roll, pitch, src); order: RS IMU (via mount) -> BNO055 (ImuHeading.roll/pitch) -> plane -> static
# autonomy/terrain/elevation.py
class ElevationMap:                 # origin / res like OccupancyGrid: cfg["lidar"]["grid_origin"], arena size + margin, res terrain.res_m
    res: float; ox: float; oy: float; nx: int; ny: int; rev: int
    h, var, n, hmin, hmax, last_t: np.ndarray (ny, nx) float32;  seen: bool (ny, nx)
    def integrate(self, cloud: Cloud, pose: tuple, pose_std: float, t: float) -> None   # pose = (x, y, yaw) world at cloud.t
    def height(self, x, y) -> tuple                     # (mean, var), nan if unseen
    def local(self, pose, half_m: float) -> "ElevationMap"   # robot-centric crop (robot frame axes) for safety / arc planner
    def known_age(self, t) -> np.ndarray                # seconds since last seen (inf unseen)
    def save(self, path) / load(self, path) -> bool     # npz; corrupt / other arena = ignored, logged (invariant 6)
class LocalMap: ...  # robot-frame rolling map of the last terrain.local_s seconds of clouds, moved by odometry deltas (no world pose):
                     # the SAFETY layer reads this (a drifting world pose must not smear a rock under the bumper)
# autonomy/terrain/scan.py
def cloud_to_scan(c: Cloud, ground: "ElevationMap|None", band=(0.06, 0.5), az_bin_deg=1.0, fov_deg=None) -> LidarScan
    # pseudo-LiDAR: nearest point above the LOCAL ground (not the flat floor) per azimuth bin, ranges in the robot frame; "no return"
    # bins = max range (free space evidence only where the floor was seen)
```
* Height measurement variance: sigma(z) = noise.a + noise.b * z^2 (D435 datasheet ~ 2 % at 2 m; measure in W1) + pose_std * |slope|.
  Kalman per cell; Mahalanobis jump -> replace (moved obstacle); ray clearing at reduced rate.
* Gates: noiseless synthetic plane / box < 1 mm; 848x480 -> cloud < 5 ms; integrate p95 < 15 ms; elevation RMS < 3 cm within 2.5 m
  (kinsim truth); a tilted camera over a flat floor gives |h| < 1 cm after alignment; a 10 deg ramp is a ramp; an obstacle seen at
  1.5 m is still in the local map at 0.2 m.

### W3 depth SLAM (lead, uses W2)

* `Slam` and `OccupancyGrid` take a **range source**, not only the LiDAR: `range_src = lidar | depth | both` (`slam.range_source: auto`
  = lidar if `features.lidar` else depth). With depth, the scan is `cloud_to_scan` (87 deg FOV, max range `terrain.scan_max_m` 4 m).
  The existing scan matcher, keyframes, loop closure and grid work unchanged. With LiDAR on, the depth scan is NOT matched (LiDAR is
  better) but feeds the grid as extra obstacles (it sees low rocks).
* Elevation-map registration (2.5D ICP on height) is the stretch goal SLAM-D2, only if W3 numbers show the narrow FOV scan is too weak.
* Gate (kinsim, LiDAR off, VIO + RS IMU odometry): end pose error on the standard tour <= 1.5x the LiDAR SLAM error; no divergence.

### W4 trav (agent `trav`): traversability + safe memory (TRV-01..03, contracts as in PROMPT section 6)

Owns `autonomy/terrain/traversability.py`, `safe_memory.py`, tests. Limits derived from the rover geometry in robot.yaml (hardware
profile: wheel radius, length, width; ground clearance is NOT in the config: guess 0.10 m, marked CALIBRATE) and `imu.tilt_warn_deg /
tilt_stop_deg` (12 / 25). Synthetic elevation grids only; no dependency on W2 code (uses an object with the ElevationMap attributes).

### W5 planner (agent `planner`, wave 2): global planner on terrain cost + local arc planner (PLN-01..03)

Owns `autonomy/terrain/planner.py`, `local.py`, tests; the terrain hook in `lidar_proc.astar` is a `cost_extra` argument (lead applies).

### W6 vio (agent `vio`): RGB-D visual-inertial odometry + depth-scaled optical flow

Owns `autonomy/vio.py`, `tests/test_vio.py`, `tools/vio_eval.py`.
```python
class RgbdVio:
    def __init__(self, cfg): ...                 # cfg["vio"]
    def update(self, gray: np.ndarray, depth: np.ndarray, intr: tuple, t: float, gyro_q: "np.ndarray|None") -> dict
    # gray / depth are pixel-registered (same size or depth an integer stride of gray); intr = (w,h,fx,fy,cx,cy) of gray;
    # gyro_q: rotation camera(t_prev) -> camera(t) from the IMU (3x3) or None.
    # returns dict(ok, t, t_prev, T (4x4 camera(prev)->camera(now)), dx, dy, dz, droll, dpitch, dyaw (robot frame via mount),
    #              n, inliers, ratio, rms_px, reason, cov (6x6 or None), ms)
```
* Method (pick by measurement): KLT optical flow on a gray pyramid (FAST / GFTT corners, forward-backward check), 3D from depth at
  the previous frame, PnP RANSAC (`cv2.solvePnPRansac`, gyro rotation as the initial guess), refine; reject when inliers < min or
  the gyro rotation disagrees > `vio.max_gyro_disagree_deg`. "Optical flow" fallback: when depth is missing at features, the
  existing GroundVO math with the camera height taken from the fitted floor (depth) instead of the config.
* Core use (lead): a new odometry source "vio" in `AutonomyCore._odometry` (ds, dth from VIO when ok and fresh; yaw stays IMU
  unless `vio.use_yaw`), quality -> process noise scale. Runs in the vision worker on hardware (moved to now with hist).
* Gates: synthetic RGB-D sequence (own renderer: textured ground + boxes, known trajectory): translation drift < 2 % of distance,
  yaw drift < 1 deg / 10 m; static real recording: |drift| < 1 cm / 60 s; p95 < 15 ms at 424x240 on the laptop.

### W7 sim (agent `sim`): terrain in kinsim + Webots worlds + eval harness (SIM-01..05)

Owns `autonomy/sim/terrain.py`, `tools/make_terrain_world.py`, `worlds/v7_*.wbt`, `tools/terrain_eval.py`, tests. kinsim: a seeded
heightfield (`sim.terrain`) that sets the rover z / roll / pitch from the wheel contact points, renders depth over it (and a textured
gray image for VIO if cheap), the IMU sees the tilt, lethal truth layers for scoring. Webots: ElevationGrid floor, D435-like
RangeFinder (87 x 58 deg, 0.3-6 m), Accelerometer + Gyro at the camera, sand contactProperties. Never edit the two existing worlds.

### W8 viz (agent `viz`, wave 2): `tools/render_map3d.py` (early) + Terrain tab (WebGL, no external JS)

Owns `tools/render_map3d.py`, `autonomy/web/map3d.js`, `autonomy/terrain/api.py` (`terrain_payload(core, since) -> dict`, built from
a snapshot), the Terrain tab markup, `tests/test_map3d_api.py`. Lead adds the route `/api/terrain` in dashboard.py.

### INT (lead): config, core, safety, navigator, persistence

* `config/robot.yaml` `terrain:` block (commented, CALIBRATE), `vio:`, `imu.source`, `slam.range_source`; `app.PARAMS / TOGGLES`.
* core: `_terrain(frame, t)` after `_depth` (own `_tic/_toc` "terrain"), cloud -> gravity -> local map + elevation (pose moved with
  hist) -> traversability (rate-limited) -> safety extra `terrain` (lethal LOCAL cells in the corridor) + tilt guard; status.terrain.
* `terrain.enabled: false` = zero overhead, old tests unchanged (checked by test files that touch the core).
* Invariants added: terrain lethal ⊇ old 2D depth obstacles on flat ground; terrain never bypasses the supervisor; the LOCAL map feeds
  safety, the GLOBAL map feeds planning; `ElevationMap.rev` bumped on every change.

## 4. Rejected alternatives (why)

* Voxel / TSDF (Open3D, nvblox): not installed, heavy for the Jetson control path, the arena is 2.5D (no overhangs that matter).
* RTAB-Map / ORB-SLAM3: external C++ stacks, ROS-shaped, new required deps; the owner tunes from the dashboard.
* Full tightly-coupled VIO (MSCKF / VINS): weeks of work and tuning; loosely coupled RGB-D PnP + gyro prior gets most of the gain
  because depth gives scale directly.
* Fusing the D435i IMU AND the BNO055 in one filter: first measure each; pick one source per run (`imu.source`), keep the other as a
  cross-check event (disagreement > 3 deg roll / pitch).

## 5. Team, waves, rules

Wave 1 (now): realsense, mapper, vio, trav, sim. Wave 2 (as wave 1 reports): planner, viz, reviewer (REV-01 at M2), cleanup (V6-02 /
V6-03) if capacity. Each agent works in its own git worktree `C:/Users/dutta/projects/v7wt/<agent>` on branch `v7/<agent>`, made by the
lead from `v7-realsense-3d` HEAD. One writer per file; `core.py`, `app.py`, `config/robot.yaml`, `navigator.py`, `slam.py`,
`lidar_proc.py`, `dashboard.py` only on the lead's branch. The lead reads every diff, runs the tests on the merged branch, then commits.

## 6. Risks and how each is checked

| Risk | Check |
|---|---|
| D435i IMU axes / sign wrong -> wrong gravity -> fake slopes | static test on the device: gravity in the camera frame vs the floor-plane normal (measured 1.9 deg agreement) |
| Acrylic walls invisible to the D435 too | Webots world with transparent walls; depth SLAM relies on rocks / platform edge / tags; reported honestly |
| CPU: depth 30 Hz + VIO + tags + map on one laptop | per-section timing (`status.timing`), rates test with terrain on, decimation |
| VIO on the emitter dot pattern | measured choice in W1; static drift gate |
| Pose drift smears the global map | local robot-frame map for safety; global map cells carry var from pose_std |
| Agents conflict | worktrees + file ownership + lead merges after reading diffs |

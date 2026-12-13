# Navigation rewrite v12: Nav2 with global terrain planning

Status: **Implementation approved and in progress** on `nav/nav2-3d-terrain`, based on commit `792b8b3` from `integration/2026-12-10`.

## Objective

Use ROS 2 Nav2 as the default ROS navigation stack. Keep a world-frame 3D elevation surface for terrain reasoning, derive a traversability cost grid for Nav2's global planner, and keep the local sensor costmap and existing safety supervisor in control of immediate collision stops. Add an exact waypoint mode that sends the saved waypoint coordinates straight to Nav2 for pathfinding.

The work includes the ROS/Webots stack only. It does not authorize physical rover movement.

## Repository findings

- `autonomy/terrain/elevation.py`, `traversability.py`, and `runtime.py` already build a world-frame elevation surface and local terrain map. The core creates `TerrainRuntime` only when `terrain.enabled`; current ROS Webots and hardware profiles leave it disabled.
- `autonomy/core.py` feeds the global lethal terrain mask into the existing occupancy grid. The ROS `brain_node` publishes that flattened grid on `/map`; it does not publish terrain's soft costs or the elevation surface.
- Nav2 is already available through `nav2.launch.py`. The current ROS launcher defaults to `native`; the Nav2 global costmap uses a 2D static map and LiDAR, while its local costmap combines LiDAR with the RealSense point cloud through STVL.
- Nav2's standard environmental representation is a 2D costmap used by the planner/controller. Its Voxel Layer keeps 3D voxels internally and projects them into 2D for planning; it does not replace a global elevation map. The intended design therefore keeps the elevation data and publishes a terrain cost overlay for the Nav2 global costmap. [Nav2 environmental representation](https://docs.nav2.org/jazzy/getting_started/navigation_concepts/environmental_representation/), [Voxel Layer](https://docs.nav2.org/jazzy/configuration_and_development/configuration_guide/core_servers/costmap_2d/costmap_plugins/voxel/)
- The existing `mission_node` sends only tag-tour goals. Saved waypoints and routes are handled by the native mission path and do not reach Nav2.
- `DepthProcessor` fits the floor live for its own obstacle/crater math, while the ROS depth cloud uses `camera_link` from `robot_state_publisher`. The previous self-test only updated `depth.z_m` / `depth.pitch_deg`; the shared camera transform could keep the old height and pitch and lift floor points into Nav2's obstacle band.
- The Webots and hardware profiles enabled terrain without enabling the depth feature, so `TerrainRuntime` was not created. The profiles now enable depth as well as terrain.
- The hardware camera and depth entries disagreed on height (0.35 m vs 0.67 m) and forward offset (0.20 m vs 0 m). The depth profile now uses the shared RealSense camera's configured x/y and measured 0.67 m height; the floor calibration also updates camera height and pitch when `depth.sync_camera_pitch` is enabled.
- The real 2D LiDAR height and exact mount are still undecided. The reported typical position is on the front/right leg with about 250° of view and a rear/back-left blind sector. Do not invent final mount coordinates or treat missing beams as free space. Keep the blind-sector mask configurable until the physical scan is measured. RealSense depth supplies the nearby low-obstacle and blind-sector coverage.
- ROS Webots worlds `v7_terrain_easy.wbt`, `v7_terrain_medium.wbt`, and `v7_terrain_hard.wbt` already exist. `scripts/rover.ps1` currently hardcodes `lunar_arena` when starting Webots, so it needs a world selector for the benchmark runs.

## Design and phases

### 1. Config and mounting

- Enable terrain mapping in the ROS Webots and hardware profiles.
- Set both terrain hard slope limits to 25°. The existing traversability classifier marks a cell lethal when the fitted slope is greater than the most permissive heading limit; setting both to 25° makes slopes above 25° hard obstacles regardless of route heading. Keep equality at 25° nonlethal and test the boundary.
- Set the hardware RealSense camera and depth lateral offsets to +0.30 m (left is positive). Use the configured x and floor-fit height consistently for both streams; the pitch remains provisional until floor calibration.
- The D435i IMU is physically in the camera unit. Keep its sensor-to-rover axis correction separate from camera translation; the fused ROS IMU output uses the configured primary IMU frame, so do not apply the RealSense camera rotation to it a second time.
- Add a configurable list of LiDAR blind angle intervals. A masked beam must not mark or clear global/local map space. Leave the hardware interval list explicitly uncalibrated until the physical view is measured; simulation LiDAR remains unmasked.

### 2. Floor calibration and camera TF

- When the depth camera shares the colour camera mount, the floor self-test updates `depth.z_m`, `depth.pitch_deg`, `camera.z_m`, and `camera.pitch_deg` from the same robust median plane fit.
- Report every proposed value through the existing `set_param`/persistence path. Do not update a separate webcam camera's pitch from a RealSense-only depth measurement.
- Make the Nav2 camera transform use the persisted camera pitch on launch. Document that the ROS stack must refresh/restart its static sensor transform after calibration; until then Nav2 stays held from autonomous movement.
- Test floor residual, height/pitch synchronization, rejection of walls/poor fits, and the resulting camera optical transform.

### 3. Global terrain map into Nav2

- Keep `ElevationMap` as the source of global x/y/height data and `Traversability` as the source of hard limits and soft costs.
- Publish `/terrain/elevation` as a map-frame surface point cloud for inspection and benchmark artifacts.
- Publish `/terrain/costmap` as a map-frame `OccupancyGrid`: lethal terrain -> 100; traversable soft cost -> 0..99; unseen terrain -> the configured unknown-terrain cost. Match the elevation map's resolution, origin, and dimensions.
- Add a Nav2 global static costmap layer for `/terrain/costmap` with non-trinary occupancy interpretation and max-cost combination. Keep `/map` as the layout/occupancy source and preserve dynamic LiDAR obstacles. Use the local STVL/RealSense and LiDAR layers for short-range collision avoidance.
- Keep the `SafetySupervisor`, host motor gate, stream timeouts, RC/manual stop, and E-stop as final stop authorities. Nav2 commands still pass through them.

### 4. Nav2 default and direct waypoint mode

- Default the ROS launch scripts to `nav2`, with `native` retained as an explicit compatibility option.
- Make a saved waypoint dispatch its exact x/y and optional heading as a single Nav2 `NavigateToPose` goal. Do not convert it to a tag stand-off, exploration target, or another waypoint. Nav2 supplies obstacle-aware pathfinding; failure to reach the requested point is a reported failure and does not advance silently.
- Expose a clearly named direct/dumb waypoint action in the setup UI and ROS mission command path.
- Test goal coordinates, heading, cancellation, stop/E-stop behavior, and failed/no-path outcomes.

### 5. Webots benchmarks

- Add a world selector to the Webots ROS launcher while preserving `lunar_arena` as its default world.
- Run the actual ROS node stack with Nav2 on `v7_terrain_easy`, `v7_terrain_medium`, and `v7_terrain_hard`. These are Webots runs, not a real-hardware run.
- Record for each world: final mission/waypoint state, simulated elapsed time, path length, maximum pose error against Webots truth, collision/tip/fall events, terrain cost/lethal counts, and Nav2 plan/controller failure reason.
- Start each run from its world start pose. Use the same mission and speed/safety configuration across all three worlds. A run with incomplete sensor transforms or unavailable Nav2 is a failed benchmark, not a pass.

## Files expected to change

- `TODO.md`, this plan, `docs/README.md`, and `caterpillar_autonomy/ROS_HOWTO.md`.
- `caterpillar_autonomy/config/robot.yaml`, `autonomy/selftest.py`, plus terrain mapping helpers if needed.
- `ros2_ws/src/caterpillar_ros/caterpillar_ros/brain_node.py`, `mission_node.py`, `lidar_node.py`, `config/nav2_params.yaml`, and ROS launch configuration.
- `ros2_ws/src/caterpillar_description/urdf/rover.urdf.xacro` and its launch file for the camera/IMU transforms.
- ROS/web waypoint dispatch in `autonomy/app.py`, `autonomy/web/app.js`, and the tests that cover those paths.
- `scripts/rover.ps1` and relevant launch/benchmark tests for choosing the Webots world.

Keep changes within these files unless tests or build output reveal a concrete dependency.

## Success criteria

1. Relevant unit tests pass, including the terrain hard-slope boundary, costmap encoding and geometry, floor-to-camera pitch sync, blind-sector clearing, waypoint exactness/cancellation, and launch defaults.
2. In Nav2, a terrain map update produces a matching elevation surface and nonempty traversability costmap with the same origin/resolution. Slopes above 25° are lethal in the global costmap.
3. The depth floor plane projects near z=0 through the ROS camera transform after calibration; floor points do not appear as obstacles solely from the prior camera/depth height or pitch mismatch.
4. Direct waypoint mode dispatches the configured coordinate as the Nav2 target and reports success only when Nav2 reaches that target within the configured goal tolerance.
5. The ROS/Nav2 stack completes benchmark runs in all three v7 terrain worlds with results and failures recorded. Any world failure is diagnosed and fixed or explicitly reported before completion.
6. No physical rover motion occurs as part of this work.

## Risks and limits

- The exact LiDAR position, scanner angular convention, and occluded sector are not yet physically measured. Code must support a measured blind-sector mask without claiming the current mount is usable for low obstacles.
- The 30 cm left offset is supplied by the owner; x/z and device pitch still need measurement. Hardware profiles should clearly label the remaining calibration values.
- Nav2 plans on a 2D costmap even when the costs originate from a 3D elevation map. Preserve the 3D surface for interpretation and use slope/roughness/drop costs for 2D path selection; do not describe the costmap itself as a 3D planner.
- Camera transforms in `robot_state_publisher` are static at launch. A persisted calibration made while ROS is active is not reflected in TF until the description is refreshed; autonomy must remain stopped through that refresh.
- `scripts/doc_manager.py` is absent in this checkout, so the documented validation/context/source/permission harness cannot be used.

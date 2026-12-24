# Plan: better navigation (2026-12-24)

Everything here is **UNVERIFIED** in Webots and on the rover until a run says otherwise (results go to `../EXPLORER.md`).

Why: run `floor2` (easy3 seed 2, floor map + Smac + Pure Pursuit) touched nothing but did only 2 of 8 digs. Nav2 said "no valid path" about 120 times,
and three cycles went to dump empty after "not getting closer for 60 s".
**Known cause:** the floor map itself was wrong (about 90 % of its obstacle cells were false; fixed separately in `terrain/elevation.py`).
**Suspected, not measured:** Nav2's own depth and hazard layers keep old marks in the global costmap. Phase A removes that possibility.

| Phase | Goal | Files | Done when |
|---|---|---|---|
| **A. One map for planning** | With the floor map on, the global costmap is floor map + hard hazards (crater, edge, fence, detections) + inflation. Depth and all hazards stay in the LOCAL costmap. Nav2 plans in `odom` (= the arena frame with `odom_source: fused`), so RTAB-Map's drift cannot move the plan. A failed plan clears the costmaps and tries again; no 90 degree recovery spins, no blind back-up, no 5 s waits | `nav2_explorer.yaml`, `bt_explorer.xml`, `params.py`, `brain_node.py`, `explorer.py` | easy3 seed 2: no "no valid path" for more than 10 s while our own route exists |
| **B. Never give up a target** | A blocked dig leg is driven again; an empty dump only when the time left is needed for the remaining dumps (`limits.bank`). Lanes off (bank + lanes was measured worse; bank alone was never measured) | `zone_run.py`, `robot.yaml` `mission.zones` | no empty dump while the bank has time; off on hardware (`profiles.hardware`) |
| **C. Three sensor modes** | RealSense only, LiDAR only, both; chosen by the existing switches `depth.enabled` and `features.lidar` | `explorer.py`, `core.py`, `params.py`, launch, `brain_node.py` | unit tests for each mode and for a sensor dying; then one Webots run each |

## Sensor modes

| Mode | Ground (craters, slopes, low rocks) | Walls, tall things | Global map for Nav2 | Speed |
|---|---|---|---|---|
| RealSense only | floor map | floor map | floor map | by ground type |
| LiDAR only | **not seen at all** | LiDAR | the core's SLAM grid `/core/map` | capped (`explorer.sensors.lidar_only_v_mps`) |
| both | floor map | floor map + LiDAR grid | floor map with the LiDAR's cells added | by ground type |

A 2D LiDAR sees one flat slice. Craters, slopes and rocks lower than its beam are invisible to it: LiDAR only is for flat ground with a person at the stop button.

When a sensor dies while driving:

- Depth lost, LiDAR alive: stop for `loss_wait_s` (a RealSense restart takes 2-3 s), then go on slowly on the LiDAR.
- LiDAR lost, `lidar.required: true` (default): stop (safety supervisor and motor gate).
- LiDAR lost, `lidar.required: false`, depth fresh: go on with depth.
- Nothing left: stop.

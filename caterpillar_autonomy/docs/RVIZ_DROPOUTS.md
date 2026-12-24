# RViz dropouts (TODO "RViz dropouts"), analysis from the files, 2026-12-24

Scope: static analysis only. No ROS graph was started, so nothing here is measured. Files: `ros2_ws/src/caterpillar_description/rviz/rover.rviz`,
`ros2_ws/src/caterpillar_ros/caterpillar_ros/*.py`, `launch/bringup.launch.py`, `ROS_HOWTO.md`, `../TODO.md`.

## Earlier observations (the evidence that exists)
* ROS_HOWTO.md lines 101-105: with RViz + operator window about 120 s: IMU 83, LiDAR 19, camera 16 stream dropouts, worst 1.36 s; with `-NoRviz` none;
  with neither GUI almost none. The laptop had about 2 GB free. So the measured dropouts are CPU/RAM contention, not a protocol fault.
* TODO.md line 56: RViz makes the sensor streams drop and stop the rover. TODO.md line 74: one stalled Webots mission (camera silent) not reproduced.
* The sensor QoS is fine (checked below): no best-effort / reliable mismatch was found, so "missing data" is not a QoS incompatibility.

## Likely causes, ranked
1. **RViz load on a memory-starved laptop (dominant, measured).** RViz renders at `Frame Rate: 30` (rover.rviz:346) and decodes the JPEG camera
   topic in the Image display (rover.rviz:328-341), draws up to 5 clouds / 3 maps. Host swapping or a busy CPU stalls the Python socket threads,
   which are the streams the rover stops on. Mitigation: lower frame rate, shallower queues (done), `-NoRviz` on the rover laptop.
2. **Depth cloud volume.** `depth_cloud_node.py:61` (`stride` 0 = about 160 columns) publishes about 160x120 points at the camera rate, via
   `make_cloud` in Python (no GPU), as sensor-data QoS (best effort, so RViz drops frames silently when late = flicker, by design).
   A larger stride (parameter `stride`, default 0 in depth_cloud_node.py:44) halves RViz and node cost. Not changed here (it would also change
   what STVL sees).
3. **Full-grid /map republished every 0.5 s** (`brain_node.py:74` MAP_HZ 2.0, `_tick_map` ~596-605: `data.tolist()` of the whole grid under
   `app.lock`). Python list conversion of a large grid is a stall source for the core lock and a rendering reload in RViz (map texture rebuilt each message).
   MAP_QOS is Transient Local depth 1 (brain_node.py:63), which RViz's Map display matches (rover.rviz:236). Not changed (brain_node is not ours to edit
   in this task; MAP_HZ is a literal and should go to `ros:` in robot.yaml, noted below).
4. **Stamp clock mix.** Markers, plan, map, hazards use `self.get_clock().now()` (brain_node.py:598,610,621,680) while TF and sensors use the
   source time + host offset (`common.stamp`, base_node.py:101: /clock published from the source with `use_sim_time`). On sim / webots both are the
   same clock (use_sim_time true, bringup.launch.py:9), so this is consistent. On hardware (`use_sim_time` false) `get_clock()` is the wall clock
   while TF is monotonic + `epoch_offset`; an offset error larger than the TF buffer (10 s) or a few 100 ms makes RViz's message filter drop every
   marker / plan / hazard message ("earlier than all the data in the transform cache" or "extrapolation into the future"): this looks exactly like
   flicker. UNVERIFIED, but it is the only code-level mechanism for intermittent missing displays. Check by `ros2 topic echo /tf --once` stamp vs `date +%s.%N`
   on the hardware run.
5. **TF is only sent per state message** (`brain_node.py:551-560`, from `_on_state`). If the brain stalls (cause 1/3), `Fixed Frame: map` (rover.rviz:345)
   has no new `map->odom` and everything stamped "now" waits in the filter (Filter size 10) and then drops; the TF display `Frame Timeout: 15` hides the loss.
   On `nav explorer`, map->odom comes from RTAB-Map instead (brain_node.py:553), so any RTAB stall also drops all map-frame displays.
6. **Queue depth 5 on best-effort cloud displays** kept stale frames and memory; each frame is also held by the message filter (`Filter size: 10`).
7. **Hazards / plan / markers are Reliable** (rover.rviz 189,223,312,325) with depth 5 against publishers at depth 2-5: harmless (compatible); under load a slow RViz
   back-pressures nothing (DDS keep-last), so not a cause.

## What was changed (rover.rviz only, safe, no code / safety / motor / config change)
* `Frame Rate: 30` -> `15` (rover.rviz:346).
* Topic queue `Depth` 5 -> 2 for LaserScan, `/depth/points`, Hazards, STVL voxels (lines 117, 151, 185, 219), 5 -> 1 for the Camera image (line 336).
* Kept: decay time 0 (no accumulation), transient-local on `/map` and `/robot_description` (already correct), best-effort for sensor topics.
* Not applied: moving MAP_HZ / point stride into `robot.yaml ros:`. They are literals in `brain_node.py` and `depth_cloud_node.py` (a stack-wide
  change to node code), left for a decision; see next steps.

## Validation
* YAML parse of rover.rviz: ok. `bash -n scripts/rover.sh`: ok.
* `python -m unittest tests.test_roslink`: 29 tests OK.
* No live ROS graph was started.

## UNVERIFIED (needs a visible RViz run)
* That 15 Hz / shallow queues actually reduce the stream dropouts (compare the ROS_HOWTO.md section 4 table: IMU / LiDAR / camera dropout counts, with and without RViz).
* Cause 4 on hardware (wall clock vs `epoch_offset` stamps).
* Whether Image display on a CompressedImage topic is the heaviest single display (try disabling it first).

## Next steps if dropouts remain
1. Run RViz on a second machine (ROS domain over the network) or keep `-NoRviz` on the rover laptop.
2. Set `depth_cloud_node` `stride` to 8 and MAP_HZ to 1 (move both into `ros:` of robot.yaml).
3. Measure `ros2 topic hz /tf /depth/points /map` and `ros2 topic bw` during a dropout.

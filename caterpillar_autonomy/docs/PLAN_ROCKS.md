# Plan: small rocks (2026-12-24)

Status: PLAN, no code changed. Goal: see rocks of radius 0.08-0.12 m early, do not drive or turn onto them, get off when it happens anyway.
Paths are relative to `caterpillar_autonomy/`. Line numbers are the working copy of 2026-12-24 16:20; `safety.py`, `depth.py`, `robot.yaml` and `map3d.py` were being edited by the 3D-map work at that time, so they will move.
Times are SIM seconds of `rows.jsonl`. Data: the six `logs/eval/z_easy3_*_1224` runs (same world, seed 1). Webots was not started for this plan.

## 1. Short answer
1. **The camera sees the rocks. The rover then loses them before it reaches them.** All its memories fail in the last metre, where the camera cannot see the ground.
2. **It gets stuck and does not notice.** 21 jams against a rock in the six runs, 223 s in all, the longest 78 s: wheels turning, mostly in GOTO/MAP with no safety limit.
3. **The safety check looks straight ahead only, but most contacts happen in a curve.**

Build order: rock memory, jam detection + retreat along the driven track, safety check of the real curve, then depth resolution.

## 2. Verified causes

### A. Rocks are detected, also at 53 x 30 pixels
Our `DepthProcessor` run again over the 3,300 depth frames stored in `z_easy3_real_1224/.../rtabmap.db`, compared with the true rock positions:

| Distance from camera | < 0.6 m | 0.6-0.9 | 0.9-1.2 | 1.2-1.6 | 1.6-2.0 | 2.0-2.5 | 2.5-3.0 | 3-4 |
|---|---|---|---|---|---|---|---|---|
| Rock found, per frame | **4 %** | 70 % | 95 % | 87 % | 85 % | 70 % | 53 % | 31 % |

Below 2 m, 189 of about 34,000 obstacle points were neither rock nor wall. The height-above-ground method (`ground.py`) already works: no new detector is needed.
"0 of 8 / 3 of 8 rocks found" in the run reports says nothing about this: that list is not filled from depth obstacles.

### B. Every memory drops the rock in the blind strip
The ground closer than 0.71 m to the camera is out of the picture (Webots: 0.6 m high, 12 deg down).

- **Safety memory drifts** (`near_memory.py`, points kept in the wheel-odometry frame). Over 10 s, relative position error is 0.14-0.21 m median / 0.51-0.53 m p90 with odometry, against 0.07-0.08 / 0.19-0.22 m with the fused pose
  (odometry rebuilt from `dist_total`, so approximate). Replayed with the TRUE motion, the same memory has the rock within 3 cm at most contacts; with odometry it is 0.1-0.5 m off or gone. Wheels spinning against a rock push the memory away further.
- **Our own map erases it.** Beams that pass over a low rock to a wall count as "free" (`lidar_proc.py:303`). Replay: rock 3 fell from +6 to -4 (certainly free) in the last 5 s before the contact at t 325; rock 6 the same before t 849, 1311; rock 3 again before 1347.
- **RTAB-Map never has the rocks.** In its stored local grids a rock in view is marked in 0-1 % of frames, at every distance (87 % of its obstacle cells are walls). One reason: `Grid/MinClusterSize` 10, while a rock has 10 raised points in only 6 % of views at 1.5-2 m and 0 % beyond 2 m.
  Its limits on angle and height are the other likely reason (not separated).
- **Nav2 therefore depends on our `/hazards`,** which carry the drifting memory. That Nav2's own obstacle layer also clears low rocks with rays to far walls follows from how the layer works; not measured here.
- Map resets on a pose correction (`core.py:436`, 0.15 m) add to this.

### C. Safety checks a straight corridor, also in a curve
`safety.py:230-235`: as soon as |v| > 0.001 m/s only the straight corridor is tested. The real-outline turn test (`_turn_clear`, line 168) runs only when v is zero, or after the corridor has already stopped the rover.
Of 40 rock touches in the six runs, 22 began in a curve, 8 straight, 7 in a pure pivot, 3 standing. Example t 324.6-325.8: v 0.22-0.35 with w 1.2 swung into rock 3, no limit.
So "pivots are not covered" is no longer right for pure pivots (covered since 12-23); **curves and slow creeping turns are the hole**.

### D. Stuck is not detected
- t 338-416, `z_easy3_real`: at (4.6, 3.9) against rock 3, 19.6 m commanded, wheels counted 17.4 m, true net 0.20 m, position uncertainty grew to 1.47 m. Nav2 reported "Failed to make progress" at 347, 384, 411, 415. Its 90 deg spin at 415 freed the rover, by luck.
- `z_easy3_after` t 317-336 (rock 1, 4.6 m commanded, 0.18 m net); `z_easy3_pad` t 527-549 and 560-570.
- Why nothing fires: `_wheelspin` needs visual odometry, which is off here, and |w| < 0.15 (`core.py:673`); `_camera_stall` needs a tag in view; the IMU stall test follows the wheel speed.
- Shape: chassis underside is 6.5 cm above ground, rocks are 10-14 cm high, so here the nose jams between the wheels. True high-centring cannot be shown in this world, but looks the same to the detector proposed below.
- Recovery can make it worse: with the ground behind "not known free", `_back` drives FORWARD (`recovery.py:239`), i.e. into a rock that safety does not know. Read from code; not seen in a log.

### E. Footprint padding did not solve it
`z_easy3_pad_1224` has finished: 15 rock touches, 17 lethal entries, 2 of 4 dumps, time limit reached; best clearance -0.021 m, no wall touch. Before (`real`): 7 touches, 11 entries, finished. One seed each, so no ranking, but padding cannot help with a rock that is not in the costmap.

### F. The trap at x 5, y 4.7
Real but not in every run: 226 s (`after`) and 126 s (`real`), 0-2 s in the other four. The wall is touched by recovery and Nav2 turns. `safety.py:255` ignores the arena-file wall for turns when the estimate puts the body inside it; that this was the case there is inferred.

### G. Resolution: secondary, and NOT only a simulator problem
| Path | Image | Used by our detector |
|---|---|---|
| Webots | 424x240, /4 in `webots_io.py:138`, /2 on the ROS link | 53x30 |
| **Real D435i under ROS** | 640x480, /2 in the driver, /2 on the link = 160x120, then /4 (`depth.py:71`: only pictures under 120 rows keep every pixel) | **40x30** |
| Real D435i, `main_real.py` | 320x240, /4 | 80x60 |

Rendered test, 289 views: rock found at 2.5 m 64-68 % (53x30), 91-95 % (106x60), 100 % (212x120); at 3 m 38-43 / 62-76 / 90 %. Below 2 m about equal. Laptop time 5 / 7 / 10-11 ms per frame.
More pixels means earlier planning, not fewer contacts by itself.

**The real rover is worse off in the near field.** If the camera still points 5.6 deg UP (note of 2026-12-22), the ground is visible only from about 1.4 m ahead. Tilting it 12 deg down gives 0.69 m, 20 deg 0.52 m. This costs no code. Afterwards measure `depth.pitch_deg` / `camera.pitch_deg` and check that tags are still seen.

## 3. Approaches compared
| Approach | Verdict |
|---|---|
| More depth pixels | Task 4. Helps from 2.5 m on, does nothing for the last 0.7 m |
| New detector / YOLO | No. Detection is already good, YOLO weights for rocks do not exist |
| **Rock memory in the corrected position frame** | **First.** Prototype on all six runs: at 37 of 41 contacts the rock was in memory; 0-22 % of its cells away from the walls lay more than 0.3 m from a rock (some of these may be real slopes) |
| **Check of the driven curve with that memory** | With Task 1. Prototype: warned before 39 of 41 contacts, at least 0.5 s before in 35. It also fired in 1-6 % of moving samples with no rock within 0.25 m |
| Bigger margins / more padding | No. Tried, and it closes gaps |
| **Depth-based "am I moving?"** | **Yes.** Compares two depth pictures: do they fit "stood still" better than "moved as commanded"? Prototype on all six runs: 13 alarms, no false one (true motion at most 31 % of the wheels), 0.4 ms. It missed several jams of 4-9 s and creeping ones: only 2 pictures/s and a fixed 2 s spacing |
| Stuck from IMU tilt | Only as extra information in the log: jammed nose = no tilt |
| Retreat over the ground just driven | Yes: this is ground the body itself has covered, so not blind |

The prototype numbers are open-loop replays of old runs: they show that the information was there, not how the rover will behave with it.

## 4. Tasks (no shared files)
**First let the 3D-map work land and commit** (`core.py`, `safety.py`, `depth.py`, `robot.yaml`). `map3d` does not replace this plan: by its own rule it only slows the rover, it never stops it.
Order by value: 1, 2, 3, 4. All four can be written in parallel against the interfaces below; merge 1 last, because it calls 2. All new config keys are added by Task 1.

### Task 1: rock memory + hooks (highest value)
Files: `autonomy/rockmap.py` (new), `autonomy/core.py`, `config/robot.yaml`, `tests/test_rockmap.py` (new).

```python
class RockMap:                                                   # world frame = fused pose, 5 cm cells
    def update(self, obstacles, frame, pose_cap, t)              # robot-frame points, pose at capture time
    def pose_jumped(self, old, new, t)                           # tag / wall fix: cells seen in the last recent_s move with the pose
    def bump(self, pose, t)                                      # jam: confirm cells at the nose, or add a strip just in front of it
    def held(self, dt, by_rocks)                                 # see held_max_s
    def points(self, pose) -> np.ndarray                         # (N, 2) robot frame, confirmed cells within radius_m
    def clear(self); def status(self) -> dict
```
- **Forget only by looking:** a cell goes when its spot was in clear view (floor visible, nothing in front, `look_range_m`) without a hit for `forget_s`. Never by age, never because a beam passed over it. Reuse the geometry of `NearMemory._in_view`.
- `core.py`: feed in `_depth` with the fused pose moved back to capture time through `core.hist`. Publish as safety extra **`depth_rock`**: the prefix `depth` already goes to Nav2 (`brain_node.py:70`), so no ROS change.
- `_redraw_map` and `take_start_fix`: call `pose_jumped`, do not clear. `clear_arena_memory` and `forget_pose`: clear. Any exception: log once, switch the rock map off, the rover goes on with today's sources.
- Also here, the hooks for Task 2: feed `JamWatch`; while jammed count travelled distance as 0 before `hist.step` (`core.py:1911`) and add no trail points; on an alarm `bump()` then `mission.fault(..., kind="jam")`.
- `near_memory` stays as it is.

```yaml
rockmap: {enabled: true, cell_m: 0.05, max_range_m: 2.5, confirm_frames: 4, confirm_s: 0.25, look_range_m: 2.0, forget_s: 1.5,
          radius_m: 4.0, recent_s: 20.0, held_max_s: 20.0, held_unseen_s: 60.0, max_cells: 4000}
jam: {enabled: true, min_cmd_m: 0.30, window_s: 12.0, still_factor: 0.25, better_than: 0.8, confirm: 3, min_pixels: 150,
      retreat_m: 0.35, retreat_mps: 0.10, trail_m: 1.5, cover_min: 0.97, turn_deg: 40.0, moved_m: 0.12}
# in safety:
  sweep: {enabled: true, horizon_s: 0.9, margin_m: 0.04, step_s: 0.1}
# in depth:
  target_rows: 60
# profiles.webots.depth.stride: 4 -> 2
```
`held_max_s`: a cell not seen for `held_unseen_s` that alone holds the rover this long is dropped, so a ghost cannot block for ever. This removes only the new source, never an existing one. **Owner decision.**

Tests: rock kept through the blind strip and 60 s later; beams over it do not erase it; removed rock forgotten after a look; 0.3 m pose jump gives one rock, not two; one-frame glimpse not confirmed; ghost released; no layout or `sim` rock appears without depth; exception = off, rover still runs.
Accept: replay of the stored runs has the rock (>= 8 cells within 0.12 m) at >= 90 % of the contacts; added tick time p95 <= 3 ms on the laptop; `test_near_memory`, `test_learned_map`, `test_explorer`, `test_zone_mission` no worse than before.

### Task 2: notice a jam, get off
Files: `autonomy/jam.py` (new), `autonomy/recovery.py`, `tests/test_jam.py` (new).

```python
class JamWatch:
    def command(self, v, w, dt)                    # what really went to the motors
    def depth(self, frame, yaw, t) -> str | None   # alarm text; yaw from the IMU
    jammed: bool
class DrivenGround:                                # union of the body outlines of the last trail_m, fused pose
    def add(self, pose); def retreat(self, pose, dist, rocks) -> float | None     # turn radius (inf = straight), None = not covered
```
- Test: move the older depth picture by 0, 25 ... 250 % of the commanded motion (IMU gives the turn) and compare with the new one. Alarm when "stood still" wins `confirm` times. The older picture is the one `min_cmd_m` of commanded travel ago, so creeping at 0.03 m/s is caught too. Commanded motion, not encoders: they are not proven on the rover.
  Only flat floor in view = undecided = no alarm.
- `KINDS` gets `jam`. It must interrupt a running recovery (`recovery.py:113` ignores it today; 6 of the jams were in a recovery or ran into one).
- Ladder: (1) stop, back `retreat_m` along the driven ground; only if at least `cover_min` of the body outline stays on it and no known rock is there; otherwise not. (2) turn `turn_deg` away from the rock, then the other way. (3) short back + turn. Each rung is checked with the depth test (`moved_m`), not with wheels.
  Then a new goal, so Nav2 plans again with the bump mark. **Never "drive forward instead", never skip the target**: rungs repeat, with a log line.
- All motion goes through `mission` and the safety supervisor as today. No `retrace` flag, no raised reverse limit.

Tests: spinning wheels with a fixed picture = alarm; normal driving, pure turning, flat empty floor, a person walking by = none; creeping jam found; retreat refused off the driven ground and with a rock behind; curve driven in = same curve out; jam during NO_PATH interrupts it; safety "obstacle behind" still wins.
Accept: stored runs: every jam >= 5 s found (stricter than the prototype: needs the variable spacing), 0 alarms while true motion is above 50 %. Kinematic simulator with a blocked nose: free in <= 15 s.

### Task 3: safety checks the real curve
Files: `autonomy/safety.py`, `tests/test_safety_sweep.py` (new).
- `_sweep_clear(pts, v, w)`: move the body outline along the commanded arc for `horizon_s` (at least the stopping time) and use `_gaps`. A pose fails when a point comes closer than `margin_m` AND closer than now, so driving away always stays possible.
- Runs in ADDITION to the corridor, after it, for every command with |v| > 0.001. If it fails, scale v and w together (75, 50, 25 %), which keeps the curve; else stop with limit "obstacle in the curve" and `blocked`. The rest of the turn then meets the existing checks (line 265).
- Nothing existing is loosened. `margin_m` of the corridor stays.

Tests: v 0.25 / w 1.2 with a rock beside the front corner is slowed, then stopped; same rock behind the turn = free; v 0.005 with fast turn is checked; leaving a touching rock allowed; with random points and commands the result is never faster than today's; e-stop, manual, link loss unchanged.
Accept: `test_units`, `test_safety_reverse`, `test_arena_edge`, `test_avoid_hold`, `test_terrain_planner` pass; <= 0.5 ms per tick with 600 points.

### Task 4: resolution, and numbers we can trust
Files: `autonomy/depth.py`, `ros2_ws/src/caterpillar_ros/config/rtabmap_explorer.yaml`, `tools/zone_eval.py`, `tests/test_depth_resolution.py` (new).
- `_stride`: `max(1, rows // target_rows)`: 160x120 -> 80x60 (was 40x30), 320x240 -> 80x60 (as now), Webots 106x60 -> all.
- RTAB-Map: `Grid/DepthDecimation: "1"`. It is 4 now; at 106x60 it would shrink the picture to 53x30 again. Do not try to make RTAB-Map see rocks: Task 1 delivers them.
- `zone_eval.py`: report rock touches (separate), jam count and seconds, rock-memory hits per rock, and save the safety limit source per row. Print native_fallback in the result; the rover uses `true`, the runs use `false`.

Accept: found at 2.5 m >= 90 % in the rendered test; depth processing p95 <= 15 ms on the laptop; Jetson time measured before the field.

## 5. Proof
1. Unit tests and offline replay (no Webots). 2. easy3 seed 1, then seeds 2 and 3, `native_fallback` false, then once `true`.
Targets for easy3, proposed: no jam over 15 s, at most 2 rock touches per run (now 1-15), none deeper than 2 cm, no less digging than now, standing time not above the 526-620 s of the last two runs. **If standing time rises, look at the limit source first; do not cut margins.**
Useful even alone: Tasks 1 + 3 (avoid) and Task 2 (get off). For a deadline, do 1 and 2 first.

## 6. Not verified / risks
- Closed-loop behaviour: nothing was run. More remembered rocks can mean more holds: the safety corridor is 0.375 m half wide in Webots, Nav2 may plan with 0.355 m.
- Pose error (up to 1.03 m once in `pad`) moves remembered rocks. Of the contacts, two had no warning in the replay (t 849 `real`, t 71 `pad`) and four less than 0.5 s.
- Real D435i: noise, sand, sun and the motion test on real pictures. Webots depth has no noise. Jetson time.
- High-centring on a real, rounded rock; whether the wheels then still grip for the retreat.
- Only one world and seed was available.

## 7. Owner decisions
1. Tilt the real camera down (about 12-20 deg)? Largest gain for the least work.
2. May a remembered rock that nobody has seen for 60 s be dropped after holding the rover for 20 s?

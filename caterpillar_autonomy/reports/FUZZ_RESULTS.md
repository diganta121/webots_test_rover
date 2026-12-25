# Fuzz results (simulator only) and open items

Updated 2026-12-25. Two runs, both on the kinematic simulator, never a real port. The machine was shared with Webots, so "core.step > 250 ms" (I7) fires often; it is load, not a finding.

## 1. Sensor fault table (`--sim-errors-table --seeds 1 2 3`, 04:01-05:30, 99 runs, 5305 s)
Full table, plain-language notes and open points: `docs/SENSOR_FAULT_TABLE.md`. (Case seeds behind seeds 1 / 2 / 3: 13 / 418 / 489.)
- **32 of 33 rows PASS, 1 FAIL** (`depth_dropout_90`, seeds 1 and 3, S4).
- No crash (I1), no non-finite command, no motion in manual / E-STOP / dead link, no rock or wall contact in any of the 99 runs.
- S2 (critical sensor lost -> zero command): PASS 12 of 12 (IMU silent, link lost, plus the two E-STOP combinations); mission FAULT with the watchdog reason about 1 s after the loss.
- S3 (E-STOP stays on, commands zero): PASS 9 of 9.
- FAIL `depth_dropout_90`: 90 % of the depth picture missing -> the core reads "something touching the camera", puts stop points in front, and the rover stops for good.
  Safe, and it says so every 5 s, but the mission is still GOTO at 150 s (no finish, no FAULT reason). The same seeds finish at 41 / 81 s without the fault. Rerun at 06:03: same result.
  Verdict: limit of the design + open point (no give-up). Proposed fix: section 3.
- Open point A: `depth_noise_10pct` (3 of 3) and `depth_scale_0.7` (2 of 3) end in FAULT "no path around obstacle" (phantom obstacles from bad depth). Safe, but the mission is lost.

## 2. Random motion + sensor errors (`--gen 3 --cases 40`, 2026-12-25 about 06:10-06:27, 992 s)
Same result as the earlier run (the generator is seeded): 6 of 40 cases with findings; end states FAULT 22, DONE 8, GOTO 8, MANUAL 2. **No I1, I2, I3, I5, I6; no crash.**
Today's code gave the same 6 cases as before. Evidence (replays and probes; logs in `logs/fuzz_g3b`, `logs/fuzz_r30.txt`, `logs/fuzz_probe30.txt`):

| case | stage | finding | evidence | verdict |
|---|---|---|---|---|
| 1 | 5 | S1 | contact t=2.95 in ESCAPE (pivot in place, v=0), start clearance 0.19 m (body circumradius 0.35 m): the rock was under the body corners from the first tick | harness: random start overlaps a rock. The harness check now uses the circumradius (this case becomes H1) |
| 16 | 1 | S1 | VISUAL at 0.30 m/s, camera only, no range sensor | limit of stage 1 (documented: not rock / wall safe) |
| 25 | 6 | S1 | contact t=4.5 while the simulated RC driver drove (cmd = 0, manual) | harness (RC driver) |
| 30 | 3 | S1 | section 3: the simulated YOLO sees the rock, then forgets it 0.1 s before the stop point | **defect of the autonomy** (fix below) |
| 31 | 4 | I4 up to 0.12 m | starts 0.1 s after an RC burst that left the body 0.08 m inside the wall; autonomy then only pivots (v=0, w=-0.25..-0.5) in MAP mode; stage 4 has no range sensor | harness (RC left it there) + stage limit; autonomy never drove forward or reverse into the wall |
| 38 | 1 | S1 | contact t=0.95, start clearance 0.30 m, camera only | stage 1 limit + start overlap (becomes H1 with the new check) |

Not covered by any invariant: "no blind reverse" (open point B).

## 3. Case 30: does the simulated YOLO see the rock? Yes. Why does the rover still hit it?
Probe (case 30 with a hook on `AutonomyCore.step`): stage 3, YOLO `backend: sim`, no LiDAR, no depth, VISUAL at 0.30 m/s.
- The rock that is hit (r 0.11 m, dead ahead, bearing -6 to -10 deg) is detected from d = 1.25 m (t=7.8) down to d = 0.86 m (t=9.0): discs (1.25,-0.13), (1.01,-0.31), (0.86,-0.33)
  in the robot frame, ranges correct, and they are in the safety extra `yolo:rocks`.
- From d = 0.77 m (t = 9.2) it is gone: the camera (z 0.6 m, pitch 12 deg, hfov 60 deg) sees no floor nearer than about 0.8-1.0 m, and `YoloManager._finish` also drops anything
  under `yolo.min_range_m` 0.5 m. At t = 9.3 the extra `yolo:rocks` is replaced by the next frame's list, which holds only another rock 2.2 m away. The near rock is forgotten.
- The stop is needed when clearance < `required_clear(0.3 m/s)` = 0.3 x (0.05 + 0.15) + 0.3^2 / (2 x 0.4) + 0.12 = 0.29 m (about 0.32 with scan age), i.e. rock centre at about 0.65-0.70 m
  from the robot centre (half length 0.235 m, rock r 0.11 + ring 0.03). The rock was last seen at 0.86 m, so the stop point was never reached while it was still known.
  The rover keeps 0.30 m/s and touches the rock at t = 10.95. With a LiDAR or depth the rock would be seen (the cases with a range sensor pass).
- Verdict: **defect of the autonomy** (design gap), not a harness fault and not only a stage-1 limit (YOLO is the stated range source at stage 3): the camera has a blind zone
  of 0.8-1.0 m in front of the rover, and the safety extra has no memory, so a rock that leaves the image is forgotten before the rover has braked for it.

### Proposed fix for case 30 (NOT applied; `autonomy/*` is frozen)
`autonomy/core.py`, `AutonomyCore._yolo_poll`, between line 2183 (`keep = [...]`) and line 2184 (`self.safety.set_extra("yolo:" ...)`). Remember what a model saw in world
coordinates for a short time and give it to the safety corridor while it is inside the camera's blind zone. Add `self._yolo_mem = {}` in `__init__`.

```python
mem = self._yolo_mem.setdefault(p["model"], [])           # entries [x_world, y_world, r, t_seen]
c, s = math.cos(pose[2]), math.sin(pose[2])
for d in keep:                                            # this frame: replace the old reading of the same rock
    wx, wy = pose[0] + c * d["x"] - s * d["y"], pose[1] + s * d["x"] + c * d["y"]
    mem[:] = [m for m in mem if math.hypot(m[0] - wx, m[1] - wy) > 0.25]
    mem.append([wx, wy, d["r"], t])
def rel(m):                                               # world -> robot frame
    dx, dy = m[0] - pose[0], m[1] - pose[1]
    return dict(x=c * dx + s * dy, y=-s * dx + c * dy, r=m[2])
blind_m, ttl = float(yc.get("memory_blind_range_m", 1.2)), float(yc.get("memory_s", 6.0))
mem[:] = [m for m in mem if t - m[3] <= ttl and (m[3] == t or rel(m)["x"] < blind_m)]   # an old item farther than blind_m was looked at and not found: drop it
keep = keep + [rel(m) for m in mem if m[3] != t]          # remembered, not seen this frame
```
Config (comment it in `config/robot.yaml`, `yolo:` block): `memory_s: 6.0`, `memory_blind_range_m: 1.2`. Test (`tests/`): stage 3, YOLO sim, no LiDAR, start 3 m from a 0.11 m rock
dead ahead: minimum distance must stay > 0.30 m. Also worth considering: cap the VISUAL speed at 0.15 m/s while no range sensor is on (stopping margin 0.11 m -> 0.03 m).

### Proposed fix for `depth_dropout_90` (NOT applied)
`autonomy/core.py`, `_depth`, after the `near_mem.blind` branch (line 1823-1824): count the seconds the depth camera is blind; after `depth.blind_fault_s` (suggest 20 s)
fault the mission with "depth camera blind for N s" when the LiDAR is not fresh; when the LiDAR is fresh, stop writing the blind stop row (the LiDAR covers the front).

## 4. Harness changes this session (`tools/fuzz_core.py`)
- S1 start-overlap test uses the body circumradius (0.5 x hypot(length, width)) instead of 0.8 x half the short side; the old value let case 1 (start 0.19 m) through as S1. Syntax checked
  (`py_compile`); the 40 cases were NOT rerun with it.
- Earlier changes kept: first-contact context for S1, H1 class, I5 spin accumulator reset during RC bursts, I4 context.

## 5. Open points
1. Case 30 fix (YOLO memory). Until then, stages 3-4 without LiDAR need a spotter at the E-STOP; 0.3 m/s is too fast for a camera-only range source.
2. `depth_dropout_90`: no give-up / reason for a permanently blind depth camera (mission stays GOTO).
3. A: `depth_noise_10pct` and `depth_scale_0.7` lose the mission ("no path around obstacle").
4. B: add a "no blind reverse" invariant to the harness.
5. 40-case run not repeated after the circumradius change (cases 1 and 38 should move from S1 to H1).
6. Everything here is simulated; no row says anything about the real rover.

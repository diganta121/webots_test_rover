# Fuzz results (gen 3, 40 cases) and open items

Run: `python tools/fuzz_core.py --gen 3 --cases 40 --jobs 1 --out logs/fuzz_g3` (574 s, simulator only). Result: **no crash, no I1/I2/I3/I6**
(no exception, no non-finite command, no motion in manual / e-stop / dead link). 6 of 40 cases had findings. End states: FAULT 22, DONE 8, GOTO 8, MANUAL 2.

The 6 cases were replayed (`--gen 3 --replay N`). The harness now prints the state at the FIRST contact (time, driver, node, commanded v/w,
true v, nearest obstacle, start clearance, active features); S1 used to be judged only at the end of the run, so its time was meaningless.
The simulator counts a contact when the rover centre is closer than 0.30 m to a rock / box surface.

| case | stage | finding | first contact / evidence | cause | verdict |
|---|---|---|---|---|---|
| 1 | 5 | S1 | t=2.95, autonomy in ESCAPE, cmd v=0 w=-0.5, **start clearance 0.19 m** (< 0.30), before any fault | random start already inside the contact radius | harness gap (now reported as H1) |
| 16 | 1 | S1 | t=8.35, autonomy in VISUAL driving at 0.30 m/s to the tag, rock 0.18 m. Features: camera only (no LiDAR, depth, YOLO) | stage 1 has no range sensor; the camera does not see rocks in the simulator | expected limit of stage 1 (CLAUDE.md "stage 1 is not wall-safe"); not a defect |
| 25 | 6 | S1 | t=4.5, **teleop** (RC burst 3.5-7.1 s), cmd = 0 (manual), true v 0.32 | the simulated RC driver ran into the rock; autonomy output was zero | harness (RC driver) |
| 30 | 3 | S1 | t=10.95, autonomy in VISUAL at 0.30 m/s, YOLO on but no LiDAR / depth, rock 0.18 m | no range sensor; YOLO alone did not stop the visual approach | open: see below |
| 30 | 3 | I5 (766 deg) | disappeared after the harness fix | the spin accumulator counted rotation made by the RC driver (the wiggle burst 34.8-40.7 s) | harness bug, fixed |
| 31 | 4 | I4 (up to 0.16 m through the wall at (6.15, 0.2)) | starts 0.1 s after an RC burst ended (33.7-37.7 s, v 0.31) and deepens 0.10 -> 0.16 m under autonomy MAP mode; stage 4 = no range sensor | RC drove the rover to the wall, autonomy then drove on with no wall sensor | probably harness / stage limit; NOT re-run after the change (stopped by the SIM_RUNNING rule), message now carries the context |
| 38 | 1 | S1 | t=0.95, autonomy in VISUAL at 0.30 m/s, start clearance 0.30 m, camera only | stage 1 has no range sensor | expected limit of stage 1 |

Result: no finding shows the autonomy hitting something while a range sensor was available. Real exposure: **stages 1-4 drive at 0.3 m/s toward a tag
(VISUAL) with no LiDAR and (case 30) with YOLO only, and hit rocks.** Run those stages only with a spotter at the E-STOP.

## Harness changes (tools/fuzz_core.py)
- first-contact context for S1 (`first contact t= driver= node= mode=`, and the full dict printed by `--replay`);
- S1 with a start inside the contact radius is reported as `H1` (harness) instead of S1;
- the I5 spin accumulator is reset during RC bursts;
- I4 messages carry cmd, mode, time since the RC burst, the overlap the RC left and the active features.

## Sensor fault table (`--sim-errors-table --seeds 1 2 3`)
**Not run.** The coordinator's SIM_RUNNING rule (Webots run in progress) forbade starting it; `docs/SENSOR_FAULT_TABLE.md` is unchanged.
Command: `python tools/fuzz_core.py --sim-errors-table --seeds 1 2 3 --jobs 1 --out logs/fuzz_se` (after `SIM_RUNNING` is gone; one process).

## Open
1. Fault table with 3 seeds not run.
2. Case 31 not re-run with the new I4 context (replay takes about 2-4 min).
3. Case 30: VISUAL approach with YOLO as the only range source does not avoid a rock in the path. Needs a check whether the simulated YOLO sees that rock
   (`yolo.backend: sim`, range / FOV) before calling it a defect in `autonomy/navigator.py`; no autonomy file was edited.
4. A full 40-case re-run with the fixed harness (the I5 and S1/H1 counts will change).
5. I7 (step > 250 ms) appeared in replays 30 / 31 only because other processes loaded the machine; not a finding.

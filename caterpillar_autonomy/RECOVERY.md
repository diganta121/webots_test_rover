# Recovery: competition mode and debug mode

`autonomy.mode` in `config/robot.yaml` (dashboard toggle "COMPETITION mode"):

* **competition** (default): interventions cost points, so a fault is corrected by a bounded ladder (`autonomy/recovery.py`).
  Every rung is logged (WARN, category `recovery`) and counted in `status.recovery`. Over `autonomy.max_recoveries` (20 per run)
  the mission faults exactly as in debug mode.
* **debug**: the old behaviour: stop, FAULT, wait for a human (Retry). Use it to find *where* something goes wrong.

The safety supervisor stays the last step: recovery only changes what the mission asks for (new mission state `RECOVER`).
Core exceptions (`core exception`), mechanism failures and bad plans are never recovered. Excavate / dump steps are not
recovered either (only GOTO faults and the watchdog / tilt waits).

| Class | Trigger | Ladder |
|---|---|---|
| turn | turn guard (wrong sign / too far) | 1 stop 1 s, re-measure, turn toward the goal in guarded steps <= 45 deg, retry; 2 same with slow arcs (no pivots); 3 skip the target |
| no_path | NO_PATH / blocked stand-off | reverse 0.4 m; **look around once** (below); then other stand-offs around the tag (+30, -30, +60, -60 deg, +0.3 m each), then skip (point targets: reverse + retry, then skip) |
| stuck | `stuck_backoffs` entries into AVOID within `stuck_radius_m` and `stuck_window_s` (the same moves near an obstacle) | reverse, then look around: spin up to `look_around_deg` in guarded chunks, stop at the first tag seen (the core's tag fix corrects the pose), re-plan the route. At most `look_around_max` per step, then the other ladders / the NO_PATH timeout take over |
| stall | wheel stalled, camera stall | 1 reverse 0.3 m, retry; 2 reverse, turn away 45 deg, replan; 3 skip |
| not_found | target / pose lost | stop, rotate in place (<= 360 deg, guarded chunks, spin cap respected) until a tag shows, retry; 2nd time skip |
| watchdog | critical worker silent | hold for as long as it takes (logged every `wait_max_s`, no FAULT); resume 2 s after all answer again; LiDAR / IMU silent > `sensor_dead_s` (3 s) is dropped for the run (LiDAR only if depth can guard), restored after 5 s healthy |
| exception | the core raised while driving | stop; resume after 2 s without one; raising for longer than 2 s, or a 4th time on one step, faults |
| link | motor link lost | safety holds; moves again 2 s after the link is stable; step time-outs do not run meanwhile; > `max_link_resumes` (5) faults |
| dither | commanded v flips forward / back `dither_flips` times in `dither_window_s` (|v| >= `dither_min_v`) with net displacement < `dither_radius_m`, GOTO only (not excavate / dump / pause) | 1 stop `dither_hold_s`, turn +`dither_turn_deg` (120), drive `dither_clear_m` (0.5 m) forward; 2 the same turn -120; 3 look around; `dither_give_up_after` (4) and later: skip the target. Cooldown `dither_cooldown_s` after each trigger |
| tilt | tilt stop | resume after level 3 s, backing out 0.3 m first |
| manual | RC CH5 manual | resumes 1 s after CH5 is back on auto (operator handing control back) |
| E-STOP | dashboard / RC | **never** auto-cleared |

**Skipped targets** (and the excavate / dump steps that depend on them) are appended to the end of the plan once. A second skip faults.

**Hold is not stuck** (2026-12-07, `tests/test_avoid_hold.py`): while the safety supervisor zeroes the command (E-STOP, manual, link lost,
a hold such as tilt or a watchdog, a stale LiDAR) it sets `safety.info["held"]`; the core passes it to the navigator as `ctx.held` and the AVOID
deadlock breaker (`lidar.avoid_stuck_s`) restarts its window instead of counting the standstill as "no progress". Before, a 3-4 s hold in a
narrow gap grew the inflation by `lidar.avoid_extra_step_m`, the gap closed, A* found no path and the mission faulted (debug) or needed a
`no_path` rung (competition). The pivot-stall check (`search.pivot_stall_s`) ignores held cycles too: a pivot zeroed by safety is not a
pivot stuck in the sand (before, it used up the spot's turn budget and the rover crept on 0.05 m/s arcs for 0.8 m). Root cause and numbers:
`SELFFIX_WEBOTS.md` finding 1.

Untested on the rover: everything here was exercised on the kinematic simulator only (`tests/test_recovery.py`). Real LiDAR dropouts,
the recovery turns under load (`search.turn_pwm`) and reversing without rear LiDAR (`mission.excavate.allow_retrace_reverse`) need a rover run.

Fault injection and the Webots proof of every row above (except stall / not_found / manual): `SELFFIX_WEBOTS.md`; kinematic-sim tests of the same faults through the I/O: `tests/test_fault_wrap.py`.


## Look around (2026-12-12)
Found in a Webots run: the LiDAR read a hill as a wall, the rover back-and-forth'd at it, and after a rebuild the pose was ~1 m off while claiming certainty. `Recovery._look_around` spins on the spot (guarded turn chunks, spin cap respected, no safety override: a pivot the supervisor vetoes ends the look-around) and stops as soon as any known tag is in view. Settings: `autonomy.look_around_deg / look_around_max / stuck_backoffs / stuck_radius_m / stuck_window_s`. Competition mode only (debug mode still faults). Verified in the kinematic simulator only (`tests/test_recovery.py::LookAround`); not on the rover. Not covered: the pose reset on a rebuild, and how the LiDAR map treats slopes.

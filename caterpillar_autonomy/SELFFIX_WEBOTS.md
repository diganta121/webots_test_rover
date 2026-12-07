# Self-fix proof in Webots (PLAN_v9 part 4)

Faults are injected into the I/O of the autonomy core while it drives in **headless Webots** (R2025a, stage 6, `lunar_arena` with flat printed tags,
mission = drive to tag 2's stand-off, 7.5 m across the arena). Each fault runs twice: `autonomy.mode: competition` (the rover must fix it,
`RECOVERY.md`) and `debug` (the old fault-and-wait behaviour, the control). Times are **simulated seconds** (Webots runs about 2x real time).

## How to run it

```powershell
cd caterpillar_autonomy
python tools/webots_selffix.py --list                                   # the plan, starts nothing
python tools/webots_selffix.py --only lidar_silence --modes competition  # one scenario
python tools/webots_selffix.py                                           # all (22 runs, about 25 min wall); writes this file's table + SELFFIX_WEBOTS.json
python tools/webots_selffix.py --from-json SELFFIX_WEBOTS.json           # rebuild the table block from a result file (no Webots)
```

* Scenarios, fault times, expected end state per mode and the "when was it noticed" patterns: `selffix:` in `config/robot.yaml`. The fault entries are the
  `faults:` list that `adapters/fault_wrap.py` understands (also usable with `main_sim.py` and the kinematic simulator: `tests/test_fault_wrap.py`).
* One Webots at a time; the runner waits while another `webots-bin.exe` exists and for 1500 MB free memory, and stops only the process tree it started.
  It never writes `worlds/*.wbt` (a temp copy; the blocked stand-off is a rock added to that copy), `config/user_overrides.yaml` or `data/`.
* Everything below the table comes from the controller's own run log (`RunLogger` jsonl in a temp `CATERPILLAR_LOG_DIR`): the injector writes a `fault` event,
  the recovery ladder writes `recovery` events, the status samples (5 Hz) give the mission state and the commanded speed.
* A run ends when the mission has been in DONE / FAULT / STOPPED for `selffix.settle_s` (20 s) after the last fault ended, or at `selffix.sim_s` (240 s).
  So a debug FAULT is observed to still be a FAULT at least 20 s after the fault is over: it did not recover by itself.

Definitions: **detected** = first log event matching `selffix.detect[kind]` at or after the fault starts (seconds after the injection). **Ladder steps** = recovery
rungs logged (`#n` rungs, DROPPED / restored, resumed, skipping), with the count per class from `status.recovery`. **Stopped / resumed** = first status sample after
the fault with the mission not in GOTO (or the command at zero) / first later sample in GOTO with the rover commanded to move; resumed is seconds after the injection.
**Done after** = seconds from the injection to the mission DONE. Baseline (no fault): DONE at 35.8 s (tag 1 missions: 21.0 s). For `blocked_standoff` the rock is in the world from t = 0, so
"detected" is the time of the first NO_PATH, and the "stopped" column shows an unrelated early pause (8.2 s).

## Findings

**Result: 20 of 22 runs ended as expected; every fault kind was detected and, in competition mode, the mission finished (DONE) for all kinds except the E-STOP, which
stayed STOPPED as it must. The two other runs are a finding (below), not a loosened threshold.**

1. **FINDING (planner, not the injected fault): a stop at about (2.95, 2.20) m during the drive ends in `NO_PATH` after 12 s when nobody recovers it.**
   `link_loss_early` and `tilt_early` in debug mode end in `FAULT (no path around obstacle)` at 24.83 s sim time, both runs identical to the centisecond, and both
   runs also did so in a first exploratory run. In competition mode the same stop is recovered: `link_loss_early` by the `no_path` ladder (rung 1: reverse, +38 s
   against the baseline), `tilt_early` because its back-out (0.3 m) moves the rover away from the spot. The same faults 12 s later in the drive (`link_loss`, `tilt`)
   do not do this, and the baseline passes the spot at speed. The rover sits between layout rocks (3.0, 2.8) r 0.15 and (2.4, 1.7) r 0.18 and the crater (4.0, 2.1);
   after the pause it is in `AVOID` with zero speed and the planner finds no path for 12 s. Root cause not investigated (planner start cell inside the inflated obstacles
   after a stop? a depth-blind stop row like REGR-F?); this is a rover-code issue to look at (`navigator.py` / `core.py` planning near a standstill), not something the
   fault injector causes: `link_loss` only zeroes the wheel command and clears `link_ok`. Evidence: `SELFFIX_WEBOTS.json` runs `link_loss_early / debug` and `tilt_early / debug`
   (`excerpt`, `final_reason`).

   **ROOT CAUSE (2026-12-07, fixed, class: rover-code bug; the table below is the run BEFORE the fix).** The AVOID deadlock breaker
   (`Navigator._avoid`, `lidar.avoid_stuck_s` 3 s) counted the safety hold as "no progress while avoiding". Reproduced on the kinematic
   simulator (same arena, tour, depth and tag-gate overrides; the kinsim rover is slower, so the stop has to land at t = 15.5 s instead of 10 s
   to put it in the same gap at (3.1, 2.3)): link lost 15.5-18.5 s; the 3 s stuck window 15.85-18.85 s saw 0.016 m of travel, so at 18.85 s it
   raised `grid.extra` 0 -> 0.08 m (`lidar.avoid_extra_step_m`), the lethal radius went 0.30 -> 0.40 m and the gap between the rock (3.0, 2.8)
   and the crater (4.0, 2.1) closed: A* had found a 12-waypoint path every second up to 18.0 s and found none from 18.85 s on. With no path
   the navigator commands 0, which the breaker again reads as no progress (the next step would have been 0.16 m), and `lidar.avoid_timeout_s`
   (12 s) later `NO_PATH` -> FAULT at 30.85 s, rover still at (3.13, 2.28). Same for a 4 s tilt stop (t = 14.5 / 15.0 / 15.5 s all FAULT at
   31.9 s). Not the planner's start cell (its clearance was 0.35-0.45 m, outside the 0.30 m margin), not the depth blind row, near memory or a
   prior map (no new grid cells near the start: the per-layer dump showed only the layout rock and crater), not FaultWrap. Competition mode hid it
   (the `no_path` ladder or the tilt back-out resets `extra`). Fix: `SafetySupervisor` sets `info["held"]` whenever it zeroes the command
   (E-STOP, manual, link lost, a hold, a stale LiDAR); the core passes it as `ctx.held`; `_avoid` restarts the stuck window on a held cycle.
   A real standstill with the wheels commanded still grows the inflation as before. Tests: `tests/test_avoid_hold.py` (5; 4 failed before the
   fix). Kinematic sweep after the fix: link loss at 10 / 14.5 / 15 / 15.5 / 16 / 17 s and tilt at 10 / 14.5 / 15 / 15.5 / 16 s all DONE.
   Webots after the fix (`--only link_loss_early tilt_early`, both modes): 4/4 DONE, debug runs DONE 43.5 s (link) and 44.5 s (tilt) after the fault
   (before: FAULT at 24.83 s); competition link_loss_early 45.3 s with no `no_path` rung (before: 63.7 s, one rung). tilt_early competition was slower
   (54.8 / 57.1 s against 37.6 s): a second false stall during the same hold, see "Pivot stall during a hold" below.

   **Pivot stall during a hold (same root cause, second place, fixed).** In AVOID the follower asks for a pivot when the path turns more than
   `approach.turn_only_deg`. Held by safety, the IMU measures no rotation, and `Navigator._pivot_watch` (`search.pivot_stall_s` 2.5 s) logged
   `pivot stalled: no rotation for 2.5 s with turn power applied` at 12.61 s (tilt_early, Webots), which marks the spot's turn budget as used
   (`spin limit: 720 deg`): arcs only (0.05 m/s, w 0.1 rad/s) until the rover has moved `search.spot_reset_m` 0.8 m. In arc mode the stall
   check logged again every 2.56 s (27.65 ... 40.45 s, see the open item below) while the rover crept from (3.03, 2.25) to (3.60, 2.35) at
   0.03 m/s (arc speed x the IMU slip scale 0.6) for 15 s. Fix: `_pivot_watch` ignores held cycles (`ctx.held`) like `ctx.blocked`; a pivot with the wheels commanded and no rotation still uses
   up the budget. Tests: `tests/test_avoid_hold.py` HoldIsNotAPivotStall (2; the held case failed before). Webots after both fixes (both
   scenarios, both modes, 4/4 DONE, no `pivot stalled` / `spin limit` / `no_path` events): fault to DONE link_loss_early competition 29.7 s /
   debug 28.9 s, tilt_early competition 40.4 s (3 s level wait + 0.3 m back-out) / debug 30.2 s; no-fault baseline 25.8 s from the same moment.

   **Open (not fixed, pre-existing):** (1) once the spin guard is in arc mode, `_pivot_watch` still compares the measured yaw rate with the RAW
   pivot command (up to 1 rad/s) instead of the 0.1 rad/s arc that is actually sent, so a slowly turning arc is reported as `pivot stalled` every
   `pivot_stall_s` (a misleading WARN; the guard's 0.8 m reset is not affected). (2) In AVOID a tripped guard means 0.8 m at arc speed
   (0.05 m/s, less after the IMU slip scale) through what may be a clear path: about 15-25 s after any genuine pivot stall. Both need their own
   test and fix.
2. **Debug mode does not fault for every fault kind.** It faults (and stays faulted) for LiDAR silence, IMU silence, a wrong-way turn and a blocked stand-off. For a
   motor-link loss and for a tilt stop the old behaviour was never a mission FAULT: the safety supervisor holds the wheels and the mission continues the moment the
   condition clears (`link_loss` / `tilt` debug: resumed 3.1 s / 4.2 s after the injection, competition waits `link_stable_s` 2 s / `tilt_level_s` 3 s and backs out
   0.3 m first: 5.2 s / 12.9 s). A camera blackout is a soft watchdog event in both modes (tags are treated as missing). The expectations in `config/robot.yaml` say so.
3. **Cost of competition mode is time, not safety.** Mission DONE later than the no-fault 35.8 s: LiDAR silence +16 s (the rover drove on the depth camera for 12 s; the
   safety supervisor logged `obstacle ahead (clearance 0.09 m)` once during that time, so the margin was thin but the guard did its job), IMU silence +3 s, link loss +5 s
   (debug +3 s), tilt +15 s (debug +4 s), blocked stand-off +72 s (three `no_path` rungs, the third stand-off at -30 deg worked), camera blackout -0.5 s. The wrong-way
   turn runs use tag 1 (a pivot is needed at the start; no-fault DONE at 21.0 s in a separate baseline run): DONE at 36.9 s = +16 s (three turn rungs, then skip and come back).
4. **A 4 to 5 s wrong-way turn is cheap in Webots but was slow on the kinematic simulator:** `tests/test_fault_wrap.py` (4 s glitch, 115 deg turn needed at the
   start) recovers but only after about 60 s, because the rung-2 slow-arc mode (`0.04 m/s`) stays on for about 30 s after the glitch has long gone. Not changed here.
5. **A permanently inverted turn (a wiring fault) ends in FAULT after the bounded ladder** (kinematic test): 2 x 3 turn rungs and a skip; the mission faults, as designed.
   A turn gain of x3 is absorbed by the closed loop and never reaches the guard.
6. **E-STOP**: pressed through the dashboard path (`app.command("estop")`) at 10 s; the mission goes STOPPED, the commanded speed stays 0 for the rest of the run (checked
   from the status samples) and the E-STOP flag is still set at the end, in both modes. After an operator Clear (`estop_then_clear`, 5 s later) the flag is gone but the
   mission stays STOPPED and the rover does not move: it needs an explicit Start.

## What this does not prove

* Everything is **simulated sensor and motor behaviour**: no real ESP32, serial port or LiDAR is involved. LiDAR / IMU silence is "no data and an aging heartbeat"
  (`adapters/fault_wrap.py` supplies the heartbeats the simulator and Webots do not have), not a dying serial reader; the link loss is the `link_ok` flag plus a zeroed
  command, not the firmware's own stop; the tilt is injected into the IMU attitude and gravity vector only (the Webots rover stays flat and the LiDAR / depth are not
  tilted), so it tests the tilt stop and its resume logic, not how the maps behave on a real slope.
* One run per case. The simulation is close to deterministic here (the exploratory runs gave the same numbers as the final run to 0.1 s), but this is no statistics.
* Webots timing differs from the rover (vision thread timing in fast mode, `REGR-E`). The fault times (10 s, 22 s) are tied to this arena and mission.
* Not covered: stall (`stall` ladder), `not_found`, manual hand-back, the recovery budget in Webots, mechanism faults, tag-less targets, several faults at once.

## Table and raw log excerpts (generated)

<!-- BEGIN GENERATED (tools/webots_selffix.py) -->

Generated 2026-12-07 10:16 by `python tools/webots_selffix.py` (Webots R2025a, headless, simulated seconds, stage 6, mission `{"mode": "tour", "tour": [2]}`).

| Fault | Mode | Injected (sim s) | Detected after (s) | Ladder steps | Final mission state | Stopped at / resumed after (s) | Done after (s) | Verdict |
|---|---|---|---|---|---|---|---|---|
| baseline | competition | none | - | 0 | DONE | - / - | - | PASS |
| lidar_silence | competition | lidar_silence t=10 dur=8 | 1.0 | 4 (watchdog 1) | DONE | 10.5 / 5.4 | 41.7 | PASS |
| lidar_silence | debug | lidar_silence t=10 dur=8 | 1.0 | 0 | FAULT | 10.5 / - | - | PASS |
| imu_silence | competition | imu_silence t=10 dur=8 | 1.0 | 4 (watchdog 1) | DONE | 11.0 / 5.4 | 29.2 | PASS |
| imu_silence | debug | imu_silence t=10 dur=8 | 1.0 | 0 | FAULT | 11.0 / - | - | PASS |
| link_loss | competition | link_loss t=22 dur=3 | 0.1 | 1 (link 1) | DONE | 22.0 / 5.2 | 19.0 | PASS |
| link_loss | debug | link_loss t=22 dur=3 | 0.1 | 0 | DONE | 22.0 / 3.1 | 16.4 | PASS |
| tilt | competition | tilt t=22 dur=4 | 0.1 | 1 (tilt 1) | DONE | 22.0 / 12.9 | 29.0 | PASS |
| tilt | debug | tilt t=22 dur=4 | 0.1 | 0 | DONE | 22.0 / 4.2 | 17.7 | PASS |
| link_loss_early | competition | link_loss t=10 dur=3 | 0.1 | 2 (no_path 1, link 1) | DONE | 10.2 / 22.0 | 63.7 | PASS |
| link_loss_early | debug | link_loss t=10 dur=3 | 0.1 | 0 | FAULT | 10.2 / - | - | FINDING: expected DONE, ended in FAULT (no path around obstacle) |
| tilt_early | competition | tilt t=10 dur=4 | 0.1 | 1 (tilt 1) | DONE | 10.2 / 13.3 | 37.6 | PASS |
| tilt_early | debug | tilt t=10 dur=4 | 0.1 | 0 | FAULT | 10.2 / - | - | FINDING: expected DONE, ended in FAULT (no path around obstacle) |
| camera_blackout | competition | camera_blackout t=10 dur=6 | 1.5 | 0 | DONE | - / - | 25.3 | PASS |
| camera_blackout | debug | camera_blackout t=10 dur=6 | 1.5 | 0 | DONE | - / - | 25.3 | PASS |
| wrong_way_turn | competition | turn_overshoot t=0.0 dur=5 | 0.6 | 4 (turn 3) | DONE | 0.8 / 10.5 | 36.9 | PASS |
| wrong_way_turn | debug | turn_overshoot t=0.0 dur=5 | 0.6 | 0 | FAULT | 0.8 / - | - | PASS |
| blocked_standoff | competition | blocked_standoff tag=2 | 20.0 | 3 (no_path 3) | DONE | 8.2 / 28.9 | 108.0 | PASS |
| blocked_standoff | debug | blocked_standoff tag=2 | 20.0 | 0 | FAULT | 8.2 / - | - | PASS |
| estop | competition | estop t=10 | 0.0 | 0 | STOPPED | 10.2 / - | - | PASS |
| estop | debug | estop t=10 | 0.0 | 0 | STOPPED | 10.2 / - | - | PASS |
| estop_then_clear | competition | estop t=10 | 0.0 | 0 | STOPPED | 10.2 / - | - | PASS |

Raw log excerpts (first line of each distinct message from 1 s before the fault; `fault` lines come from the injector):

### baseline / competition  (final DONE, ended by settled, 63.7 s wall, sim t_end 57.3)

```
t=   0.00 INFO  mission  mission step 1/1: go to 2
t=   0.00 INFO  mission  mission start
t=   0.06 INFO  mission  mission STOPPED -> GOTO
t=  34.69 INFO  mission  mission GOTO -> PAUSE
t=  35.71 INFO  mission  mission PAUSE -> DONE
```

### lidar_silence / competition  (final DONE, ended by settled, 78.1 s wall, sim t_end 72.7)

```
t=   9.98 WARN  fault    fault injected: lidar_silence start at t=10.0 s
t=  10.50 INFO  safety   safety: lidar stale
t=  11.01 ERROR safety   watchdog: LiDAR scan stream silent for 1.0 s
t=  11.01 WARN  recovery recovery: watchdog #1 (watchdog: LiDAR scan stream silent for 1.0 s); recovery 1/20
t=  11.01 INFO  safety   safety: watchdog: LiDAR scan stream silent for 1.0 s
t=  11.01 INFO  mission  mission GOTO -> RECOVER
t=  12.99 ERROR recovery recovery: lidar silent for more than 3.0 s: DROPPED for this run; depth now guards and maps
t=  13.06 INFO  safety   watchdog: every critical worker answers again
t=  15.10 WARN  recovery recovery: every critical worker answers again: resuming
t=  15.10 INFO  mission  mission RECOVER -> GOTO
t=  17.98 INFO  fault    fault injected: lidar_silence end at t=18.0 s
t=  22.21 INFO  safety   safety: obstacle ahead (clearance 0.09 m)
t=  23.10 WARN  recovery recovery: lidar is back and stable for 5.0 s: restored
t=  34.75 INFO  safety   safety: speed reduced for clearance (clearance 0.18 m)
t=  50.69 INFO  mission  mission GOTO -> PAUSE
t=  51.71 INFO  mission  mission PAUSE -> DONE
```

Controller errors: [[11.008, 'safety', 'watchdog: LiDAR scan stream silent for 1.0 s'], [12.992, 'recovery', 'recovery: lidar silent for more than 3.0 s: DROPPED for this run; depth now guards and maps']]

### lidar_silence / debug  (final FAULT, ended by settled, 42.7 s wall, sim t_end 39.4)

```
t=   9.98 WARN  fault    fault injected: lidar_silence start at t=10.0 s
t=  10.50 INFO  safety   safety: lidar stale
t=  11.01 ERROR safety   watchdog: LiDAR scan stream silent for 1.0 s
t=  11.01 INFO  safety   safety: watchdog: LiDAR scan stream silent for 1.0 s
t=  11.01 WARN  mission  mission GOTO -> FAULT (watchdog: LiDAR scan stream silent for 1.0 s)
t=  11.65 INFO  narrate  Fault: watchdog: LiDAR scan stream silent for 1.0 s. Fix it, then press Retry (keeps the map and pose) or Start. Position: Obstacle zone (100 % sure).
t=  17.98 INFO  fault    fault injected: lidar_silence end at t=18.0 s
t=  18.05 INFO  safety   watchdog: every critical worker answers again (the mission stays in FAULT until Retry / Start)
```

Controller errors: [[11.008, 'safety', 'watchdog: LiDAR scan stream silent for 1.0 s'], [16.064, 'safety', 'watchdog: LiDAR scan stream silent for 6.1 s']]

### imu_silence / competition  (final DONE, ended by settled, 55.1 s wall, sim t_end 59.4)

```
t=   9.98 WARN  fault    fault injected: imu_silence start at t=10.0 s
t=  11.01 ERROR safety   watchdog: IMU stream silent for 1.0 s (to drive without the IMU, switch the IMU feature off; the rover then uses LiDAR / camera / command model)
t=  11.01 WARN  recovery recovery: watchdog #1 (watchdog: IMU stream silent for 1.0 s (to drive without the IMU, switch the IMU feature off; the rover then uses LiDAR /); recovery 1/20
t=  11.01 INFO  safety   safety: watchdog: IMU stream silent for 1.0 s (to drive without the IMU, switch the IMU feature off; the rover then uses LiDAR / camera / command model)
t=  11.01 INFO  mission  mission GOTO -> RECOVER
t=  12.99 ERROR recovery recovery: imu silent for more than 3.0 s: DROPPED for this run; the pose comes from LiDAR / camera / command model
t=  13.06 INFO  safety   watchdog: every critical worker answers again
t=  15.10 WARN  recovery recovery: every critical worker answers again: resuming
t=  15.10 INFO  mission  mission RECOVER -> GOTO
t=  17.98 INFO  fault    fault injected: imu_silence end at t=18.0 s
t=  23.10 WARN  recovery recovery: imu is back and stable for 5.0 s: restored
t=  38.08 INFO  mission  mission GOTO -> PAUSE
t=  39.10 INFO  mission  mission PAUSE -> DONE
```

Controller errors: [[11.008, 'safety', 'watchdog: IMU stream silent for 1.0 s (to drive without the IMU, switch the IMU feature off; the rover then uses LiDAR / camera / command model)'], [12.992, 'recovery', 'recovery: imu silent for more than 3.0 s: DROPPED for this run; the pose comes from LiDAR / camera / command model']]

### imu_silence / debug  (final FAULT, ended by settled, 42.7 s wall, sim t_end 39.4)

```
t=   9.98 WARN  fault    fault injected: imu_silence start at t=10.0 s
t=  11.01 ERROR safety   watchdog: IMU stream silent for 1.0 s (to drive without the IMU, switch the IMU feature off; the rover then uses LiDAR / camera / command model)
t=  11.01 INFO  safety   safety: watchdog: IMU stream silent for 1.0 s (to drive without the IMU, switch the IMU feature off; the rover then uses LiDAR / camera / command model)
t=  11.01 WARN  mission  mission GOTO -> FAULT (watchdog: IMU stream silent for 1.0 s (to drive without the IMU, switch the IMU feature off; the rover then uses LiDAR / camera / command model))
t=  11.65 INFO  narrate  Fault: watchdog: IMU stream silent for 1.0 s (to drive without the IMU, switch the IMU feature off; the rover then uses LiDAR / camera / command model). Fix it, then pres
t=  17.98 INFO  fault    fault injected: imu_silence end at t=18.0 s
t=  18.05 INFO  safety   watchdog: every critical worker answers again (the mission stays in FAULT until Retry / Start)
```

Controller errors: [[11.008, 'safety', 'watchdog: IMU stream silent for 1.0 s (to drive without the IMU, switch the IMU feature off; the rover then uses LiDAR / camera / command model)'], [16.064, 'safety', 'watchdog: IMU stream silent for 6.1 s (to drive without the IMU, switch the IMU feature off; the rover then uses LiDAR / camera / command model)']]

### link_loss / competition  (final DONE, ended by settled, 46.3 s wall, sim t_end 63.2)

```
t=  21.95 WARN  fault    fault injected: link_loss start at t=22.0 s
t=  22.02 INFO  safety   safety: link lost
t=  24.96 INFO  fault    fault injected: link_loss end at t=25.0 s
t=  25.02 INFO  safety   safety: link back: waiting until it is stable
t=  27.07 INFO  recovery recovery: motor link stable again: resumed (1/5)
t=  39.94 INFO  mission  mission GOTO -> PAUSE
t=  40.96 INFO  mission  mission PAUSE -> DONE
```

### link_loss / debug  (final DONE, ended by settled, 42.2 s wall, sim t_end 61.2)

```
t=  21.95 WARN  fault    fault injected: link_loss start at t=22.0 s
t=  22.02 INFO  safety   safety: link lost
t=  24.96 INFO  fault    fault injected: link_loss end at t=25.0 s
t=  37.25 INFO  mission  mission GOTO -> PAUSE
t=  38.27 INFO  mission  mission PAUSE -> DONE
```

### tilt / competition  (final DONE, ended by settled, 56.6 s wall, sim t_end 72.4)

```
t=  21.95 WARN  fault    fault injected: tilt start (35 deg) at t=22.0 s
t=  22.02 INFO  safety   safety: tilt too large
t=  25.98 INFO  fault    fault injected: tilt end at t=26.0 s
t=  26.05 INFO  safety   safety: tilt: waiting for level
t=  29.06 WARN  recovery recovery: tilt #1 (level again: backing out the way it came); recovery 1/20
t=  29.06 INFO  mission  mission GOTO -> RECOVER
t=  34.56 INFO  mission  mission RECOVER -> GOTO
t=  49.86 INFO  mission  mission GOTO -> PAUSE
t=  50.88 INFO  mission  mission PAUSE -> DONE
```

### tilt / debug  (final DONE, ended by settled, 46.3 s wall, sim t_end 63.0)

```
t=  21.95 WARN  fault    fault injected: tilt start (35 deg) at t=22.0 s
t=  22.02 INFO  safety   safety: tilt too large
t=  25.98 INFO  fault    fault injected: tilt end at t=26.0 s
t=  38.53 INFO  mission  mission GOTO -> PAUSE
t=  39.55 INFO  mission  mission PAUSE -> DONE
```

### link_loss_early / competition  (final DONE, ended by settled, 66.9 s wall, sim t_end 95.0)

```
t=   9.98 WARN  fault    fault injected: link_loss start at t=10.0 s
t=  10.05 INFO  safety   safety: link lost
t=  12.99 INFO  fault    fault injected: link_loss end at t=13.1 s
t=  13.06 INFO  safety   safety: link back: waiting until it is stable
t=  15.10 INFO  recovery recovery: motor link stable again: resumed (1/5)
t=  24.83 WARN  recovery recovery: no_path #1 (no path); recovery 1/20
t=  24.83 INFO  mission  mission GOTO -> RECOVER
t=  31.94 INFO  mission  mission RECOVER -> GOTO
t=  72.64 INFO  mission  mission GOTO -> PAUSE
t=  73.66 INFO  mission  mission PAUSE -> DONE
```

### link_loss_early / debug  (final FAULT, ended by settled, 34.1 s wall, sim t_end 48.4)

```
t=   9.98 WARN  fault    fault injected: link_loss start at t=10.0 s
t=  10.05 INFO  safety   safety: link lost
t=  12.99 INFO  fault    fault injected: link_loss end at t=13.1 s
t=  24.83 WARN  mission  mission GOTO -> FAULT (no path around obstacle)
t=  25.47 INFO  narrate  Fault: no path around obstacle. Fix it, then press Retry (keeps the map and pose) or Start. Position: Obstacle zone (100 % sure).
```

### tilt_early / competition  (final DONE, ended by settled, 50.4 s wall, sim t_end 69.4)

```
t=   9.98 WARN  fault    fault injected: tilt start (35 deg) at t=10.0 s
t=  10.05 INFO  safety   safety: tilt too large
t=  13.95 INFO  fault    fault injected: tilt end at t=14.0 s
t=  14.02 INFO  safety   safety: tilt: waiting for level
t=  17.02 WARN  recovery recovery: tilt #1 (level again: backing out the way it came); recovery 1/20
t=  17.02 INFO  mission  mission GOTO -> RECOVER
t=  23.17 INFO  mission  mission RECOVER -> GOTO
t=  46.40 INFO  mission  mission GOTO -> PAUSE
t=  47.42 INFO  mission  mission PAUSE -> DONE
```

### tilt_early / debug  (final FAULT, ended by settled, 32.5 s wall, sim t_end 46.8)

```
t=   9.98 WARN  fault    fault injected: tilt start (35 deg) at t=10.0 s
t=  10.05 INFO  safety   safety: tilt too large
t=  13.95 INFO  fault    fault injected: tilt end at t=14.0 s
t=  24.83 WARN  mission  mission GOTO -> FAULT (no path around obstacle)
t=  25.47 INFO  narrate  Fault: no path around obstacle. Fix it, then press Retry (keeps the map and pose) or Start. Position: Obstacle zone (100 % sure).
```

### camera_blackout / competition  (final DONE, ended by settled, 38.2 s wall, sim t_end 58.6)

```
t=   9.98 WARN  fault    fault injected: camera_blackout start at t=10.0 s
t=  11.52 WARN  vision   watchdog: camera stalled: tags are treated as missing until it answers again
t=  15.94 INFO  fault    fault injected: camera_blackout end at t=16.0 s
t=  34.18 INFO  mission  mission GOTO -> PAUSE
t=  35.20 INFO  mission  mission PAUSE -> DONE
```

### camera_blackout / debug  (final DONE, ended by settled, 38.2 s wall, sim t_end 56.6)

```
t=   9.98 WARN  fault    fault injected: camera_blackout start at t=10.0 s
t=  11.52 WARN  vision   watchdog: camera stalled: tags are treated as missing until it answers again
t=  15.94 INFO  fault    fault injected: camera_blackout end at t=16.0 s
t=  34.18 INFO  mission  mission GOTO -> PAUSE
t=  35.20 INFO  mission  mission PAUSE -> DONE
```

### wrong_way_turn / competition  (final DONE, ended by settled, 40.2 s wall, sim t_end 60.7)

```
t=   0.00 INFO  mission  mission step 1/1: go to 1
t=   0.00 INFO  mission  mission start
t=   0.00 WARN  fault    fault injected: turn_overshoot start (x-1) at t=0.1 s
t=   0.06 INFO  mission  mission STOPPED -> GOTO
t=   0.64 WARN  recovery recovery: turn #1 (turn sign mismatch: the rover rotates the other way from the command. Check hardware.invert_turn / swap_sides / imu.yaw_); recovery 1/20
t=   0.64 INFO  mission  mission GOTO -> RECOVER
t=   2.82 WARN  recovery recovery: guarded recovery turn stopped (wrong_sign)
t=   2.82 WARN  recovery recovery: turn #2 (turn sign mismatch: the rover rotates the other way from the command. Check hardware.invert_turn / swap_sides / imu.yaw_); recovery 2/20
t=   4.99 INFO  fault    fault injected: turn_overshoot end at t=5.1 s
t=  10.37 WARN  recovery recovery: guarded recovery turn stopped (timeout)
t=  10.37 WARN  recovery recovery: turn #3 (turn sign mismatch: the rover rotates the other way from the command. Check hardware.invert_turn / swap_sides / imu.yaw_); recovery 3/20
t=  10.37 WARN  recovery recovery: skipping go to tag 1 (dump zone) for now (turn failed 3 times (turn sign mismatch: the rover rotates the other way from the command. Check hardware.invert_turn 
t=  10.37 WARN  recovery recovery: coming back to 1 skipped step(s)
t=  10.37 INFO  mission  mission RECOVER -> GOTO
t=  35.65 INFO  mission  mission GOTO -> PAUSE
t=  36.67 INFO  mission  mission PAUSE -> DONE
```

Controller errors: [[0.64, 'search', "turn sign mismatch: the rover rotates the other way from the command. Check hardware.invert_turn / swap_sides / imu.yaw_sign and run the 'Turn direction and size' self-test; a stalled or dragging whee"]]

### wrong_way_turn / debug  (final FAULT, ended by settled, 17.9 s wall, sim t_end 27.9)

```
t=   0.00 INFO  mission  mission step 1/1: go to 1
t=   0.00 INFO  mission  mission start
t=   0.00 WARN  fault    fault injected: turn_overshoot start (x-1) at t=0.1 s
t=   0.06 INFO  mission  mission STOPPED -> GOTO
t=   0.64 WARN  mission  mission GOTO -> FAULT (turn sign mismatch: the rover rotates the other way from the command. Check hardware.invert_turn / swap_sides / imu.yaw_sign and run the 'Turn dire
t=   1.28 INFO  narrate  Fault: turn sign mismatch: the rover rotates the other way from the command. Check hardware.invert_turn / swap_sides / imu.yaw_sign and run the 'Turn direction and size' 
t=   4.99 INFO  fault    fault injected: turn_overshoot end at t=5.1 s
```

Controller errors: [[0.64, 'search', "turn sign mismatch: the rover rotates the other way from the command. Check hardware.invert_turn / swap_sides / imu.yaw_sign and run the 'Turn direction and size' self-test; a stalled or dragging whee"]]

### blocked_standoff / competition  (final DONE, ended by settled, 95.8 s wall, sim t_end 130.6)

```
t=   0.00 INFO  mission  mission step 1/1: go to 2
t=   0.00 INFO  mission  mission start
t=   0.06 INFO  mission  mission STOPPED -> GOTO
t=  19.97 WARN  recovery recovery: no_path #1 (no path); recovery 1/20
t=  19.97 INFO  mission  mission GOTO -> RECOVER
t=  27.71 INFO  mission  mission RECOVER -> GOTO
t=  41.02 INFO  safety   safety: obstacle ahead (clearance 0.09 m)
t=  52.86 WARN  recovery recovery: no_path #2 (no path); recovery 2/20
t=  60.67 WARN  recovery recovery: no path: trying the stand-off at +30 deg around tag 2: 1.13 m out, +0.65 m lateral
t=  89.34 WARN  recovery recovery: no_path #3 (no path); recovery 3/20
t=  97.09 WARN  recovery recovery: no path: trying the stand-off at -30 deg around tag 2: 1.60 m out, -0.00 m lateral
t= 106.88 INFO  mission  mission GOTO -> PAUSE
t= 107.90 INFO  mission  mission PAUSE -> DONE
```

### blocked_standoff / debug  (final FAULT, ended by settled, 32.0 s wall, sim t_end 42.0)

```
t=   0.00 INFO  mission  mission step 1/1: go to 2
t=   0.00 INFO  mission  mission start
t=   0.06 INFO  mission  mission STOPPED -> GOTO
t=  19.97 WARN  mission  mission GOTO -> FAULT (no path around obstacle)
t=  20.61 INFO  narrate  Fault: no path around obstacle. Fix it, then press Retry (keeps the map and pose) or Start. Position: Obstacle zone (100 % sure).
```

### estop / competition  (final STOPPED, ended by settled, 23.9 s wall, sim t_end 34.0)

```
t=   9.98 WARN  fault    fault injected: estop pressed (must stay latched) at t=10.0 s
t=   9.98 WARN  safety   EMERGENCY STOP
t=  10.05 INFO  mission  mission GOTO -> STOPPED (stopped by operator)
```

### estop / debug  (final STOPPED, ended by settled, 23.4 s wall, sim t_end 33.0)

```
t=   9.98 WARN  fault    fault injected: estop pressed (must stay latched) at t=10.0 s
t=   9.98 WARN  safety   EMERGENCY STOP
t=  10.05 INFO  mission  mission GOTO -> STOPPED (stopped by operator)
```

### estop_then_clear / competition  (final STOPPED, ended by settled, 26.0 s wall, sim t_end 36.1)

```
t=   9.98 WARN  fault    fault injected: estop pressed (must stay latched) at t=10.0 s
t=   9.98 WARN  safety   EMERGENCY STOP
t=  10.05 INFO  mission  mission GOTO -> STOPPED (stopped by operator)
t=  14.98 INFO  fault    fault injected: estop operator presses Clear (the mission must still wait for Start) at t=15.0 s
t=  14.98 WARN  safety   emergency cleared
```

<!-- END GENERATED -->

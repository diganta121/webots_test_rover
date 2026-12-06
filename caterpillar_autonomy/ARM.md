# ARM: 4-DOF excavation arm, current sensing, overload handling (PLAN_v8 items 13, 14)

Status: written and tested against the simulator and a fake board only. Nothing here has moved a real servo. Every number in
`robot.yaml` `arm:` is a CALIBRATE placeholder.

## Switch on
`arm.enabled: true` (and stage 6, `features.mechanism`). Off (default): the legacy mechanism actions (ARM_DOWN / ARM_UP / DUMP) behave as before.
On: the mission's excavate step runs a scoop (`dig`) on the excavation machine, the dump step runs `dump`, "back from manual" runs `stow`.
`autonomy.mode: competition | debug` (read with default competition, `cfg["autonomy"]["mode"]`; the key is added by the lead's workstream).

## Files
| File | What |
|---|---|
| `autonomy/arm/kinematics.py` | chain from config, FK, analytic IK (yaw + planar 3-link + tool pitch, elbow / yaw branches), DLS fallback, limits, Cartesian line, servo us map |
| `autonomy/arm/excavate.py` | stepped state machine: approach, penetrate, drag, curl, lift, stow; dump; overload handling |
| `autonomy/arm/current.py` | CUR calibration, arm = total - left - right (low-passed), overload / rise / brown-out / stale detector |
| `autonomy/arm/protocol.py` | v2 line protocol encode / parse |
| `autonomy/arm/sim.py` | simulated arm: slew, soil resistance by depth and speed, rocks, 3 current sensors |
| `autonomy/arm/tool.py` | logic of the dashboard Arm tab (describe, FK, IK, jog rules) |
| `autonomy/web/arm.js`, tab "Arm" | canvas side + top views, jog sliders, click-to-IK, chain editor, current plot |
| `firmware/mechanism_esp32_v2/mechanism_esp32_v2.ino` | board firmware (compiles for esp32:esp32:esp32, core 3.3.10; never flashed) |
| `adapters/hardware.py` `MechanismEsp32` | JOINTS / SPEED / HOLD out, CUR / ARM / OVL / NACKJ in; `tests/fakes.py` `FakeMechV2Link` |

## Config (frame: x forward, y left, z up, metres, origin on the ground under the robot centre)
`arm.mount` (arm base on the robot), `arm.joint_order`, `arm.joints.<name>`: `axis` z|y, `link` [dx,dy,dz] after the joint rotation, `sign`, `zero_deg`,
`limit_lo_deg/hi_deg` (servo degrees), `channel`, `home_deg` (stow), servo map `servo_min/max_deg` -> `us_min/max`. Joint angle = sign x (servo - zero);
+y rotation tilts a forward link down. Tool pitch = sum of the y-axis joint angles (down positive). Analytic IK needs the layout
[z, y, y, y] with links along x (joint 0 may have an x/z offset); any other chain uses the numeric solver.
`arm.dig.*` the scoop, `arm.dump.*` the bin pose, `arm.overload.*` the correction policy, `arm.current.*` sensors and thresholds, `arm.sim.*` the soil.
Edit all of it in the Arm tab (saved through the normal setting path) or in the file.

## Board protocol v2 (host side `autonomy/arm/protocol.py`)
Unchanged: HELLO / PING / ACTION / ABORT / DONE / NACK. New: host `JOINTS,seq,a1..a5` (servo deg x10), `SPEED,seq,dps*10`, `HOLD,seq`, `RELAX,seq`;
board `ARM,jseq,state,a1..a5` (~20 Hz), `CUR,ts_ms,left_mA,right_mA,total_mA,mV` (50 Hz), `OVL,reason,mA`, `NACKJ,seq,code`. A seq not above the last is ignored.
Pins: servos GPIO 13,14,25,26,27; ADC1 current 34 (left), 35 (right), 36 (total), voltage 39. ADC1 only. The board stays LOCKED
(no servo attached, NACKJ LIMITS_NOT_CONFIRMED) until `LIMITS_CONFIRMED = true` is set in the sketch.

## Overload logic
Events: `level` (arm current over `overload_mA` for `overload_s`), `rise` (faster than `rise_mA_s` above `rise_min_mA`: a rock hit), `brownout`,
`stale` (no CUR while moving), `stall` (a joint lags the command by `tracking_tol_deg` for `stall_timeout_s`). Drive-driver current above
`drive_stall_mA` is only reported. Detection is ignored for `inrush_s` after a move starts.
* competition: hold, wait `overload.settle_s`, back off `backoff_m` along the path, replan from where the arm is, depth x `depth_factor`, speed x `speed_factor`;
  after `max_retries` the scoop is skipped (arm stowed, logged, mission continues). Lost current sensor: slow down and go on (board limit still applies).
  Unreachable dig point: pulled in by `reach_step_m` until reachable. A refused or timed-out task is logged and the mission continues.
* debug: hold and report (`done`, `ok=False`, fault text); the mission faults.
The rover does not drive during a scoop (the arm digs from the stand-off); the safety supervisor still sees every drive command.

## Tests
`python -m unittest tests.test_arm` (kinematics round trip, limits, unreachable, line continuity, CUR parsing, detector, competition vs debug,
rock spike, stall, fake-board adapter, mission cycle with a rock, dashboard logic).

## Needs the rover
Measure links, mount, zero / limits / signs per servo, us range; calibrate ZERO_MV / MV_PER_A of the three current sensors and the divider on GPIO39
(then use `arm.current.sensors` offsets); set the thresholds from real scoops; compile check and flash of the v2 sketch; dump pose; the soil model is made up.

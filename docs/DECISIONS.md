# Decisions (newest first)

Format: date - question - votes (seat: option, confidence) - result - undo - look again. How: `docs/agents/COUNCIL.md`.

## 2026-12-28 Tag checkpoints (owner, after watching the simulator demo)
- Before going to the dump zone, pass a point from which at least 3 of the 4 tags are seen (code: prefers 3, accepts 2, drives straight on if there is no such spot or no time).
- A soft recovery (look for the tags again) every few metres of travel and every 3 turns. Distances and the time cost are to be measured in the simulator.
- Why: with one tag in view the map and position were not put right; the error grows when turning and driving away from the tags.

## 2026-12-28 Map, setup modes, tag pairs (owner)
- **Map:** do not wipe it without need; when things are bad enough, wiping is fine as long as the job gets done. Changed surroundings with low position uncertainty:
  fuse and overwrite with the new readings.
- **Two setups, both with confirmation:** workshop (before the competition) and competition (at the arena). Reference pictures of tags, start area, excavation
  direction and dump spot, each skippable (skip switches the feature off). Force drive past errors.
- **Tags:** a tag error must never throw the bot away, also the error that changes with the place in the picture; tags still give orientation. A fourth tag:
  0+1 face excavation, 2+3 face dump; spacing inside a pair is precise, between the pairs it may be wrong.
- **Final bot:** 3 voltage + current sensors.

## 2026-12-26 Walls (owner)
Owner: "use walls". Rover, simulators and test bot use them by default. The rulebook forbids it for mapping, navigation and collision avoidance (autonomy rules 3 and 4;
the owner was told). `--no-walls` (or `CATERPILLAR_NO_WALLS=1`) = a run by the rules, nothing can switch the walls on again; `tools/no_wall_proof.py` proves that mode.

## 2026-12-25 - open, for the owner
- **Walls.** The rules forbid using them; `ekf.wall_fix` and `arena_edge.virtual_walls` do. Every Webots pass up to today had wall fixes available. No vote taken:
  a competition rule is not up for a vote. Next step: runs with clear walls and both switches off.

## 2026-12-25 - council: the next two steps
Question: agents have room for two steps while the owner is away from the rover. Plan by an Opus agent; its claims were checked in the code.
| Seat | First | Second | Confidence |
|---|---|---|---|
| Points | C crater entries | A | 60 % |
| Safety and rules | A | B as a switch | 70 % (veto: D moving the real arm, E waiting) |
| Reality | E wait for the real recordings | A | 60 % |

**Result:** A (dump heading, sand scored on the berm, 600 s clock): 3 of 3. Second place: no majority, so the safest one that can be undone: **B, position without walls, as a switch**.
C next. D waits for the owner's bench measurements. **Conditions on B:** the SafetySupervisor is not changed; a stop for what the depth camera sees stays; proven on `:acrylic`.
**Undo:** both are switches in `config/robot.yaml`. **Look again:** when the real recordings are analysed (drift above 0.3 m per dump moves B first).
**Open for the owner:** may the rover respect a boundary computed from its own position and the drawn arena size? Ask the judges.

## Taken by the owner
- 2026-12-26: **a dig may be up to 1.0 m off** (was 0.5 m), provided neither the rover nor its arm touches a wall or an obstacle and the rover enters no crater.
  Built as: `tools/arm_reach.py` checks the area the arm would sweep at every dig and dump from the true pose (the arm does not move in the simulator; assumed are the arm of
  `robot.yaml`, placeholders, as a rectangle on the ground from the body to `arm.dig.reach_x_m` / `arm.dump.x_m` with `zone_eval.arm_width_m` / `bucket_width_m`, AND the arm of the CAD model at the front right corner: a touch of either fails the run). Only with that check `zone_eval.accept_dig_m` is 1.0. The rover
  itself is still told 0.5 m (`dig_tol_told_m`). Every result line gives both verdicts; old runs: `tools/run_analysis/rescore.py`. Baseline 983a025, 36 runs with the SLOW one:
  4 pass by the new rule, 3 by the old; 3 runs newly fail the arm check (CAD arm over the east wall while digging northwards). **Undo:** `accept_dig_m: 0.5`. **Look again:** when the arm is measured.
- 2026-12-26: **what is useful in the simulator is not switched off on the real rover.** `ekf.redraw_stuck_s` 60 s, `ekf.tag_heading.drift_from_tags` and `lanes` (reversing up to 2 m on its own track) on in `profiles.hardware`. All UNVERIFIED on the rover, and nothing looks behind while the rear camera is off. Undo: one key each.
- 2026-12-25: **the real rover gets everything it needs on by default**, and everything goes to `main`. Switched on in `profiles.hardware`: `terrain.use.*` + `terrain.route`, `ekf.tag_heading`, `odometry.fuse.steer`
  + `vo.use_for_odometry`, `explorer.ladder.stand`, `safety.sweep`, the time bank; `memory.load_map` off. Our choice of "needed": what the good Webots runs used. Left off: `lanes` (no time saved), `rockmap`, `jam` (bad in
  Webots), rear camera (not measured), arm (limits not confirmed), speed stays 0.15 m/s (it drove 2.3 x too fast). Replaces "off on the rover until Webots proves it". All UNVERIFIED on the rover. Undo: one key each.
- 2026-12-25: **the 3D floor map may only hold what the rover measured itself in this run**; no map of an earlier run, no arena file knowledge. In TODO, not finished.
- 2026-12-25: all work paused; goes on in Ubuntu. Rover facts (motors rewired, camera 60 cm / 20 deg down, dig one minute): `HANDOVER.md`.
- 2026-12-25: a cost map of the ways already travelled (safe, preferred, faster), and **reversing up to 1 - 2 m, only within that region** (`lanes.*`). Built as: the whole tail must stay on the
  rover's own fresh track by odometry; anything seen behind, the tilt stop and E-STOP still stop it. (Was off on the real rover by our caution until 2026-12-26.)
- 2026-12-25: the target is **3 full cycles in 10 minutes** (replaces 4 cycles in 1800 s); keep tuning until it works. Runs over 600 s are failures.
- 2026-12-25: Nav2 (Smac 2D + Regulated Pure Pursuit) on the 3D floor map is the default; 1-3 simulators at a time instead of one.
- 2026-12-14: no LiDAR in the explorer setup; lost = spin and look for a marker; failed targets are queued again, never given up; no blind reverse.
- 2026-12-28 (owner), testbot only: the cable behind is ignored by the LiDAR (173 deg +-4, to 0.2 m; real things in that wedge are not seen) and it stops farther from things (`stop_distance_table` 0.12 m at any speed). UNVERIFIED on the bot.
- 2026-12-28 (owner), testbot only: it turns only at high PWM, so the motors are pulsed (0.08 s on, 0.12 s off, `hardware.pulse_on_s` / `pulse_off_s`) instead of lowering pwm_min. UNVERIFIED on the bot.
- 2026-12-28 (owner), testbot only: at the start it moves off a wall (LiDAR, straight, supervisor unchanged), turns 380 deg whatever it has seen, maps the start, reverses up to 0.45 m towards a target behind, and goes to another spot (at most 3) instead of faulting on too few tags. This lets it drive before the position is known (LiDAR only; not for tags that contradict the file). Pulse length, then PWM, follow the turn rate the IMU measures. UNVERIFIED on the bot; wall clearance by LiDAR is not for a `--no-walls` run.
- 2026-12-28 (owner), testbot only: `start_fix.max_yaw_deg` 10 -> 25 (tag facing angles too noisy); distance limits stay 5 cm.
- 2026-12-28 (owner), testbot only: motors over Wi-Fi (TCP 8888, 10 lines/s), sensor board back on USB; speed cap 0.12 -> 0.08 m/s with a dashboard slider, pulse pause 0.3 s.
- 2026-12-28 (owner asked for Wi-Fi): `motor_esp32_test` now applies the 300 ms host timeout it declared and never used (motors kept the last command). Command lines unchanged; `WIFI,` / `NET?` added.
- 2026-12-28 (owner approved plan): the start position comes from tags in the same picture, and the start survey stops turning once two are in view (the start map then covers less).
- 2026-12-28 (owner): on hardware nothing is simulated in place of a broken device.
- 2027-01-01 (owner): tilt escape approved: `recovery.tilt_stuck_s: 8.0` stays on (reverse only, after the tilt stop has held 8 s). UNVERIFIED on sand.
- 2027-01-01 (owner): arm board reconnect mid-run: reconnect, send the arm to fold, do not extend it again in that run. Servo arm, no homing.
- 2027-01-01 (owner): LiDAR lost mid-run with the depth camera working: continue, more cautiously (`safety.lidar_lost_v_mps` 0.10, `lidar_lost_w_rad_s` 0.35, no reverse except retracing). Explorer mode (not used by the final bot) still stands still. UNVERIFIED on the bot.
- 2027-01-01 (owner): final bot: RPLIDAR A2M12; BNO086 on the Jetson I2C pins.
- 2027-01-01 (owner): `safety.py` approved as it is; the hash in `tests/test_native.py` is updated and ignores line endings.
- 2027-01-01 (owner): no decision-tree rewrite before the competition; NO_WALLS appendix cut at handover; LiDAR map not made slope-aware; no firmware rock stop in manual; telemetry setting unchanged; no licence, version 0.1; stay with pip.
- 2027-01-02 (owner), final bot: the wheel encoders are not used (hand turns showed no counts; `final.features.encoders: false` in user_overrides). Position then rests on visual odometry, IMU, LiDAR matching and tags. UNVERIFIED.

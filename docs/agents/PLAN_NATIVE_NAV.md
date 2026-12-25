# Plan: our own driver on the 3D floor map (GOAL items 3 and 4). For review, no code changed yet

**Target.** One floor map, one route, two drivers. `terrain/route.py` (own process) stays the only planner; its cost, marks and bad-ground memory serve both.
`ExternalDrive` (explorer.py) becomes the one place that decides whose velocity counts: `nav2`, `native` or `ladder`. Native = a better path follower on that
route. A fault of Nav2 (abort, silence, crash) changes the driver in the same tick; a fault of the ground (our safety stops, too steep, standing) starts the
ladder, whoever drives. `SafetySupervisor.filter` stays last and is not touched. The old A* / AVOID / ESCAPE code stays as last resort when there is no floor map.

## Accepted, with these corrections (coordinator, 2026-12-26). They win over the text below
- **Order:** S1 a native leg always follows the route; S2 switch in the core with the body check, back to Nav2 at the NEXT leg; S3 ROS side (health, respawn, kill test); S4 take-back in mid-leg. Report, then Webots. S5 = steps 5 + 6.
  The new follower of step 4 (beyond the body check) and step 7 wait for native Webots runs. Step 8 and every slope cost in `fastpath.py` / classes belong to the bad-ground agent.
- **Abort:** sweep the body outline, tail too, along the route on the live classes: free = native, hit = ladder. (Truth: rock or lethal ground 0.5 m ahead at 38 of 73 abort places on medium, 10 of 37 on easy3.) Silence counts after 2 s, not 1.
- **Late Nav2 commands:** the slot is emptied at every switch and cancel; after that only commands count that arrive after the CURRENT send was accepted. Health times run on the simulator-speed clock.
- **A native leg with a fresh route:** only the ladder reacts to a block, the old AVOID / ESCAPE stays out. The recheck keeps cells that became occupied after the route was made. Pure `--nav native` stays exactly as it is (the reference).
- **S5 memory** replaces `_tilt_keepout`: like STEEP (centre only), not reopened by level "steep", never on start, dig or dump area, very dear instead of closed at the last level; a disc under the rover still leaves a way out.
- **S5 back-out:** the predicted 22 deg counts, from 18 deg real tilt; it leaves reverse budget for the escape at 25 deg; none while slip is reported at high roll.
- `native_fallback` stays the switch, on in the scorer, which reports seconds per driver and the number of switches. `safety.py` as in 983a025, tested.

## What I found (36 runs of 983a025; tilt from 0.26 s samples; kinsim = kinematic simulator, no real slip)
| Finding | Evidence |
|---|---|
| Aborts are the big loss, on easy3 and medium | 759 aborts: easy 13, easy2 12, easy3 268, medium 466. First abort until 0.5 m further: 72, 104, 1480, 2926 s in all (9 runs each), median 10-21 s. Ladder time 48, 81, 889, 1169 s |
| Most are "collision ahead", at the same place | 603 "patience exceeded", 21 "no progress". 632 of 734 on easy3 / medium within 0.35 m of the abort before. Nav2's local costmap adds raw depth and `/hazards` to our map; the layer is searched by another agent. Our safety's silence there proves nothing: Nav2 was commanding 0 |
| Real silence is rare here | 4 events; 1 `velocity_smoother` died. A crash was never tested |
| A dead Nav2 is not noticed | `NavWatch` ignores a missing answer (stays "active"); "not active" makes `drive()` stand for good with no failure and no fallback |
| Native fallback comes late, then holds the leg | on easy3 / medium the ladder gave the leg back after 22 s on average (42 of 92 bursts of aborts); `_native_leg` lasts until the next `begin()` |
| Native never drove in these runs | scorer sets `native_fallback` false. The 18 "native planner" lines of medium 2 come from `_tilt_keepout`: the rover was held above 25 deg, and the next `begin()` cancelled it. So neither proof for nor against |
| Older native runs are bad but old | easy3 1, 2026-12-24, before route and ladder: 4 of 8 digs, 12 entries into lethal ground, still 668 s; with `blind_to_grid` off: 1240 s still |
| Native alone CAN drive a zone mission in kinsim | `zone_batch` + `cac.json`, layout 1, no rock contact in any: easy2 3 trips in 475 s, easy3 3 in 454 s, medium 2 3 in 528 s (a dig 0.58 m off); medium 1 twice: 3 in 574 s, and 2 in 600 s with 2 entries into lethal ground. So runs do not repeat unless `runtime.deterministic` is true. No Webots native zone run found |
| What native uses of the 3D map | route only when "better" than straight (else straight, 54-65 s of about 210 s) and more than 1 m away; lethal cells as a grid layer |
| What it ignores | start heading and ladder marks of the route (only `brain_node` sets `route.yaw`, `route.marks`); speed class ahead, slope, tilt, tail; it rejects the route through old grid cells the planner had cleared (`_path_hits_lethal`), then A* drives (19-22 s) |
| Stop at 25 deg comes too late | 6 stops above 25 deg, all medium; two never ended (373 and 318 s), the others 5-46 s. A plain 22 deg trigger comes 0-0.26 s before 25 in 2 of 5 episodes. With 0.5 s look-ahead it comes at least 0.77 s before in all 5, at the price of 17 alarms on medium and 5 on easy3 (9 runs each). Medium 1: already backing at 23 deg ROLL it slid over 25 |

## Switching (interface to Nav2)
- **One owner.** `ext.owner`. `/cmd_vel` lands in a shadow slot; `drive()` returns it only while the owner is `nav2`. So a late Nav2 command cannot move the rover, whatever Nav2 does.
- **Nav2 -> native, same tick:** abort or rejection; no velocity for `silent_s` 1.0 s after the goal was accepted (3 s before acceptance); not active; no lifecycle answer for 5 s.
  The Nav2 action is cancelled at once but NOT waited for (a dead server needs 3 s; the owner gate already makes it harmless). An abort alone makes no mark and no ladder rung.
- **Native -> Nav2, also mid-leg:** native has driven at least `native_min_s` 5 s and 0.5 m from the fault; Nav2 active for 3 s; slot empty; no ladder; tilt below 12 deg; fresh route from here.
  Then the route is sent and Nav2 runs in the shadow while native keeps driving. 1.0 s of steady non-zero velocities without abort = Nav2 owns. An abort in the shadow costs nothing.
- **No flipping:** a Nav2 fault within 30 s of a take-back doubles `native_min_s` (5, 10, 20, 40 s); after 3 on one leg native keeps the leg.
- **State handed over:** the goal, the route and its arc position, ladder spots and marks, spin guard. The owner survives `begin()`. Speed: the safety ramps go on from the last command, so no jump.
- Every switch: one log line (why, seconds with the old driver), `explorer.status`, dashboard. No new Behaviour node: both drive in `MAP`.

## Steps, in order (each its own commit, off-switch in `robot.yaml`, on in `profiles.hardware`, UNVERIFIED)
1. **Native always follows the route.** `core._route_update` sets yaw and marks (moved out of `brain_node`); a native leg takes every fresh route, also when straight is about equal and in the last metre;
   recheck only against the classes the route used. *Files:* core.py, navigator.py, brain_node.py. *Test:* level course where straight = route: the follower holds the path (today: straight line); a cell cleared by the
   floor map does not reject the route; `route.yaw` set without ROS. *Proof:* kinsim with `deterministic: true`, easy2, easy3, medium x 3 layouts, no worse than today. *Risk:* low; it only touches native legs.
2. **The switch in the core.** `ExternalDrive` owner, shadow slot, times above; `NavWatch` counts missing answers; `drive()` no longer stands when Nav2 is away; ladder only for ground faults; `_native_leg` goes.
   Pure `--nav native` gets the same object with Nav2 "never there", so ladder and back-out are the same in every mode. *Files:* explorer.py, navigator.py, core.py, recovery.py (`_tilt_keepout`), fsm_spec.py texts.
   *Tests:* abort -> native velocity in the same tick; no answer for 5 s -> native; late `/cmd_vel` ignored; take-back in mid-leg; alternating faults: at most 4 switches a minute; whole core in kinsim with the
   played Nav2 of `test_ladder.WholeCoreTests` that aborts, goes silent and dies: leg DONE, standing under 2 s. *Risk:* medium: native drives on where Nav2 refused, perhaps rightly. Hence step 4's body check before any Webots verdict on medium.
3. **ROS side.** `brain_node`: cancel without waiting, shadow send, health from lifecycle answer + action server + command age; `respawn` for the Nav2 nodes in `explorer.launch.py`, else a killed node never returns.
   *Test:* `test_smoke.TestExplorerActions`: never two actions in flight, take-back only from an empty slot. *Proof (Webots):* easy2 layout 2 x 3: SIGSTOP, then SIGKILL of the `controller_server` this run started, in
   mid-leg: standing under 2 s, trip goes on, Nav2 takes back. Then easy3 1 and 2 x 3 with fallback on. *Risk:* a respawned node needs the lifecycle manager's reset + startup, about 10-40 s; native drives meanwhile.
4. **A better follower.** `terrain/follow.py`, pure: monotonic projection on the route; look-ahead 0.3-0.6 m by speed; v = smallest of limit, class cap ahead (brakes BEFORE rough ground), curvature, goal braking; turn on the spot from 45 deg
   (out at 23), but on more than 8 deg tilt an arc of at least 0.5 m radius. **Body and tail:** the real 0.50 x 0.51 m outline moved 1 s along the command over seen rock / crater cells; a hit = shorter look-ahead, then the other turning side,
   then slower, then ladder. More than 0.3 m off the route = replan at once. *Tests:* cross-track under 0.10 m on an S-curve with slip; slows before the class edge; tail beside a rock: turns the other way; no pivot at 10 deg. *Proof:* kinsim, then
   Webots `--nav native` easy2 1, easy3 1 x 3 (first native zone runs ever): 3 trips, no contact, at most 10 % slower than Nav2. *Risk:* medium; the old follower stays as switch.
5. **Back out before grip is lost.** While driving forward: tilt + 0.5 s x tilt rate >= 22 deg = ground fault "too steep": stop, first rung = back out on the own fresh track (`lanes.back_m`, at most 2 m), straight. No reverse where the
   track is shorter than 0.15 m. Roll counts like pitch. *Files:* imu_motion.py (rate), recovery.py (`Env`), ladder.py, explorer.py. *Tests:* the tilt series of medium 1 / 2 / 3 replayed: reverse asked at least 0.7 s before 25; 21 deg steady: no alarm;
   no track: no reverse. *Proof:* medium 1, 2, 3 x 3: no stop at 25 deg longer than 20 s. *Risk:* false alarms at crests; reversing on a side slope can still slide (medium 1), so step 6 matters more than this one.
6. **Bad ground is remembered, slopes and rocks cost more.** A "too steep" spot (or one where a whole ladder round failed) becomes a disc (r 0.35 m, ahead for pitch, under the rover for roll) that is closed for this run, also for the
   last-resort levels and also on the own track; only the start may lie in it. Route cost grows with slope from 8 deg, `clearance_m` 0.35 -> 0.45. If nothing else is left: "partial", never the same spot. *Files:* route.py, fastpath.py, core.py.
   *Tests:* gentle detour of 1.5 x taken instead of a 17 deg side slope; second plan never crosses the disc; disc between rover and only way -> partial, no exception. *Proof:* kinsim 3 layouts x easy, easy3, medium with old / new
   costs, then easy 1 and medium 2 x 3. *Risk:* it changes Nav2's routes too: longer ways on easy. Out if easy gets slower by more than 5 %.
7. **Crossing at an angle, only at route level "steep".** Same slope split over both axes: 22 deg straight = about 16 / 16 deg at 45 deg. The way over steep cells is re-laid as a slanted line with its heading set before the slope. First measure
   straight up, 45 deg and along the slope at 18 and 21 deg in Webots (slip, tilt, slide); build only if 45 deg wins. *Test:* plane of 20 deg: planned max axis tilt under 15. *Risk:* small gain: safety already stops for any slope above 22.
8. **Speed, optional, after 1-6.** Rough cap (0.6 x) acts about 108 s per easy3 run. `lanes.max_tilt_deg` 8 equals `rough_slope_deg` 8, so slopes never become lanes: try 12. *Proof:* kinsim, easy3 x 3.

**Medium 2, where fallback must help:** at t 230 it drove along the side with 18 deg roll for 4 s before 25. A driver switch alone would not have saved it. Step 6 keeps the route off, step 5 backs out 1.8 s earlier. After 25 deg nothing here helps.

## Safety stays last
Same call, same limits, no new exception, no change in `safety.py`. The 2 m reverse, tilt stop, E-STOP, CH5 and the tilt escape stay as they are. Native and shadow only produce wishes. A test compares `safety.py` with 983a025.

## Left out on purpose
New planners or an MPC; reversing as a way of driving; Nav2 parameters and its costmap layers (other agent); RTAB-Map fallback (needs the position agent first); gyro drift while stuck; deleting A* / ESCAPE; recovery above 25 deg.

## Conflicts
`brain_node.py`, `core.py`, `explorer.launch.py`, `params.py`, `zone_eval.py` are being edited in `work/speed` (clocks): rebase steps 1-3 on it and use its `self.now()`. `zone_eval.py`: I need `native_fallback` true and "seconds per driver"
from its owner. `imu.py` (`work/heading`): I touch only `imu_motion.py`. Position filter: a jump clears `route.trail`; the bad-ground discs must move or go too. The local-costmap agent may cut the aborts: good, but re-measure before judging step 2.

## Open questions (my answer first)
1. Abort = switch at once, without a ladder rung? **Yes**: the ladder needed about 22 s and mostly ended at the same spot; our safety and the ladder still catch real ground.
2. Look-ahead on the 22 deg back-out, so it may start at a real 19-21 deg on a steep climb? **Yes**, else 2 of 5 cases leave no time. The owner said 22-23, so please confirm.
3. Remembered bad ground a real "closed" for the run? **Yes**, but only from tilt or a full failed round, never from an abort.
4. Which driver is default? **Nav2** for now; decide after step 4 with 3 layouts x 3 native runs beside Nav2's.
5. Attempts: steps 1-3 first and merged alone (GOAL 3); 5 and 6 together (GOAL 4); 7 and 8 only with time left.

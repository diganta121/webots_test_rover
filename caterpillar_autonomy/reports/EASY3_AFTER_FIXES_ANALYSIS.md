# easy3:9x5 seed 1, Explorer, after the 12-24 code fixes: log analysis (read-only, one seed)

Data: `logs/eval/z_easy3_after_1224/{runs.jsonl, zeval_0gm788ja/{rows.jsonl, ros.log, rover_overrides.json}}`, before = `logs/eval/z_easy3_1224/`, `EASY3_RUN_ANALYSIS_2026-12-24.md` (same folder).
Times = SIM seconds (rows.jsonl). Wall-time ros.log lines were mapped to sim time through the 1 Hz ALIGN truth poses. Footprint 0.47 x 0.51 (as the scorer), truth layers regenerated with `zone_eval.make_run`.
`ros.log` has no brain safety events: "who drove" comes from rows (`state`, `nav`, `lim`, `cmd`) and Nav2 lines. Inferred points are marked (inf).

## Who drives (both runs): `native_fallback: false` in rover_overrides
nav `MAP` = `Navigator._external`: Nav2 drives, our SafetySupervisor filters last. `RECOVER/NO_PATH` = the explorer gave up on a leg (3 fails), our mission pivots / backs off. Our own A* never drives a leg in this eval.

## (1) Wall touch and lethal entries (6 lethal entries = 6 contacts with ROCK cells; the truth lethal layer holds only the 8 rocks, reason "step")
| t (s) | where (x, y, yaw) | state/nav | command | what |
|---|---|---|---|---|
| 148.8-171 | (5.06, 4.70, -74..-84) | GOTO/MAP then RECOVER/NO_PATH | v 0, w -1.2 / +1.0 | WALL, clearance 0.000 to -0.003 m. Nav2 pinned at the top wall; planner "failed to plan from (5.03,4.74)" 8x; ros.log shows Nav2 `spin` and `backup` recoveries at 149-163. The spin (w 1.2) swings the corner into the wall. Safety said "obstacle ahead" (v 0) but does not stop a pivot. |
| 304.5 | (4.25, 1.14, 26) | RECOVER/MAP | v 0, w -0.48 | lethal + rock 1 (4.61, 0.93): our recovery pivot, rock 0.0 m to the corner |
| 333.6, 335.3 | (4.81, 1.27, -152) | GOTO/MAP | v 0.24-0.27, w -0.9, lim empty | lethal x2 + rock 1 again: Nav2 steers over the rock, safety silent |
| 999.8 | (5.03, 1.08, 160) | GOTO/MAP | v 0 w -0.7, lim "obstacle ahead" | lethal at the moment safety held (already in contact; the arc before it was driven) |
| 1258 | (5.13, 2.63, -9) | GOTO/MAP | v 0.33, lim empty | lethal, rock 5 (4.84, 2.33): Nav2 at full speed, 13 plan failures to the dig point in 1258-1273 |
| 1501 | (4.88, 3.77, -116) | GOTO/MAP | v 0.30, w 1.0 | lethal + rock 0.012 m, Nav2 turning at speed |
| 1561-1619 | (4.6-4.8, 4.67-4.73) | RECOVER/NO_PATH | back-off v -0.10, pivots w +-0.48 | WALL x9 (-0.000 to -0.006): our recover pivots at 0.27 m from the wall; "obstacle behind" held at 1561 only |
| 1657 | (2.67, 3.67) | GOTO/MAP | v 0.04 | rock 2 (2.26, 3.65) 0.02 m |
So: 4 of 6 lethal entries were Nav2 driving (v 0.24-0.33, no safety limit, rock not in the stop corridor); 1 was our RECOVER pivot; 1 at a safety hold. The wall contacts are 1-6 mm corner scrapes during pivots (spin recovery, then our RECOVER pivots) at y 4.67-4.74, i.e. inside the wall inflation band; no safety path acted on them (a pivot is not an "ahead" case). Nav2 did not drive straight into the wall; its spin did, and our NO_PATH pivots repeated it.

## (2) Why cycles failed and what RECOVER was
- Cycle 1 (0-220, no dig): sat 88-171 s at (5.0, 4.5-4.7) between the top wall and rock 8 (5.58, 4.13): corridor under the 0.63 m inflation is closed (inf); "obstacle ahead" 105 s; planner fails to the dig point (t 33) and to the dump point; zone why "excavation point is blocked (no_path failed 2 times)". 17 s NO_PATH.
- Cycle 2 (220-409, no dig): GOTO 223-291 to (4.1, 0.9) "obstacle ahead", rock 1 (4.61, 0.93) + hill x 4.1-5.1 block; plan fails t 283/352/395; zone why "not getting closer ... 60 s (3.8 m away at best)" (far-stall rule, `zone_run.py`).
- Cycles 3 and 4 dug (483/489 and 1292/1310): the outbound 1.0,1.8 -> 8.3,3.0 took 74 s and 130 s at v 0.3; the failure is the RETURN: 680 s (c3) and 405 s (c4) vs 7.4 m shortest, 19 plan failures towards (1.0, 1.8) from x 5-7.
- RECOVER 380 s = NO_PATH 246 s (c1 17, c2 6, c3 131, c4 91) + MAP 123 s + TURN_FAULT 7 s + dwell 4 s. Episodes (sim s): 622-636, 804-832, 960-991 (c3, at x 6.4-7.1, y 0.6-3.8); 1560-1631 (c4, at the top wall x 4.8). "obstacle ahead" holds 561 s of the 1721 s (c3 241, c4 196, c1 105).
- Pose is not the cause: pos_err_max 1.18 m once (ALIGN max 1.07), mean 0.22; digs/dumps pose_err 0.03-0.09 m. Dig errors 0.16-0.43 m are stand-off.

## (3) Better or worse than z_easy3_1224? (one seed: indicative only)
| | before | after |
|---|---|---|
| state / time | DONE 1172 s | DONE 1721 s (+47 %) |
| digs of 8 | 2 (1 cycle) | 4 (2 cycles) better |
| lethal / wall / rock | 2 / 0.004 clear / touched | 6 / touched / touched worse |
| RECOVER, obstacle-ahead hold | 289 s, 422 s | 380 s, 561 s (share 25 -> 22 %, 36 -> 33 %: same) |
| dist odo error | 7.6 % | 10.3 % |
| found rocks / false craters | 0 / 0 | 1 / 5 false craters at (1.7-2.9, 3-4.9) |
The 4 fixes act on OUR grid / A* / STVL (`stvl.enabled: false` default) / terrain layer and `spin_unmeasured_gain` (stage 1); with `native_fallback: false` and Nav2 on the RTAB-Map grid none of them is on the driving path (inf from `navigator._external`, `config`). The difference to the earlier run is therefore not attributable to them: more digs = a straighter outbound luck in cycles 3/4; more contacts = more time and distance. 5 false craters (terrain shadow?) are new and unexplained. Verdict: neutral to unproven, not an improvement.

## Ranked causes
1. Nav2 / RTAB-Map grid cannot route the return through the rock band x 4-6 and closes the top wall corridor; with `native_fallback: false` the leg dies in NO_PATH (high).
2. Nav2 drives at 0.3 m/s over rocks that are 1-3 depth pixels (stride 4) and not in our stop corridor (high for the symptom, medium for the cause).
3. Recovery pivots (Nav2 spin, our NO_PATH pivots) near the wall (high).
4. Far-stall rule 60 s ends legs that were merely slow (medium).

## Minimal config-first fixes (not implemented)
- `explorer.native_fallback: true` in the eval, as the rover runs it; re-run the same seed to test the A* fixes at all.
- `explorer.inflation_margin_m` 0.25 -> 0.15 and `max_fails` 3 -> 5; `depth.stride` 4 -> 2 in `profiles.webots.depth`.
- Pivots near a wall: raise the pivot-veto radius (`safety.margin_m`) or turn off Nav2 spin in the behavior_server list.
- Log the brain's `status.limit` / command source per second to ros.log; score rocks from the RTAB grid.

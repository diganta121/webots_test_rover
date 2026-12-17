# Navigation robustness plan (2026-12-16, branch `nav/realsense-explorer`)

Owner priorities: **robustness first** (a run must never end in FAULT), speed (4 cycles in 1800 s) second.
Binding directive (2026-12-16): **never give up and never reverse blind when lost / uncertain** (obstacles or walls may be behind). Only drive forward where obstacles can be seen.

## Holes found
1. Blind reverse deadlock with no LiDAR (`avoid_backoff_needs_known` never true) -> NO_PATH -> FAULT (medium seeds 5, 6).
2. Recovery budget spent -> FAULT; repeated `skip_target` -> FAULT.
3. Lost behaviour is one rescan lap only; far zones have no tags.
4. Dither detector misses pivot see-saw (only linear v flips).
5. Link loss counted from sim / WSL stream stalls (`max_link_resumes`).
6. Tilt keep-out never expires (`hits = 1000`).
7. `terrain/planner.plan` has no production caller.
8. Arm failures do not fail a cycle.
9. RTAB-Map drift up to 2.86 m vs 0.5 m dig tolerance.
10. Unverified claims and hard-coded literals in navigator.py.

## Phases
- **Phase 1 (done in code, tests pass except as noted):** renewable recovery budget (`autonomy.max_renewals`), link blips under `autonomy.link_blip_s` not counted, blind reverse off by default (`lidar.avoid_backoff_blind_m: 0.0`), reverse allowed only over floor seen free (`rear_known_free`) or the rover's own driven trail (`rear_on_trail`, `autonomy.trail_tol_m`), `_back` drives forward instead when the rear is unknown, failed targets re-queued (`autonomy.give_up_target: false`), never a FAULT from `skip_target`.
- **Phase 2 (done in code, 2026-12-16):** the rescan (lost / not found) runs up to `autonomy.rescan_rounds` laps; between laps with no tag it turns toward the nearest marker stand-off and drives FORWARD `autonomy.rescan_explore_m` (stops at a tag or an obstacle ahead, never reverses, ends with resume, never a fault). Left / right flips of the commanded turn rate while nearly stopped (`autonomy.dither_min_w`) count as dither flips. Tilt keep-outs expire after `autonomy.tilt_keepout_ttl_s` (moved here from phase 3). Tests `tests/test_recovery_phase2.py`. Still open: breadcrumb retrace / RTAB-Map pose fallback; the zone mission already drives waypoints with no tag search (`mission.zone_plan`).
- **Phase 3 (open):** profile stand-still time, wire `terrain.planner.plan`, literals to config, per-cycle deadline.
  - Profile 2026-12-16 (easy RX4 seed 2, 825 s of a run killed for low RAM): driving 41 %, pivots 21 %, RECOVER/NO_PATH 26 %, stopped by "reverse limit" 90 s and "obstacle ahead" 70 s. Cycles take 200-300 s when nothing goes wrong, so lost time is the target, not top speed.
  - Done: a back-off held by the reverse limit gives up after `autonomy.reverse_veto_s` and drives forward (`tests/test_recovery_phase2.py::ReverseLimitTests`); Nav2 `explorer.inflation_margin_m` 0.25 (unverified). Next: re-run easy, then the pivots (171 s).

## Consequence of the no-reverse rule
Blocked-stand-off scenario takes ~360 s (was 90 s with blind back-off) but reaches DONE with 1-3 `no_path` recoveries. In debug mode the same scenario now also reaches DONE with no recovery engaged. **DONE is not proof of a pass**: check `recovery.total` and the run log.

## Self-test (subproblems)
- Skipping one calibration no longer stops the rest (`tests/test_selftest_skip.py`).
- Resume of an interrupted full run; refusal feedback in the auto / full run (dashboard + `web/app.js`).
- Open: further time reduction; IMU mount estimator is 10.13 deg off vs the 8 deg limit (do not relax the limit); optional UI resume button.

## LiDAR caveat
The LiDAR sees about 270 deg (front and left, blind behind). Use it for loop closure only; the navigator must not rely on it (owner directive 1).

## Online findings
Nav2 recovery behaviours (spin, back up, clear costmap, wait) are bounded and escalate; WPI / UNH LunaCats / NASA IPEx / NASA SRC2 (arXiv 2109.09620) use waypoint-based autonomy with stuck detection and retries. No RTAB-Map lost-recovery source was found.

## Verification
`python -m unittest tests.test_recovery tests.test_safety_reverse tests.test_livelock tests.test_fsm tests.test_zone_mission tests.test_explorer tests.test_fault_wrap tests.test_blind_backoff tests.test_recovery_budget tests.test_selftest_skip`; then (owner 2026-12-16: easy only, no medium / hard) visible Webots: `python tools/terrain_eval.py --webots --show --worlds easy --configs RX4 --seeds 1 --cycles 4 --zones tools/zones_v7_terrain.json --out logs/eval/nav_robust`.

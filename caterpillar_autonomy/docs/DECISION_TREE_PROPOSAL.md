# Decision tree for the autonomy: PROPOSAL ONLY (nothing implemented, owner decides)

Why: the navigator has about 20 nodes (`fsm_spec.py`) and the mission 10+; recoveries (RECOVER, AVOID, ESCAPE, SEARCH_*) overlap, which produced the livelocks in `FINDINGS_FUZZ.md` (AVOID <-> MAP at a wall) and in the 2026-12-24 fuzz (`gen 3` case 1; a 765 deg pivot in MOVE_TURN). The owner directives are simple: never give up a target, never reverse blind, when lost spin and find a marker, finish in 1800 s.

Proposal: ask the same five questions in the same order every control cycle, and let each answer pick ONE behaviour. The existing states stay as the behaviours; only the choice between them moves into one ordered table (written in `fsm_spec.py`, so the Behaviour tab and `test_fsm` keep working).

1. **Safe?** E-STOP, manual (CH5), lost critical sensor, tilt: stop (safety supervisor, unchanged, always last).
2. **Where am I?** pose std small or a tag seen lately: continue. Else "pose doubtful": forward-only pivot to find a marker (cap `search.spin_cap_deg`), then re-check.
3. **What is the target?** the current step's target; a failed target is re-queued, never dropped.
4. **Is the way clear?** clear: approach. Blocked ahead: replan around it; blocked and nothing known behind: pivot (never reverse blind). No path: widen the search spot, not give up.
5. **Is time left?** under the limit the mission runs the step plan; near the limit it skips only optional steps.

Cost / risk: a rewrite of `Navigator.step` ordering is large; every recovery loop already fixed would have to be re-proved (`tests/test_fsm`, `test_livelock`, `test_recovery`, fuzz). Suggest doing it only after the RX comparison (`reports/EXPLORER_COMPARISON.md`) is complete, behind a config switch, default off.

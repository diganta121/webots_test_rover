# Explorer comparison (D0 / D3 current code vs RX explorer configs), from the logged runs

Status 2026-12-24: **PARTIAL.** Compiled from the results already recorded in `EXPLORER.md` (Webots R2025a, `tools/terrain_eval.py`, truth scoring). The full same-scenario matrix (11 scenarios x D0 / D3 / RX / RX2, run alone, one at a time) was never finished: the earlier RX pass ran at the same time as the baseline and is NOT fair (RX needs a live clock, the baseline runs lockstep). No new Webots run was made on 2026-12-24 (free RAM below 4 GB, owner away). Earlier easy3 runs before the brain-world fix are INVALID.

| Scenario | Config | Result | Note |
|---|---|---|---|
| easy / T1 | D0 (current code, depth only) | ARRIVED 126 s, path 13.8 m | long detour (goal 6.3 m away) |
| easy / T1 | D3 | not arrived in 150 s | RECOVER turns |
| easy / T1 | RX (explorer) | ARRIVED 111.5 s, path 12.2 m, error 0.08 m, 0 lethal entries | RTAB-Map drift mean 1.18 m, max 2.12 m (heading right within 1 deg) |
| 11 scenarios | RX pass 1 | 1 / 11 arrived | NOT fair (CPU contention), see above |
| easy10 seed 2 | RX2 (fused odometry) | DONE 22/22 steps, 1728 s, 133.9 m, 0 lethal entries | only just under 1800 s |
| medium seed 6 | RX4 | past 2400 s with cycles left | limit NOT met |
| hard seed 2 | RX4 | GOTO at 1800 s, 1 of 4 cycles | limit NOT met; tilt hold found and fixed (re-run pending) |
| easy seed 2 (tags moved 0.2-0.3 m) | RX4 | see EXPLORER.md "Tag misplacement result" | |

## What it shows (and does not)
- The explorer configs reach goals the depth-only baseline did not, with fewer lethal entries, but the time limit (1800 s for 4 cycles) is met only on easy worlds.
- Webots gives RTAB-Map a picture made from the depth, so its drift here is not what a real RealSense would give: UNVERIFIED on the rover.
- To finish this document: run RX2 / RX4 alone (one Webots at a time, 4 GB free), the same 11 scenarios, then fill the table. The decision-tree redesign waits for it (`docs/DECISION_TREE_PROPOSAL.md` is a proposal only).

GOAL: close the open audit items of the rover (TODO.md, section "Audit of 2026-12-25") that can be closed WITHOUT the real rover. No new features: evidence, fixes, proof. Work until every exit condition holds or is blocked by the owner.

READ FIRST: AGENTS.md, caterpillar_autonomy/CLAUDE.md, docs/HANDOVER.md, that TODO section. Nothing else whole.

ROLE: you are the orchestrator. You decide, split, review and merge; subagents do the work. At most 2 at a time, each in its own worktree with its own files. Sonnet for coding, Opus for hard debugging and reviews. Give each one: the exact commit, the files it owns, the exit condition, the rules below. Check their claims in the diff and logs before merging. Choices that are not obvious: council (docs/agents/COUNCIL.md), recorded in docs/DECISIONS.md.

ORDER (commit small, test, merge, tick TODO.md with the commit)
1. TESTS: all test files on one commit, one process per file. Every failure fixed at the cause or listed with proof (load, stale fact, known limit).
2. TRACEABILITY: every run log and zone_eval result holds commit + dirty flag, hash of the resolved config, active overrides, seed, world, Webots version, build time. The start prints what user_overrides.yaml changes and warns about old values.
3. MAP ONLY FROM THIS RUN: nothing saved is loaded by default in any profile; Start, and Stop + Start, give an empty map. Test: a planted old map and layout change neither map nor route.
4. NO WALLS: tools/no_wall_proof.py passes on the frozen commit; each log lists the sources that moved the position or map.
5. MISSION: Webots, 9x5, 60 s digs (set the simulated arm to it), 600 s, all rover errors (:real:real-v0.3), overrides cac.json. easy, easy2, easy3, medium x layouts 1-3 x 3 runs. Find the top cause of failure, fix it, re-run ONLY what it touches plus one easy course. Known top causes: position drift in turns on slopes and slip; crater on medium; too little time. Also one series with the camera 20 deg down like the rover's (simulator: 12).
6. FAULTS: depth dropout with LiDAR, 10 % depth noise, depth scale 0.7, fuzz case 39, route planner killed: safe stop or finish, always with a plain reason.
7. PERCEPTION SCORE: found / missed / invented rocks and place error by size and distance, separately for depth, YOLO and Nav2 costmap.

EXIT: 1-4, 6, 7 done; 5: each easy course at least 8 of 9 PASS by zone_eval, medium at least 6 of 9, no wall touched, all on one frozen commit. Not reachable after 3 honest tries: stop, and write the numbers, the cause and what it would take.

MACHINE: Ubuntu 24.04, 16 cores, 15 GB. Up to 4 Webots at once through tools/sim_queue.py; keep its memory and CPU guards; no full test suite beside them. A run with link losses does not count.

NEVER: motor commands to a real port; weaken SafetySupervisor, E-STOP, CH5, tilt or reverse rules; use arena walls; give the rover rock or crater positions; loosen a test, limit or scorer; switch the arm on; push, touch main, delete branches or data; commit user_overrides.yaml, logs or recordings.

TRUTH: PASS only from zone_eval; one run proves nothing; killed or overloaded runs do not count; everything here is UNVERIFIED on the rover. Report failures as plainly as passes.

REPORT after each step, at most 10 lines: what changed (commit), numbers before / after, what is open, next step. At the end: the [R] items as a one-page list for the owner's next rover day.

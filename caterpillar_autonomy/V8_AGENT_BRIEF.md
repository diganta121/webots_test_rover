# V8 agent brief (read fully before starting)

You are one workstream of docs/archive/PLAN_v8.md (read it, and CLAUDE.md of this folder: architecture, frames, the 18 invariants). The lead merges.

## Hard rules
1. NO HARDWARE TODAY: do not open any serial port, camera or RealSense, do not run main_real.py. Everything is tested against
   fakes (tests/fakes.py style), the kinematic simulator (autonomy/sim) or synthetic data. Firmware is written and, if you can,
   compiled; never flashed.
2. Work ONLY in your worktree (path in your task) on your branch `v8/<name>`. Never touch other worktrees, never switch branches,
   never merge, rebase, force, reset --hard or stash. Commit locally after every verified step (small commits). No push.
3. Every CLAUDE.md invariant holds (safety supervisor last, any core exception stops the rover, tests isolated via tests/__init__.py
   and IsolatedTest, never write config/user_overrides.yaml or data/ of the repo, Python 3.10 syntax, no magnetometer, spin cap,
   guarded turns, one camera model, pose-filter API). New behaviour behind a config switch; zero cost when off.
4. Everything tunable goes in config/robot.yaml (commented) and, when useful live, app.PARAMS / TOGGLES.
5. No new REQUIRED dependency (optional imports guarded, the feature reports why it is off). No external JS in autonomy/web/.
6. Honest results: never claim a number you did not measure; say what is untested.
7. Commit messages: imperative subject <= 72 chars, body says what and why, and end with these two lines:
   Co-authored-by: kl mithunvel <klm@smtw.in>
   Co-Authored-By: Claude Opus 5.5 <noreply@anthropic.com>
8. Run your own tests and the neighbours you could break (python -m unittest tests.<file>), not the whole suite (the lead does).
9. If the usage limit stops you, your commits are what survives: commit early.

## Report at the end (your final message, <= 40 lines)
What you built (files), how it is switched on, test names + results, measured numbers, what is untested / needs the rover, open
questions for the owner, the exact commits.

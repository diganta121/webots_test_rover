# Claude Log

## 2026-12-03 — Adopt the Claude rules library and document the rover project
- Cloned `KL-Mithunvel/claude` into a temp directory and copied its contents (minus `.git`) into the repo root with no name conflicts; committed as 81137d2. The template's old `TODO.md`, log and branch-policy text described the template repo, not this project, so they were replaced.
- Read the project: main stack is `caterpillar_autonomy/` (AprilTag marker navigation, Webots and real robot, two ESP32 boards, SmartElex 10D option, dashboard). `rover-waypoints-code/` is an older, separate waypoint approach with a different serial protocol. `webots-sim1..4` are near-duplicate snapshots; `components/` and `simulations/` are a PythonRobotics-style library not imported by the main stack.
- Filled in `.CLAUDE/CLAUDE.md`: overview and repo map, preflight gates (physical safety, marker facts, wiring, where it runs), run commands, architecture and protocols, key modules, data files, platform constraints, deployment notes, known technical debt, development rules. Removed the template's Branch Policy and About sections; dropped the Schema Reference and Key Conventions sections as not applicable. Copied Standard User Rules and `PROJ_STARTER.md` into User Rules by script (verbatim) and added project overrides.
- Rewrote `TODO.md` for this project; wrote a root `README.md` (it was empty); updated `CLAUDE_INDEX.md`.
- Untracked the 197 committed `__pycache__/*.pyc` files (already covered by the new `.gitignore`).
- Decisions (owner): keep `LICENSE`; untrack `__pycache__`; do **not** change any duplicated files (`webots-sim1..4`, `components/`) — document only. `CLAUDE-COMMON.md` left untouched (shared file).
- Found but not fixed (in `TODO.md`): tag size 0.40 vs 0.190 m; README mission-ID contradiction; hardcoded `AprilTagVision` args in `main_real.py`; mechanism and encoders still disabled; no tests; `COM23`/camera index committed in `robot.yaml`.
- Not run: no code was executed and nothing was tested; documentation was derived from reading the source and the existing READMEs.

## Earlier history (template repo, `KL-Mithunvel/claude`)
- 2026-09-28 — Moved the machine-vision material to a separate branch there and added generic rules (Documentation Discipline, Secrets, Preflight Gates, Standard Project Layout, `.gitignore`, `tools/compute_survey.py`). Merged PR #3 (the "ok KLM" opener). Recorded that `main` and `machine-vision` are never merged. The branch policy applies to that repo only and is not carried over here.

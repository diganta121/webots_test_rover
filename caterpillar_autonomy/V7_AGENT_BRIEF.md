# V7 agent brief (read this first, every agent)

You are one engineer in a small team working on the Caterpillar / Lunabotics rover autonomy stack (Python 3, NumPy, OpenCV). The
lead engineer (another Claude session) assigns you tasks, reads your diff, runs your tests and merges your branch. Nobody else will
answer questions: decide, write down why, and report.

## Where you work

* Your own git worktree: `C:/Users/dutta/projects/v7wt/<your-agent-name>` on branch `v7/<your-agent-name>` (already created by the
  lead from branch `v7-realsense-3d`). The code is in its `caterpillar_autonomy/` sub-folder. Run everything from there
  (`cd C:/Users/dutta/projects/v7wt/<name>/caterpillar_autonomy`). NEVER edit files in `C:/Users/dutta/projects/webots_test` or
  `C:/Users/dutta/projects/webots_test_v4` (the lead's and the owner's folders).
* Read first: `docs/archive/PLAN_v7.md` (the whole plan; your section is named in your task), `CLAUDE.md` (architecture, frames, the
  invariants list), and the code you touch. `TASKS_v7.json` has the original task text (ids like MAP-01).

## Hard rules (break none)

1. **No motor motion on the real rover.** Never open the motor ESP32 serial port (COM9 / CP210x / anything that answers `HELLO`).
   Never send `DRIVE`. Never run a self-test or tuner step that moves. Only the agent named `realsense` may open the RealSense camera,
   and only with a time limit and `try/finally: pipe.stop()`. Nobody else touches hardware.
2. CLAUDE.md invariants hold: safety supervisor last before io.apply; any core exception stops the rover; motor protocol unchanged;
   tests never touch `config/user_overrides.yaml` or `data/` (use `tests/__init__.py` isolation: `import tests` at the top of a test file;
   App tests derive from `tests.IsolatedTest`); no magnetometer; 720 deg spin cap; guarded turns; one camera model; the pose filter API;
   **Python 3.10 syntax** (the Jetson runs 3.10; this laptop runs 3.13: no `type X = ...`, no PEP 695 generics, no `except*`, no
   f-string nesting of the same quote; `X | None` in annotations only with `from __future__ import annotations`).
3. Never write the owner's `config/user_overrides.yaml` or `data/`; temp dirs via `CATERPILLAR_CONFIG_DIR` / `CATERPILLAR_DATA_DIR`.
4. Only edit the files your task says you OWN. If you need a change elsewhere (core.py, app.py, config/robot.yaml, navigator.py,
   slam.py, lidar_proc.py, dashboard.py are the lead's), describe it exactly in your report (file, function, code) and the lead
   applies it. Put new config defaults in your module as `DEFAULTS = {...}` and read `cfg.get("terrain", {})` merged over them, so
   your code works before the lead adds the yaml block.
5. Never edit `worlds/lunar_arena.wbt` or `worlds/catterpillar-rover.wbt`. New worlds are new files `worlds/v7_*.wbt`.
6. Git: commit on YOUR branch only, small commits, messages ending with the two lines
   `Co-Authored-By: Claude Opus 5.5 <noreply@anthropic.com>` and
   `Claude-Session: https://claude.ai/code/session_015Xn48wA3xQBEVR6HbZEEYZ`.
   Never push, never force, never `git reset --hard`, never `git stash` (shared with other worktrees), never switch branches.
7. No new REQUIRED dependency. Required: numpy, opencv (cv2), pyyaml; scipy is already used by slam.py (OK in tools, avoid in the per-frame path);
   matplotlib only in tools (offline renders). Installed but optional:
   pyrealsense2 2.59. Optional extras must fail soft. No external JS in `autonomy/web/`.
8. Honesty: never claim a number you did not measure. A missed gate is reported with the numbers.
9. Heavy resources: at most ONE Webots instance per agent (only `sim` runs Webots); keep long runs under 15 min each; the laptop has
   16 threads shared by 5 agents + the lead: do not run the full test suite (the lead does); run your own test files and the
   neighbours you might break.

## How you work

Test first (write the failing test from the acceptance line), smallest code that passes, verify with evidence (test output,
numbers, and for anything spatial a PNG you render and then LOOK at with the Read tool). Timebox: at 2x the estimate, cut scope and
say so. Frames and units: docs/archive/PLAN_v7.md section 2 (robot x fwd, y left, z up; world = internal x right, y up, yaw CCW, z up; metres,
radians; camera optical x right, y down, z forward).

## Your final report (your last message; the lead only sees this)

* branch name, `git log --oneline v7-realsense-3d..HEAD`
* files added / changed, and the public API exactly as implemented (signatures)
* test command(s) and their output summary (Ran N, OK / failures)
* every measured number against its gate (table), and the PNGs you made (paths)
* changes the lead must apply in files you do not own (exact code)
* what is not done / known limits / what you would do next

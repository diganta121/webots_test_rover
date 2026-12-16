# CLAUDE_INDEX.md

Master index of all documents in this `.CLAUDE/` library. Every new project-based document added to this directory must get an entry here.

---

## Core Documents

| File | Role | Read when |
|------|------|-----------|
| [CLAUDE.md](CLAUDE.md) | Project brief for this rover — overview, gates, run commands, architecture, debt, rules, plus the copied user rules | Starting any session |
| [CLAUDE-COMMON.md](CLAUDE-COMMON.md) | Universal workflow rules — companion files, deployment model, commands & workflow, template skeleton, examples | Always — read this first |
| [PROJ_STARTER.md](PROJ_STARTER.md) | Personal preferences — interaction rules, coding standards, tech stack choices, commit style | Always — copy into every new project's User Rules |
| [CLAUDE_INDEX.md](CLAUDE_INDEX.md) | This file — master document index | Whenever adding a new document to `.CLAUDE/` |

## Session Files

| File | Role | Read when |
|------|------|-----------|
| [README.md](../README.md) | Project overview and repo map | First look at the project |
| [docs/README.md](../docs/README.md) | Index of every project document with sizes (stack docs, v7, v8, archive, older code) | Looking for any doc |
| [docs/BRANCHES.md](../docs/BRANCHES.md) | Branch map and merge record; `v7-realsense-3d` (on GitHub) holds `rules-2026` / `calib-lab` / v7 / v8 | Before merging or pushing anything |
| [caterpillar_autonomy/CLAUDE.md](../caterpillar_autonomy/CLAUDE.md) | Stack developer handover: architecture, 18 invariants, where to change things, tests | **Before touching any stack code** |
| [caterpillar_autonomy/CONTEXT.md](../caterpillar_autonomy/CONTEXT.md) | Friend's status dump: what was done, test status, open items, next rover steps | Picking up the work |
| [caterpillar_autonomy/README.md](../caterpillar_autonomy/README.md), [USAGE.md](../caterpillar_autonomy/USAGE.md), [CALIBRATION.md](../caterpillar_autonomy/CALIBRATION.md), [FLOW.md](../caterpillar_autonomy/FLOW.md) | What it is, how to use every part, calibration order and accuracy, program flow | Running or calibrating the rover |
| [caterpillar_autonomy/PLAN_v9.md](../caterpillar_autonomy/PLAN_v9.md) | v9 plan (2026-12-07): ROS 2 on this machine, Webots bridge, RViz + STVL, self-fix proof in Webots, GUI split, rover readiness; one section per part. |
| [caterpillar_autonomy/WEBOTS_ROS.md](../caterpillar_autonomy/WEBOTS_ROS.md) | v9 part 2: headless Webots streams telemetry (`tools/webots_run.py`); design + measurements |
| [caterpillar_autonomy/SELFFIX_WEBOTS.md](../caterpillar_autonomy/SELFFIX_WEBOTS.md) | v9 part 4: self-fix proof in headless Webots, competition vs debug per fault, findings |
| [caterpillar_autonomy/GUI_SPLIT.md](../caterpillar_autonomy/GUI_SPLIT.md) | GUI split: what the rover computes vs the ground station; measured 2026-12-07 (before / after, one-core stress variant); `tools/bench_gui_split.py`; `--headless-rover`; shared token. |
| [caterpillar_autonomy/PLAN_v8.md](../caterpillar_autonomy/PLAN_v8.md) | v8 plan: owner's list, decisions D1–D3, workstreams, status (the v8 docs are listed in docs/README.md) | Continuing the v8 work |
| [caterpillar_autonomy/TERRAIN.md](../caterpillar_autonomy/TERRAIN.md) | 3D terrain layer: how it works, every `terrain:` key, hard limits vs risk, what is measured / placeholder / not wired | Using or changing the terrain layer |
| [caterpillar_autonomy/ROVER_DAY.md](../caterpillar_autonomy/ROVER_DAY.md) | First rover run, in order (Run / Expect / If not per step; preflight + `--mode`) | Before touching the rover |
| [caterpillar_autonomy/tools/rover_preflight.py](../caterpillar_autonomy/tools/rover_preflight.py) | Read-only GO / NO-GO before the rover starts (`HELLO,1` identify only; tests `tests/test_rover_preflight.py`) | Before every rover session |
| [caterpillar_autonomy/CALIB_REVIEW.md](../caterpillar_autonomy/CALIB_REVIEW.md) | Review of every self-test step, masks, depth marker check | Calibrating |
| [caterpillar_autonomy/CALIB_CROSSCHECK.md](../caterpillar_autonomy/CALIB_CROSSCHECK.md) | Mis-set camera sweep: what each calibration recovers, what to trust, rover procedure, findings, migration plan | Calibrating, before the rover day |
| [docs/CAC2027_BUILD_ANALYSIS.md](../docs/CAC2027_BUILD_ANALYSIS.md) | 2027 event rules summary, build inventory and gap table (source PDF alongside) | Before deciding what to build or change for the event |
| [docs/ROS_GUI_PLAN.md](../docs/ROS_GUI_PLAN.md) | ROS 2 wrapper GUI plan (laptop in hand, Jetson on the bot), route A vs B, phases, open questions | Before any ROS or GUI work |
| [caterpillar_autonomy/ros/README.md](../caterpillar_autonomy/ros/README.md) | ROS 2 Jazzy wrapper node + operator GUI: topics, safety rules, install script, first-run checklist | Before running or changing the ROS wrapper / GUI |
| [caterpillar_autonomy/ROS_HOWTO.md](../caterpillar_autonomy/ROS_HOWTO.md) | How to run the node-based ROS 2 stack (`scripts/rover.ps1`): modes, nodes, topics, safety, real rover checklist, troubleshooting, verified vs not | Before running ROS on this laptop or the rover |
| [docs/NAV_ROBUSTNESS_PLAN.md](../docs/NAV_ROBUSTNESS_PLAN.md) | Navigation robustness plan: holes found, phases 1–3 (never FAULT, never reverse blind, lost explore, dither), self-test, LiDAR caveat | Before changing recovery / navigator behaviour |
| [docs/ROS2_DESIGN.md](../docs/ROS2_DESIGN.md) | Design of the node-based ROS 2 stack: nodes, ports, data flow | Before changing a ROS node or topic |
| [caterpillar_autonomy/gazebo/README.md](../caterpillar_autonomy/gazebo/README.md) | CAC 2027 arena for Gazebo: layout yaml, generator, files, frames, first-run checklist | Before running or changing the Gazebo arena |
| [TODO.md](../TODO.md) | Task tracker — in progress, done, not started | Every session to pick up where things left off |
| [CLAUDE-LOG.md](CLAUDE-LOG.md) | Session log — dated entries of what was done and why | Every session start; append before closing |

## Tooling and Defaults

| Path | Role | Read when |
|------|------|-----------|
| [../tools/compute_survey.py](../tools/compute_survey.py) | Compute survey (CPU, RAM, disk, GPU) — used by the "Survey the environment" preflight gate | Before compute-heavy development in any project |
| [../.gitignore](../.gitignore) | Baseline ignore list — venvs, `.env`, `data/`, IDE and OS files | Copying into a new project |

## Skills

| Path | Role |
|------|------|
| [skill/](skill/) | Custom Claude Code slash commands for this repo — see subdirectory for individual skill files |
| [skill/grill-me/SKILL.md](skill/grill-me/SKILL.md) | Relentless, codebase-aware interview workflow for plans and designs |
| [../docs/GRILL-ME.md](../docs/GRILL-ME.md) | Explained workflow, decision tree, question format and completion criteria |

---

## How to Add a New Document

1. Create the file in `.CLAUDE/`.
2. Add a row to the relevant section above (or create a new section if it doesn't fit).
3. Include: filename as a relative markdown link, one-line role description, and when to read it.
4. Commit the new file and this index together in the same commit.

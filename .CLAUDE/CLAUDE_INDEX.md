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
| [docs/README.md](../docs/README.md) | Index of every project document (friend's docs, archive, older code) | Looking for any doc |
| [docs/BRANCHES.md](../docs/BRANCHES.md) | Branch map and merge record; lists the two branches still missing | Before merging or pushing anything |
| [caterpillar_autonomy/CLAUDE.md](../caterpillar_autonomy/CLAUDE.md) | Stack developer handover: architecture, 18 invariants, where to change things, tests | **Before touching any stack code** |
| [caterpillar_autonomy/CONTEXT.md](../caterpillar_autonomy/CONTEXT.md) | Friend's status dump: what was done, test status, open items, next rover steps | Picking up the work |
| [caterpillar_autonomy/README.md](../caterpillar_autonomy/README.md), [USAGE.md](../caterpillar_autonomy/USAGE.md), [CALIBRATION.md](../caterpillar_autonomy/CALIBRATION.md), [FLOW.md](../caterpillar_autonomy/FLOW.md) | What it is, how to use every part, calibration order and accuracy, program flow | Running or calibrating the rover |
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

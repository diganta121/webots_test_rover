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
| [README.md](../README.md) | Project overview and repo map (points to `caterpillar_autonomy/README.md`) | First look at the project |
| [caterpillar_autonomy/README.md](../caterpillar_autonomy/README.md) | Main stack: setup, running, calibration, protocols, safety | Before touching the main stack |
| [caterpillar_autonomy/ESP32_INTEGRATION.md](../caterpillar_autonomy/ESP32_INTEGRATION.md) | Two-ESP32 layout, pin map, protocols, open-loop travel maths | Before touching firmware or serial code |
| [caterpillar_autonomy/TEST_BUILD_NOTES.md](../caterpillar_autonomy/TEST_BUILD_NOTES.md) | Staged bench/Webots test checklist | Before a hardware test |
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

---

## How to Add a New Document

1. Create the file in `.CLAUDE/`.
2. Add a row to the relevant section above (or create a new section if it doesn't fit).
3. Include: filename as a relative markdown link, one-line role description, and when to read it.
4. Commit the new file and this index together in the same commit.

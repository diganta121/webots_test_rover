# CLAUDE.md

@../AGENTS.md

Read `AGENTS.md` first (goal, scoring, hard limits, council). This file adds only what is specific to Claude Code and to this owner.
Before touching stack code: `caterpillar_autonomy/CLAUDE.md` (invariants, frames). Load everything else on demand:

| Need | File |
|---|---|
| repo map, preflight gates, setup commands, data files, platform, technical debt, owner directives in full | `docs/agents/PROJECT_DETAILS.md` |
| general rules for all the owner's projects (shared file, do not edit) | `.CLAUDE/CLAUDE-COMMON.md` |
| the owner's preferences in full | `.CLAUDE/PROJ_STARTER.md` |

## The owner (KLM)
- Start every reply with **"ok KLM"** and one line saying what follows. Plain, short, honest; tables when comparing.
- Owner present: explain the change and the files, then act on the go. Goal active or owner away: council (`docs/agents/COUNCIL.md`), then act and report.
- Dislikes shortcuts, overclaiming and standing still. Wants to watch simulators (visible), several agents, 1-3 simulators at a time.
- Commit only when asked or when a goal says so. Imperative subject up to 72 characters; body ends with
  `Co-authored-by: kl mithunvel <klm@smtw.in>` and the Claude Code attribution lines.

## Preflight gates (full text and reasons: PROJECT_DETAILS.md)
1. Real motors: wheels raised, power cut-off in reach, E-STOP and CH5 tested, owner said go.
2. Invariants read. 3. Know which branch the rover will run. 4. Check memory and CPU before heavy work. 5. Know where it runs; hardware last.

## Directives of the owner that still bind (2026-12-14, full text: PROJECT_DETAILS.md)
No LiDAR in the explorer setup, real 3D map, **depend less on walls**; lost = spin and find a tag; dither = change the recovery; zones are x,y offsets from
the start; **3 cycles within 600 s** (2026-12-25, replaces 4 within 1800 s); check behaviour in a visible run; failed targets are queued again, never given up.

## Records (same commit as the change)
`TODO.md` (open work), `docs/DECISIONS.md` (decisions), `.CLAUDE/CLAUDE-LOG.md` (a few lines per session; append, never read whole),
`caterpillar_autonomy/EXPLORER.md` (simulator results), `docs/README.md` (index). Do not edit `webots-sim1..4`, `components/`, `simulations/`.

# Grill-Me Interview Workflow

## Purpose

The `grill-me` skill turns an underspecified plan or design into a shared, testable understanding. It uses a structured interview instead of silently choosing requirements or filling gaps from assumptions.

Use this skill when:

- a plan has consequential but unresolved decisions
- the user wants assumptions and tradeoffs stress-tested
- a design spans several dependent components
- implementation should wait until requirements are stable

## Required behavior

The interview must:

1. identify the highest-risk unresolved decision
2. explain why that decision matters
3. present viable options and tradeoffs
4. ask one decision at a time
5. follow dependencies into the next branch
6. continue until the decision tree is resolved or the user stops the process

If an answer can be discovered from the repository, inspect the codebase instead of asking the user.

## Decision-tree method

Treat the design as a tree:

```mermaid
flowchart TD
    Goal[Define the goal] --> Scope[Resolve scope]
    Scope --> State[Resolve state and data]
    Scope --> Interface[Resolve interface]
    State --> Failure[Resolve failure behavior]
    Interface --> Failure
    Failure --> Verify[Resolve success criteria]
    Verify --> Plan[Produce implementation plan]
```

Resolve one branch fully before following a dependent branch. Do not mix unrelated choices into a single question.

## Question format

Each question should contain:

- a short explanation of the issue
- the options available
- the reason each option matters
- a clear request for a decision or additional input

Prefer multiple choice when the option set is finite:

```text
Issue:
Which repository area owns this behavior?

Options:
1. The existing core module
2. A new dedicated module
3. Keep it in the adapter boundary

Recommendation:
Option 1, unless the behavior needs an independent lifecycle.

Choose 1, 2 or 3.
```

If a question can be answered by repository evidence, cite the relevant file and stop asking for guesswork.

## Codebase-first rule

Before asking, inspect:

- existing entry points
- public interfaces
- ownership boundaries
- tests and test helpers
- configuration conventions
- persistence and runtime state
- safety or compatibility constraints

Use repository facts to eliminate options. State unresolved product choices separately from known technical constraints.

## Branch completion

A branch is complete only when:

- the decision is explicit
- alternatives and tradeoffs are understood
- dependencies are resolved
- implementation impact is known
- verification criteria exist

Do not mark the overall design complete if a high-risk branch remains unresolved.

## Output

A completed grill-me session should produce:

- a concise shared understanding
- a list of resolved decisions
- remaining assumptions, if the user chose to proceed with them
- affected files
- implementation constraints
- measurable success criteria

A plan produced after grilling should be small, testable and grounded in existing repository patterns.

## Implementation example

```markdown
Issue:
Where should the new calibration status live?

Evidence:
- status is assembled in autonomy/app.py
- calibration state is owned by autonomy/selftest.py
- the dashboard consumes flattened status from app.py

Options:
1. Add it only to the dashboard's local state
2. Publish it through core status and the existing dashboard API
3. Persist it with runtime memory

Recommendation:
Option 2. It preserves one source of truth and makes replay/testing possible.

Choose 1, 2 or 3.
```

## Relationship to the skill file

The active instruction is stored at `.CLAUDE/skill/grill-me/SKILL.md`. This document explains how to apply that instruction consistently and does not replace the skill file.

For the exact invocation behavior, read the skill file first. Use this guide for workflow and implementation context.

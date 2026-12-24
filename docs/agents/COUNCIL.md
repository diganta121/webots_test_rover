# The council: deciding well when the owner is not there

**When:** a session goal is active or the owner does not answer, AND the choice matters (more than about an hour of work, hard to undo, touches safety,
the rules or the architecture, or two reasonable ways exist). Not for small reversible choices: decide those yourself and go on.
When the owner is present: ask, or propose and go. The owner overrules every vote at any time.

## How (cheap on purpose)
1. **Write the question** in at most 15 lines: the decision, 2-3 real options (one of them "do nothing"), the evidence with file or log paths, what it costs.
2. **Three voters at the same time, independent**: none sees the others' answers or your favourite. Read-only, Sonnet is enough; Opus for architecture.
   | Seat | Judges |
   |---|---|
   | **Points** | expected points in a 10-minute run, risk of losing points, time left until the competition |
   | **Safety and rules** | people, rover, competition rules, invariants. **May veto**, naming the rule |
   | **Reality** | will it work with real sensors, sand, slip, light and a Jetson? what test on the rover would prove it? |
   A big decision (architecture, dropping a feature) gets two more: **Builder** (effort, maintenance) and **Devil's advocate** (argues against the favourite).
3. **Each answers in at most 120 words:** option, why, the strongest argument against it, confidence 0-100 %, what evidence would change the vote.
4. **Count:** majority wins. A veto stands until its reason is removed. No majority, or average confidence below 60 %: take the option that is safest and
   can be undone, or run the smallest experiment that settles it.
5. **Record** in `docs/DECISIONS.md` (newest first): date, question, votes, result, how to undo it, when to look again. Tell the owner in the next message.

## What a vote can never do
The list "Never without the owner" in `/AGENTS.md`. Voters are agents: their agreement is not the owner's approval, also not for a pending permission.

## Improving the project on its own (goal active, nothing urgent left)
1. **Plan:** one Opus agent lists the 5 best next steps with: points gained or penalty avoided, chance of success, hours, how it is proven.
2. **Vote:** the council ranks them. Take the top one or two; no pet projects.
3. **Do:** Sonnet / Haiku implement in files nobody else owns; tests first.
4. **Attack:** a different agent tries to break it and looks for shortcuts that work only in the simulator (`:real`, `:acrylic`, `:clutterN` courses).
5. **Keep or drop** by measured results on at least 3 layouts against the version before. Record both. Repeat.

Cost: voters get the question, not the whole repository. Three short votes cost less than one wrong night.

# What the rover does when the way is blocked, and better routes (2026-12-25)

## Where the seconds went (Webots logs, seconds per run)
| run | total | drive | turn on spot | recover | still, route ok | still, no route | held by safety | link / sensor held | arm | legs given up |
|---|---|---|---|---|---|---|---|---|---|---|
| easy2 1 / 2 / 3 | 382 / 365 / 396 | 278 / 268 / 299 | 40 / 36 / 27 | 8 / 6 / 11 | 7 / 7 / 8 | 9 / 7 / 8 | 0 | 0 | 40 / 40 / 43 | 0 |
| easy3 1 / 2 / 3 | 567 / 438 / 417 | 328 / 323 / 300 | 38 / 30 / 38 | **71** / 18 / 10 | **81** / 16 / 20 | 10 / 9 / 7 | 2 / 1 / 0 | 0 | 36 / 41 / 41 | 12 / 2 / 1 |
| easy 1 / 2 / 3 (q2) | 414 / 1217* / 499 | 287 / 56 / 310 | 30 / 5 / 41 | 24 / **241** / 33 | 16 / 61 / 29 | 7 / 21 / 8 | 12 / **824** / 1 | 0 / 0 / 35 | 38 / 9 / 41 | 2 / 74 / 3 |
| medium (q2 / q4 / q5) | 1036* / 739* / 193* | 148 / 166 / 80 | 19 / 14 / 8 | **441** / 31 / 37 | 60 / 12 / 25 | **263 / 346** / 7 | 17 / 14 / 0 | 80 / **140** / 26 | 7 / 9 / 8 | 30 / 9 / 6 |

\* stopped by hand / log still running. Recoveries, all runs, "helped" = moved more than 0.5 m within 10 s: back off alone 6 of 20; back off + "look around not needed" 16 of 25;
"no path" 0 of 27; "cannot turn either way" at a wall 0 of 25. A turn on the spot takes 2.65 s per 90 deg (median of 148).

## One ladder (`autonomy/ladder.py`, `explorer.ladder`, node UNBLOCK in the Behaviour tab)
```
 Nav2 aborts | our safety stops it 0.8 s | no velocity 3 s        (held by E-STOP / link / sensor: nothing counts)
        |
        v
  mark the spot (extra cost, fades in 25 s, never a wall)
  reroute ....... next route really another one? ---- yes --> drive it          <= 1.5 s
  back 0.35 m ... ground behind known free? ---------- moved --> new route      ~ 3 + 1.5 s
  look 35 deg ... ground level (< 6 deg)? ------------ turned -> new route      <= 4 + 1.5 s
  back 0.6 m  ... as above
  creep 0.15 m .. nothing ahead for the safety check?
  look, other way
        | every rung once per spot (0.35 m, 90 s); a rung that cannot help is skipped at once
        v
  leg handed back: dig point 0.25 m nearer the start / to either side; else the leg again. Next time at this spot: round 2, longer moves
```
End of a "partial" route: look first. The target is dropped only by the time bank. It replaces: Nav2's tree (2 tries + 1 s waits) x `max_fails` 3 x 2 s x recovery `no_path`.
`explorer.ladder.enabled: false` brings the old counting back. The look-around lap is refused on ground steeper than 6 deg (it slid the rover 0.6 m).
Nav2: a turn counts as progress, standing is noticed after 6 s (was 15); the tree retries in one place only. DWB / MPPI not needed: a stop now means another route.

## Routes (`terrain/fastpath.py`, `terrain/route.py`, own process)
Start heading (a turn costs 2.6 s per 90 deg); staying on the way being driven unless the new one is 10 % + 0.5 s better; marks of the ladder; ground of the own track is never a
stone; corners rounded; "no way" is known from connected areas before the expensive solve. Not done: cost by direction on a side slope (the solver is isotropic; the ground classes
already make steep ground dearer).

UNVERIFIED in Webots and on the rover. Tests: `tests/test_ladder.py`, `tests/test_fastpath.py`.

## Standing on a slope: what is done and what only the owner can change (2026-12-25)

Run `cac_medium_9x5_real_real-v0.3_1` (medium, realistic errors, 600 s): the rover stood on the 30 deg side of a hill from 157 s to 500 s.

| time | what happened |
|---|---|
| 119-124 s | the camera looks over the edge from 1.2-1.7 m. The side is hidden, so its cells stay "unknown", which the route crosses |
| 132 s | nose-down onto it: 26 deg, tilt stop |
| 140-149 s | recovery reverses 0.21 m: the pitch goes from -26 to -10 deg. **That was enough** |
| 150 s | blocked again, the ladder backs out: 0.5 m of reverse are used up (`safety.reverse_max_m`) |
| 154 s | the ladder "creeps forward" 0.15 m, back onto the side: 27 deg |
| 165 s | reversing refused (run used up), "driving forward instead" refused (above the tilt stop only reversing is let through). Only driving forward 0.2 m would give a new reverse run. Nothing allowed is left; it slid free by itself after 343 s |

Done, without raising any limit: hidden sides are no way any more (`terrain/hidden.py`); no creeping forward with the nose more than 8 deg down; the ladder asks for no more
reverse than is left; in the dead end the rover stands still and says "stuck on a slope of 27 deg ... No allowed move is left: drive it back by hand (RC)" (health
panel, narrative, log) instead of repeating refused moves. **If it gets there anyway, it still cannot free itself.**

**Proposal for the owner (NOT implemented, a safety limit):** give the tilt escape a reverse run of its own, `safety.reverse_tilt_m: 0.3`.
- Needed in this run: 0.21 m the first time. From the second place it was about 0.15 m back to the spot that measured -10 deg.
- Worst case: 0.5 + 0.3 = 0.8 m backwards in one go without a rear camera, instead of 0.5 m. Less than what is already allowed over measured ground (1.5 m) or while digging (2.0 m).
- Suggested conditions: only while the tilt stop holds, only over the rover's own track of the last 60 s (it stood there a moment ago), at 0.1 m/s, once per 60 s, never with an
  obstacle behind (LiDAR or rear camera). The tilt stop itself (25 deg) stays.
- Not proposed: a higher tilt stop, forward or turning while tilted. A turn at the edge (150 s) is what let it slide from -10 to -22 deg.

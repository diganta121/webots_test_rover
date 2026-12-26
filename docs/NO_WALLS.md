# How our rover works without the arena walls

DRAFT for the judges. Checked in software and in a simulator. **UNVERIFIED on the real rover.**

The rule: the walls may not be used for mapping, navigation or collision avoidance, and the team must prove it.

**Since 2026-12-26 (owner) the walls are used by default. A run by the rules starts with `--no-walls`; everything below is about that mode.**
Our rover has one setting for this, `competition.no_walls`. It is on by default on the real rover.

## How the rover knows where it is
1. **Start:** its camera sees the tags in the start zone. Their places are written in the arena file.
2. **On the way:** it counts wheel turns, measures turning with a gyroscope (no compass), and sees with its cameras how the ground moves past.
3. **Back in the start zone:** it sees the tags again and corrects its position.

Between the tags the position slowly gets worse. We accept that. The rover does not repair it with a wall.

## What is switched off
| Function | What it would do with a wall |
|---|---|
| Wall position fix | measure the distance to a wall and correct the position |
| Map matching, loop closure, LiDAR motion | lay the present view over an earlier one; a wall would hold it in place |
| Walls in the obstacle map | draw the walls before the start |
| Virtual walls | stop the rover, or steer the route planner, at the place where the drawing has a wall |
| Filters at the arena edge | ignore things because they are beyond a wall, or drop-offs because they are inside |
| LiDAR check | compare the measured distances with the walls |
| Digging direction, next scoop, side lanes | keep away from a wall |
| Search area | end at the walls |

## What stays on
- **The depth camera stops the rover for anything in front of it**: a rock, a person, or a wall it happens to see. It does not know which one it is.
  Such a thing is also marked as an obstacle on the map. It is never used to correct the position.
- **The arena drawing** gives the places of the tags and zones. Its size is still used to turn the drawing the right way round, to draw the web page,
  to write the log, to recognise saved files, and to choose how many metres an empty map covers.
- **The cameras' motion measurement** follows any still pattern in the picture. That can include a pattern on a wall, or behind a clear one.
  It gives only the movement since the last picture, never the distance to a wall as a position.

## How to check it
From `caterpillar_autonomy/`, on the rover's computer:

    python tools/no_wall_proof.py --drive 60

1. It builds the rover's program with the settings of the day and asks each function above for a wall. All must say `off`.
2. It searches the source code for every place that reads the arena size. Each must be on a list with a reason. An unknown one is an error.
3. It drives 60 seconds in a simulator, beside walls that are in full view. The wall data is booby-trapped: reading it ends the test with an error.

`tests/test_no_walls.py` repeats all three. It also runs with the setting off, to show that the trap really catches a use of the walls.
What this cannot show: the search looks for the known names of the arena size, and the drive covers only the code used in those 60 seconds.

## Settings for the run
Maps saved in an earlier run can contain walls and rocks. With `competition.no_walls` on, no saved map is loaded in the arena (obstacle map, floor map,
3D map), whatever their own settings say. The rover's log says so once at the start. The tool prints `LOOK AT` for other things a judge may ask about.

## Question for the judges
May the rover's route planner prefer to stay inside a box, computed only from its own position and the published arena size? Nothing is sensed, and the
box does not stop the rover. The setting `competition.keep_in_box` is ready and **off** until we have an answer.

---

## Appendix for the team: what it costs (cut this before handing the page over)
Kinematic simulator, course `easy3:9x5`, 3 cycles asked, at most 900 s, seeds 1-3, one run each, 2026-12-25. Position error = where the rover believes it is
minus where it is, over the whole run. `python tools/no_wall_proof.py --cost --cycles 3 --seeds 1 2 3`

| | Largest error (m), seeds 1 / 2 / 3 | 95 % of the time below (mean) | At a dig, median / worst | At a dump, median / worst | Largest heading error | Closest to a wall (m) | Wall contacts |
|---|---|---|---|---|---|---|---|
| Solid walls, switch off | 0.24 / 0.20 / 0.22 | 0.14 | 0.03 / 0.08 | 0.05 / 0.11 | 3 deg | 0.27 | 0 |
| Solid walls, switch on | 0.91 / 0.70 / 0.58 | 0.57 | 0.20 / 0.57 | 0.09 / 0.25 | 9 deg | 0.33 | 0 |
| Clear walls, switch off | 0.19 / 0.29 / 0.70 | 0.29 | 0.16 / 0.33 | 0.05 / 0.17 | 8 deg | 0.22 | 0 |
| Clear walls, switch on | 0.89 / 1.10 / 0.76 | 0.54 | 0.19 / 0.66 | 0.15 / 0.22 | 12 deg | **0.11** | 0 |

- No run touched a wall, but with clear walls and the switch on the closest pass was 0.11 m. Three seeds do not show that contact is rare.
- Digs and dumps are not compared: most runs of ALL four rows did not finish 3 cycles in this simulator (it has no Nav2). The Webots runs decide about that.
- **Runs do not repeat exactly.** Seed 1 again (solid walls, switch on) gave 1.67 m instead of 0.91 m. Read the table as a size, not as exact values.

**What limits it: the heading.**
1. Between tags the gyroscope drifts. The simulator has 1.4 deg per minute; on the rover we have readings of 0, 0.3 and 4.1. After 160 s without a tag the
   heading was 3 deg off and the position 0.2 m.
2. The large errors came with a tag IN VIEW. In the traced run the rover stayed 5 to 6 m from the tags for over 4 minutes. Its heading error grew to 16 deg and its
   position slid 1.5 m sideways, which is what turning round one far tag gives. It believed it was right to 0.03 m. No normal tag fix was accepted for up to 50 s at a
   time, although tags were seen, at moments all three. This fits `core._tag_angle_misread`: it uses the tag's distance and direction with the rover's OWN heading and
   drops the tag's angle, so a wrong heading confirms itself. Read from the trace and the code, not yet confirmed in a run log. Wall matching used to hide it.

Not measured: the same runs with 0.3 deg per minute (stopped, the computer was short of memory), and anything on the rover.

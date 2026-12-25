# How our rover works without the arena walls

DRAFT for the judges. Checked in software and in a simulator. **UNVERIFIED on the real rover.**

The rule: the walls may not be used for mapping, navigation or collision avoidance, and the team must prove it.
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
Maps saved in an earlier run can contain walls and rocks. With `competition.no_walls` on, the saved floor map and 3D map are not loaded, whatever their
own settings say. The rover's log says so once at the start. One setting is still ours to make: `memory.load_map: false` (it is in the field settings).
The tool prints `LOOK AT` when it is not set, and for other things a judge may ask about.

## Question for the judges
May the rover's route planner prefer to stay inside a box, computed only from its own position and the published arena size? Nothing is sensed, and the
box does not stop the rover. The setting `competition.keep_in_box` is ready and **off** until we have an answer.

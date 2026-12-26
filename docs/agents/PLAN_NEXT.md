# Plan: get the failing Webots runs to pass

**Now (30 of 36 runs, commit `983a025`):** 2 PASS. Easy and easy2: 12 of 15 runs make all 3 trips. Easy3: 0 of 8, medium: 0 of 7.
**Aim:** easy and easy2 pass in at least 7 of 9 runs each; easy3 makes 3 trips; medium stops driving into bad ground. These are targets, not promises.
**Fixed rules:** no scorer limit is loosened (one exception, decided by the owner: the dig distance, see step 2), no safety rule is weakened, no arena walls are used.

## Step 0: finish the measurement
- Let the last 6 runs end, then complete the results table and commit it. This is the baseline for every comparison below. These runs stay at normal speed, so they remain comparable.

- **Still unmet from the earlier goal, now part of this plan:**
  - Repeat the one run that was too slow (easy2, layout 2, third round), so all 36 count.
  - Write the 36-run table, the top 3 causes and the next 3 tasks into `EXPLORER.md`, `TODO.md` and `HANDOVER.md`, then commit.
  - Heading more than 10° off for longer than 5 s still happens (easy3 2, medium 1 and 2): steps 1 and 4.
  - Standing still for more than 90 s still happens (easy3 2: 383 s, medium 1: 339 s): step 4.
  - Medium still drives into bad ground: step 4. Lost time on the third trip: step 3.
  - After the fixes: a new frozen commit with the full test suite, the no-wall proof (rover and `cac.json` settings) and 36 new runs: step 6.

## Step 0b: run Webots faster than real time
- Today the scorer fixes Webots at real time, because Nav2, the map and the route planner run beside it on a live clock. Just switching Webots to "fast" would make them fall behind and give false failures.
- So: put every part on the simulator's clock, then try 1.5x, 2x and 3x, and also 4 runs at once instead of 3 if memory allows.
- Use the fastest setting that is still honest: no link losses, and the same layouts give about the same trips, heading and position errors as at normal speed. If a speed changes the results, it isn't used.
- Quick checks while fixing use the fast setting. If no faster setting proves honest, I say so and stay at normal speed.

## Step 1: heading errors in turns (easy, easy2)
- Five of these 15 runs fail **only** on heading: 12-22° off, for 3 s at most, mostly in turns of 27-56°/s.
- Likely cause: the simulated IMU reading arrives late. First check this against the logs.
- Fix: estimate the delay from the wheels and gyro and correct for it. Turning stays at full speed (owner: as fast as possible); if the correction isn't enough, I report it instead of slowing down.

## Step 2: position at the dig (all courses)
- **Owner's decision: a dig may be up to 1.0 m off** (was 0.5 m), as long as neither the rover nor the arm touches a wall or obstacle and the rover enters no crater. I write this into `DECISIONS.md` and the scorer, and show results under both limits so old and new runs stay comparable.
- The scorer must then really check the **arm's reach** at each dig against walls, rocks and craters, not only the rover's body. If that check is missing, it comes first.
- All misses so far (0.51-0.88 m) are inside the new limit. By that alone, two more of the 30 runs would pass (easy 2 and easy 3, first round), if the arm check agrees.
- Position still matters for walls and craters: at those digs the rover was 0.4-0.8 m off, but believed about 0.2 m.
- Find where the error builds up on the way out, then fix the largest source.
- Use the **rear camera** for this: at the dig it faces the start tags, so the rover needs no turn and loses no time. The simulator already has it on, so first find out why it reads so few tags from the dig side (6-8 m away), then fix that.
- Make the rover's own estimate of its error honest (it now says 0.2 m when it is 0.4-0.8 m off).

## Step 2b: calibrate the rear camera (self-test, needed before it goes on in the real rover)
- Measure its field of view, its distance scale against a tag of known size, and its offset: forward, sideways, height, tilt and direction.
- How: the front camera measures a tag, the rover turns half a lap by itself, the rear camera measures the same tag. The difference gives the offset; standing at 2-3 distances gives field of view and scale.
- No Ready button, results shown before they are saved, and a warning if front and rear disagree afterwards.
- Build and test it in the simulator with a wrong mount on purpose: it must find the true values.

## Step 3: time for the third trip (easy 3, easy2 3, easy3)
- Several runs end after 3 digs but only 2 dumps. Find the largest loss, probably "Nav2 aborted" near the dig point, and fix that cause first.
- **Fallback when Nav2 aborts, goes silent or crashes:** our own planner and driver take over at once, on the **same floor map and costs**, so the known rocks and holes stay known. A simple version exists (`native_fallback`), but it keeps the whole leg and only starts after repeated failures.
- Note: the scorer switches even the existing fallback **off**, to judge Nav2 alone. The real rover has it on. From now on it is on in both, and the table says how often it was needed.
- **Switch back:** when Nav2 has been healthy for a few seconds and finds a valid route from where the rover is now, it takes over again, also in the middle of a leg. A minimum time between switches stops it flipping back and forth.
- **Same for the map/position part:** if the ROS mapping (RTAB-Map today) stops, the rover goes on with its own position from wheels, IMU and tags, and takes the mapping back only when both agree, without a jump. slam_toolbox needs a flat LiDAR scan, which at this height mostly shows the walls, so it stays off unless you want it despite the no-walls rule.
- The safety check stays last in line whichever one is driving; a switch never moves the rover by itself. Every switch is logged and shown on the dashboard.
- Test: kill Nav2, then the mapping, in the middle of a trip in Webots. The trip must go on, and both must be taken back when they return.

## Step 4: bad ground and getting stuck (easy3, medium)
- Medium: replay the 8 cm step the rover saw and then forgot. If the tilt-doubt rule is to blame, make it **stricter**.
- Keep routes away from steep slopes and further from rocks, so the rover doesn't get wedged. A gentler route always wins, if there is one.
- **No better route (owner):** cross the steep ground at an angle to the slope, so the tilt is shared between both axes instead of all in one. This gives more control but more slip, so the position is trusted less there. First compare diagonal, straight across and straight up in Webots for slip, tilt and tip-over margin; the best angle becomes the default.
- **Too steep (owner: 25°):** back out along its own fresh track (2 m at most), mark that ground as bad, compare the other routes and take the best one. The same spot is not tried again.
- Today the safety check stops **all** driving at 25°, so the rover would be stuck there. I therefore start backing out a little earlier, at about 22-23°, and leave the 25° stop as it is.
- Learn gyro drift while the wheels turn but the rover doesn't move (easy3 2: over 10° off for 304 s).

## Step 5: switch on the LiDAR, mounted above the obstacles
- It looks over rocks and holes, so it can't replace the depth camera. "The LiDAR sees nothing" must **never** count as free ground or erase a rock the camera found. That is the first test to write.
- Good for: tall things and people around the rover, above all **behind** it when it reverses. Any stop it causes is an extra one; no other stop is removed.
- Not for position by default: at that height it mostly sees the arena walls, which the rules don't let us use.
- Height: just above the body, about camera level (roughly 0.60 m, to be measured). Add it as a setting, put the LiDAR there in the simulator, then compare 3 runs with and without it.
- Mask off the arm in every position it can take, not just parked. The masked directions count as **not seen**, never as free.
- On the rover: the self-test already covers its rate, front/left direction and own-body mask; the mask has to be taken with the arm in its different positions.

## Step 5b: a second simulator in Gazebo (owner 2026-12-26: Gazebo now, Godot saved for later)
- Gazebo works with ROS 2 directly. Everything below stays as written, with Gazebo in place of Godot.
- Same arena, rocks, craters, tags and rover size as in Webots, but another physics engine and other camera pictures. A fault that shows in only one of them points to code that was tuned to that simulator.
- **The rover gets only what real hardware would give:** wheel encoder ticks, raw gyro and accelerometer, front and rear camera pictures, depth picture, LiDAR distances. All with noise and delay. **No x/y position and no true heading**; it has to work those out itself.
- It takes only motor commands back. The true position goes to a separate file that only the scorer reads, and a test proves that the rover's side can't see it.
- Built like the Webots connection, as one more adapter, so the autonomy code itself stays the same. If possible it speaks the same message format as the real boards, so that code is tested too.
- In small steps: flat floor and encoders, then IMU and tags, then depth and rocks, then the whole mission. After each step compare with Webots.
- Limit: Godot's wheel slip and soil aren't real either. Passing in both makes the code more trustworthy, but doesn't replace the test on the real rover.

## Step 5c: a trained driver (RL) to score our own against (owner's idea)
- Purpose: a yardstick. Where the trained driver is clearly faster or gets through and ours doesn't, there is something to improve in ours.
- It replaces only the driving part: from the rover's own floor map, estimated position and goal to a speed and turn rate. It gets **no true position and no rock list**, just like our own driver.
- Train it in the repo's simple, fast simulator with random slip, delay, noise and layouts, because Webots is far too slow for the millions of steps needed. Then score both drivers with the same scorer in Webots, on layouts it never trained on, and later in Godot.
- Reward: trips and time; penalties for contacts, craters, steep tilt and slip. The safety check stays last in line for it too.
- Start small: one course and a short training run on this laptop's graphics card. If it doesn't come near our driver, I stop there and report it.
- It is for comparison in simulation only and does **not** drive the real rover, unless you decide that later.

## Step 6: prove it
- After each step: a unit test that fails without the fix, then 3 runs each on 2 affected layouts. A fix that makes another course worse comes out.
- At the end: freeze one commit, run the full test suite, then all 36 runs again at the fastest setting proven in step 0b (about 2½ h at normal speed), with a few repeated at normal speed as a check.

**Order:** 0b first, because it shortens everything after it. Then 1 and 2, side by side, because they decide most easy and easy2 runs. Then 3, then 4, the hardest and least certain. Godot (5b) can be built alongside, because it touches no navigation code. The trained driver (5c) comes last before the final proof, because it needs a scorer and simulator that are settled. The LiDAR (5) comes after 1 and 2, so its effect can be told apart from theirs.

## Later, when you have the real rover (nothing above waits for this)
- Record the IMU in fast turns: is its delay as large as the simulated one? Until then step 1 is proven in the simulator only. (Already in `TODO.md`, marked [R].)
- Run the rear camera calibration on the rover, then switch that camera on.

## Questions for you
- Slopes: may the rover also reverse slowly **above** 25°, along its own track only? That changes a safety rule, so I leave it out unless you say yes.
- Rear camera: which model is it, and roughly where does it sit (height, distance behind the centre, looking level or down)?
- LiDAR: is it the RPLIDAR A2M12, and where does it sit (distance from the rover's centre, forward and sideways)?
- LiDAR: do the tag boards or their poles reach that height? If so, it could help measure the distance to them without using walls.

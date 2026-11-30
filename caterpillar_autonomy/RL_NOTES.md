# Should the next stage use reinforcement learning?

Short answer: **not end-to-end, and not before the competition.** Use the recorded runs to tune the existing controller's ~20
parameters automatically (Bayesian optimisation over replays and simulator runs, "RL-lite"). Keep RL as a later, narrow experiment
(a residual on one low-level controller, behind the safety supervisor) once there is a simulator that matches the real sand.

This file is the reasoning, so it can be argued with.

## What RL would be asked to learn

| Part of the stack | Today | Would RL help? |
|---|---|---|
| Safety (stop on manual / e-stop / dead link / tilt / wall, spin cap, turn guards) | hand-written rules, tested every tick by `tools/fuzz_core.py` | **No.** These must be provable and explainable; a learned policy cannot be shown to never pivot past 720 deg. They stay as the last layer whatever drives. |
| Localisation (tags, IMU, encoders, LiDAR SLAM, filter) | estimation, not control | **No.** RL does not estimate; it needs a good state as input. |
| Mission order (go / dig / dump / re-localise) | a fixed plan, editable in the Behaviour tab | **No.** The rules make the order obvious; learning it buys nothing. |
| Search for a hidden tag / exploration | heuristic search (sweep, retrace, map aim) | Maybe, but the 2026 rules put all tags in the start zone: the search is now rare. |
| Driving on sand (approach gains, turn PWM, slip handling) | PID + feed-forward + auto-tuner | **Possibly**, as a *residual* (a correction added to the PID), if the simulator's sand is realistic. |
| Digging (arm depth / speed vs. load) | scripted | Possibly later, from teleoperated demonstrations (imitation learning), not from scratch. |

## Why not end-to-end

1. **The simulator is the problem.** RL needs 10^5 - 10^7 steps, which only a simulator can give, and the policy learns the
   simulator's quirks. Ours are deliberately simple (`CLAUDE.md`: "Do not tune real-rover numbers in it"): sand is a few gain /
   slip factors, Webots craters are visual only, rocks do not appear in the kinematic camera. Two things in this repo show how
   big the gap is: the head-on single-tag heading error was 5-6 deg in the kinematic simulator and near zero in Webots
   (`USAGE.md` section 18), and Webots' lens distortion is not OpenCV's model (`CALIB_LAB.md`). A policy trained on either would
   be tuned to an artefact.
2. **Few real trials, expensive mistakes.** A wall bump is -50 points; the rover is tested in short sessions. RL's exploration
   is exactly the behaviour the competition punishes.
3. **The owner wants to tweak live.** Sliders and switches (`app.PARAMS`) only make sense for a controller whose numbers mean
   something. A neural policy has no "turn a bit slower" knob.
4. **Debuggability.** Every behaviour today is a named state with a logged reason (Behaviour tab, run logs, `plot_run.py`). The
   bugs found this round (a NaN disabling the spin cap, a wrong IMU sign making the rover wiggle for 90 s) were found and fixed
   *because* the logic is explicit.

## What to do instead (in order)

1. **Tune the existing parameters automatically from data.** The recorder (`recorder.py`) and replay (`tools/replay.py`) already
   capture real runs. Score = the competition score proxy (time to points, arrival error, wall clearance, dug mass). Optimise
   ~5-20 parameters (approach gains, turn PWM, slow-down distances, avoidance margins) with Bayesian optimisation (e.g.
   `scikit-optimize` / `optuna`): 20-50 evaluations, each a simulator / Webots run or a short real trial. The auto-tuner
   (`autotune.py`) is the real-rover half of this already.
2. **Make the simulator earn trust first.** Calibrate Webots against recorded real runs: same commands in, compare the
   trajectories (the replay tool gives both). Fit slip / turn efficiency until the curves match. Only then is anything learned
   in simulation worth carrying over.
3. **If RL, then a residual on one controller.** For example the approach controller: `w = PID(bearing) + pi(state)`, with
   `|pi| <= 0.2 rad/s`, trained in Webots with domain randomisation (sand gain, slip, latency, camera noise), and the output still
   going through `SafetySupervisor.filter` and the turn guards. Easy to switch off (one toggle), easy to compare (A/B in replay).
   PPO / SAC from stable-baselines3 on a gym wrapper around `AutonomyCore` + Webots would be the tool.
4. **Digging from demonstrations.** Record teleoperated digs (load cell + arm state + current), fit a behaviour-cloning model
   for depth / speed. Again behind the mechanism's limit checks.

## Where the effort would buy more right now

* Measure the rover's camera mount (`cam_mount`, new) and pitch: object distances depend on it more than on anything learned.
* Run the fuzz harness after every change (`tools/fuzz_core.py`); it found 6 real bugs in a day.
* Calibrate the IMU / encoder signs on the rover (the new turn-direction check now stops a wrong sign within ~5 s).

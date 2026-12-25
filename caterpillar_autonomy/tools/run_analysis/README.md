# Small scripts for looking at Webots runs

Quick work scripts, no tests (except `summary.py`: `tests/test_run_summary.py`). Run them from `caterpillar_autonomy/`; `<run>` is a folder name in `logs/eval/` (label + case + layout, e.g. `lane_easy2_9x5_real_real-v0.3_1`).

| Command | Shows |
|---|---|
| `python tools/run_analysis/timeline.py <run> 0 15` | every 15 s: true place, position error, speed, state; and why it was blocked |
| `python tools/run_analysis/zoom.py <run> 46 90 2` | all messages and the error along / across between second 46 and 90 |
| `python tools/run_analysis/speed_loss.py <run> ...` | on ground driven before: metres lost to the follower, the ground speed limit, slip |
| `python tools/run_analysis/crater.py <run> medium:9x5 1` | how near body and wheels came to each crater, steepest ground |
| `python tools/run_analysis/stand_check.py` | the stuck check (`ladder.StandWatch`) replayed on the recorded runs, right and wrong alarms (the run labels are written in the file) |
| `python tools/run_analysis/summary.py <run> ...` | one run in 30 lines: result, phases, errors, standstills, aborts, stops (start here) |
| `cac.json` | the settings all competition runs of 2026-12-25 used: `--overrides @tools/run_analysis/cac.json` |

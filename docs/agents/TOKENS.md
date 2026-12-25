# Spend few tokens (people and agents)

Run from `caterpillar_autonomy/`. Ask the tools first, then read only the lines they name.

## Find code and settings: `tools/code_index.py`
| Command | Answers |
|---|---|
| `python3 tools/code_index.py reverse_limit` | where every function / class / method with that in its name is: file:first-last line, signature, docstring |
| `python3 tools/code_index.py --file core.py` | outline of one file (`--max 200` for all of a big one) |
| `python3 tools/code_index.py --callers reverse_limit` | every call or use, with the enclosing function (tests included) |
| `python3 tools/code_index.py --key terrain.route` | `config/robot.yaml`: line, value, comment, all profiles. A part of a key works too (`--key stand`) |

At most 60 lines (`--max N`). `--callers` matches the name only, not the class. Strings such as `getattr(x, "name")` are not found: grep for those.

## Look at a Webots run: `tools/run_analysis/summary.py`
`python3 tools/run_analysis/summary.py logs/eval/series3_easy2_9x5_real_real-v0.3_1` (or only the folder name; several at once): at most 30 lines per
run with result, fail reasons, contacts, phase times, largest heading / position errors, tag fixes, standstills, Nav2 aborts, safety stops.
Its times are the log's, the same as `timeline.py <run> 0 15` and `zoom.py <run> 46 90 2`: use those two to go into one moment. No ad-hoc log parsers before
that; if a number is missing often, add it to `summary.py`.

## Reading and working
- Read parts of files, at most about 150 lines at a time (`sed -n 200,320p file`). `grep -n` or the index gives the line.
- Never print `autonomy/core.py`, `config/robot.yaml`, `TODO.md` or `EXPLORER.md` whole. Never `cat` a log, `.jsonl` or `ros.log`: filter or count.
- One task per session. Between research and coding, compact: keep the file:line list and the decision, drop the output.
- Subagent reports: at most 40 lines (less when the task says so).
- Simple search ("where is X", "who calls Y"): a small model. Safety and navigation code (supervisor, stops, planner, position): the large model.

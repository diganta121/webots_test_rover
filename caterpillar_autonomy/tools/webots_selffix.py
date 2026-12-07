#!/usr/bin/env python3
"""Self-fix proof in headless Webots (PLAN_v9 part 4): inject the faults of `selffix.scenarios` (robot.yaml) and log how the rover fixes itself.

    python tools/webots_selffix.py --list
    python tools/webots_selffix.py --only baseline lidar_silence --modes competition      # a quick first look
    python tools/webots_selffix.py                                                         # every scenario in competition AND debug mode

Per scenario and mode: a temp copy of the arena world (flat printed tags; `blocked_standoff` adds a rock on the stand-off of its tag), headless
Webots started by tools/webots_launch.py (ONE at a time; waits while another Webots runs and for free memory), the faults passed to the
controller as the `faults:` override (adapters/fault_wrap.py: simulated seconds), `autonomy.mode` set to the mode under test. The run ends by
itself (CATERPILLAR_MAX_SIM_S) or earlier, once the mission has stayed in a final state for `selffix.settle_s`. Everything is read back from the
controller's RunLogger .jsonl in a temp CATERPILLAR_LOG_DIR: the fault, detection and `recovery:` events, the status samples (mission state,
command, recovery counters). Writes SELFFIX_WEBOTS.json and the generated part of SELFFIX_WEBOTS.md (between the markers; the text around them
is yours and survives a re-run). Never writes worlds/*.wbt, config/user_overrides.yaml or data/; stops only the Webots tree it started.

Definitions (sim seconds, samples are 5 Hz): detect = first log event matching selffix.detect[kind] at or after the fault starts; stop = first
status sample after the fault where the mission is not in GOTO or the rover is commanded to stand still; resume = first sample after the stop
where the mission is in GOTO and the rover is commanded to move (> `moving_mps`); done = first sample in DONE.
"""
import argparse
import glob
import json
import os
import re
import subprocess
import sys
import tempfile
import time

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, ROOT)
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
os.environ.setdefault("CATERPILLAR_CONFIG_DIR", tempfile.mkdtemp(prefix="selffix_cfg_"))      # never the repo's user_overrides.yaml / data/
os.environ.setdefault("CATERPILLAR_DATA_DIR", tempfile.mkdtemp(prefix="selffix_data_"))
import webots_launch as L  # noqa: E402
from adapters.fault_wrap import blocker_rock, parse_schedule  # noqa: E402
from autonomy.config import deep_merge, load_config  # noqa: E402

BEGIN, END = "<!-- BEGIN GENERATED (tools/webots_selffix.py) -->", "<!-- END GENERATED -->"
FINAL = ("DONE", "FAULT", "STOPPED")
MOVING_MPS = 0.02


# ---------------------------------------------------------------- reading a run log (pure functions, unit tested)
def read_log(path):
    """(events, samples) of one RunLogger .jsonl. Unreadable / half-written lines are skipped (the file is being written)."""
    ev, sm = [], []
    with open(path, encoding="utf-8", errors="replace") as fh:
        for line in fh:
            try:
                d = json.loads(line)
            except ValueError:
                continue
            if "sample" in d:
                sm.append(d)
            elif "msg" in d:
                ev.append(d)
    return ev, sm


def fault_window(faults):
    """(first fault start, last fault end) in sim seconds of a faults list; end = start for point faults (a blocked stand-off is in the world
    from t = 0); (None, None) = no faults."""
    spans = []
    for f in parse_schedule(faults):
        end = f.t + (f.dur if f.dur is not None else 0.0)
        if f.kind == "estop" and f.clear_after is not None:
            end = f.t + f.clear_after
        spans.append((f.t, end))
    return (min(s[0] for s in spans), max(s[1] for s in spans)) if spans else (None, None)


def mission_of(s):
    return s["sample"].get("mission")


def cmd_of(s):
    c = s["sample"].get("cmd") or {}
    return abs(c.get("v") or 0.0), abs(c.get("w") or 0.0)


def analyse(events, samples, faults, detect_re, moving=MOVING_MPS):
    """Everything the table needs from one run. `detect_re` = regex text of the first fault's kind."""
    t0, t1 = fault_window(faults)
    out = dict(fault_start=t0, fault_end=t1, final_state=None, final_reason="", t_end=None)
    if samples:
        last = samples[-1]["sample"]
        out.update(final_state=last.get("mission"), final_reason=str(last.get("reason") or "")[:200], t_end=samples[-1]["t"], estop_final=bool(last.get("estop")),
                   recovery=last.get("recovery") or {}, degraded=(last.get("recovery") or {}).get("degraded", []))
    out["done_t"] = next((s["t"] for s in samples if mission_of(s) == "DONE"), None)
    out["fault_state_t"] = next((s["t"] for s in samples if mission_of(s) == "FAULT"), None)
    injected = [e for e in events if e.get("cat") == "fault"]
    out["injected"] = [dict(t=e["t"], msg=e["msg"]) for e in injected]
    start = injected[0]["t"] if injected else t0
    out["fault_start_seen"] = start
    rx = re.compile(detect_re, re.I) if detect_re else None
    det = next((e for e in events if rx and start is not None and e["t"] >= start - 0.5 and e.get("cat") != "fault" and rx.search(e["msg"])), None)
    out["detected"] = bool(det)
    out["detect_t"] = det["t"] if det else None
    out["detect_msg"] = det["msg"][:160] if det else ""
    out["detect_after_s"] = round(det["t"] - start, 2) if det and start is not None else None
    ladder = [e for e in events if e.get("cat") == "recovery" and (start is None or e["t"] >= start - 0.5)]
    out["ladder"] = [dict(t=e["t"], level=e["level"], msg=e["msg"][:200]) for e in ladder]
    out["ladder_steps"] = len([e for e in ladder if re.search(r"#\d|DROPPED|restored|resum|skipping|budget", e["msg"])])
    stop = next((s for s in samples if start is not None and s["t"] >= start and (mission_of(s) != "GOTO" or cmd_of(s)[0] < moving and cmd_of(s)[1] < moving)), None)
    out["stop_t"] = stop["t"] if stop and (out["done_t"] is None or stop["t"] < out["done_t"]) else None       # the stand-still at the goal is not a stop
    resume = None
    if out["stop_t"] is not None:
        resume = next((s for s in samples if s["t"] > stop["t"] and mission_of(s) == "GOTO" and cmd_of(s)[0] > moving), None)
    out["resume_t"] = resume["t"] if resume else None
    out["resume_after_s"] = round(resume["t"] - start, 1) if resume and start is not None else None
    out["done_after_s"] = round(out["done_t"] - start, 1) if out["done_t"] is not None and start is not None else None
    after = [s for s in samples if start is not None and s["t"] >= start + 1.0]
    out["max_cmd_after_fault"] = round(max([max(cmd_of(s)) for s in after] or [0.0]), 3)
    out["estop_latched"] = bool(after) and all(s["sample"].get("estop") for s in after)
    out["errors"] = [dict(t=e["t"], msg=e["msg"][:160]) for e in events if e["level"] in ("ERROR", "CRITICAL") and e.get("cat") not in ("recovery", "safety")][:8]
    return out


def verdict(res, mode, expect, kind):
    """PASS when the final state is the expected one (and, for an E-STOP, nothing moved after it); else a FINDING with the reason."""
    want = (expect or {}).get(mode)
    got = res.get("final_state")
    if want is None:
        return "n/a", "no expectation configured"
    if kind == "estop" and (res.get("max_cmd_after_fault") or 0) > MOVING_MPS:
        return "FINDING", f"E-STOP: the rover was still commanded to move after it (max {res['max_cmd_after_fault']})"
    if kind == "estop" and not res.get("estop_final") and not any("clear" in i["msg"].lower() for i in res.get("injected", [])):
        return "FINDING", "E-STOP flag no longer set at the end of the run"
    if got != want:
        return "FINDING", f"expected {want}, ended in {got}" + (f" ({res.get('final_reason')[:90]})" if res.get("final_reason") else "")
    return "PASS", ""


# ---------------------------------------------------------------- running Webots
def other_webots_pids():
    """PIDs of webots-bin.exe processes that are running right now (they are another agent's: we never touch them)."""
    try:
        if os.name == "nt":
            out = subprocess.run(["tasklist", "/FI", "IMAGENAME eq webots-bin.exe", "/FO", "CSV", "/NH"], capture_output=True, text=True).stdout
            return [int(m.group(1)) for m in re.finditer(r'"webots-bin\.exe","(\d+)"', out)]
        out = subprocess.run(["pgrep", "-f", "webots-bin"], capture_output=True, text=True).stdout
        return [int(x) for x in out.split()]
    except (OSError, ValueError):
        return []


def webots_version(rc):
    """`Webots version: R2025a` -> "R2025a" (or "?")."""
    try:
        out = subprocess.run([L.webots_exe(rc), "--version"], capture_output=True, text=True, timeout=30).stdout
        return (re.search(r"version:\s*(\S+)", out) or [None, "?"])[1]
    except (OSError, subprocess.SubprocessError):
        return "?"


def wait_alone(max_s, log=print):
    t0 = time.time()
    while other_webots_pids():
        if time.time() - t0 > max_s:
            raise RuntimeError(f"another Webots is still running after {max_s:.0f} s: {other_webots_pids()}")
        log(f"[selffix] another Webots is running ({other_webots_pids()}): waiting")
        time.sleep(15)


def world_text(cfg, faults):
    """The arena world with flat printed tags (make_world.replace_markers) and a rock on the stand-off of every blocked_standoff fault."""
    from make_world import replace_markers, rock_node
    with open(L.world_path(L.run_config()["world"]), encoding="utf-8") as fh:
        text = fh.read()
    text = replace_markers(text, cfg, "flat")
    for i, f in enumerate(parse_schedule(faults)):
        if f.kind == "blocked_standoff":
            rock = blocker_rock(cfg, f)
            rock["uid"] = f"blocker{i}"
            text = text.rstrip() + "\n" + rock_node(rock) + "\n"
    return text


def ended_early(samples, faults, settle_s):
    """True when the mission has been in a final state for `settle_s` of simulated time and the last fault ended that long ago."""
    if not samples:
        return False
    _, t1 = fault_window(faults)
    last = samples[-1]
    if mission_of(last) not in FINAL:
        return False
    since = last["t"]
    for s in reversed(samples):
        if mission_of(s) != mission_of(last):
            break
        since = s["t"]
    return last["t"] - since >= settle_s and (t1 is None or last["t"] - t1 >= settle_s)


def run_one(scn, mode, sc, rc, keep=False, log=print):
    """One Webots run. Returns the analysed result dict (never raises for a failed run: `error` says why)."""
    faults = scn.get("faults") or []
    parse_schedule(faults)                                                    # a bad entry fails here, before Webots starts
    cfg = load_config(profile="webots")
    ov = deep_merge(deep_merge({}, sc.get("overrides") or {}), scn.get("overrides") or {})
    ov = deep_merge(ov, {"autonomy": {"mode": mode}, "faults": faults, "dashboard": {"enabled": False}})
    res = dict(scenario=scn["name"], mode=mode, faults=faults, expect=(scn.get("expect") or {}).get(mode), ok=False)
    wait_alone(float(sc["other_webots_wait_s"]), log)
    wr = L.WebotsRun(f"fix_{scn['name']}_{mode}", world_text=world_text(cfg, faults), secs=float(sc["sim_s"]), telemetry=False, dashboard=False,
                     overrides=ov, rc=rc)
    wr.log = log
    t_wall = time.time()
    events, samples = [], []
    try:
        wr.start(ready=lambda: bool(glob.glob(os.path.join(wr.log_dir, "*.jsonl"))), timeout=float(rc["ready_timeout_s"]))
        res["startup_s"] = round(wr.started_s, 1)
        while True:
            if wr.proc.poll() is not None:
                res["ended_by"] = "controller" if wr.proc.returncode == 0 else f"webots exit {wr.proc.returncode}"
                break
            files = sorted(glob.glob(os.path.join(wr.log_dir, "*.jsonl")))
            if files:
                events, samples = read_log(files[-1])
                if ended_early(samples, faults, float(sc["settle_s"])):
                    res["ended_by"] = "settled"
                    break
            if time.time() - t_wall > float(sc["wall_s"]):
                res["ended_by"] = "wall timeout"
                break
            time.sleep(float(sc["poll_s"]))
    except (RuntimeError, MemoryError, FileNotFoundError) as e:
        res["error"] = str(e)
        log(f"[selffix] ERROR {scn['name']}/{mode}: {e}")
    finally:
        res["stopped"] = wr.stop()
        res["wall_s"] = round(time.time() - t_wall, 1)
    files = sorted(glob.glob(os.path.join(wr.log_dir, "*.jsonl")))
    if files:
        events, samples = read_log(files[-1])
    kind = (parse_schedule(faults)[0].kind if faults else "")
    res.update(analyse(events, samples, faults, (sc.get("detect") or {}).get(kind, "")))
    res["controller_errors"] = wr.controller_problems()
    res["verdict"], res["why"] = verdict(res, mode, scn.get("expect"), kind) if "error" not in res else ("ERROR", res["error"][:200])
    res["excerpt"] = excerpt(events, samples, res)
    res["ok"] = res["verdict"] == "PASS"
    if keep:
        res["log_dir"] = wr.log_dir
    else:
        wr.cleanup()
    return res


# ---------------------------------------------------------------- the document
def excerpt(events, samples, res, limit=26):
    """The log lines worth reading for this run: fault injection, safety / watchdog (first of each message), recovery rungs, mission state changes."""
    out, seen = [], set()
    lo = (res.get("fault_start_seen") or 0.0) - 1.0
    for e in events:
        if e["t"] < lo:
            continue
        cat, msg = e.get("cat"), e["msg"]
        if cat in ("fault", "recovery") or (cat == "safety") or msg.startswith(("mission ", "Fault", "EMERGENCY", "watchdog", "nav TURN", "emergency")) or "FAULT" in msg:
            key = msg[:90] if cat == "recovery" else re.sub(r"[\d.]+", "#", msg)[:60]          # every recovery rung is shown, repeated safety lines once
            if key in seen:
                continue
            seen.add(key)
            out.append(f"t={e['t']:7.2f} {e['level']:5} {cat:8} {msg[:170]}")
    if len(out) > limit:
        out = out[:limit - 1] + [f"... ({len(out) - limit + 1} more)"]
    return out


def shown_stop(r):
    """The stop time of a run, unless it is only the stand-still at the goal (a result written by an older version of this tool may still hold it)."""
    st, dn = r.get("stop_t"), r.get("done_t")
    if st is None or (dn is not None and st >= dn):
        return None
    return st if (r.get("resume_after_s") is not None or r.get("final_state") != "DONE") else None      # DONE without a resume = it only stood still at the goal


def fmt(v, nd=1):
    return "-" if v is None else (f"{v:.{nd}f}" if isinstance(v, float) else str(v))


def generated_md(results, sc, meta):
    L_ = [BEGIN, "", f"Generated {meta['when']} by `python tools/webots_selffix.py` (Webots {meta['webots']}, headless, simulated seconds, "
          f"stage {meta['stage']}, mission `{json.dumps(sc['overrides'].get('mission'))}`).", "",
          "| Fault | Mode | Injected (sim s) | Detected after (s) | Ladder steps | Final mission state | Stopped at / resumed after (s) | Done after (s) | Verdict |",
          "|---|---|---|---|---|---|---|---|---|"]
    for r in results:
        inj = ", ".join(f"{f['kind']} " + (f"t={f['t']}" if "t" in f else f"tag={f.get('tag')}") + (f" dur={f['dur']}" if f.get("dur") is not None else "") for f in r["faults"]) or "none"
        rec = r.get("recovery") or {}
        kinds = [f"{k} {v}" for k, v in sorted((rec.get("by_kind") or {}).items())] + ([f"link {rec['link_resumes']}"] if rec.get("link_resumes") else [])
        steps = f"{r.get('ladder_steps', 0)} ({', '.join(kinds)})" if kinds else str(r.get("ladder_steps", 0))
        v = r["verdict"] + (f": {r['why']}" if r.get("why") else "")
        L_.append(f"| {r['scenario']} | {r['mode']} | {inj} | {fmt(r.get('detect_after_s'))}{'' if r.get('detected') else ' (not detected)' if r['faults'] else ''} | {steps} | "
                  f"{r.get('final_state')} | {fmt(shown_stop(r))} / {fmt(r.get('resume_after_s') if shown_stop(r) is not None else None)} | {fmt(r.get('done_after_s'))} | {v} |")
    L_ += ["", "Raw log excerpts (first line of each distinct message from 1 s before the fault; `fault` lines come from the injector):", ""]
    for r in results:
        L_ += [f"### {r['scenario']} / {r['mode']}  (final {r.get('final_state')}, ended by {r.get('ended_by', '?')}, {fmt(r.get('wall_s'))} s wall, "
               f"sim t_end {fmt(r.get('t_end'))})", "", "```"] + (r.get("excerpt") or ["(no log lines)"]) + ["```", ""]
        if r.get("controller_errors"):
            L_ += [f"Controller errors: {r['controller_errors'][:3]}", ""]
    L_ += [END]
    return "\n".join(L_)


def write_outputs(results, sc, meta, md_path, json_path):
    with open(json_path, "w", encoding="utf-8") as fh:
        json.dump(dict(meta=meta, scenarios=results), fh, indent=1, default=str)
    block = generated_md(results, sc, meta)
    old = open(md_path, encoding="utf-8").read() if os.path.exists(md_path) else ""
    if BEGIN in old and END in old:
        new = old[:old.index(BEGIN)] + block + old[old.index(END) + len(END):]
    else:
        new = (old.rstrip() + "\n\n" if old else "# Self-fix proof in Webots\n\n") + block + "\n"
    with open(md_path, "w", encoding="utf-8") as fh:
        fh.write(new)


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--only", nargs="+", default=None, help="scenario names (default: every selffix.scenarios entry)")
    ap.add_argument("--modes", nargs="+", default=None, choices=("competition", "debug"), help="default: the scenario's own modes (both)")
    ap.add_argument("--list", action="store_true", help="print the plan and exit (starts nothing)")
    ap.add_argument("--out", default=os.path.join(ROOT, "SELFFIX_WEBOTS.md"))
    ap.add_argument("--json", default=None, help="default: next to --out")
    ap.add_argument("--from-json", default=None, help="rebuild the document from an earlier result JSON (starts no Webots)")
    ap.add_argument("--keep", action="store_true", help="keep the run folders (world copy, controller log)")
    a = ap.parse_args(argv)
    rc, cfg = L.run_config(), load_config(profile="webots")
    sc = cfg["selffix"]
    if a.from_json:
        with open(a.from_json, encoding="utf-8") as fh:
            old = json.load(fh)
        write_outputs(old["scenarios"], sc, old["meta"], a.out, a.json or os.path.splitext(a.out)[0] + ".json")
        print(f"[selffix] rebuilt {a.out} from {a.from_json}")
        return 0
    plan = [(s, m) for s in sc["scenarios"] if not a.only or s["name"] in a.only for m in (a.modes or s.get("modes") or ["competition", "debug"])]
    unknown = sorted(set(a.only or []) - {s["name"] for s in sc["scenarios"]})
    if unknown:
        print(f"[selffix] unknown scenario(s) {unknown}; known: {[s['name'] for s in sc['scenarios']]}", file=sys.stderr)
        return 2
    for s, m in plan:
        print(f"[selffix] plan: {s['name']:18} {m:11} faults {json.dumps(s.get('faults') or [])}")
    if a.list:
        return 0
    if L.webots_exe(rc) is None:
        print("[selffix] Webots not found: set WEBOTS_EXE or webots_run.exe in config/robot.yaml", file=sys.stderr)
        return 2
    meta = dict(when=time.strftime("%Y-%m-%d %H:%M"), webots=webots_version(rc), stage=rc["stage"], runs=len(plan))
    results = []
    json_path = a.json or os.path.splitext(a.out)[0] + ".json"
    for i, (s, m) in enumerate(plan, 1):
        print(f"[selffix] ({i}/{len(plan)}) {s['name']} / {m}", flush=True)
        r = run_one(s, m, sc, rc, keep=a.keep)
        results.append(r)
        print(f"[selffix]   -> {r['verdict']} final={r.get('final_state')} detect={r.get('detect_after_s')} resume={r.get('resume_after_s')} done={r.get('done_after_s')} "
              f"ended={r.get('ended_by')} wall={r.get('wall_s')} s {r.get('why', '')}", flush=True)
        write_outputs(results, sc, meta, a.out, json_path)               # after every run: a crash keeps what is done
    bad = [r for r in results if not r["ok"]]
    print(f"[selffix] {len(results) - len(bad)}/{len(results)} as expected; written {a.out} and {json_path}")
    return 0 if not bad else 1


if __name__ == "__main__":
    sys.exit(main())

#!/usr/bin/env python3
"""One zone_eval run in at most 30 lines. Run from caterpillar_autonomy/: python3 tools/run_analysis/summary.py RUNDIR [RUNDIR...]

RUNDIR = a folder of one run (logs/eval/<name>, or just <name>) holding runs.jsonl and zeval*/ (logs/*.jsonl, ros.log). Times are log seconds (the clock of
timeline.py and zoom.py, a few seconds later than the t of the result line). Errors and standstills are measured on the truth of the simulator."""
import collections
import glob
import json
import math
import os
import re
import sys

MAX_LINES = 30
ARM = ("EXC_", "DUMP", "SETTLE")                     # mission states in which the rover stands on purpose
STILL_S, STILL_M, STILL_RAD = 10.0, 0.1, 0.2


def wrap(a):
    return math.atan2(math.sin(a), math.cos(a))


def load(path):
    """-> (samples, messages) of one core log."""
    samples, msgs = [], []
    with open(path, encoding="utf-8", errors="replace") as fh:
        for line in fh:
            try:
                q = json.loads(line)
            except ValueError:
                continue
            if "sample" in q:
                samples.append(q["sample"])
            elif q.get("msg"):
                msgs.append((float(q.get("t") or 0.0), str(q.get("cat", "")), str(q["msg"])))
    return samples, msgs


def run_part(samples):
    """From the start of the mission to its end, only samples with truth."""
    out, started = [], False
    for s in samples:
        if not s.get("truth"):
            continue
        started = started or s.get("mission") not in (None, "STOPPED", "IDLE")
        if started:
            out.append(s)
            if s.get("mission") in ("DONE", "FAULT"):
                break
    return out


def phases(samples):
    """-> [dict(dig=, carry=, ...)] per cycle: phase -> (from, to or None when the run ended inside it)."""
    if not samples:
        return []
    dig = "EXC_ARM_DOWN" if any(s.get("mission") == "EXC_ARM_DOWN" for s in samples) else "EXC_ADVANCE"
    order = ("trip", "dig", "carry", "dump")
    starts = {"dig": lambda m: m == dig, "carry": lambda m: m == "GOTO", "dump": lambda m: m == "DUMP", "trip": lambda m: m in ("GOTO", "DONE", "FAULT")}
    cycles, cur, k, t0 = [], {}, 0, samples[0]["t"]
    for s in samples:
        nxt = order[(k + 1) % 4]
        if starts[nxt](s.get("mission")):
            cur[order[k]] = (t0, s["t"])
            k, t0 = (k + 1) % 4, s["t"]
            if k == 0:
                cycles.append(cur)
                cur = {}
                if s.get("mission") != "GOTO":
                    return cycles
    cur[order[k]] = (t0, None)
    return cycles + [cur]


def turn_rate(samples, i):
    a, b = samples[max(i - 1, 0)], samples[min(i + 1, len(samples) - 1)]
    dt = b["t"] - a["t"]
    return math.degrees(wrap(b["truth"][2] - a["truth"][2])) / dt if dt > 0 else 0.0


def worst(samples, value, n=3, apart=20.0):
    """-> [(value, index)] the n largest, at least `apart` seconds from each other."""
    got = []
    for v, i in sorted(((value(s), i) for i, s in enumerate(samples) if s.get("pose")), reverse=True):
        if all(abs(samples[i]["t"] - samples[j]["t"]) >= apart for _, j in got):
            got.append((v, i))
            if len(got) == n:
                break
    return got


def common(items):
    c = collections.Counter(x for x in items if x)
    return c.most_common(1)[0][0] if c else ""


def standstills(samples, msgs):
    """-> [dict(t, s, x, y, why)]: at least STILL_S without leaving STILL_M / STILL_RAD, the arm's own work not counted."""
    out, i, n = [], 0, len(samples)
    arm = lambda s: str(s.get("mission")).startswith(ARM) or s.get("mission") == "DONE"      # noqa: E731
    while i < n:
        a = samples[i]
        j = i
        while j + 1 < n and not arm(samples[j + 1]) and math.dist(samples[j + 1]["truth"][:2], a["truth"][:2]) < STILL_M \
                and abs(wrap(samples[j + 1]["truth"][2] - a["truth"][2])) < STILL_RAD:
            j += 1
        dur = samples[j]["t"] - a["t"]
        if arm(a) or dur < STILL_S:
            i += 1
            continue
        part = samples[i:j + 1]
        lim = common((s.get("safety") or {}).get("limit") for s in part)
        said = [m for t, cat, m in msgs if a["t"] - 3 <= t <= samples[j]["t"] and cat in ("nav", "safety", "recovery", "mission")]
        why = f"{common(s.get('mission') for s in part)}/{common(s.get('nav') for s in part)}" + (f", safety '{lim}'" if lim else "") \
            + (f", log '{said[-1][:70]}'" if said else "")
        out.append(dict(t=a["t"], s=dur, x=a["truth"][0], y=a["truth"][1], why=why))
        i = j + 1
    return out


def tag_fixes(samples, cycles):
    """-> per dig: (dig start, time and true x of the last accepted tag fix before it, or None). pose.n_tag counts the accepted tag updates."""
    fixes, last = [], None
    for s in samples:
        n = (s.get("pose") or {}).get("n_tag")
        if n is None:
            continue
        if last is not None and n > last:
            fixes.append((s["t"], s["truth"][0]))
        last = n
    digs = [c["dig"][0] for c in cycles if "dig" in c]
    return [(d, next((f for f in reversed(fixes) if f[0] <= d), None)) for d in digs]


def safety_stops(samples):
    """-> {text (source): [times entered, seconds]} of every stretch in which the supervisor held the rover."""
    out, key, t = {}, "", 0.0
    for s in samples:
        q = s.get("safety") or {}
        text = re.sub(r"\s*\(.*?\)|-?\d+(\.\d+)?", "", str(q.get("limit") or "")).strip()
        stop = bool(text) and (q.get("blocked") or text.startswith(("tilt", "depth camera stale")))
        now = f"{text} ({q.get('source')})" if stop and q.get("source") else text if stop else ""
        if key:
            out[key][1] += s["t"] - t
        if now and now != key:
            out.setdefault(now, [0, 0.0])[0] += 1
        key, t = now, s["t"]
    return out


def nav2_aborts(lines):
    """-> (Counter of 'server: reason' per aborted action, number of 'collision ahead' warnings). The reason = the server's last ERROR / WARN before the abort."""
    last, aborts, ahead = {}, collections.Counter(), 0
    for line in lines:
        m = re.match(r"\[(\w+?)(?:-\d+)?\] \[(?:ERROR|WARN)\] \[[\d.]+\] \[[^\]]*\]: (.*)", line.strip())
        if not m:
            continue
        server, text = m.groups()
        if "collision ahead" in text:
            ahead += 1
        elif "Aborting handle" in text:
            aborts[f"{server}: {last.pop(server, 'no reason logged')}"] += 1
        else:
            last[server] = re.sub(r"-?\d+(\.\d+)?", "N", text)[:60]
    return aborts, ahead


def find_run(d):
    """-> (runs.jsonl record or {}, core log or None, ros.log or None, rows.jsonl of the scorer or None)."""
    rec = {}
    try:
        with open(os.path.join(d, "runs.jsonl"), encoding="utf-8") as fh:
            rec = json.loads(fh.read().strip().split("\n")[-1])
    except (OSError, ValueError):
        pass
    zs = sorted(glob.glob(os.path.join(d, "zeval*")), key=os.path.getmtime)
    mine = [z for z in zs if os.path.basename(z) == os.path.basename(str(rec.get("dir", "")).replace("\\", "/"))]
    if mine or zs:
        d = (mine or zs)[-1]
    logs = sorted(glob.glob(os.path.join(d, "logs", "*.jsonl")), key=os.path.getsize)
    ros, rows = (p if os.path.isfile(p) else None for p in (os.path.join(d, "ros.log"), os.path.join(d, "rows.jsonl")))
    return rec, logs[-1] if logs else None, ros, rows


def scorer_rows(path, samples):
    """-> the rows zone_eval scored (same errors as its result line), their t moved onto the clock of the log; else the log's own samples."""
    n = collections.Counter(tuple(s["truth"]) for s in samples)
    at = {tuple(s["truth"]): s["t"] for s in samples if n[tuple(s["truth"])] == 1}       # a standing rover repeats its truth: no clock from that
    try:
        with open(path, encoding="utf-8") as fh:
            rows = [json.loads(line) for line in fh]
        shift = sorted(at[tuple(r["truth"])] - r["t"] for r in rows if tuple(r["truth"]) in at)
        shift = shift[len(shift) // 2]
    except (OSError, TypeError, ValueError, KeyError, IndexError):
        return samples
    return [dict(t=r["t"] + shift, truth=r["truth"], pose=None if not r.get("pose") else dict(zip(("x", "y", "yaw"), r["pose"]))) for r in rows]


def capped(rows, n):
    return rows if len(rows) <= n else rows[:n - 1] + [f"  ... {len(rows) - n + 1} more"]


def summary(rundir):
    d = rundir if os.path.isdir(rundir) else os.path.join("logs", "eval", rundir)
    name = os.path.basename(os.path.normpath(d))
    if not os.path.isdir(d):
        return [f"== {name}: no such run folder"]
    rec, log, ros, scored = find_run(d)
    out = []
    if rec:
        out.append(f"== {name}: {'FAIL' if rec.get('fails') else 'PASS'}  state {rec.get('state')} t={rec.get('t')} speed={rec.get('speed')}")
        out.append("fails: " + ("; ".join(rec.get("fails") or []) or "none")[:400])
        out.append(f"contacts: rock touches {rec.get('rock_touches')}, clearance wall {rec.get('wall_clear_m')} rock {rec.get('rock_clear_m')} m, "
                   f"lethal entries {rec.get('lethal')}, jams {rec.get('jams')} ({rec.get('jam_s')} s); ellipse {rec.get('ellipse_in')}, dist {rec.get('dist_err_pct')} %")
        berm = [round(100 * x["share"]) for x in (rec.get("berm") or {}).get("dumps", [])]
        out.append(f"digs off {[x['err'] for x in rec.get('digs') or []]} m, dumps off {[x['err'] for x in rec.get('dumps') or []]} m, on berm {berm} %")
    else:
        out.append(f"== {name}: NO RESULT (no runs.jsonl record: killed or still running)")
    if log is None:
        return out + ["no core log"]
    samples, msgs = load(log)
    samples = run_part(samples)
    if not samples:
        return out + ["no samples with truth after the start"]
    cycles = phases(samples)
    rows = []
    for i, c in enumerate(cycles):
        rows.append(f"cycle {i + 1}: " + " | ".join(f"{k} {a:.0f}-" + (f"{b:.0f} ({b - a:.0f} s)" if b is not None else f"end ({samples[-1]['t'] - a:.0f} s, not finished)")
                                                    for k, (a, b) in c.items()))
    out += capped(rows, 4)
    head = lambda s: abs(math.degrees(wrap(s["pose"]["yaw"] - s["truth"][2])))                              # noqa: E731
    pos = lambda s: math.dist((s["pose"]["x"], s["pose"]["y"]), s["truth"][:2])                             # noqa: E731
    seen = scorer_rows(scored, samples) if scored else samples
    for label, fn, fmt in (("heading error (deg)", head, "{:.1f}"), ("position error (m)", pos, "{:.2f}")):
        out.append(f"largest {label}: " + ", ".join(f"{fmt.format(v)} at t={seen[i]['t']:.0f} turning {turn_rate(seen, i):+.0f} deg/s" for v, i in worst(seen, fn)))
    fixes = tag_fixes(samples, cycles)
    out.append("last tag fix before dig: " + ("; ".join(f"dig {i + 1} (t={d:.0f}) " + (f"at t={f[0]:.0f} x={f[1]:.2f}" if f else "none") for i, (d, f) in enumerate(fixes)) or "no dig"))
    still = standstills(samples, msgs)
    out.append(f"standstills over {STILL_S:.0f} s (arm work not counted): {len(still)}" + (", longest first" if len(still) > 1 else ""))
    out += capped([f"  t={q['t']:.0f} {q['s']:.0f} s at ({q['x']:.1f}, {q['y']:.1f}) {q['why']}" for q in sorted(still, key=lambda q: -q["s"])], 6)
    if ros:
        with open(ros, encoding="utf-8", errors="replace") as fh:
            aborts, ahead = nav2_aborts(fh)
        out.append(f"Nav2 aborts in ros.log: {sum(aborts.values())} ('collision ahead' warnings: {ahead})")
        out += capped([f"  {n} x {k}" for k, n in aborts.most_common()], 4)
    else:
        out.append("Nav2 aborts: no ros.log")
    stops = safety_stops(samples)
    out.append(f"safety stops: {sum(n for n, _ in stops.values())}")
    out += capped([f"  {n} x {k}, {s:.0f} s" for k, (n, s) in sorted(stops.items(), key=lambda q: -q[1][1])], 5)
    return capped(out, MAX_LINES)


if __name__ == "__main__":
    if len(sys.argv) < 2:
        sys.exit(__doc__)
    for r in sys.argv[1:]:
        print("\n".join(line[:420] for line in summary(r)))

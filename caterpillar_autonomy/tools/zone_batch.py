#!/usr/bin/env python3
"""Zone mission in the kinematic simulator, many seeds in parallel processes, optional A / B pairs (docs/PLAN_STRATEGY.md task D).

    python tools/zone_batch.py --case easy3:9x5 --seeds 1-10 --jobs 3
    python tools/zone_batch.py --case easy3:9x5 --seeds 1-10 --jobs 3 --ab @ab.json          # {"off": {overrides}, "on": {overrides}}: same seeds, both arms
    python tools/zone_batch.py --case easy:9x5 --seeds 1 2 --set mission.zones.limits.bank=false

Per run: the world and the truth come from tools/zone_eval.py (make_run), the rover (AutonomyCore) is told only what `rover` says, the result is scored
by zone_eval.score on the truth. Not covered (kinsim has no ROS): Nav2, RTAB-Map, link delays, real contact and slip. Pitfalls handled here: the simulator
config needs depth.enabled (else "depth camera stale"), score needs mission.idx as the step, zones.dig.seed is the seed (else runs do not repeat).
Windows: the workers run at below-normal priority so another simulation on the same machine keeps its speed.
"""
import argparse
import json
import math
import os
import sys
import tempfile
import time
from concurrent.futures import ProcessPoolExecutor, as_completed

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, ROOT)
sys.path.insert(0, os.path.join(ROOT, "tools"))

SAMPLE_TICKS = 6                       # one row (and one score sample) every this many control ticks


def parse_seeds(items):
    """['1-10'] or ['1', '2', '5'] -> [1..10] / [1, 2, 5]."""
    out = []
    for it in items:
        a, _, b = str(it).partition("-")
        out += list(range(int(a), int(b) + 1)) if b else [int(a)]
    return out


def set_path(d, dotted, value):
    """d['a']['b'] = value for 'a.b'; the value is read as JSON when it parses (true, 0.5, [1, 2]), else it is a string."""
    try:
        value = json.loads(value)
    except ValueError:
        pass
    keys = dotted.split(".")
    for k in keys[:-1]:
        d = d.setdefault(k, {})
    d[keys[-1]] = value


def load_overrides(text):
    """'@file.json' or an inline JSON object -> dict."""
    if not text:
        return {}
    raw = open(text[1:], encoding="utf-8").read() if text.startswith("@") else text
    out = json.loads(raw)
    if not isinstance(out, dict):
        raise ValueError("overrides must be a JSON object")
    return out


def rock_contacts(rows, rocks, length, width):
    """Number of times the rover body (a rectangle length x width) ENTERED a rock (a stay on the same rock counts once). rows: dicts with truth = [x, y, yaw]."""
    touching, n = set(), 0
    for r in rows:
        x, y, yaw = r["truth"]
        c, s = math.cos(yaw), math.sin(yaw)
        now = set()
        for i, o in enumerate(rocks):
            dx, dy = o["x"] - x, o["y"] - y
            rx, ry = c * dx + s * dy, -s * dx + c * dy             # the rock centre in the robot frame
            gap = math.hypot(max(abs(rx) - length / 2, 0.0), max(abs(ry) - width / 2, 0.0))
            if gap - o["r"] <= 0.0:
                now.add(i)
        n += len(now - touching)
        touching = now
    return n


def leg_times(digs, dumps):
    """Seconds of every leg from the times of the digs and dumps: 'out' = the way to the first dig of a cycle, 'scoop' = to a further dig,
    'back' = the way to a dump. Legs of a cycle that never dug are folded into the next event."""
    ev = sorted([(d["t"], "dig") for d in digs] + [(d["t"], "dump") for d in dumps])
    out, prev_t, prev_k = dict(out=[], scoop=[], back=[]), 0.0, "dump"
    for t, k in ev:
        key = "back" if k == "dump" else ("scoop" if prev_k == "dig" else "out")
        out[key].append(round(t - prev_t, 1))
        prev_t, prev_k = t, k
    return out


def free_mb():
    """Free physical memory in MB (None when unknown)."""
    try:
        if os.name == "nt":
            import ctypes

            class MS(ctypes.Structure):
                _fields_ = [("l", ctypes.c_ulong), ("load", ctypes.c_ulong), ("total", ctypes.c_ulonglong), ("avail", ctypes.c_ulonglong),
                            ("tpf", ctypes.c_ulonglong), ("apf", ctypes.c_ulonglong), ("tv", ctypes.c_ulonglong), ("av", ctypes.c_ulonglong), ("ave", ctypes.c_ulonglong)]
            m = MS()
            m.l = ctypes.sizeof(MS)
            ctypes.windll.kernel32.GlobalMemoryStatusEx(ctypes.byref(m))
            return m.avail / 2 ** 20
        for line in open("/proc/meminfo"):
            if line.startswith("MemAvailable"):
                return int(line.split()[1]) / 1024
    except (OSError, ValueError, AttributeError):
        pass
    return None


def lower_priority():
    if os.name == "nt":
        import ctypes
        ctypes.windll.kernel32.SetPriorityClass(ctypes.windll.kernel32.GetCurrentProcess(), 0x4000)       # BELOW_NORMAL_PRIORITY_CLASS


def run_case(case_text, seed, overrides=None, cycles=4, sim_limit=2100.0, dt=0.05, wall_limit=3600.0, out=None):
    """One zone run in kinsim -> record dict. `overrides` go to the ROVER config only (what the rover is told), never to the truth world."""
    import zone_eval as Z
    from autonomy.config import load_config
    from autonomy.core import AutonomyCore
    from autonomy.sim.kinsim import SimIO
    from autonomy.sim.terrain import deep_merge

    case = Z.parse_case(case_text)
    run = Z.make_run(case, seed, tempfile.mkdtemp(prefix="zbatch_", dir=out))
    ov = deep_merge(run["rover"], {"mission": {"cycles_total": cycles, "zones": {"dig": {"seed": seed}}}, "depth": {"enabled": True}, "runtime": {"vision_worker": "inline"}})
    ov = deep_merge(ov, overrides or {})
    rover = load_config(profile="webots", stage=6, overrides=ov)
    truth = run["cfg"]
    truth["depth"]["enabled"] = True
    truth["features"].update(depth=True, lidar=False)
    s = run["start"]
    io = SimIO(truth, seed=seed, start=dict(x=s[0], y=s[1], yaw=s[2]))
    core = AutonomyCore(rover)
    core.start(0.0)
    rows, n, t_wall = [], 0, time.time()
    note = ""
    while io.sim.t < sim_limit:
        io.advance(dt)
        cmd = core.step(io.read_frame())
        io.apply(cmd)
        n += 1
        if n % SAMPLE_TICKS == 0:
            m = io.sim
            rows.append(dict(t=m.t, truth=[m.x, m.y, m.yaw], pose=[float(v) for v in core.ekf.x[:3]], err=None, state=core.mission.state, step=core.mission.idx,
                             dist=core.dist_total, nav=core.nav.mode, lim=core.safety.info.get("limit")))
        if core.mission.state in ("DONE", "FAULT"):
            break
        if time.time() - t_wall > wall_limit:
            note = f"wall limit {wall_limit:.0f} s"
            break
    sc = Z.score(rows, run, case, cycles)
    # score() takes every SETTLE after a GOTO on a dump leg as a dump: the hold at a lane point (pass-through waypoint) looks like one. With a
    # mechanism the truth is the mission's own DUMP state.
    dumps = [dict(t=r["t"], err=round(math.hypot(r["truth"][0] - run["dump"][0], r["truth"][1] - run["dump"][1]), 3))
             for p, r in zip(rows, rows[1:]) if r["state"] == "DUMP" and p["state"] != "DUMP"]
    sc["dumps_score"], sc["dumps"] = len(sc["dumps"]), dumps
    sc["fails"] = [f for f in sc["fails"] if "dumps, planned" not in f and not f.startswith("dump ")] + ([f"{len(dumps)} dumps, planned {cycles}"] if len(dumps) != cycles else [])
    zr = core.mission.zone
    rb = rover["robot"]
    run_s = float(zr.c["run_s"])
    rec = dict(case=case_text, seed=seed, end=[round(float(v), 4) for v in (io.sim.x, io.sim.y, io.sim.yaw)], state=core.mission.state, reason=(core.mission.reason or note)[:120], t=round(io.sim.t, 1), wall_s=round(time.time() - t_wall),
               digs=len(sc["digs"]), dumps=len(sc["dumps"]), dumps_score=sc["dumps_score"], planned_digs=cycles * zr.dig_cfg["scoops"], planned_dumps=cycles,
               digs_by_run_s=sum(1 for d in sc["digs"] if d["t"] <= run_s), dumps_by_run_s=sum(1 for d in sc["dumps"] if d["t"] <= run_s),
               contacts=rock_contacts(rows, run["T"].rocks, rb["length_m"], rb["width_m"]), rock_clear_m=sc["rock_clear_m"], wall_clear_m=sc["wall_clear_m"],
               legs=leg_times(sc["digs"], sc["dumps"]), lane_changes=len(zr.lane_log), lanes=zr.lane_log[:12], cycles_log=[dict(c) for c in zr.summary],
               dig_t=[d["t"] for d in sc["digs"]], dump_t=[d["t"] for d in sc["dumps"]], fails=sc["fails"])
    return rec


def _job(args):
    arm, case, seed, overrides, kw = args
    lower_priority()
    try:
        rec = run_case(case, seed, overrides, **kw)
    except Exception as e:                                   # one broken run must not end the batch
        import traceback
        rec = dict(case=case, seed=seed, error=repr(e)[:300], tb=traceback.format_exc()[-600:], digs=0, dumps=0, t=None, contacts=None, state="ERROR")
    rec["arm"] = arm
    return rec


def _fmt(v, nd=0):
    return "-" if v is None else (f"{v:.{nd}f}" if isinstance(v, float) else str(v))


def format_table(records):
    """Plain text: one line per run (arm, seed), then the mean per arm and, with two arms, the paired difference per seed."""
    lines = ["arm      seed  digs      dumps     t_s   contacts  lanes  state  back_legs_s"]
    for r in sorted(records, key=lambda r: (r["arm"], r["seed"])):
        back = ",".join(f"{v:.0f}" for v in (r.get("legs") or {}).get("back", []))
        lines.append(f"{r['arm']:8s} {r['seed']:4d}  {r['digs']}/{r.get('planned_digs', '?')}".ljust(30) + f"{r['dumps']}/{r.get('planned_dumps', '?')}".ljust(10)
                     + f"{_fmt(r['t']):>6s}  {_fmt(r.get('contacts')):>8s}  {_fmt(r.get('lane_changes')):>5s}  {r['state']:6s} {back}")
    arms = sorted({r["arm"] for r in records}, key=[r["arm"] for r in records].index)
    for a in arms:
        rs = [r for r in records if r["arm"] == a and r["t"] is not None]
        if rs:
            m = lambda k: sum(r[k] for r in rs) / len(rs)       # noqa: E731
            lines.append(f"MEAN {a:8s} n={len(rs)} digs {m('digs'):.2f} dumps {m('dumps'):.2f} t {m('t'):.0f} contacts {m('contacts'):.2f} "
                         f"digs<=run_s {m('digs_by_run_s'):.2f} dumps<=run_s {m('dumps_by_run_s'):.2f}")
    if len(arms) == 2:
        by = {(r["arm"], r["seed"]): r for r in records}
        worse = []
        for sd in sorted({r["seed"] for r in records}):
            a, b = by.get((arms[0], sd)), by.get((arms[1], sd))
            if a and b and a["t"] is not None and b["t"] is not None:
                lines.append(f"seed {sd:3d}: digs {a['digs']} -> {b['digs']}, dumps {a['dumps']} -> {b['dumps']}, t {a['t']:.0f} -> {b['t']:.0f}, contacts {a['contacts']} -> {b['contacts']}")
                if b["digs"] < a["digs"] or b["dumps"] < a["dumps"] or b["contacts"] > a["contacts"]:
                    worse.append(sd)
        lines.append(f"seeds where {arms[1]} is worse than {arms[0]} (fewer digs / dumps or more contacts): {worse or 'none'}")
    return "\n".join(lines)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--case", default="easy3:9x5", help="terrain:size[:option], as tools/zone_eval.py")
    ap.add_argument("--seeds", nargs="+", default=["1"], help="1-10 or 1 2 5")
    ap.add_argument("--cycles", type=int, default=4)
    ap.add_argument("--jobs", type=int, default=1, help="parallel processes (about 0.7 GB each)")
    ap.add_argument("--overrides", default="", help="rover config overrides: inline JSON or @file.json")
    ap.add_argument("--set", nargs="*", default=[], help="dotted rover overrides, e.g. mission.zones.limits.bank=false")
    ap.add_argument("--ab", default="", help="@file.json {\"off\": {...}, \"on\": {...}}: every seed runs in both arms")
    ap.add_argument("--sim-limit", type=float, default=2100.0, help="simulated seconds before a run is cut off")
    ap.add_argument("--wall", type=float, default=3600.0, help="wall seconds before a run is cut off")
    ap.add_argument("--dt", type=float, default=0.05)
    ap.add_argument("--out", default="", help="folder for results.jsonl and the generated worlds (default: a temp folder)")
    ap.add_argument("--min-free-mb", type=float, default=1500.0, help="fewer jobs when less memory than this would be left")
    a = ap.parse_args()
    out = a.out or tempfile.mkdtemp(prefix="zbatch_out_")
    os.makedirs(out, exist_ok=True)
    base = load_overrides(a.overrides)
    for kv in a.set:
        set_path(base, *kv.split("=", 1))
    arms = load_overrides(a.ab) if a.ab else {"run": {}}
    if a.ab and len(arms) != 2:
        ap.error("--ab needs exactly two arms")
    from autonomy.sim.terrain import deep_merge
    kw = dict(cycles=a.cycles, sim_limit=a.sim_limit, dt=a.dt, wall_limit=a.wall, out=out)
    jobs = [(arm, a.case, sd, deep_merge(base, ov), kw) for sd in parse_seeds(a.seeds) for arm, ov in arms.items()]
    free, nproc = free_mb(), max(1, a.jobs)
    if free is not None and free - nproc * 700 < a.min_free_mb:
        nproc = max(1, int((free - a.min_free_mb) // 700))
        print(f"free memory {free:.0f} MB: {nproc} job(s) instead of {a.jobs}", flush=True)
    recs = []
    with ProcessPoolExecutor(max_workers=nproc) as ex, open(os.path.join(out, "results.jsonl"), "w") as fh:
        futs = [ex.submit(_job, j) for j in jobs]
        for f in as_completed(futs):
            r = f.result()
            recs.append(r)
            fh.write(json.dumps(r) + "\n")
            fh.flush()
            print(f"[{len(recs)}/{len(jobs)}] {r['arm']} seed {r['seed']}: digs {r['digs']} dumps {r['dumps']} t {r['t']} {r['state']} {r.get('error', '')}", flush=True)
    print(format_table(recs))
    print(f"results: {os.path.join(out, 'results.jsonl')}")


if __name__ == "__main__":
    main()

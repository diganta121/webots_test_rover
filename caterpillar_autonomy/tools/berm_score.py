#!/usr/bin/env python3
"""Does the sand land on the berm, and how many full cycles end inside the run time?  Pure functions + a reader for recorded runs.

    python tools/berm_score.py logs/eval                      # every */zeval*/logs/*.jsonl below a folder, or single files (run logs or rows.jsonl)
    python tools/berm_score.py --budget run.jsonl             # also the seconds per part of the run

Judged on the TRUE pose of the simulator. The bucket opens at arm.dump.x_m / y_m in front of the rover; the sand falls as an even disc of radius
mission.zones.berm.spread_m; the share of that disc on the berm target must be at least min_share. A full cycle = at least one scoop out of the
excavation strip, then a dump on the berm, without a manual or fault state since the start (the rules count one hands-free run).
Clock: from Start. The simulated arm is far too quick, so every dig / dump is stretched to mission.zones.clock.arm_dig_s / arm_dump_s and everything
after it moves back ("late" times below). GUESS: arm lengths, reach, arm times and spread are placeholders until they are measured on the rover.
"""
import argparse
import glob
import json
import math
import os
import sys

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, ROOT)
from autonomy.sim.pile import add as add_pile, pile_cfg  # noqa: E402
from autonomy.zone_run import BERM, CLOCK, bucket_xy, share_on  # noqa: E402

DIG_STATES = ("EXC_ARM_DOWN", "EXC_ADVANCE", "EXC_ARM_UP", "EXC_RETREAT")
STRIP_M = 1.5                    # rules: the excavation zone is the last 1.5 m of the arena


def params(cfg, W, H):
    """Everything the score needs, from the config. W, H = arena size (m); the start corner is the internal point (0, H)."""
    z = cfg["mission"].get("zones") or {}
    b, c, a = {**BERM, **(z.get("berm") or {})}, {**CLOCK, **(z.get("clock") or {})}, cfg["arm"]
    return dict(rect=(float(b["x_m"]), H - float(b["y_m"]), 0.5 * float(b["w_m"]), 0.5 * float(b["h_m"])), W=W, H=H, spread=float(b["spread_m"]), min_share=float(b["min_share"]),
                dump=(float(a["dump"]["x_m"]), float(a["dump"]["y_m"])), dig=(float(a["dig"]["reach_x_m"]), float(a["dig"]["reach_y_m"])),
                body=(0.5 * float(cfg["robot"]["length_m"]), 0.5 * float(cfg["robot"]["width_m"])), pile=(float(pile_cfg(cfg)["h_m"]), float(pile_cfg(cfg)["r_m"])),
                arm_dig_s=float(c["arm_dig_s"]), arm_dump_s=float(c["arm_dump_s"]))


def events(rows):
    """rows: dicts t, state, truth (x, y, yaw), oldest first -> [dict(kind dig | dump, t0, t1, pose)]: every arm action, with the pose at its end."""
    out, cur = [], None
    for r in rows:
        kind = "dump" if r["state"] == "DUMP" else "dig" if r["state"] in DIG_STATES else None
        if cur is not None and kind != cur["kind"]:
            cur["t1"] = r["t"]
            out.append(cur)
            cur = None
        if kind and r.get("truth"):
            cur = cur or dict(kind=kind, t0=r["t"], t1=r["t"])
            cur.update(t1=r["t"], pose=tuple(float(v) for v in r["truth"][:3]))
    return out + ([cur] if cur else [])


def pile_clear(rows, p):
    """Metres between the rover's body and the sand of its own dumps (cones of sim.pile, a GUESS), the least after the first dump; < 0 = drove into it. None: no dump."""
    piles, best, todo = [], None, [e for e in events(rows) if e["kind"] == "dump"]
    for r in rows:
        while todo and r["t"] >= todo[0]["t1"]:
            piles = add_pile(piles, *bucket_xy(todo.pop(0)["pose"], *p["dump"]), *p["pile"])
        if not r.get("truth"):
            continue
        x, y, c, s = r["truth"][0], r["truth"][1], math.cos(r["truth"][2]), math.sin(r["truth"][2])
        for q in piles:
            dx, dy = q["x"] - x, q["y"] - y
            d = math.hypot(max(0.0, abs(c * dx + s * dy) - p["body"][0]), max(0.0, abs(-s * dx + c * dy) - p["body"][1])) - q["r"]
            best = d if best is None else min(best, d)
    return None if best is None else round(best, 2)


def score(rows, p, run_s=600.0, want=3):
    """-> dict(ok, fails, cycles (full, in time), cycles_any (full, whenever), dumps, digs, end_s). p = params(...)."""
    rows = [r for r in rows if r.get("state")]
    go = next((i for i, r in enumerate(rows) if r["state"] not in ("STOPPED", "DONE")), None)
    if go is None:
        return dict(ok=False, fails=["the mission never started"], cycles=0, cycles_any=0, dumps=[], digs=[], end_s=None)
    rows, late, loaded = rows[go:], 0.0, False
    t0, stop = rows[0]["t"], next((r["t"] for r in rows if r["state"] in ("MANUAL", "FAULT")), math.inf)
    digs, dumps, full = [], [], []
    for e in events(rows):
        real = p["arm_dig_s"] if e["kind"] == "dig" else p["arm_dump_s"]
        late += max(0.0, real - (e["t1"] - e["t0"]))
        t = e["t1"] - t0 + late
        if e["kind"] == "dig":
            x, y = bucket_xy(e["pose"], *p["dig"])
            inside = 0.0 <= x <= p["W"] and 0.0 <= y <= p["H"]
            digs.append(dict(t=round(t, 1), at=[round(x, 2), round(y, 2)], in_strip=inside and x >= p["W"] - STRIP_M, beyond_wall=not inside))
            loaded = loaded or digs[-1]["in_strip"]
            continue
        x, y = bucket_xy(e["pose"], *p["dump"])
        s = share_on(p["rect"], (x, y), p["spread"])
        off = (x - p["rect"][0], y - p["rect"][1])
        d = dict(t=round(t, 1), at=[round(x, 2), round(y, 2)], off=[round(v, 2) for v in off], heading=round(math.degrees(e["pose"][2])), share=round(s, 2), loaded=loaded)
        d["full"] = loaded and s >= p["min_share"] and e["t1"] <= stop
        loaded = False
        dumps.append(d)
        full += [d] if d["full"] else []
    n = sum(d["t"] <= run_s for d in full)
    fails = [f"dump {i + 1}: only {100 * d['share']:.0f} % of the sand on the berm (bucket {d['off'][0]:+.2f}, {d['off'][1]:+.2f} m off its middle)" for i, d in enumerate(dumps) if d["share"] < p["min_share"]]
    fails += [f"dump {i + 1}: nothing dug in the excavation strip before it" for i, d in enumerate(dumps) if not d["loaded"]]
    fails += [f"dig {i + 1}: the bucket reaches beyond the arena wall" for i, d in enumerate(digs) if d["beyond_wall"]]
    if n < want:
        k = f", cycle {want} ended after {full[want - 1]['t']:.0f} s" if len(full) >= want else ""
        fails.insert(0, f"{n} full cycles inside {run_s:g} s, wanted {want}{k}")
    if math.isfinite(stop):
        fails.append(f"not hands-free: manual or fault after {stop - t0:.0f} s")
    return dict(ok=not fails, fails=fails, cycles=n, cycles_any=len(full), dumps=dumps, digs=digs, pile_clear_m=pile_clear(rows, p), end_s=round(rows[-1]["t"] - t0 + late, 1))


PARTS = ("search at the start", "drive out", "dig", "drive back", "tag check", "final turn", "dump", "turns on the spot", "standing / blocked", "recovery")


def budget(rows, p):
    """Seconds per part of a run (arm parts stretched to the realistic times), split at the end of each dump: [{part: s}, ...]. Turns on the spot,
    standing and recovery are taken OUT of the drives, so the numbers add up. The tag check counts standing and turning: the drive there is on the way back."""
    rows = [r for r in rows if r.get("state")]
    go = next((i for i, r in enumerate(rows) if r["state"] not in ("STOPPED", "DONE")), None)
    if go is None:
        return []
    out, cur, back, found, was, arm = [], dict.fromkeys(PARTS, 0.0), False, False, None, 0.0

    def close_arm(kind):
        cur["dig" if kind in DIG_STATES else "dump"] += max(0.0, (p["arm_dump_s"] if kind == "DUMP" else p["arm_dig_s"]) - arm)

    for a, b in zip(rows[go:], rows[go + 1:]):
        dt, st = b["t"] - a["t"], a["state"]
        work = st if st == "DUMP" or st in DIG_STATES else None
        if was and not work:
            close_arm(was)
            back = was != "DUMP"
            if was == "DUMP":
                out.append(cur)
                cur = dict.fromkeys(PARTS, 0.0)
            arm = 0.0
        was = work
        found = found or st == "GOTO"
        if work:
            arm += dt
            cur["dump" if st == "DUMP" else "dig"] += dt
        elif st == "RECOVER":
            cur["recovery" if found else "search at the start"] += dt
        elif st in ("STOPPED", "DONE"):
            break
        elif not (a.get("truth") and b.get("truth")) or dt <= 0:
            continue
        else:
            v = math.hypot(b["truth"][0] - a["truth"][0], b["truth"][1] - a["truth"][1]) / dt
            w = abs(math.remainder(b["truth"][2] - a["truth"][2], 2 * math.pi)) / dt
            k = "tag check" if a.get("target") == "w:z_tags" and v < 0.04 else "final turn" if back and a.get("nav") == "ALIGN" else \
                "turns on the spot" if v < 0.04 and w > 0.08 else "standing / blocked" if v < 0.02 else "drive back" if back else "drive out"
            cur[k] += dt
    if was:
        close_arm(was)
    if any(v > 0.5 for v in cur.values()):
        out.append(cur)
    return [{k: round(v, 1) for k, v in c.items()} for c in out]


def read_run(path):
    """-> (rows, (W, H)) of a run log (*.jsonl with `sample` lines) or of a rows.jsonl of zone_eval. The size is None when the file does not say."""
    rows, size = [], None
    with open(path, encoding="utf-8") as f:
        for line in f:
            try:
                r = json.loads(line)
            except ValueError:
                continue                                                     # a killed run ends in half a line
            if r.get("world"):
                a = r["world"].get("arena") or {}
                size = (a["w"], a["h"]) if a.get("w") else size
            s = r.get("sample") or (r if "state" in r and "truth" in r else None)
            if s and s.get("truth"):
                rows.append(dict(t=float(s["t"]), state=s.get("mission", s.get("state")), truth=s["truth"], pose=s.get("pose"), nav=s.get("nav"), target=s.get("target")))
    return rows, size


def main():
    from autonomy.config import load_config
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("paths", nargs="+", help="run logs, rows.jsonl, or folders to search for zeval*/logs/*.jsonl")
    ap.add_argument("--run-s", type=float, default=600.0)
    ap.add_argument("--want", type=int, default=3, help="full cycles wanted")
    ap.add_argument("--budget", action="store_true")
    ap.add_argument("--json", action="store_true", help="one JSON line per run")
    a = ap.parse_args()
    files = [f for q in a.paths for f in (sorted(glob.glob(os.path.join(q, "**", "zeval*", "logs", "*.jsonl"), recursive=True)) if os.path.isdir(q) else [q])]
    import tests  # noqa: F401  (throw-away config folder: the shipped config, not the settings of this computer)
    cfg, tot, runs = load_config(profile="webots"), [], 0
    for f in files:
        rows, size = read_run(f)
        r = score(rows, params(cfg, *(size or (9.0, 5.0))), a.run_s, a.want)
        runs += bool(r["dumps"])
        tot.append(r)
        name = os.path.relpath(f, a.paths[0]) if os.path.isdir(a.paths[0]) else f
        if a.json:
            print(json.dumps(dict(file=f, **r)))
            continue
        print(f"{'PASS' if r['ok'] else 'FAIL'} {name.split(os.sep)[0][:24]:24s} cycles in time {r['cycles']} (any time {r['cycles_any']}), dumps "
              + (" ".join(f"{100 * d['share']:.0f}%@{d['t']:.0f}s/{d['heading']}deg" for d in r["dumps"]) or "none") + f", end {r['end_s']} s")
        for b in budget(rows, params(cfg, *(size or (9.0, 5.0)))) if a.budget else []:
            print("     " + ", ".join(f"{k} {v:.0f}" for k, v in b.items() if v >= 0.5) + f" = {sum(b.values()):.0f} s")
    ds = [d for r in tot for d in r["dumps"]]
    if not a.json and ds:
        print(f"{len(tot)} runs, {runs} with a dump, {len(ds)} dumps: {sum(d['share'] >= float(BERM['min_share']) for d in ds)} on the berm, mean share {100 * sum(d['share'] for d in ds) / len(ds):.0f} %, "
              f"{sum(d['share'] < 0.05 for d in ds)} missed it completely; runs that pass: {sum(r['ok'] for r in tot)}")


if __name__ == "__main__":
    main()

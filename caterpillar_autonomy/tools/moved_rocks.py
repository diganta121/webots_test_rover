#!/usr/bin/env python3
"""Do the map and the route follow when rocks move? One zone mission in Webots on flat ground, real time.

    python3 tools/moved_rocks.py --out DIR --nav native|explorer --seed 1

Cycle 1: one rock lies on the straight line from start to excavation, one well beside it. After the first dig, while the rover is more than 1.6 m from
every old and new place, the first rock is moved off the line and the second one onto it. The rover is told nothing about rocks or about the move.
Judged on the truth: all digs and dumps done, no contact with a rock at the place where it was at that moment, and the route of the second cycle
passes the new rock (and may use the freed place). /map.png is saved just before the move and at the end, to be looked at.
"""
import argparse
import json
import math
import os
import sys
import threading
import time
import urllib.request

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(ROOT, "tools"))
import zone_eval as Z  # noqa: E402

import numpy as np  # noqa: E402

R, H = 0.17, 0.35
MOVER = '''import json
from controller import Supervisor
r = Supervisor(); ts = int(r.getBasicTimeStep()); cfg = json.load(open(%r)); root = r.getRoot().getField("children")
nodes = [root.getMFNode(i) for i in range(root.getCount())]
name = lambda n: (n.getField("name").getSFString() if n.getField("name") else "")
bot = next(n for n in nodes if n.getTypeName() in ("Robot", "Rosbot") and name(n) != "rock mover")
rocks = [next(n for n in nodes if name(n) == "moving_%%d" %% i) for i in range(len(cfg["a"]))]
far = False
while r.step(ts) != -1:
    x, y, _ = bot.getPosition()
    far = far or abs(x - cfg["dig"][0]) + abs(y - cfg["dig"][1]) < 0.6           # the first dig has been reached
    if far and all((x - p[0]) ** 2 + (y - p[1]) ** 2 > 1.6 ** 2 for p in cfg["a"] + cfg["b"]):
        for n, p in zip(rocks, cfg["b"]):
            n.getField("translation").setSFVec3f([p[0], p[1], %f])
        json.dump(dict(t=r.getTime()), open(cfg["done"], "w"))
        break
while r.step(ts) != -1:
    pass
'''


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--out", required=True)
    ap.add_argument("--nav", default="native", choices=("native", "explorer"))
    ap.add_argument("--seed", type=int, default=1)
    ap.add_argument("--cycles", type=int, default=3)
    a = ap.parse_args()
    a.out = os.path.abspath(a.out)
    os.makedirs(a.out, exist_ok=True)
    a.render, a.poll, a.sim_limit, a.wall, a.label = False, 0.3, 1500.0, 2400.0, "_moved"
    case, keep = Z.parse_case("flat:9x5"), {}
    done, conf = os.path.join(a.out, f"moved_{a.nav}_{a.seed}.json"), os.path.join(a.out, f"mover_{a.nav}_{a.seed}.json")
    if os.path.exists(done):
        os.remove(done)
    make0, score0, webots0 = Z.make_run, Z.score, Z.WebotsRun

    def make(case_, seed, tmp):
        run = make0(case_, seed, tmp)
        rng = np.random.default_rng(1000 + seed)
        s, d = np.array(run["start"][:2]), np.array(run["dig"][:2])
        u = (d - s) / np.linalg.norm(d - s)
        n = np.array([-u[1], u[0]])
        n = n if (s + 3.5 * u + 1.3 * n)[1] < 4.2 and (s + 3.5 * u + 1.3 * n)[1] > 0.8 else -n
        p1, p2 = s + (3.2 + rng.uniform(-0.2, 0.2)) * u, s + (5.0 + rng.uniform(-0.2, 0.2)) * u
        A, B = [p1, p2 + 1.3 * n], [p1 + 1.3 * n, p2]
        keep.update(a=[list(map(float, p)) for p in A], b=[list(map(float, p)) for p in B], run=run)
        json.dump(dict(a=keep["a"], b=keep["b"], dig=list(run["dig"][:2]), done=done), open(conf, "w"))
        for i, p in enumerate(keep["a"]):
            run["text"] += (f'\nSolid {{\n  translation {p[0]:.3f} {p[1]:.3f} {H / 2}\n  children [ Shape {{ appearance PBRAppearance {{ baseColor 0.45 0.43 0.40 roughness 1 metalness 0 }} '
                            f'geometry Cylinder {{ height {H} radius {R} }} }} ]\n  name "moving_{i}"\n  boundingObject Cylinder {{ height {H} radius {R} }}\n  locked TRUE\n}}\n')
        run["text"] += '\nRobot {\n  name "rock mover"\n  controller "rock_mover"\n  supervisor TRUE\n}\n'
        return run

    class Run(webots0):
        def __init__(self, *x, **k):
            super().__init__(*x, **k)
            p = os.path.join(self.dir, "controllers", "rock_mover")
            os.makedirs(p)
            open(os.path.join(p, "rock_mover.py"), "w").write(MOVER % (conf, H / 2))

    def score(rows, run, case_, cycles):
        keep["rows"] = rows
        return score0(rows, run, case_, cycles)

    Z.make_run, Z.WebotsRun, Z.score = make, Run, score
    stop = threading.Event()

    def snap():                                             # the map as the operator sees it: overwritten until the move, then a second series
        while not stop.wait(3.0):
            try:
                b = urllib.request.urlopen("http://127.0.0.1:8765/map.png", timeout=5).read()
                open(os.path.join(a.out, f"map_{a.nav}_{a.seed}_{'after' if os.path.exists(done) else 'before'}.png"), "wb").write(b)
            except Exception:
                pass
            if os.path.exists(done) and "t_move" not in keep:
                keep["t_move"] = time.time()

    threading.Thread(target=snap, daemon=True).start()
    rec = Z.run_one(case, a.seed, a, {})
    stop.set()
    rows, fails = keep.get("rows") or [], [f for f in rec.get("fails", []) if not f.startswith("path")]
    rb = keep["run"]["cfg"]["robot"]
    moved, clear, gap = os.path.exists(done), 9.0, {}
    if not moved:
        fails.append("the rocks were never moved")
    # truth time of the move: the mission rows start at 0 when Start is pressed, the simulator clock earlier; the rover is > 1.6 m away from all places
    # at the move, so the exact moment does not matter: it is after the first dig and before the next row that comes near one of them
    dig_t = rec["digs"][0]["t"] if rec.get("digs") else math.inf
    near = lambda r: min(math.hypot(r["truth"][0] - p[0], r["truth"][1] - p[1]) for p in keep["a"] + keep["b"])      # noqa: E731
    after = False
    for r in rows:
        after = after or (r["t"] > dig_t and near(r) > 1.6)
        F = Z.footprint(*r["truth"], rb["length_m"], rb["width_m"])
        for i, p in enumerate(keep["b" if after else "a"]):
            d = float(np.hypot(F[:, 0] - p[0], F[:, 1] - p[1]).min()) - R
            clear = min(clear, d)
            k = ("after" if after else "before", i)
            gap[k] = min(gap.get(k, 9.0), d)
    if clear <= 0:
        fails.append(f"touched a moved rock ({clear:.3f} m)")
    out = dict(rec, case="moved_rocks", fails=fails, moved=moved, rock_clear_m=round(clear, 3), gaps={f"{k[0]} rock {k[1]}": round(v, 2) for k, v in gap.items()}, a=keep["a"], b=keep["b"])
    with open(os.path.join(a.out, "runs.jsonl"), "a") as fh:
        fh.write(json.dumps(out, default=str) + "\n")
    print(f"{'PASS' if not fails else 'FAIL'} moved rocks {a.nav} s{a.seed}: {rec.get('state')} t={rec.get('t')} digs={[d['err'] for d in rec.get('digs', [])]} "
          f"dumps={[d['err'] for d in rec.get('dumps', [])]} rock={clear:.3f} gaps={out['gaps']} {'; '.join(fails)}", flush=True)


if __name__ == "__main__":
    main()

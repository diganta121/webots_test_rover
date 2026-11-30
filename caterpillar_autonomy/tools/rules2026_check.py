#!/usr/bin/env python3
"""2026 rules check in the kinematic simulator: tags ONLY in the start zone, excavation / dump reached as map points (waypoints).

    python tools/rules2026_check.py [--seeds 3] [--stages 4 5 5s] [--arena config/arena_2026.yaml]

Tours: "tag" = tag 2 stand-off (one tag in view) -> p:excavate (8.2 m east, no tag there) -> p:dump -> tag 1;
"reloc" (default) = p:reloc (all three start-zone tags in view: two-tag heading, ekf.pair_fix) -> p:excavate -> p:dump -> p:reloc.
Per run: success, time, TRUE position error at each arrival, the closest any corner of the rover footprint came to an arena wall
(a wall bump costs 50 points), rock contacts, crater falls. Stages: 4 = encoders + IMU + pose filter (no LiDAR), 5 = + LiDAR,
5s = + LiDAR + SLAM. The layout's rocks and craters are on (clutter).
"""
import argparse
import json
import math
import os
import sys

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, ROOT)


def wall_clearance(cfg, x, y, yaw):
    """Smallest distance from a corner of the footprint to the arena boundary (negative = through the wall)."""
    A = cfg["sim"]["arena"]
    x0, x1, y0, y1 = A["cx"] - A["w"] / 2, A["cx"] + A["w"] / 2, A["cy"] - A["h"] / 2, A["cy"] + A["h"] / 2
    L, W = cfg["robot"]["length_m"] / 2, cfg["robot"]["width_m"] / 2
    c, s = math.cos(yaw), math.sin(yaw)
    best = 1e9
    for dx, dy in ((L, W), (L, -W), (-L, W), (-L, -W)):
        px, py = x + c * dx - s * dy, y + s * dx + c * dy
        best = min(best, px - x0, x1 - px, py - y0, y1 - py)
    return best


TOURS = {"tag": [2, "p:excavate", "p:dump", 1], "reloc": ["p:reloc", "p:excavate", "p:dump", "p:reloc"]}


def run(stage_name, seed, arena, secs, tour="reloc", pair=True):
    import tests  # noqa: F401  (temp config / data dirs)
    from tests.harness import run_mission
    stage = int(stage_name[0])
    ov = {"world": {"arena_file": arena}, "mission": {"tour": TOURS[tour], "mode": "tour"}, "ekf": {"pair_fix": bool(pair)}}
    if stage_name.endswith("s"):
        ov["slam"] = {"enabled": True}
    track = dict(wall=1e9, wall_t=None)

    def hook(i, t, cfg, io, core, cmd):
        s = io.sim
        w = wall_clearance(cfg, s.x, s.y, s.yaw)
        if w < track["wall"]:
            track.update(wall=w, wall_t=round(t, 1), wall_at=(round(s.x, 2), round(s.y, 2)))

    r = run_mission(stage=stage, seed=seed, secs=secs, overrides=ov, hook=hook, clutter=True)
    return dict(stage=stage_name + ("/" + tour) + ("" if pair else "/nopair"), seed=seed, state=r["state"], reason=r["reason"], t=r["t"],
                arrivals=[(a["id"], a["pos_err"]) for a in r["arrivals"]], wall_min_m=round(track["wall"], 3),
                wall_t=track["wall_t"], wall_at=track.get("wall_at"), collided=r["collided"], min_obst=r["min_obst"], craters=r["craters"])


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--seeds", type=int, default=3)
    ap.add_argument("--stages", nargs="+", default=["4", "5", "5s"])
    ap.add_argument("--arena", default="config/arena_2026.yaml")
    ap.add_argument("--secs", type=float, default=400.0)
    ap.add_argument("--out", default="")
    ap.add_argument("--tour", default="reloc", choices=sorted(TOURS))
    ap.add_argument("--no-pair", action="store_true", help="ekf.pair_fix off (heading from single tags only)")
    a = ap.parse_args()
    rows = []
    for st in a.stages:
        for seed in range(a.seeds):
            r = run(st, seed, a.arena, a.secs, a.tour, not a.no_pair)
            rows.append(r)
            print(json.dumps(r), flush=True)
    print()
    print(f"{'stage':6s} {'done':>5s} {'t mean':>7s}  arrival error (m) per point: max over seeds   wall min (m)  rock hits")
    for st in a.stages:
        rs = [r for r in rows if r["stage"].split("/")[0] == st]
        errs = {}
        for r in rs:
            for k, e in r["arrivals"]:
                errs[k] = max(errs.get(k, 0.0), e)
        print(f"{st:6s} {sum(r['state'] == 'DONE' for r in rs):2d}/{len(rs):<2d} {sum(r['t'] for r in rs) / len(rs):7.1f}  "
              f"{', '.join(f'{k}: {v:.2f}' for k, v in errs.items()):45s} {min(r['wall_min_m'] for r in rs):8.2f}   "
              f"{sum(bool(r['collided']) for r in rs)}")
    if a.out:
        with open(a.out, "w") as f:
            f.write("".join(json.dumps(r) + "\n" for r in rows))


if __name__ == "__main__":
    main()

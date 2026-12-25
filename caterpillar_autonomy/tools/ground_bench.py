#!/usr/bin/env python3
"""How well does the depth camera tell ground from obstacles on uneven sand? Simulated depth frames with known rocks and known ground.

    python3 tools/ground_bench.py                     # the settings of config/robot.yaml
    python3 tools/ground_bench.py --plane             # the old single floor plane, for comparison

Every terrain preset x three camera mounts (the rover of 2026-12-22: 0.58 m up, tilted 5.6 deg UP; 0.37 m level; 0.58 m tilted 15 deg down)
x a depth.pitch_deg that is right, 6 deg off and 8.7 deg off (what the rover had). Counts, within 2 m:
  FALSE   obstacle points where no rock, pole, wall or ground steeper than 20 deg is within 0.2 m
  pits    real craters 20 cm and deeper with their inside in the picture, without a crater or drop-off point
  MISSED  rocks with at least 9 cm in clear view, 0.6-2.2 m ahead, without any obstacle point
"""
import argparse
import collections
import copy
import math
import os
import sys
import time
from multiprocessing import get_context

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

from autonomy.config import load_config  # noqa: E402
import cv2  # noqa: E402
cv2.setNumThreads(1)                 # one process per core here: forked or nested cv2 threads hang
from autonomy.depth import DepthProcessor  # noqa: E402
from autonomy.sim.kinsim import KinSim  # noqa: E402

TERRAINS = ("flat", "easy", "easy2", "easy3", "medium", "hard", "real")
MOUNTS = {"rover": (0.583, -5.6), "low": (0.366, 0.0), "down15": (0.583, 15.0)}
_D = load_config(profile="webots")["depth"]
MOUNTS["webots"] = (_D["z_m"], _D["pitch_deg"])                                       # the simulated rover: height and angle from config/robot.yaml
ERRS = (0.0, 6.0, -8.7)


def frame(ter, mount, k):
    z, p = MOUNTS[mount]
    rng = np.random.default_rng([TERRAINS.index(ter), list(MOUNTS).index(mount), k])
    cfg = load_config(profile="webots", stage=6, overrides={
        "sim": {"terrain": {"enabled": True, "preset": ter, "seed": k % 3, "clear_start_m": 0, "depth": {"width": 320, "height": 240, "gray": False}},
                "craters": []}, "arena_edge": {"walls": "solid"},
        "depth": {"enabled": True, "pitch_deg": p, "z_m": z, "x_m": 0.0, "min_range_m": _D["min_range_m"] if mount == "webots" else 0.3}})
    if not ter.startswith(("easy2", "easy3")):
        cfg["sim"]["obstacles"] = [dict(x=3 + 0.9 * i, y=1.0 + (i * 1.7) % 3.2, r=.1 + .02 * (i % 4), h=.12 + .02 * (i % 4)) for i in range(5)]
    for _ in range(200):
        x, y, yaw = rng.uniform(1.2, 7.8), rng.uniform(.9, 4.1), rng.uniform(-math.pi, math.pi)
        s = KinSim(cfg, start=dict(x=x, y=y, yaw=yaw))
        gap = min((math.hypot(o["x"] - x, o["y"] - y) - o["r"] for o in s.obstacles), default=9)
        if gap > .45 and max(abs(s.pitch_extra), abs(s.roll_extra)) < math.radians(22):
            break
    return cfg, s, (x, y, yaw), s.render_depth()


def score(job):
    ter, mount, k, plane, ov = job
    cfg, s, (x, y, th), fr = frame(ter, mount, k)
    out = {}
    for err in ERRS:
        c = copy.deepcopy(cfg)
        c["depth"].update(pitch_deg=MOUNTS[mount][1] + err, max_range_m=6.0)
        c["depth"]["ground"].update(ov)
        if plane:
            c["depth"]["ground"]["enabled"] = False
        p = DepthProcessor(c)
        t = time.perf_counter()
        for i in range(7):
            r = p.process(fr, i * .1)
        m = collections.Counter(n=1, ms=(time.perf_counter() - t) / 7e-3, craters=len(r.craters), edges=len(r.edges))
        P = r.obstacles
        W = np.stack([x + math.cos(th) * P[:, 0] - math.sin(th) * P[:, 1], y + math.sin(th) * P[:, 0] + math.cos(th) * P[:, 1]], 1)
        real = (W[:, 0] < .3) | (W[:, 0] > 8.7) | (W[:, 1] < .3) | (W[:, 1] > 4.7)
        for o in s.obstacles:
            real |= np.hypot(W[:, 0] - o["x"], W[:, 1] - o["y"]) < o["r"] + .2
        for q in s.truth_markers.values():
            real |= np.hypot(W[:, 0] - q["x"], W[:, 1] - q["y"]) < .3
        if len(W):
            real |= np.stack([s.terrain.slope_deg(W[:, 0] + i * .08, W[:, 1] + j * .08) for i in (-1, 0, 1) for j in (-1, 0, 1)]).max(0) > 20
        bad = ~real & (np.hypot(P[:, 0], P[:, 1]) < 2.0)
        m.update(false=int(bad.sum()), ff=int(bad.any()))
        for o in s.obstacles:
            dx, dy = o["x"] - x, o["y"] - y
            f, left = math.cos(th) * dx + math.sin(th) * dy, -math.sin(th) * dx + math.cos(th) * dy
            if not (.6 < math.hypot(f, left) < 2.2 and f > 0):
                continue
            u, hw = fr.cx - fr.fx * left / f, max(2, int(fr.fx * o["r"] / f * .6))
            if not hw < u < fr.depth.shape[1] - hw:
                continue
            col = fr.depth[:, int(u - hw):int(u + hw) + 1]
            on = (col > f - o["r"] - .06) & (col < f - o["r"] * .5)
            if on.sum() < max(2, 60 * fr.depth.size / 76800) or on.any(1).sum() * f / fr.fy < .09:
                continue
            hit = len(W) and np.min(np.hypot(W[:, 0] - o["x"], W[:, 1] - o["y"])) <= o["r"] + .15
            m.update(rocks=1, missed=int(not hit))
        C = np.vstack([r.craters, r.edges])                               # real pits (20 cm and deeper) whose inside is in the picture
        C = np.stack([x + math.cos(th) * C[:, 0] - math.sin(th) * C[:, 1], y + math.sin(th) * C[:, 0] + math.cos(th) * C[:, 1]], 1)
        p.cfg["depth"]["pitch_deg"], p._live = MOUNTS[mount][1], None
        X, Y, _, _, _ = p.points_robot(fr)
        wx, wy = x + math.cos(th) * X - math.sin(th) * Y, y + math.sin(th) * X + math.cos(th) * Y
        for q in s.terrain.features:
            if q["type"] == "crater" and q["depth"] >= 0.2 and .6 < math.hypot(q["x"] - x, q["y"] - y) < 2.2:
                if (np.hypot(wx - q["x"], wy - q["y"]) < 0.7 * q["r"]).sum() >= 15:
                    hit = len(C) and np.min(np.hypot(C[:, 0] - q["x"], C[:, 1] - q["y"])) <= q["r"] + .2
                    m.update(pits=1, pmiss=int(not hit))
        out[(err, ter)] = m
    return out


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--plane", action="store_true", help="depth.ground off: the old single floor plane")
    ap.add_argument("--n", type=int, default=20, help="frames per terrain and mount")
    ap.add_argument("--mount", nargs="*", default=["rover", "low", "down15"], choices=list(MOUNTS))
    ap.add_argument("--set", nargs="*", default=[], help="depth.ground values to try, e.g. max_slope_deg=25")
    a = ap.parse_args()
    ov = {k: float(v) for k, v in (s.split("=") for s in a.set)}
    jobs = [(t, m, k, a.plane, ov) for t in TERRAINS for m in a.mount for k in range(a.n)]
    tot = collections.OrderedDict(((e, t), collections.Counter()) for e in ERRS for t in TERRAINS)
    with get_context("spawn").Pool(max(1, (os.cpu_count() or 2) - 4)) as pool:
        for r in pool.imap_unordered(score, jobs, chunksize=4):
            for k, m in r.items():
                tot[k].update(m)
    for (e, t), m in tot.items():
        print(f"angle {e:+5.1f} deg  {t:7s} FALSE {m['false'] / m['n']:5.1f} points a frame, in {100 * m['ff'] / m['n']:3.0f} % of frames | rocks {m['rocks']:3d} "
              f"MISSED {m['missed']:3d} | crater cells {m['craters'] / m['n']:5.1f} drop-off cells {m['edges'] / m['n']:5.1f} | {m['ms'] / m['n']:.1f} ms")
    for e in ERRS:
        s = sum((m for (x, _), m in tot.items() if x == e), collections.Counter())
        print(f"TOTAL angle {e:+5.1f}: false in {s['ff']} of {s['n']} frames, rocks missed {s['missed']} of {s['rocks']}, "
              f"pits missed {s['pmiss']} of {s['pits']}, crater cells {s['craters'] / s['n']:.1f} a frame")


if __name__ == "__main__":
    main()

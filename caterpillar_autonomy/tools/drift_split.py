#!/usr/bin/env python3
"""Where the position error between tag sightings comes from, from the log of a simulator run (samples with truth): wrong heading, wrong distance, sideways.

    python tools/drift_split.py logs/eval/<label>/zeval_x/logs/<run>.jsonl [more logs]

Only steps WITHOUT a tag fix count, so what the tags do to the pose stays out. For every stretch of at least --secs seconds the error that grew is split exactly:
heading = the true way driven in the believed direction, forward = believed minus true way along the rover, side = the same across it (vectors: they can cancel)."""
import argparse
import json
import math
import os

import numpy as np


def wrap(a):
    return (a + math.pi) % (2 * math.pi) - math.pi


def read(path):
    """(t, pose, truth, number of tag fixes) of every sample with truth."""
    out = []
    with open(path, encoding="utf-8") as f:
        for line in f:
            try:
                s = json.loads(line).get("sample")
            except ValueError:
                continue
            if s and s.get("truth") and s.get("pose"):
                p = s["pose"]
                out.append([s["t"], p["x"], p["y"], p["yaw"], *s["truth"][:3], p["n_tag"] + 1000 * p.get("reinits", 0)])
    return np.array(out, float).reshape(-1, 8)


def body(P):
    """Steps of a track as (forward, sideways) and the heading in the middle of each step."""
    d = np.diff(P, axis=0)
    m = P[:-1, 2] + wrap(d[:, 2]) / 2
    return np.cos(m) * d[:, 0] + np.sin(m) * d[:, 1], -np.sin(m) * d[:, 0] + np.cos(m) * d[:, 1], m


def split(A, secs=20.0):
    """Rows (start s, length s, true way m, error grown, by heading, by distance, sideways, believed / true way, heading error at start and end in deg)."""
    if len(A) < 3:
        return np.zeros((0, 10))
    t, (pf, pl, pm), (tf, tl, tm) = A[:, 0], body(A[:, 1:4]), body(A[:, 4:7])
    c, s = np.cos, np.sin
    H = np.c_[(c(pm) - c(tm)) * tf - (s(pm) - s(tm)) * tl, (s(pm) - s(tm)) * tf + (c(pm) - c(tm)) * tl]
    F, L = np.c_[c(pm), s(pm)] * (pf - tf)[:, None], np.c_[-s(pm), c(pm)] * (pl - tl)[:, None]
    fix = np.nonzero(np.diff(A[:, 7]) != 0)[0]
    rows = []
    for a, b in zip([-1, *fix], [*fix, len(tf)]):
        a += 1
        if b - a < 1 or t[b] - t[a] < secs:
            continue
        q = slice(a, b)
        e = [float(np.hypot(*x[q].sum(0))) for x in (H + F + L, H, F, L)]
        way = np.abs(tf[q]).sum()
        rows.append([t[a], t[b] - t[a], way, *e, np.abs(pf[q]).sum() / max(way, 1e-3), *(math.degrees(wrap(A[k, 3] - A[k, 6])) for k in (a, b))])
    return np.array(rows, float).reshape(-1, 10)


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("logs", nargs="+")
    p.add_argument("--secs", type=float, default=20.0)
    o = p.parse_args()
    for path in o.logs:
        R = split(read(path), o.secs)
        print(f"{os.path.basename(path)}: {len(R)} stretches without a tag fix")
        for r in R:
            print("  from {:4.0f} s, {:3.0f} s, {:5.1f} m: error grew {:.2f} m = heading {:.2f}, distance {:.2f}, sideways {:.2f}; believed / true way {:.3f}; heading error {:+.1f} -> {:+.1f} deg".format(*r))
        if len(R):
            print("  mean: grown {:.2f}, heading {:.2f}, distance {:.2f}, sideways {:.2f} m".format(*R[:, 3:7].mean(0)))


if __name__ == "__main__":
    main()

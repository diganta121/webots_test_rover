#!/usr/bin/env python3
"""V8 FUSE: measure the RGB-D VIO in the kinematic simulator (terrain world with a textured gray image + depth).

For each scenario and seed it runs the same mission three times:
  off      vio.enabled false (the baseline: encoders / IMU / tags feed the pose filter)
  measure  vio.enabled true, use_for_odometry false (VIO runs and is logged only: its own dead-reckoning track vs the truth)
  on       vio.enabled true, use_for_odometry true (the pose filter takes the VIO speed)
and prints: pose error of the filter vs the truth (mean / final, m), the dead-reckoned VIO track error vs the truth path, the VIO
ms per frame (median / p95), how often it ran, and whether the mission finished.
    python tools/vio_kinsim_eval.py [--stage 4] [--secs 120] [--seeds 1 2] [--preset flat medium] [--json out.json]
Numbers are for THIS simulator (sand-textured synthetic ground, D435-like depth noise): not the sand of the arena."""
import argparse
import json
import math
import os
import sys

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
from tests.harness import run_mission  # noqa: E402

DEPTH = {"enabled": True, "min_range_m": 0.3, "max_range_m": 6.0, "pitch_deg": 15.0, "z_m": 0.30, "x_m": 0.1, "y_m": 0.0}


def one(variant, preset, seed, stage, secs):
    vio = {"enabled": variant != "off", "use_for_odometry": variant == "on"}
    ov = {"vio": vio, "depth": DEPTH, "sim": {"terrain": {"enabled": True, "preset": preset, "seed": seed}}}
    errs, ms = [], []

    def hook(i, t, cfg, io, core, cmd):
        e = core.ekf.x[:2]
        s = io.sim
        errs.append(math.hypot(e[0] - s.x, e[1] - s.y))
        if core.vio is not None and core.vio.vio.last:
            ms.append(core.vio.vio.last["ms"])

    r = run_mission(stage=stage, seed=seed, secs=secs, overrides=ov, hook=hook)
    core = r["core"]
    out = dict(variant=variant, preset=preset, seed=seed, state=r["state"], t=r["t"], err_mean=float(np.mean(errs)), err_final=errs[-1],
               err_max=float(np.max(errs)), collided=bool(r["collided"]))
    if core.vio is not None:
        tr, tt = core.tracks["vio"], core.tracks["truth"]
        for k in ("cmd", "imu", "enc"):                    # the other dead-reckoning tracks (never corrected by tags) against the same truth
            if core.track_seen.get(k):
                out[k + "_track_end_err"] = float(math.hypot(core.tracks[k][0] - tt[0], core.tracks[k][1] - tt[1]))
                out[k + "_dist"] = core.track_dist[k]
        out.update(vio_track_end_err=float(math.hypot(tr[0] - tt[0], tr[1] - tt[1])), vio_dist=core.track_dist["vio"], truth_dist=core.track_dist["truth"],
                   ms_p50=float(np.median(ms)) if ms else None, ms_p95=float(np.percentile(ms, 95)) if ms else None,
                   vio_stats=dict(core.vio.vio.stats), vio_error=core.vio.error)
    return out


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--stage", type=int, default=4)
    ap.add_argument("--secs", type=float, default=120.0)
    ap.add_argument("--seeds", type=int, nargs="*", default=[1, 2])
    ap.add_argument("--preset", nargs="*", default=["flat", "medium"])
    ap.add_argument("--variants", nargs="*", default=["off", "measure", "on"])
    ap.add_argument("--json")
    a = ap.parse_args()
    rows = []
    for preset in a.preset:
        for seed in a.seeds:
            for v in a.variants:
                r = one(v, preset, seed, a.stage, a.secs)
                rows.append(r)
                print(json.dumps({k: (round(x, 3) if isinstance(x, float) else x) for k, x in r.items()}), flush=True)
    if a.json:
        with open(a.json, "w") as f:
            json.dump(rows, f, indent=1, default=str)


if __name__ == "__main__":
    main()

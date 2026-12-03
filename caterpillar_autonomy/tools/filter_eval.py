#!/usr/bin/env python3
"""Pose filter reliability in whole simulated missions (kinematic simulator): EKF vs UKF vs particle filter, many seeds.

    python tools/filter_eval.py                       # 3 kinds x 4 scenarios x 6 seeds, prints a table, writes filter_eval.json
    python tools/filter_eval.py --kinds ukf pf --seeds 3 --scen wrong_start

Scenarios: normal (stage 5 tour, clean arena), clutter (rocks + craters), wrong_start (the robot really starts 0.8 m / 25 deg away from
where the config says), slip (wheel slip on sand: sim.slip higher). Per run: mission result, sim time, RMS / max / p95 position error
of the filter against the truth, heading RMS, arrival errors. Never touches config/user_overrides.yaml or data/.
"""
import argparse
import json
import math
import os
import sys
import tempfile
import time

os.environ.setdefault("CATERPILLAR_CONFIG_DIR", tempfile.mkdtemp(prefix="feval_cfg_"))
os.environ.setdefault("CATERPILLAR_DATA_DIR", tempfile.mkdtemp(prefix="feval_data_"))
ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, ROOT)

import numpy as np  # noqa: E402

from autonomy.mathutil import wrap  # noqa: E402
from tests.harness import run_mission  # noqa: E402

SCEN = {
    "normal": dict(),
    "clutter": dict(clutter=True),
    "wrong_start": dict(shift=(0.8, 0.0, math.radians(25))),
    "slip": dict(ov={"sim": {"wheel_gain_sigma": 0.15, "turn_slip": 0.7}}),     # heavy, uneven slip: odometry 15 % off, turns lose 30 %
}


def one(kind, scen, seed, stage, secs):
    sc = SCEN[scen]
    errs, herrs = [], []
    ov = {"ekf": {"kind": kind, "mode": "single"}}
    for k, v in sc.get("ov", {}).items():
        ov.setdefault(k, {}).update(v)

    def setup(cfg, io, core):
        if "shift" in sc:
            dx, dy, dth = sc["shift"]
            io.sim.x += dx
            io.sim.y += dy
            io.sim.yaw = wrap(io.sim.yaw + dth)

    def hook(i, t, cfg, io, core, cmd):
        if i % 4:
            return
        x = core.ekf.x
        s = io.sim
        errs.append(math.hypot(x[0] - s.x, x[1] - s.y))
        herrs.append(abs(wrap(x[2] - s.yaw)))

    t0 = time.time()
    r = run_mission(stage=stage, seed=seed, secs=secs, overrides=ov, setup=setup, hook=hook, clutter=sc.get("clutter", False))
    e = np.array(errs) if errs else np.zeros(1)
    late = e[len(e) // 3:] if len(e) > 3 else e                       # after the first third: has it converged?
    out = dict(kind=kind, scen=scen, seed=seed, state=r["state"], reason=r["reason"][:60], t=r["t"], wall=round(time.time() - t0, 1),
               rms=round(float(np.sqrt(np.mean(e ** 2))), 3), p95=round(float(np.percentile(e, 95)), 3), max=round(float(e.max()), 3),
               late_max=round(float(late.max()), 3), head_rms_deg=round(math.degrees(float(np.sqrt(np.mean(np.array(herrs or [0]) ** 2)))), 1),
               arrivals=[a["pos_err"] for a in r["arrivals"]], collided=r["collided"], craters=r["craters"])
    r["core"].close()
    return out


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--kinds", nargs="+", default=["ukf", "ekf", "pf"])
    ap.add_argument("--scen", nargs="+", default=list(SCEN))
    ap.add_argument("--seeds", type=int, default=6)
    ap.add_argument("--stage", type=int, default=5)
    ap.add_argument("--secs", type=float, default=300)
    ap.add_argument("--json", default=os.path.join(ROOT, "filter_eval.json"))
    a = ap.parse_args()
    rows = []
    for scen in a.scen:
        for kind in a.kinds:
            for seed in range(a.seeds):
                r = one(kind, scen, seed, a.stage, a.secs)
                rows.append(r)
                print(json.dumps(r), flush=True)
    print(f"\n{'scenario':12s} {'kind':5s} {'done':>5s} {'rms':>6s} {'p95':>6s} {'max':>6s} {'late max':>8s} {'head':>6s} {'arrive':>7s}")
    for scen in a.scen:
        for kind in a.kinds:
            rr = [r for r in rows if r["scen"] == scen and r["kind"] == kind]
            arr = [x for r in rr for x in r["arrivals"]]
            print(f"{scen:12s} {kind:5s} {sum(r['state'] == 'DONE' for r in rr):2d}/{len(rr):<2d} "
                  f"{np.median([r['rms'] for r in rr]):6.3f} {np.median([r['p95'] for r in rr]):6.3f} {max(r['max'] for r in rr):6.3f} "
                  f"{max(r['late_max'] for r in rr):8.3f} {np.median([r['head_rms_deg'] for r in rr]):6.1f} {np.median(arr) if arr else float('nan'):7.3f}")
    with open(a.json, "w") as f:
        json.dump(rows, f, indent=1)


if __name__ == "__main__":
    main()

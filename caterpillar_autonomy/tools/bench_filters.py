#!/usr/bin/env python3
"""Pose filter benchmark: cost per control tick and accuracy of EKF / UKF / particle filter and of the bank modes on the same synthetic run.

    python tools/bench_filters.py                  # 3000 ticks (150 s at 20 Hz), a tag fix every 8th tick, 5 % odometry noise + 5 % bias
    python tools/bench_filters.py --particles 500 --ticks 6000 --json filters.json

Per configuration: ms per tick (predict + IMU yaw update + a tag fix every 8th tick; p50 / p95 / mean), RMS and final position error against the truth,
mean NIS of the tag fixes (3 = consistent), and for the wrong-start test the number of tag fixes until the pose is within 0.3 m.
Never touches config/user_overrides.yaml or data/ (temporary folders).
"""
import argparse
import json
import math
import os
import sys
import tempfile
import time

os.environ.setdefault("CATERPILLAR_CONFIG_DIR", tempfile.mkdtemp(prefix="bench_cfg_"))
os.environ.setdefault("CATERPILLAR_DATA_DIR", tempfile.mkdtemp(prefix="bench_data_"))
sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

import numpy as np  # noqa: E402

from autonomy.config import load_config  # noqa: E402
from autonomy.mathutil import wrap  # noqa: E402
from autonomy.ukf import make_pose_filter  # noqa: E402


class Run:
    def __init__(self, seed, bias=0.05, tag_every=8, rng_m=2.5, tag_sigma=0.105):
        self.r = np.random.default_rng(seed)
        self.truth = np.array([2.0, 2.0, 0.0])
        self.k, self.bias, self.tag_every, self.rng_m, self.ts = 0, bias, tag_every, rng_m, tag_sigma

    def step(self):
        ds, dth = 0.02, 0.012 * math.sin(self.k / 25.0)
        th = self.truth[2] + dth / 2
        self.truth += [ds * math.cos(th), ds * math.sin(th), dth]
        self.truth[2] = wrap(self.truth[2])
        self.k += 1
        fix = None
        if self.k % self.tag_every == 0:
            fix = self.truth + self.r.normal(0, [self.ts, self.ts, 0.6 * self.ts])
            fix[2] = wrap(fix[2])
        return (ds * (1 + self.bias + 0.05 * self.r.normal()), dth + 0.004 * self.r.normal(), wrap(self.truth[2] + 0.02 * self.r.normal()), fix)


def build(name, particles):
    c = load_config(profile="webots", stage=4)["ekf"]
    cfg = load_config(profile="webots", stage=4)
    e = cfg["ekf"]
    e["pf_particles"] = particles
    if name in ("ekf", "ukf", "pf"):
        e.update(kind=name, mode="single")
    elif name == "shadow (ukf + ekf + pf)":
        e.update(kind="ukf", mode="shadow", bank=["ekf", "pf"])
    elif name == "fuse (ukf + ekf + pf)":
        e.update(mode="fuse", bank=["ukf", "ekf", "pf"])
    elif name == "chain (ukf, pf)":
        e.update(mode="chain", chain=["ukf", "pf"])
    return cfg, make_pose_filter(cfg)


def pct(v, p):
    v = sorted(v)
    return v[min(len(v) - 1, int(p / 100.0 * len(v)))]


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--ticks", type=int, default=3000)
    ap.add_argument("--particles", type=int, default=300)
    ap.add_argument("--json", default=None)
    a = ap.parse_args()
    rows = []
    names = ["ekf", "ukf", "pf", "shadow (ukf + ekf + pf)", "fuse (ukf + ekf + pf)", "chain (ukf, pf)"]
    print(f"{'filter':26s} {'p50 ms':>7s} {'p95 ms':>7s} {'mean':>6s} {'rms err m':>10s} {'final m':>8s} {'NIS':>5s} {'wrong start: fixes to <0.3 m':>30s}")
    for name in names:
        cfg, f = build(name, a.particles)
        run = Run(1)
        f.init_pose(2.0, 2.0, 0.0, 0.15, 0.1)
        ms, errs, nis = [], [], []
        for _ in range(a.ticks):
            ds, dth, yaw, fix = run.step()
            t0 = time.perf_counter()
            f.predict(ds, dth, 1.0, 0.05)
            f.update_yaw(yaw, 0.02)
            if fix is not None:
                f.update_tag(fix, run.rng_m, run.k * 0.05, 0.0)
                nis.append(getattr(f, "last_nis", 0.0))
            ms.append((time.perf_counter() - t0) * 1000.0)
            errs.append(math.hypot(f.x[0] - run.truth[0], f.x[1] - run.truth[1]))
        cfg2, g = build(name, a.particles)
        r2 = Run(7, bias=0.0, tag_every=4, tag_sigma=0.06)
        g.init_pose(2.0 + 1.6, 2.0 - 1.1, 0.5, 0.15, 0.1)
        fixes, rec = 0, None
        for _ in range(400):
            ds, dth, yaw, fix = r2.step()
            g.predict(ds, dth, 1.0, 0.05)
            if fix is not None:
                fixes += 1
                g.update_tag(fix, 2.5, r2.k * 0.05, 0.0)
                if math.hypot(g.x[0] - r2.truth[0], g.x[1] - r2.truth[1]) < 0.3:
                    rec = fixes
                    break
        row = dict(filter=name, ms_p50=round(pct(ms, 50), 3), ms_p95=round(pct(ms, 95), 3), ms_mean=round(float(np.mean(ms)), 3),
                   rms_err_m=round(float(np.sqrt(np.mean(np.square(errs[200:])))), 3), final_err_m=round(errs[-1], 3),
                   nis_mean=round(float(np.mean(nis[5:])), 2) if (len(nis) > 6 and any(nis)) else None, wrong_start_fixes=rec)
        rows.append(row)
        print(f"{name:26s} {row['ms_p50']:7.3f} {row['ms_p95']:7.3f} {row['ms_mean']:6.3f} {row['rms_err_m']:10.3f} {row['final_err_m']:8.3f} "
              f"{row['nis_mean'] if row['nis_mean'] is not None else '-':>5} {str(rec) if rec else 'not within 400 ticks':>30s}")
    print(f"\n{a.particles} particles; ticks of 0.05 s (20 Hz): a tick must stay far below 50 ms. A tag fix every 8th tick; the main run has a 5 % odometry bias.")
    if a.json:
        with open(a.json, "w") as fh:
            json.dump(rows, fh, indent=1)


if __name__ == "__main__":
    main()

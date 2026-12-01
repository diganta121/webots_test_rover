"""Depth SLAM vs LiDAR SLAM vs depth without SLAM on the cluttered tour (V7 SLAM-D1). Writes JSONL rows to stdout.
    python tools/depth_slam_eval.py > calib_lab_out/v7/dslam_eval.jsonl"""
import os, sys, math, json, tempfile
os.environ["CATERPILLAR_CONFIG_DIR"] = tempfile.mkdtemp(); os.environ["CATERPILLAR_DATA_DIR"] = tempfile.mkdtemp()
sys.path.insert(0, ".")
import numpy as np
from tests.harness import run_mission
from autonomy.mathutil import wrap
CFGS = {"L": {"features": {"lidar": True}, "depth": {"enabled": True}},
        "Dslam": {"features": {"lidar": False}, "depth": {"enabled": True}},
        "Dnoslam": {"features": {"lidar": False}, "depth": {"enabled": True}, "slam": {"range_source": "lidar"}}}
rows = []
for seed in (1, 2, 3):
    for name, ov in CFGS.items():
        errs = []
        def hook(i, t, cfg, io, core, cmd):
            if i % 20 == 0 and core.ekf.initialised:
                s = io.sim; x = core.ekf.x
                errs.append((t, math.hypot(x[0] - s.x, x[1] - s.y), abs(math.degrees(wrap(x[2] - s.yaw)))))
        ov2 = json.loads(json.dumps(ov)); ov2["mission"] = {"mode": "tour"}
        r = run_mission(6, seed=seed, secs=300, start=None, overrides=ov2, hook=hook, clutter=True)
        e = np.array([x[1] for x in errs]) if errs else np.array([np.nan])
        row = dict(cfg=name, seed=seed, state=r["state"], t=r["t"], collided=r["collided"], pos_err_mean=round(float(e.mean()), 3), pos_err_max=round(float(e.max()), 3),
                   slam=dict(r["core"].slam.stats) if r["core"].slam else None, reason=(r["reason"] or "")[:60])
        print(json.dumps(row), flush=True); rows.append(row)

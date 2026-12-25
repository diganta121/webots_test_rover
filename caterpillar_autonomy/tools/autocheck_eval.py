#!/usr/bin/env python3
"""The automatic check (autonomy/autocheck.py) in the fast simulator: one wrongly wired rover per fault. Shows what it found, what it proposed, and what
the second run says. Nothing is written outside a temporary folder.

    python tools/autocheck_eval.py                              # every fault, seed 0
    python tools/autocheck_eval.py --faults healthy --seeds 5
    python tools/autocheck_eval.py --faults "mirrored turn" -v   # every line of every run
    python tools/autocheck_eval.py --log logs/20261222_*_hardware.jsonl       # what a recorded real run says (read only)"""
import argparse
import glob
import json
import math
import os
import sys
import tempfile
import time

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, ROOT)
if __name__ == "__main__":                                              # an evaluation must never touch the rover's own settings
    os.environ["CATERPILLAR_CONFIG_DIR"] = tempfile.mkdtemp(prefix="cat_cfg_")
    os.environ["CATERPILLAR_DATA_DIR"] = tempfile.mkdtemp(prefix="cat_data_")

from autonomy.app import App  # noqa: E402
import cv2  # noqa: E402
cv2.setNumThreads(1)
from autonomy.config import deep_merge, load_config  # noqa: E402
from autonomy.sim.miswired import FAULTS, MiswiredIO  # noqa: E402
from tests.apprun import SimApp  # noqa: E402
from tests.harness import test_overrides  # noqa: E402

ARENA = """arena: {width: 9.0, height: 5.0}
start_pose: {x: 2.05, y: 2.5, heading_deg: 180.0, sigma_m: 0.15, sigma_deg: 8.0}
markers:
  0: {x: 0.05, y: 1.7, facing_deg: 0.0, center_z: 0.45, size_m: 0.18, sigma_m: 0.05}
  1: {x: 0.05, y: 2.5, facing_deg: 0.0, center_z: 0.45, size_m: 0.18, sigma_m: 0.05}
  2: {x: 0.05, y: 3.3, facing_deg: 0.0, center_z: 0.45, size_m: 0.18, sigma_m: 0.05}
tasks: {}
obstacles: []
"""


def rover(fault="healthy", seed=0, speed=20.0, more=None):
    """A running simulated rover (SimApp) with this fault, 2 m in front of three 18 cm tags. Camera height and angle about as on the real one: at 0.2 m
    height the simulated visual odometry reads only 0.6 x the distance, which the check (rightly) calls wrong."""
    broken, ov = FAULTS[fault]
    d = tempfile.mkdtemp(prefix="cat_arena_")
    with open(os.path.join(d, "a.yaml"), "w", encoding="utf-8") as f:
        f.write(ARENA)
    start = dict(x=2.05, y=2.5, yaw=math.pi)
    ov = deep_merge({"world": {"arena_file": os.path.join(d, "a.yaml")}, "sim": {"floor_texture": True, "depth_tag_boards": True, "marker_noise_m": 0.0},
                     "camera": {"z_m": 0.6, "pitch_deg": 5.0}, "depth": {"enabled": True, "z_m": 0.6, "pitch_deg": 5.0}, "vo": {"enabled": True}, "vision": {"tag_size_m": 0.18}, "encoders": {"counts_per_rev": 1000.0},
                     "dashboard": {"enabled": False}}, deep_merge(ov, more or {}))
    ov = deep_merge(test_overrides(start), ov)
    a = SimApp.__new__(SimApp)
    a.cfg = load_config(profile="webots", stage=6, overrides=ov)
    a.io = MiswiredIO(a.cfg, seed=seed, start=start, fault=broken)
    a.app = App(a.cfg, a.io, profile="webots", log_dir=tempfile.mkdtemp(prefix="cat_logs_"), overrides=ov)
    a.dt, a.speed, a._run, a.thread = 0.05, speed, False, None
    return a


def check(a, answer=lambda text, opts: opts[0], wall=240):
    """Run the step on a started rover. -> (step, seconds of rover time)"""
    st = a.app.selftest
    st.auto_answer = answer
    t0 = a.io.t
    st.run("auto_check")
    end = time.time() + wall
    while st.worker.is_alive() and time.time() < end:
        time.sleep(0.02)
    return st.step("auto_check"), a.io.t - t0


def lines(v):
    from autonomy.autocheck import WORDS
    return "\n".join(f"      {WORDS[x['state']]:<13}{x['name']:<18}{x['text']}" + (f"  -> {x['fixes']}" if x["fixes"] else "") for x in v)


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("--faults", nargs="*", default=list(FAULTS), choices=list(FAULTS))
    p.add_argument("--seeds", type=int, default=1)
    p.add_argument("--log", nargs="*")
    p.add_argument("-v", action="store_true")
    a = p.parse_args()
    if a.log is not None:
        from autonomy.autocheck_log import report
        for f in sorted(x for g in a.log for x in glob.glob(g)):
            print(f"== {os.path.basename(f)}")
            for x in report(f):
                print("  " + x)
        return
    for name in a.faults:
        for seed in range(a.seeds):
            r = rover(name, seed)
            r.start()
            s, sec = check(r)
            pose = (r.sim.x, r.sim.y, math.degrees(r.sim.yaw))
            r.stop()
            d = s["data"]
            hist = d.get("runs") or []
            ch = {c["path"]: (c["after"], c["state"]) for c in s["changes"]}
            print(f"{name} (seed {seed}): {s['status']}, {len(hist)} run(s), {sec:.0f} s; wrong first: {[k for k, x in (hist or [{}])[0].items() if x == 'wrong']}; "
                  f"changed: {json.dumps(ch)}; wrong last: {[k for k, x in (hist or [{}])[-1].items() if x == 'wrong']}; end pose {pose[0]:.2f} {pose[1]:.2f} {pose[2]:.0f}", flush=True)
            if a.v or not hist:
                print("   ", s["msg"])
                print(lines(d.get("verdicts") or []))


if __name__ == "__main__":
    main()

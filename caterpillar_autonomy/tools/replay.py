#!/usr/bin/env python3
"""Replay a recording through a FRESH core, offline, as fast as possible, and compare with what happened.

    python tools/replay.py                                    # the newest recording in recordings/
    python tools/replay.py recordings/20261130_101500_hardware_stage5
    python tools/replay.py REC --set approach.k_w=1.2 --set vision.pass_mode=all      # try a change on yesterday's run
    python tools/replay.py REC --plot                         # also draw the replayed run (tools/plot_run.py)

What it does: loads the config the recording was made with (meta.json), applies --set changes, builds a new core with the vision
worker INLINE (deterministic) and feeds it every recorded frame. Prints how far the replayed commands and poses are from the
recorded ones (RMS, first tick where they part), the navigator nodes that differ, and writes a normal run log
(logs/<time>_stage<N>_replay.jsonl) so the Runs tab / plot_run can draw it next to the original run's log.
Never drives anything and never writes config/user_overrides.yaml or data/.
"""
import argparse
import json
import math
import os
import sys
import tempfile
import time

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
os.environ.setdefault("CATERPILLAR_CONFIG_DIR", tempfile.mkdtemp(prefix="replay_cfg_"))
os.environ.setdefault("CATERPILLAR_DATA_DIR", tempfile.mkdtemp(prefix="replay_data_"))
sys.path.insert(0, ROOT)

from autonomy.config import deep_merge, load_config  # noqa: E402
from autonomy.core import AutonomyCore  # noqa: E402
from autonomy.logger import RunLogger  # noqa: E402
from autonomy.mathutil import wrap  # noqa: E402
from autonomy.recorder import RecordingReader, list_recordings  # noqa: E402


def parse_set(items):
    ov = {}
    for kv in items or []:
        k, v = kv.split("=", 1)
        try:
            v = json.loads(v)
        except ValueError:
            pass
        d = ov
        ks = k.split(".")
        for p in ks[:-1]:
            d = d.setdefault(p, {})
        d[ks[-1]] = v
    return ov


def build_cfg(meta, sets):
    saved = dict(meta.get("cfg") or {})
    for k in ("features", "profile", "stage"):
        saved.pop(k, None)                                          # re-derived by load_config from the stage
    ov = deep_merge(saved, {"memory": {"dir": os.environ["CATERPILLAR_DATA_DIR"], "load_map": False, "autosave": False, "resume_pose": False},
                            "dashboard": {"enabled": False}, "runtime": {"vision_worker": "inline"}})
    ov = deep_merge(ov, sets)
    prof = meta.get("profile") if meta.get("profile") in ("hardware", "webots") else "hardware"
    cfg = load_config(profile=prof, stage=int(meta.get("stage") or 1), overrides=ov)
    cfg["runtime"]["vision_worker"] = "inline"
    return cfg


def replay(path, sets=None, log_dir=None, quiet=False):
    rd = RecordingReader(path)
    cfg = build_cfg(rd.meta, sets or {})
    logger = RunLogger(log_dir or os.path.join(ROOT, "logs"), cfg["stage"], "replay", 5000, False)
    core = AutonomyCore(cfg, logger=logger)
    n, dv2, dw2, dp2, npos = 0, 0.0, 0.0, 0.0, 0
    first_cmd = first_pose = None
    node_diff = 0
    started = False
    t_wall = time.perf_counter()
    for fr, rec in rd:
        if not started and rec.get("mission") not in (None, "STOPPED", "IDLE"):
            core.start(fr.t)                                         # the recorded run had been started here
            started = True
        cmd = core.step(fr)
        n += 1
        rv, rw = rec["cmd"]["v"], rec["cmd"]["w"]
        dv2 += (cmd.v - rv) ** 2
        dw2 += (cmd.w - rw) ** 2
        if first_cmd is None and (abs(cmd.v - rv) > 0.05 or abs(cmd.w - rw) > 0.15):
            first_cmd = (n, round(fr.t, 2), round(cmd.v, 3), round(rv, 3), round(cmd.w, 3), round(rw, 3))
        if rec.get("pose") and core.ekf.initialised:
            x = core.ekf.x
            e = math.hypot(x[0] - rec["pose"][0], x[1] - rec["pose"][1])
            dp2 += e * e
            npos += 1
            if first_pose is None and (e > 0.1 or abs(wrap(x[2] - rec["pose"][2])) > math.radians(5)):
                first_pose = (n, round(fr.t, 2), round(e, 3))
        if rec.get("node") and core.nav.node() != rec["node"]:
            node_diff += 1
    core.close()
    logger.close()
    out = dict(recording=os.path.basename(path), ticks=n, wall_s=round(time.perf_counter() - t_wall, 1),
               rms_dv=round(math.sqrt(dv2 / max(n, 1)), 4), rms_dw=round(math.sqrt(dw2 / max(n, 1)), 4),
               rms_pose_m=round(math.sqrt(dp2 / max(npos, 1)), 4), node_differs_pct=round(100.0 * node_diff / max(n, 1), 1),
               first_cmd_divergence=first_cmd, first_pose_divergence=first_pose, log=logger.path, sets=sets or {})
    if not quiet:
        print(json.dumps(out, indent=1))
    return out


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("rec", nargs="?", help="recording folder (default: the newest in recordings/)")
    ap.add_argument("--set", action="append", help="config change for the replay, e.g. approach.k_w=1.2 (repeatable)")
    ap.add_argument("--plot", action="store_true")
    a = ap.parse_args()
    path = a.rec
    if not path:
        base = os.path.join(ROOT, "recordings")
        recs = list_recordings(base)
        if not recs:
            sys.exit("no recordings in recordings/ (Tools tab > Record, or main_real.py --record)")
        path = os.path.join(base, recs[0]["name"])
    out = replay(path, parse_set(a.set))
    if a.plot:
        from tools.plot_run import draw
        from autonomy.runlog import Run
        png = os.path.splitext(out["log"])[0] + ".png"
        draw(Run(out["log"]), png)
        print("path drawing:", png)


if __name__ == "__main__":
    main()

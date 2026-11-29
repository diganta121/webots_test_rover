#!/usr/bin/env python3
"""Run the dashboard on a RECORDING instead of the rover (nothing moves): watch yesterday's run again with today's code.

    python main_replay.py                                      # the newest recording in recordings/, real time
    python main_replay.py recordings/20261130_101500_hardware_stage5 --speed 2
    python main_replay.py REC --set vision.pass_mode=all       # with a changed setting
    python main_replay.py REC --loop

Then open http://127.0.0.1:8765. The core starts its mission where the recorded one was started. The health panel shows how far
the new commands are from the recorded ones (rms_dv / rms_dw). For a fast offline comparison use tools/replay.py.
"""
import argparse
import os
import signal
import sys

ROOT = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, ROOT)
from adapters.replay_io import ReplayIO  # noqa: E402
from autonomy.app import App  # noqa: E402
from autonomy.config import deep_merge  # noqa: E402
from autonomy.recorder import list_recordings  # noqa: E402
from tools.replay import build_cfg, parse_set  # noqa: E402


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("rec", nargs="?")
    ap.add_argument("--speed", type=float, default=1.0)
    ap.add_argument("--loop", action="store_true")
    ap.add_argument("--set", action="append")
    ap.add_argument("--port", type=int, default=None)
    a = ap.parse_args()
    path = a.rec
    if not path:
        recs = list_recordings(os.path.join(ROOT, "recordings"))
        if not recs:
            sys.exit("no recordings in recordings/")
        path = os.path.join(ROOT, "recordings", recs[0]["name"])
    io = ReplayIO(path, speed=a.speed, loop=a.loop)
    sets = parse_set(a.set)
    if a.port:
        sets = deep_merge(sets, {"dashboard": {"port": a.port}})
    cfg = build_cfg(io.meta, deep_merge(sets, {"runtime": {"vision_worker": "thread"}}))
    cfg["dashboard"]["enabled"] = True
    cfg["runtime"]["vision_worker"] = (io.meta.get("cfg") or {}).get("runtime", {}).get("vision_worker", "inline")
    app = App(cfg, io, profile="replay", overrides=sets)
    app.start_dashboard()
    signal.signal(signal.SIGINT, lambda *_: app.shutdown() or os._exit(0))
    started = False
    try:
        while True:
            app.tick()
            if not started and io.last_rec and io.last_rec.get("mission") not in (None, "STOPPED", "IDLE"):
                app.command("start")
                started = True
    finally:
        app.shutdown()


if __name__ == "__main__":
    main()

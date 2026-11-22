#!/usr/bin/env python3
"""Kinematic simulator + dashboard (no Webots needed) for quick behaviour work.
    python main_sim.py --stage 4        then open http://127.0.0.1:8765
Runs in real time (use --speed 3 to go faster)."""
import argparse
import os
import sys
import time

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from autonomy.app import App  # noqa: E402
from autonomy.config import load_config  # noqa: E402
from autonomy.sim.kinsim import SimIO  # noqa: E402


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--stage", type=int, default=6)
    ap.add_argument("--speed", type=float, default=1.0)
    ap.add_argument("--seed", type=int, default=0)
    ap.add_argument("--no-autostart", action="store_true")
    a = ap.parse_args()
    cfg = load_config(profile="webots", stage=a.stage)
    io = SimIO(cfg, seed=a.seed)
    app = App(cfg, io, profile="webots")
    app.start_dashboard()
    if not a.no_autostart:
        app.command("start")
    dt = 0.05
    try:
        while True:
            t0 = time.time()
            io.advance(dt)
            app.tick()
            time.sleep(max(0.0, dt / a.speed - (time.time() - t0)))
    except KeyboardInterrupt:
        app.shutdown()


if __name__ == "__main__":
    main()

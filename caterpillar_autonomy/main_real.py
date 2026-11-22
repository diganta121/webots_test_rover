#!/usr/bin/env python3
"""Run the autonomy stack on the REAL rover (default profile).

    python main_real.py                       # stage 1 (camera), dashboard at http://127.0.0.1:8765
    python main_real.py --stage 5             # + IMU + encoders + pose filter + LiDAR
    python main_real.py --lidar tcp://192.168.4.1:8888 --motor-port COM7
    python main_real.py --autostart           # begin the mission immediately (default: press Start in the dashboard)

The rover never moves until you press Start in the dashboard (or pass --autostart).  CH5 switch to manual always wins.
"""
import argparse
import os
import signal
import sys
import threading
import time

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from adapters.hardware import HardwareIO  # noqa: E402
from autonomy.app import App  # noqa: E402
from autonomy.config import load_config  # noqa: E402


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--stage", type=int, default=None)
    ap.add_argument("--profile", default="hardware")
    ap.add_argument("--motor-port"), ap.add_argument("--lidar"), ap.add_argument("--imu-port"), ap.add_argument("--mech-port")
    ap.add_argument("--camera", type=int, default=None)
    ap.add_argument("--autostart", action="store_true")
    ap.add_argument("--host", default=None, help="dashboard bind address, e.g. 0.0.0.0 for phone access")
    ap.add_argument("--hz", type=float, default=20.0)
    a = ap.parse_args()
    ov = {"hardware": {}, "dashboard": {}}
    if a.motor_port:
        ov["hardware"]["motor_port"] = a.motor_port
    if a.lidar:
        ov["hardware"]["lidar_port"] = a.lidar
    if a.imu_port:
        ov["hardware"]["imu_port"] = a.imu_port
    if a.mech_port:
        ov["hardware"]["mechanism_port"] = a.mech_port
    if a.camera is not None:
        ov["hardware"]["camera_index"] = a.camera
    if a.host:
        ov["dashboard"]["host"] = a.host
    cfg = load_config(profile=a.profile, stage=a.stage, overrides=ov)
    print(f"[main] stage {cfg['stage']}, profile {cfg['profile']}, features {cfg['features']}", flush=True)
    io = HardwareIO(cfg).connect()
    for p in io.problems:
        print("[warn]", p, flush=True)
    app = App(cfg, io, profile=cfg["profile"])
    app.start_dashboard()
    signal.signal(signal.SIGINT, lambda *_: app.shutdown() or os._exit(0))
    if a.autostart:
        app.command("start")
    try:
        app.run_forever(a.hz)
    finally:
        app.shutdown()


if __name__ == "__main__":
    main()

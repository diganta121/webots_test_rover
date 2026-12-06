#!/usr/bin/env python3
"""Run the autonomy stack on the REAL rover (default profile).

    python main_real.py                       # stage 1 (camera), dashboard at http://127.0.0.1:8765
    python main_real.py --stage 5             # + IMU + encoders + pose filter + LiDAR
    python main_real.py --lidar tcp://192.168.4.1:8888 --motor-port COM7
    python main_real.py --autostart           # begin the mission immediately (default: press Start in the dashboard)
    python main_real.py --depth --camera-source realsense      # RealSense colour + depth
    python main_real.py --yolo --vo           # YOLO rock/crater detection (needs a trained model) + visual odometry
Ports and the camera can also be chosen later in the dashboard Connections tab (they are remembered).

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
from autonomy.config import headless_overrides, load_config  # noqa: E402


def main(): 
    ap = argparse.ArgumentParser()
    ap.add_argument("--stage", type=int, default=None)
    ap.add_argument("--profile", default="hardware")
    ap.add_argument("--motor-port"), ap.add_argument("--lidar"), ap.add_argument("--imu-port"), ap.add_argument("--mech-port")
    ap.add_argument("--camera", type=int, default=None, help="webcam index")
    ap.add_argument("--camera-source", choices=["webcam", "realsense"], default=None)
    ap.add_argument("--depth", action="store_true", help="enable the depth camera (RealSense)")
    ap.add_argument("--yolo", action="store_true", help="enable YOLO rock / crater detection")
    ap.add_argument("--vo", action="store_true", help="enable visual odometry (measured; see vo.use_for_odometry)")
    ap.add_argument("--autostart", action="store_true")
    ap.add_argument("--record", action="store_true", help="record every control tick to recordings/ (replay: main_replay.py, tools/replay.py)")
    ap.add_argument("--host", default=None, help="dashboard bind address, e.g. 0.0.0.0 for phone access")
    ap.add_argument("--hz", type=float, default=None, help="control loop rate (default: runtime.control_hz, 50 on the rover)")
    ap.add_argument("--telemetry", action="store_true", help="stream the data to ground stations (telemetry.* in robot.yaml, TELEMETRY.md)")
    ap.add_argument("--telemetry-host", default=None, help="telemetry bind address (default 127.0.0.1; 0.0.0.0 = the LAN, trusted network only)")
    ap.add_argument("--telemetry-port", type=int, default=None)
    ap.add_argument("--no-dashboard", action="store_true", help="no local web dashboard (use with --telemetry and ground_station.py)")
    ap.add_argument("--headless-rover", action="store_true",
                    help="the rover only senses, thinks and streams: telemetry on, dashboard off, lowest-cost stream (robot.yaml headless_rover:); draw with ground_station.py")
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
    if a.telemetry or a.telemetry_host or a.telemetry_port:
        ov.setdefault("telemetry", {})["enabled"] = True
    if a.telemetry_host:
        ov["telemetry"]["host"] = a.telemetry_host
    if a.telemetry_port:
        ov["telemetry"]["port"] = a.telemetry_port
    if a.no_dashboard:
        ov.setdefault("dashboard", {})["enabled"] = False
    if a.camera_source:
        ov["camera"] = {"source": a.camera_source}
    for flag, key in ((a.depth, "depth"), (a.yolo, "yolo"), (a.vo, "vo")):
        if flag:
            ov[key] = {"enabled": True}
    if a.headless_rover:
        ov = headless_overrides(ov)
        print("[main] headless rover: telemetry on, no dashboard; open the views with python ground_station.py --rover <host>:<telemetry port>", flush=True)
    cfg = load_config(profile=a.profile, stage=a.stage, overrides=ov)
    print(f"[main] stage {cfg['stage']}, profile {cfg['profile']}, features {cfg['features']}", flush=True)
    io = HardwareIO(cfg).connect()
    for p in io.problems:
        print("[warn]", p, flush=True)
    app = App(cfg, io, profile=cfg["profile"], overrides=ov)
    app.start_dashboard()
    app.start_telemetry()
    signal.signal(signal.SIGINT, lambda *_: app.shutdown() or os._exit(0))
    if a.record:
        app.record(True)
    if a.autostart:
        app.command("start")
    try:
        app.run_forever(a.hz)
    finally:
        app.shutdown()


if __name__ == "__main__":
    main()

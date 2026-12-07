#!/usr/bin/env python3
"""Kinematic simulator + dashboard (no Webots needed) for behaviour work and practice with the dashboard.

    python main_sim.py                    stage 6, rulebook arena with rocks and craters, then open http://127.0.0.1:8765
    python main_sim.py --stage 4 --clean  no rocks / craters
    python main_sim.py --depth --yolo --vo --speed 3
    python main_sim.py --imu-mount 90 0 0     simulate an IMU mounted rotated (try the IMU mount calibration on it)

Real time by default (--speed 3 runs three times faster). Setup-tab edits change the simulated world immediately.
"""
import argparse
import os
import sys
import time

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from adapters.fault_wrap import maybe_wrap  # noqa: E402
from autonomy.app import App  # noqa: E402
from autonomy.config import headless_overrides, load_config  # noqa: E402
from autonomy.sim.kinsim import SimIO  # noqa: E402


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--stage", type=int, default=6)
    ap.add_argument("--speed", type=float, default=1.0)
    ap.add_argument("--seed", type=int, default=0)
    ap.add_argument("--no-autostart", action="store_true")
    ap.add_argument("--clean", action="store_true", help="no rocks or craters")
    ap.add_argument("--depth", action="store_true")
    ap.add_argument("--yolo", action="store_true")
    ap.add_argument("--vo", action="store_true", help="visual odometry (turns on the textured floor)")
    ap.add_argument("--imu-mount", type=float, nargs=3, metavar=("Z", "Y", "X"), help="simulated IMU mount rotation (deg)")
    ap.add_argument("--port", type=int, default=None)
    ap.add_argument("--record", action="store_true", help="record every tick to recordings/ (replay: main_replay.py, tools/replay.py)")
    ap.add_argument("--telemetry", action="store_true", help="stream the data to ground stations (telemetry.* in robot.yaml, TELEMETRY.md)")
    ap.add_argument("--telemetry-host", default=None, help="telemetry bind address (default 127.0.0.1; 0.0.0.0 = the LAN, trusted network only)")
    ap.add_argument("--telemetry-port", type=int, default=None)
    ap.add_argument("--no-dashboard", action="store_true", help="no local web dashboard (use with --telemetry and ground_station.py)")
    ap.add_argument("--headless-rover", action="store_true",
                    help="the rover only senses, thinks and streams: telemetry on, dashboard off, lowest-cost stream (robot.yaml headless_rover:); draw with ground_station.py")
    a = ap.parse_args()
    ov = {}
    if a.clean:
        ov["sim"] = {"obstacles": [], "craters": []}
    for flag, key in ((a.depth, "depth"), (a.yolo, "yolo"), (a.vo, "vo")):
        if flag:
            ov[key] = {"enabled": True}
    if a.vo:
        ov.setdefault("sim", {})["floor_texture"] = True
        ov["camera"] = {"pitch_deg": 12.0, "z_m": 0.35}
    if a.imu_mount:
        ov.setdefault("sim", {})["imu_mount_deg"] = list(a.imu_mount)
    if a.port:
        ov["dashboard"] = {"port": a.port}
    if a.telemetry or a.telemetry_host or a.telemetry_port:
        ov.setdefault("telemetry", {})["enabled"] = True
    if a.telemetry_host:
        ov["telemetry"]["host"] = a.telemetry_host
    if a.telemetry_port:
        ov["telemetry"]["port"] = a.telemetry_port
    if a.no_dashboard:
        ov.setdefault("dashboard", {})["enabled"] = False
    if a.headless_rover:
        ov = headless_overrides(ov)
        print("[main] headless rover: telemetry on, no dashboard; open the views with python ground_station.py --rover <host>:<telemetry port>", flush=True)
    cfg = load_config(profile="webots", stage=a.stage, overrides=ov)
    io = maybe_wrap(SimIO(cfg, seed=a.seed), cfg)                      # cfg['faults'] == [] (default): the plain simulator, untouched
    app = App(cfg, io, profile="webots", overrides=ov)
    if hasattr(io, "attach"):
        io.attach(app.command, lambda *a_, **k: app.core.log(*a_, **k))
    app.start_dashboard()
    app.start_telemetry()
    if a.record:
        app.record(True)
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

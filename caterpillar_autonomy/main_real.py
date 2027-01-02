#!/usr/bin/env python3
"""Run the autonomy stack on the REAL rover (default profile).

    python main_real.py                       # stage 1 (camera), dashboard at http://127.0.0.1:8765
    python main_real.py --stage 5             # + IMU + encoders + pose filter + LiDAR
    python main_real.py --lidar tcp://192.168.4.1:8888 --motor-port COM7
    python main_real.py --autostart           # begin the mission immediately (default: press Start in the dashboard)
    python main_real.py --depth --camera-source realsense      # RealSense colour + depth
    python main_real.py --yolo --vo           # YOLO rock/crater detection (needs a trained model) + visual odometry
    python main_real.py --mode debug          # first runs: a fault stops and waits for you (default = autonomy.mode in robot.yaml)
    python tools/rover_preflight.py [same flags]   # read-only GO / NO-GO check, run it first (ROVER_DAY.md)
Ports and the camera can also be chosen later in the dashboard Connections tab (they are remembered).

The rover never moves until you press Start in the dashboard (or pass --autostart).  CH5 switch to manual always wins.
"""
import argparse
import os
import signal
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from adapters.hardware import HardwareIO  # noqa: E402
from autonomy.app import App  # noqa: E402
from autonomy.auth import get_token, is_loopback, token_env_name  # noqa: E402
from autonomy.cli_overrides import add_config_args, overrides_from_args  # noqa: E402
from autonomy.config import headless_overrides, load_config  # noqa: E402
from autonomy.runinfo import start_lines  # noqa: E402

MODE_TEXT = {"debug": "DEBUG: a fault stops the rover and waits for you (recommended for first runs)",
             "competition": "COMPETITION: bounded self-recovery, carries on without a human"}


def startup_banner(cfg, args, mode_from_flag=False):
    """The lines printed before anything connects: what this run will be. Never prints the token value (only whether one is set)."""
    from autonomy.app import STAGE_NAMES
    f, cam = cfg["features"], cfg["camera"]
    mode = "competition" if cfg["autonomy"]["mode"] == "competition" else "debug"
    dash, tele, sec = cfg["dashboard"], cfg["telemetry"], cfg["security"]
    cam_txt = "off (this stage has no camera)" if not f["camera"] else (
        f"{cam['source']}" + (f", index {cfg['hardware']['camera_index']}" if cam["source"] == "webcam" else ""))
    lidar_txt = f"ON ({cfg['lidar'].get('kind', 'delta2c')}, port {cfg['hardware']['lidar_port']})" if f["lidar"] else "off"
    listeners = [] if not dash["enabled"] else [dash["host"]]
    if tele["enabled"]:
        listeners.append(tele["host"])
    tok = "set" if get_token(sec) else "NOT set"
    if not get_token(sec) and any(not is_loopback(h) for h in listeners):
        tok += "  <-- a listener is open to the network without a password"
    if dash["enabled"]:
        shown = "127.0.0.1" if dash["host"] in ("0.0.0.0", "") else dash["host"]
        dash_txt = f"http://{shown}:{dash['port']}  (bind {dash['host']})"
    else:
        dash_txt = "off (--no-dashboard)"
    st = int(cfg["stage"])
    lines = ["=" * 78,
             f" CATERPILLAR ROVER  profile {cfg['profile']}" + (f"  BOT {cfg['bot']}" if cfg.get("bot") else ""),
             f"  mode      : {mode}  [{MODE_TEXT[mode]}]  ({'--mode' if mode_from_flag else 'config autonomy.mode'})",
             f"  stage     : {st}  ({STAGE_NAMES[st]})" + ("" if f.get("motion") else "   NOTHING MOVES"),
             f"  camera    : {cam_txt}",
             f"  lidar     : {lidar_txt}",
             f"  depth     : {'on' if f['depth'] else 'off'}   yolo: {'on' if f['yolo'] else 'off'}   visual odometry: {'on' if f['vo'] else 'off'}",
             f"  token     : {token_env_name(sec)} {tok}",
             f"  dashboard : {dash_txt}",
             f"  telemetry : {('listening on %s:%s' % (tele['host'], tele['port'])) if tele['enabled'] else 'off'}",
             "  start     : " + ("--autostart: the mission begins IMMEDIATELY" if args.autostart else "the rover does not move until you press Start in the dashboard"),
             f"  record    : {'yes (recordings/)' if args.record else 'no'}",
             "  safety    : CH5 > 1500 = manual always wins. Wheels lifted + power cut-off within reach + E-STOP tested, before Start.",
             "=" * 78]
    return lines


def main():
    ap = argparse.ArgumentParser(description="Run the autonomy stack on the REAL rover (default profile).")
    add_config_args(ap)
    ap.add_argument("--autostart", action="store_true")
    ap.add_argument("--record", action="store_true", help="record every control tick to recordings/ (replay: main_replay.py, tools/replay.py)")
    ap.add_argument("--hz", type=float, default=None, help="control loop rate (default: runtime.control_hz, 50 on the rover)")
    ap.add_argument("--headless-rover", action="store_true",
                    help="the rover only senses, thinks and streams: telemetry on, dashboard off, lowest-cost stream (robot.yaml headless_rover:); draw with ground_station.py")
    a = ap.parse_args()
    os.environ.setdefault("CATERPILLAR_BOT", "final")     # the competition bot unless another is named (CATERPILLAR_BOT= for none)
    ov = overrides_from_args(a)
    if a.headless_rover:
        ov = headless_overrides(ov)
        print("[main] headless rover: telemetry on, no dashboard; open the views with python ground_station.py --rover <host>:<telemetry port>", flush=True)
    cfg = load_config(profile=a.profile, stage=a.stage, overrides=ov)
    print("\n".join(startup_banner(cfg, a, mode_from_flag=bool(a.mode))), flush=True)
    print("\n".join(start_lines(cfg)), flush=True)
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

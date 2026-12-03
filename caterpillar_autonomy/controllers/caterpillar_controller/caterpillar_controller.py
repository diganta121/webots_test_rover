"""Webots controller for the Caterpillar rover world.

Starts EVERYTHING the world offers (camera, LiDAR, IMU, encoders, simulated mechanism) at stage 6 and a web dashboard:
    http://127.0.0.1:8765      (printed again in the Webots console)
Keyboard in the 3D view:  S = start mission,  X = emergency stop,  C = clear stop,  R = retry.
Change the stage with the dashboard, or set STAGE below / the CATERPILLAR_STAGE environment variable.
Use worlds/lunar_arena.wbt (made by tools/make_world.py) for the rulebook arena with rocks, craters and supervisor truth.
"""
import os
import sys

ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), "..", ".."))
sys.path.insert(0, ROOT)

try:
    from controller import Supervisor as Robot  # noqa: E402  (provided by Webots; a Supervisor IS a Robot and has getSelf() for the ground truth)
except ImportError:
    from controller import Robot  # noqa: E402

from adapters.webots_io import WebotsIO  # noqa: E402
from autonomy.app import App  # noqa: E402
from autonomy.config import load_config  # noqa: E402

STAGE = int(os.environ.get("CATERPILLAR_STAGE", "6"))
AUTOSTART = os.environ.get("CATERPILLAR_AUTOSTART", "1") == "1"
DASHBOARD = os.environ.get("CATERPILLAR_DASHBOARD", "1") == "1"
PORT = int(os.environ.get("CATERPILLAR_PORT", "0") or 0)                 # tools/webots_calib_check.py uses its own dashboard port
EXTRA = os.environ.get("CATERPILLAR_OVERRIDES")                          # JSON config overrides (tools/webots_calib_check.py)


def main():
    robot = Robot()
    import json
    from autonomy.config import deep_merge
    ov = {"dashboard": {"enabled": DASHBOARD}}
    if PORT:
        ov["dashboard"]["port"] = PORT
    if EXTRA:
        ov = deep_merge(ov, json.loads(EXTRA))
    cfg = load_config(profile="webots", stage=STAGE, overrides=ov)
    io = WebotsIO(robot, cfg)
    app = App(cfg, io, profile="webots", stage=STAGE, overrides=ov, log_dir=os.environ.get("CATERPILLAR_LOG_DIR") or None)   # tools: own log folder
    app.start_dashboard()
    if AUTOSTART:
        app.command("start")
    ts = io.ts
    step_every = max(1, int(cfg["webots"]["control_period_ms"] // ts))
    n = 0
    while robot.step(ts) != -1:
        n += 1
        for ch in io.poll_keys():
            if ch == "S":
                app.command("start")
            elif ch == "X":
                app.command("estop")
            elif ch == "C":
                app.command("clear_estop")
            elif ch == "R":
                app.command("retry")
        io.estop = app.core.estop
        if n % step_every == 0:
            app.tick()
    app.shutdown()


main()

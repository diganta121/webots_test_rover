"""Webots controller for the Caterpillar rover world.

Starts EVERYTHING the world offers (camera, LiDAR, IMU, encoders, simulated mechanism) at stage 6 and a web dashboard:
    http://127.0.0.1:8765      (printed again in the Webots console)
Keyboard in the 3D view:  S = start mission,  X = emergency stop,  C = clear stop,  R = retry.
Change the stage with the dashboard, or set STAGE below / the CATERPILLAR_STAGE environment variable.
Headless / scripted runs (tools/webots_run.py): CATERPILLAR_TELEMETRY=1 (+ _TELEMETRY_HOST / _TELEMETRY_PORT) streams the telemetry, CATERPILLAR_MAX_SIM_S
ends the run by itself; every switch is listed in adapters/webots_env.py.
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

from adapters.fault_wrap import maybe_wrap  # noqa: E402
from adapters.webots_env import max_sim_seconds, overrides_from_env  # noqa: E402
from adapters.webots_io import WebotsIO  # noqa: E402
from autonomy.app import App  # noqa: E402
from autonomy.config import load_config  # noqa: E402

STAGE = int(os.environ.get("CATERPILLAR_STAGE", "6"))
AUTOSTART = os.environ.get("CATERPILLAR_AUTOSTART", "1") == "1"


def main():
    robot = Robot()
    ov = overrides_from_env()                                              # dashboard / telemetry / JSON overrides from the environment
    max_s = max_sim_seconds()
    cfg = load_config(profile="webots", stage=STAGE, overrides=ov)
    io = maybe_wrap(WebotsIO(robot, cfg), cfg)                            # cfg['faults'] == [] (default): the plain adapter, untouched
    app = App(cfg, io, profile="webots", stage=STAGE, overrides=ov, log_dir=os.environ.get("CATERPILLAR_LOG_DIR") or None)   # tools: own log folder
    if hasattr(io, "attach"):
        io.attach(app.command, lambda *a, **k: app.core.log(*a, **k))      # fault injection (SELFFIX_WEBOTS.md): E-STOP + the run log
    app.start_dashboard()
    app.start_telemetry()                                                  # no-op unless telemetry.enabled (CATERPILLAR_TELEMETRY=1)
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
        if max_s and robot.getTime() >= max_s:
            print(f"[webots] CATERPILLAR_MAX_SIM_S reached ({max_s:g} s of simulated time): ending the run", flush=True)
            break
    app.shutdown()
    if max_s and hasattr(robot, "simulationQuit"):
        robot.simulationQuit(0)                                            # a Supervisor can close Webots itself: a scripted run then ends cleanly


main()

"""Webots controller for the Caterpillar rover world.

Starts EVERYTHING the world offers (camera, LiDAR, IMU, encoders, simulated mechanism) at stage 6 and a web dashboard:
    http://127.0.0.1:8765      (printed again in the Webots console)
Keyboard in the 3D view:  S = start mission,  X = emergency stop,  C = clear stop,  R = retry.
Change the stage with the dashboard, or set STAGE below / the CATERPILLAR_STAGE environment variable.
Headless / scripted runs (tools/webots_run.py): CATERPILLAR_TELEMETRY=1 (+ _TELEMETRY_HOST / _TELEMETRY_PORT) streams the telemetry, CATERPILLAR_MAX_SIM_S
ends the run by itself; every switch is listed in adapters/webots_env.py.
Use worlds/lunar_arena.wbt (made by tools/make_world.py) for the rulebook arena with rocks, craters and supervisor truth.
ROS mode: CATERPILLAR_IO_SERVER=1 makes this controller the hardware host for the ROS 2 nodes (autonomy/ioserver.py, docs/ROS2_DESIGN.md);
CATERPILLAR_IO_HOST overrides where the nodes listen. Started by scripts/rover.ps1 up webots. Without the switch nothing above changes.
"""
import os
import sys
import time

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
from autonomy.config import deep_merge, load_config  # noqa: E402
from autonomy.ioserver import IoServer  # noqa: E402
from autonomy.ros_profile import ros_overrides  # noqa: E402

STAGE = int(os.environ.get("CATERPILLAR_STAGE", "6"))
AUTOSTART = os.environ.get("CATERPILLAR_AUTOSTART", "1") == "1"
IO_SERVER = os.environ.get("CATERPILLAR_IO_SERVER", "0") == "1"   # ROS mode: this controller is the hardware host (docs/ROS2_DESIGN.md)
IO_REPORT_S = 5.0                                                  # sim seconds between the io-server status lines


def run_io_server(robot, max_s):
    """CATERPILLAR_IO_SERVER=1: the controller serves the ROS nodes through autonomy/ioserver.py (the same host as io_server.py).
    No App, no dashboard, no telemetry; the drive commands go to the Webots wheels through the motor gate.
    Keyboard in the 3D view: X = local e-stop (held until C), C = release."""
    ov = deep_merge(ros_overrides("webots"), overrides_from_env())
    ov["dashboard"] = {"enabled": False}
    ov["telemetry"] = {"enabled": False}
    cfg = load_config(profile="webots", stage=STAGE, overrides=ov)
    io = maybe_wrap(WebotsIO(robot, cfg), cfg)
    host = os.environ.get("CATERPILLAR_IO_HOST") or None
    server = IoServer(io, cfg, "webots", "webots", STAGE, clock="source", host=host).start()
    ts = io.ts
    step_every = max(1, int(cfg["webots"]["control_period_ms"] // ts))
    n = 0
    next_report = 0.0
    t_wall, t_sim = None, 0.0
    try:
        while robot.step(ts) != -1:
            n += 1
            for ch in io.poll_keys():
                if ch == "X":
                    server.gate.estop_local = True
                    print("[webots] E-STOP (keyboard X): the motors are held until C", flush=True)
                elif ch == "C":
                    server.gate.estop_local = False
                    print("[webots] e-stop released (keyboard C)", flush=True)
            if n % step_every == 0:
                server.step()
            now = robot.getTime()
            # never ahead of the wall clock: before the nodes connect Webots can run ~100x real time even with --mode=realtime, and the
            # parked rover then creeps for hundreds of simulated seconds (measured 0.45 m and 98 deg before the first command)
            wall = time.monotonic()
            if t_wall is None or now - t_sim < wall - t_wall - 0.5:
                t_wall, t_sim = wall, now                          # first step, or slower than real time: no catching up
            elif now - t_sim > wall - t_wall:
                time.sleep(min(now - t_sim - (wall - t_wall), 0.1))
            if now >= next_report:
                next_report = now + IO_REPORT_S
                up = ",".join(role for role, ok in server.connected().items() if ok) or "none"
                g = server.gate.status
                print(f"[webots] t={now:.1f} s  nodes: {up}  gate v={g['v']} w={g['w']} {g['limit']}", flush=True)
            if max_s and now >= max_s:
                print(f"[webots] CATERPILLAR_MAX_SIM_S reached ({max_s:g} s of simulated time): ending the run", flush=True)
                break
    finally:
        server.close()


def main():
    robot = Robot()
    if IO_SERVER:
        max_s = max_sim_seconds()
        run_io_server(robot, max_s)
        if max_s and hasattr(robot, "simulationQuit"):
            robot.simulationQuit(0)
        return
    ov = overrides_from_env()                                            # dashboard / telemetry / JSON overrides from the environment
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

"""The simulated garage tour in (scaled) real time, with the telemetry stream on, the spatio-temporal voxel layer (stvl) and optionally the
terrain layer enabled: the source for RViz screenshots and the voxel growth / decay numbers (ROS_BRIDGE.md "Map layers"). Not used by the rover.

  python tools/garage_stream.py                       # 127.0.0.1:8770, speed 2, stvl.decay_s from robot.yaml, until Ctrl-C
  python tools/garage_stream.py --secs 300 --speed 4 --decay 30
  python tools/garage_stream.py --terrain             # also the terrain layer (see ROS_BRIDGE.md: the tour then faults NO_PATH at the partition)
  python tools/garage_stream.py --port 0              # a free port (printed)

Then, in the ROS environment (ROS_SETUP.md): `python -m ros_bridge.node` and `rviz2 -d ros_bridge/rviz/stvl.rviz`. Every default below is
read from config/robot.yaml (telemetry.*, stvl.*, terrain.*); the flags only override them for this run.
"""
import argparse
import os
import sys
import time

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
from autonomy.app import App  # noqa: E402
from autonomy.config import load_config  # noqa: E402
from autonomy.sim.kinsim import SimIO  # noqa: E402
from tools.map_eval import garage_overrides  # noqa: E402


def build(a):
    """(cfg, io, app) for the garage tour, depth + LiDAR, stvl on, telemetry listening, no dashboard."""
    import tempfile
    ov = garage_overrides(tempfile.mkdtemp(prefix="garage_stream_"), True, False)
    ov["stvl"] = {"enabled": True}
    if a.decay is not None:
        ov["stvl"]["decay_s"] = a.decay
    if a.terrain:
        ov["terrain"] = {"enabled": True}
    ov["telemetry"] = {"enabled": True, "host": a.host, "port": a.port}
    ov["dashboard"] = {"enabled": False}
    start = dict(x=1.0, y=1.0, yaw=0.0)
    cfg = load_config(profile="webots", stage=6, overrides=ov)
    io = SimIO(cfg, seed=a.seed, start=start)
    app = App(cfg, io, profile="webots", overrides=ov)
    return cfg, io, app


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--host", default="127.0.0.1")
    ap.add_argument("--port", type=int, default=8770, help="0 = a free port")
    ap.add_argument("--speed", type=float, default=2.0, help="simulated seconds per wall second")
    ap.add_argument("--secs", type=float, default=0.0, help="stop after this many simulated seconds (0 = until Ctrl-C)")
    ap.add_argument("--decay", type=float, default=None, help="stvl.decay_s for this run (default: robot.yaml)")
    ap.add_argument("--terrain", action="store_true", help="terrain.enabled on (feeds the planner: on this tour it ends in FAULT NO_PATH at the partition)")
    ap.add_argument("--seed", type=int, default=1)
    a = ap.parse_args()
    cfg, io, app = build(a)
    app.start_telemetry()
    print(f"garage stream on {a.host}:{app.telemetry.port}  speed {a.speed}x  stvl.decay_s {app.core.stvl.c['decay_s']}  "
          f"terrain {'on' if app.core.terrain is not None else 'off'}", flush=True)
    app.command("start")
    dt = 0.05
    try:
        while not a.secs or io.t < a.secs:
            t0 = time.time()
            io.advance(dt)
            app.tick()
            time.sleep(max(0.0, dt / a.speed - (time.time() - t0)))
    except KeyboardInterrupt:
        pass
    finally:
        app.shutdown()


if __name__ == "__main__":
    main()

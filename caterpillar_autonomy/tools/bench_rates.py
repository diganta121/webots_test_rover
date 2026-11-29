#!/usr/bin/env python3
"""Control-loop rate benchmark: tick times and the loop rate actually achieved at 20 / 50 / 100 / 200 Hz.

    python tools/bench_rates.py                    # simulated time: ms per core.step (p50 / p95 / max) at each rate, same mission
    python tools/bench_rates.py --realtime         # App.run_forever against the wall clock: achieved Hz, overruns, tick p95
    python tools/bench_rates.py --rates 50 100 --secs 30

Simulated-time mode runs the kinematic simulator at dt = 1/hz with the vision worker inline (deterministic: the camera frame
is processed inside the tick, which is the worst case) and with it threaded (what the rover does). Never touches your config / data.
"""
import argparse
import math
import os
import sys
import tempfile
import threading
import time

os.environ.setdefault("CATERPILLAR_CONFIG_DIR", tempfile.mkdtemp(prefix="bench_cfg_"))
os.environ.setdefault("CATERPILLAR_DATA_DIR", tempfile.mkdtemp(prefix="bench_data_"))
sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

from autonomy.app import App  # noqa: E402
from autonomy.config import load_config  # noqa: E402
from autonomy.core import AutonomyCore  # noqa: E402
from autonomy.sim.kinsim import SimIO  # noqa: E402
from tests.harness import front_of_cfg, test_overrides  # noqa: E402


def pct(v, p):
    v = sorted(v)
    return v[min(len(v) - 1, int(p / 100.0 * len(v)))] if v else float("nan")


def run_rate(hz, secs=40.0, worker="inline", stage=4):
    """Same mission at control rate hz in simulated time. Returns dict(state, arrivals, tick ms p50/p95/max, sim_t)."""
    start = front_of_cfg(1, 2.5)
    ov = test_overrides(start)
    ov["mission"] = {"tour": [1], "mode": "tour"}
    ov["runtime"] = {"control_hz": hz, "vision_worker": worker}
    cfg = load_config(profile="webots", stage=stage, overrides=ov)
    io = SimIO(cfg, seed=0, start=start)
    core = AutonomyCore(cfg)
    core.start(0.0)
    dt = 1.0 / hz
    ms, arrived = [], None
    for _ in range(int(secs / dt)):
        io.advance(dt)
        fr = io.read_frame()
        t0 = time.perf_counter()
        cmd = core.step(fr)
        ms.append((time.perf_counter() - t0) * 1000.0)
        io.apply(cmd)
        if core.mission.state in ("PAUSE", "DONE", "FAULT") and arrived is None:
            s = io.sim
            m = io.sim.truth_markers[1]
            n = (math.cos(m["normal_yaw"]), math.sin(m["normal_yaw"]))
            D = cfg["mission"]["offsets"][1]["distance_m"]
            arrived = dict(t=round(fr.t, 1), pos_err=round(math.hypot(s.x - (m["x"] + n[0] * D), s.y - (m["y"] + n[1] * D)), 3))
        if core.mission.state in ("DONE", "FAULT"):
            break
    core.close()
    return dict(hz=hz, worker=worker, state=core.mission.state, arrived=arrived, p50=round(pct(ms, 50), 3), p95=round(pct(ms, 95), 3), max=round(max(ms), 2),
                n=len(ms))


class RealtimeSim(SimIO):
    """SimIO whose simulated time follows the wall clock (so App.run_forever's own timing is what is measured)."""

    def __init__(self, cfg, **kw):
        super().__init__(cfg, **kw)
        self._wall0 = time.perf_counter()

    def read_frame(self):
        target = time.perf_counter() - self._wall0
        while self.sim.t < target:
            self.sim.step(0.01, self.last_cmd)
        return super().read_frame()


def run_realtime(hz, secs=6.0):
    start = front_of_cfg(1, 2.5)
    ov = test_overrides(start)
    ov["mission"] = {"tour": [1], "mode": "tour"}
    ov["dashboard"] = {"enabled": False}
    ov["runtime"] = {"control_hz": hz, "vision_worker": "thread"}
    cfg = load_config(profile="webots", stage=4, overrides=ov)
    io = RealtimeSim(cfg, seed=0, start=start)
    app = App(cfg, io, profile="webots", log_dir=tempfile.mkdtemp(prefix="bench_logs_"), overrides=ov)
    app.command("start")
    th = threading.Thread(target=app.run_forever, args=(hz,), daemon=True)
    th.start()
    time.sleep(secs)
    app._run = False
    th.join(3)
    tbl = app.core.tm.table(app.core.t_prev or 0.0, 1.0 / hz, max_age=0)
    tick = tbl.get("tick", {})
    out = dict(hz=hz, achieved_hz=round(app.loop_hz, 1), overruns=app.overruns, tick_p50=tick.get("p50"), tick_p95=tick.get("p95"), tick_max=tick.get("max"),
               core_p95=tbl.get("total", {}).get("p95"), mission=app.core.mission.state)
    app.shutdown()
    return out


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--rates", type=float, nargs="*", default=[20, 50, 100, 200])
    ap.add_argument("--secs", type=float, default=40.0)
    ap.add_argument("--realtime", action="store_true")
    a = ap.parse_args()
    if a.realtime:
        for hz in a.rates:
            print("realtime", run_realtime(hz), flush=True)
        return
    for worker in ("inline", "thread"):
        for hz in a.rates:
            print(run_rate(hz, a.secs, worker), flush=True)


if __name__ == "__main__":
    main()

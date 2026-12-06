#!/usr/bin/env python3
"""Measure what the dashboard costs the rover process (V8 GUI split, see GUI_SPLIT.md). Headless kinematic simulator at a fixed control
rate, real time. Modes:
  none     no dashboard, no telemetry (baseline)
  inproc   the HTTP dashboard inside the rover process + a browser load polling it (what v7 did)
  split    telemetry stream + ground_station.py in ANOTHER process + the same browser load against the ground station (SSE for the state)
The 'browser' is a client thread set in this bench process: state every 300 ms (polling) or pushed (SSE), /map.png + /lidar.png every
500 ms, /frame.jpg every 125 ms. It reports the rover loop: tick time percentiles, overruns (tick longer than the period), CPU seconds per
wall second of the rover process, and the age of the state when the browser gets it (rover tick -> browser, same machine clock).
    python tools/gui_bench.py --mode inproc --seconds 30 --hz 50
"""
import argparse
import json
import os
import subprocess
import sys
import threading
import time
import urllib.request

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, ROOT)
from autonomy.app import App  # noqa: E402
from autonomy.config import load_config  # noqa: E402
from autonomy.sim.kinsim import SimIO  # noqa: E402


def pct(v, q):
    v = sorted(v)
    return v[min(int(len(v) * q), len(v) - 1)] if v else None


class Load:
    """The browser: pictures + state, counting what it got and how stale the state was."""

    def __init__(self, base, wall_of, sse):
        self.base, self.wall_of, self.sse = base, wall_of, sse
        self.age_ms, self.bytes, self.reqs, self.errors = [], 0, 0, 0
        self.stop = False

    def _get(self, path):
        try:
            with urllib.request.urlopen(self.base + path, timeout=5) as r:
                b = r.read()
            self.bytes += len(b)
            self.reqs += 1
            return b
        except Exception:
            self.errors += 1
            return None

    def _state(self, st):
        w = self.wall_of(st.get("t"))
        if w is not None:
            self.age_ms.append((time.time() - w) * 1000.0)

    def _poll_state(self):
        while not self.stop:
            b = self._get("/api/state")
            if b:
                self._state(json.loads(b))
            time.sleep(0.3)

    def _sse(self):
        while not self.stop:
            try:
                with urllib.request.urlopen(self.base + "/api/stream", timeout=5) as r:
                    while not self.stop:
                        line = r.readline()
                        if line.startswith(b"data: "):
                            self.bytes += len(line)
                            self._state(json.loads(line[6:]))
            except Exception:
                self.errors += 1
                time.sleep(0.5)

    def _loop(self, paths, period):
        while not self.stop:
            for p in paths:
                self._get(p)
            time.sleep(period)

    def start(self):
        for fn in ((self._sse if self.sse else self._poll_state),
                   lambda: self._loop(["/map.png", "/lidar.png"], 0.5), lambda: self._loop(["/frame.jpg"], 0.125)):
            threading.Thread(target=fn, daemon=True).start()


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--mode", choices=["none", "inproc", "split"], default="none")
    ap.add_argument("--seconds", type=float, default=30.0)
    ap.add_argument("--hz", type=float, default=50.0)
    ap.add_argument("--stage", type=int, default=5)
    ap.add_argument("--web-port", type=int, default=18765)
    ap.add_argument("--tel-port", type=int, default=18770)
    ap.add_argument("--gs-port", type=int, default=18780)
    a = ap.parse_args()
    import tempfile
    os.environ.setdefault("CATERPILLAR_CONFIG_DIR", tempfile.mkdtemp(prefix="bench_cfg_"))
    os.environ.setdefault("CATERPILLAR_DATA_DIR", tempfile.mkdtemp(prefix="bench_data_"))
    ov = {"dashboard": {"enabled": a.mode == "inproc", "port": a.web_port, "host": "127.0.0.1"},
          "telemetry": {"enabled": a.mode == "split", "port": a.tel_port, "host": "127.0.0.1"}, "runtime": {"control_hz": a.hz}}
    cfg = load_config(profile="webots", stage=a.stage, overrides=ov)
    io = SimIO(cfg, seed=0)
    app = App(cfg, io, profile="webots", log_dir=tempfile.mkdtemp(prefix="bench_logs_"), overrides=ov)
    app.start_dashboard()
    app.start_telemetry()
    gs = None
    walls = {}
    load = None
    if a.mode == "split":
        gs = subprocess.Popen([sys.executable, os.path.join(ROOT, "ground_station.py"), "--rover", f"127.0.0.1:{a.tel_port}", "--port", str(a.gs_port)],
                              stdout=subprocess.DEVNULL)
        base = f"http://127.0.0.1:{a.gs_port}"
    else:
        base = f"http://127.0.0.1:{a.web_port}"
    app.command("start")
    dt = 1.0 / a.hz
    if a.mode != "none":
        time.sleep(1.5)
        load = Load(base, lambda t: walls.get(round(t, 3)) if t is not None else None, sse=(a.mode == "split"))
        load.start()
    ticks, over = [], 0
    t_end = time.perf_counter() + a.seconds
    nxt = time.perf_counter()
    cpu0, w0 = time.process_time(), time.perf_counter()
    stats0 = None
    while time.perf_counter() < t_end:
        io.advance(dt)
        t0 = time.perf_counter()
        app.tick()
        e = time.perf_counter() - t0
        walls[round(io.t, 3)] = time.time()
        if len(walls) > 4000:
            walls.pop(next(iter(walls)))
        ticks.append(e * 1000.0)
        nxt += dt
        if e > dt:
            over += 1
        rest = nxt - time.perf_counter()
        if rest > 0:
            time.sleep(rest)
        else:
            nxt = time.perf_counter()
    wall = time.perf_counter() - w0
    out = dict(mode=a.mode, hz=a.hz, seconds=round(wall, 1), ticks=len(ticks), tick_ms=dict(p50=round(pct(ticks, 0.5), 3), p95=round(pct(ticks, 0.95), 3),
               p99=round(pct(ticks, 0.99), 3), max=round(max(ticks), 3)), overruns=over, rover_cpu_s_per_s=round((time.process_time() - cpu0) / wall, 3))
    if load:
        load.stop = True
        out["browser"] = dict(state_age_ms=dict(p50=round(pct(load.age_ms, 0.5), 1) if load.age_ms else None, p95=round(pct(load.age_ms, 0.95), 1) if load.age_ms else None,
                                                n=len(load.age_ms)), requests=load.reqs, errors=load.errors, kB_per_s=round(load.bytes / wall / 1000, 1))
    if app.telemetry:
        st = app.telemetry.stats()
        out["telemetry_kB_per_s"] = {ch: round(c["bytes"] / wall / 1000, 1) for ch, c in st["channels"].items() if c["bytes"]}
        out["telemetry_total_kB_per_s"] = round(sum(c["bytes"] for c in st["channels"].values()) / wall / 1000, 1)
        out["telemetry_dropped"] = {ch: c["dropped"] for ch, c in st["channels"].items() if c["dropped"]}
        out["streamer_encode_ms"] = {ch: c["encode_ms"] for ch, c in st["channels"].items() if c["encode_ms"] is not None}
        out["streamer_errors"] = st["errors"]
    if gs:
        try:
            out["ground_station_latency_ms"] = json.loads(urllib.request.urlopen(base + "/api/gs", timeout=5).read()).get("latency_ms")
        except Exception:
            pass
        gs.terminate()
    print(json.dumps(out, indent=1), flush=True)
    app.shutdown()
    os._exit(0)


if __name__ == "__main__":
    main()

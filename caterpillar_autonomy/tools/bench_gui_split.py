#!/usr/bin/env python3
"""What do the viewing features cost the rover process? (PLAN_v9 part 5, GUI_SPLIT.md "Measured 2026-12-07")

One rover process = the kinematic simulator + App at a fixed control rate in real time (only app.tick is timed, the simulator's own work is not).
The viewer is ALWAYS another process, so its parsing / drawing does not take the rover's GIL. Modes:

  a  dashboard off, telemetry off                      baseline
  b  dashboard on, no browser                          does an idle dashboard cost anything?
  c  dashboard on + a simulated browser (own process)  polls /api/state, /api/world, /frame.jpg, /lidar.png, /map.png, /depth.jpg, /api/log
  d  telemetry on + a client subscribed to everything  counts bytes per channel
  e  telemetry on + a client subscribed to nothing     (only hello / rpc): does the streamer still work for nobody?
  f  telemetry on + dashboard on, no client, no browser (the --telemetry without --no-dashboard default)
  g  telemetry on + ground_station.py (own process) + the same browser against the ground station: what the rover STILL computes (rpc)
  h  g with the --headless-rover preset (robot.yaml headless_rover:) and the browser also on the graphs (/api/series): v9 target
--pin N  confines the rover process to N CPU cores (the viewers run on the others): a crude stand-in for a weaker CPU, NOT a Jetson measurement.

Besides tick time (mean / p50 / p95 / max, overruns) it reports the CPU of the rover process, the CPU of each thread by name, and the CPU time
(time.thread_time, so waiting does not count) spent in the view-only functions: dashboard.api_get per path, render_*, JSON sending, the series
buffer (flatten_status) and the status dict build in the control thread, and the telemetry encoders per channel.

    python tools/bench_gui_split.py --mode c --seconds 30            # one run, JSON
    python tools/bench_gui_split.py --all --repeats 3 --seconds 30   # every mode in turn (one process at a time), a Markdown table
"""
import argparse
import collections
import json
import os
import socket
import subprocess
import sys
import tempfile
import threading
import time
import urllib.request

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, ROOT)

MODES = {"a": "dashboard off, telemetry off", "b": "dashboard on, no browser", "c": "dashboard on + simulated browser",
         "d": "telemetry on, client subscribed to all", "e": "telemetry on, client subscribed to nothing",
         "f": "dashboard + telemetry on, nobody connected",
         "g": "telemetry on + ground station process + simulated browser on the ground station",
         "h": "--headless-rover preset + ground station process + simulated browser on the ground station"}
# the pages a browser on the Dashboard tab asks for (autonomy/web/app.js): path, period s
BROWSER = [("/api/state", 0.3), ("/api/world", 0.6), ("/frame.jpg", 0.125), ("/lidar.png", 0.5), ("/map.png", 0.5), ("/depth.jpg", 0.4),
           ("/api/log?level=DEBUG&since=0&limit=200", 1.0)]


def pct(v, q):
    v = sorted(v)
    return v[min(int(len(v) * q), len(v) - 1)] if v else None


def free_port():
    s = socket.socket()
    s.bind(("127.0.0.1", 0))
    p = s.getsockname()[1]
    s.close()
    return p


# ====================================================================================================== clients (their own process)
def run_http_client(base, seconds, graphs=False):
    stop = time.time() + seconds
    pages = BROWSER + ([("/api/series?names=pose.x,pose.y,cmd.v,cmd.w,imu.wz_deg,time.tick_ms&max=700", 0.5)] if graphs else [])
    stats = collections.defaultdict(lambda: dict(n=0, bytes=0, err=0, ms=[]))

    def loop(path, period):
        while time.time() < stop:
            t0 = time.perf_counter()
            st = stats[path.split("?")[0]]
            try:
                with urllib.request.urlopen(base + path, timeout=10) as r:
                    st["bytes"] += len(r.read())
                st["n"] += 1
                st["ms"].append((time.perf_counter() - t0) * 1000.0)
            except Exception:
                st["err"] += 1
            time.sleep(max(0.0, period - (time.perf_counter() - t0)))
    ths = [threading.Thread(target=loop, args=p, daemon=True) for p in pages]
    c0 = time.process_time()
    for t in ths:
        t.start()
    for t in ths:
        t.join()
    return dict(cpu_s=round(time.process_time() - c0, 2), seconds=seconds,
                endpoints={k: dict(n=v["n"], err=v["err"], kB_per_s=round(v["bytes"] / seconds / 1000, 1),
                                   ms_p50=round(pct(v["ms"], 0.5) or 0, 1), ms_p95=round(pct(v["ms"], 0.95) or 0, 1)) for k, v in stats.items()})


def run_tel_client(port, seconds, channels):
    from autonomy.telemetry import pack_json, read_frame
    from autonomy import auth
    s = socket.create_connection(("127.0.0.1", port), timeout=5)
    s.settimeout(5)
    tok = auth.get_token(None)
    if tok:
        s.sendall(pack_json(dict(cmd="auth", token=tok)))
    if channels:
        s.sendall(pack_json(dict(cmd="subscribe", channels=channels)))
    rx = collections.defaultdict(lambda: [0, 0])
    stop = time.time() + seconds
    c0 = time.process_time()
    lat = []
    while time.time() < stop:
        try:
            h, payload = read_frame(s)
        except socket.timeout:
            continue
        ch = h.get("ch", "?")
        rx[ch][0] += 1
        rx[ch][1] += 4 + 1 + len(json.dumps(h)) + (len(payload) if payload else 0)      # frame bytes (approximation: the JSON is re-dumped compactly)
        if ch == "state" and h.get("wall"):
            lat.append((time.time() - h["wall"]) * 1000.0)
    s.close()
    return dict(cpu_s=round(time.process_time() - c0, 2), seconds=seconds, channels={k: dict(msgs=v[0], kB_per_s=round(v[1] / seconds / 1000, 2)) for k, v in rx.items()},
                total_kB_per_s=round(sum(v[1] for v in rx.values()) / seconds / 1000, 1), state_latency_ms_p50=round(pct(lat, 0.5), 1) if lat else None)


# ====================================================================================================== the rover process
class Meter:
    """CPU (thread_time) and wall time spent in wrapped functions, by name."""

    def __init__(self):
        self.d = collections.defaultdict(lambda: [0, 0.0, 0.0])
        self.lock = threading.Lock()

    def wrap(self, owner, attr, name=None, keyfn=None):
        fn = getattr(owner, attr)
        meter = self

        def w(*a, **k):
            c0, w0 = time.thread_time(), time.perf_counter()
            try:
                return fn(*a, **k)
            finally:
                key = (name or attr) + (":" + keyfn(*a, **k) if keyfn else "")
                c, wl = time.thread_time() - c0, time.perf_counter() - w0
                with meter.lock:
                    e = meter.d[key]
                    e[0] += 1
                    e[1] += c
                    e[2] += wl
        setattr(owner, attr, w)

    def report(self, seconds):
        return {k: dict(calls=v[0], cpu_ms_per_s=round(v[1] * 1000 / seconds, 2), cpu_ms_per_call=round(v[1] * 1000 / max(v[0], 1), 3),
                        wall_ms_per_call=round(v[2] * 1000 / max(v[0], 1), 3)) for k, v in sorted(self.d.items())}


def thread_cpu():
    """CPU seconds (user + system) of every live thread of this process by name, via psutil."""
    import psutil
    names = {t.native_id: t.name for t in threading.enumerate()}
    out = collections.defaultdict(float)
    for t in psutil.Process().threads():
        n = names.get(t.id, f"native-{t.id}")
        n = "main(control+sim)" if n == "MainThread" else n
        out[n] += t.user_time + t.system_time
    return out


def run_rover(a):
    import tempfile as tf
    os.environ["CATERPILLAR_CONFIG_DIR"] = tf.mkdtemp(prefix="bgs_cfg_")      # tests-style isolation: never config/user_overrides.yaml or data/
    os.environ["CATERPILLAR_DATA_DIR"] = tf.mkdtemp(prefix="bgs_data_")
    from autonomy.app import App
    from autonomy.config import load_config
    from autonomy.sim.kinsim import SimIO
    import autonomy.app as A
    import autonomy.core as C
    import autonomy.dashboard as D
    import autonomy.depth as DEP
    import autonomy.logger as L
    import autonomy.telemetry as T

    dash, tel = a.mode in "bcf", a.mode in "defgh"
    wp, tp = free_port(), free_port()
    ov = {"dashboard": {"enabled": dash, "port": wp, "host": "127.0.0.1"}, "telemetry": {"enabled": tel, "port": tp, "host": "127.0.0.1"},
          "runtime": {"control_hz": a.hz}}
    if a.mode == "h":
        from autonomy.config import headless_overrides
        ov = headless_overrides(ov)
        ov["telemetry"]["port"], ov["telemetry"]["host"] = tp, "127.0.0.1"
    if a.depth:
        ov["depth"] = {"enabled": True}
    cfg = load_config(profile="webots", stage=a.stage, overrides=ov)
    io = SimIO(cfg, seed=0)
    app = App(cfg, io, profile="webots", log_dir=tf.mkdtemp(prefix="bgs_logs_"), overrides=ov)

    m = Meter()
    m.wrap(D, "api_get", keyfn=lambda app_, path, *r, **k: path)
    for n in ("render_camera", "render_lidar", "render_map", "_png_bytes", "camera_jpeg"):
        m.wrap(D, n)
    m.wrap(D.Handler, "_send", "http_send(json+write)")
    m.wrap(DEP, "colorize")
    m.wrap(A, "flatten_status", "tick:series_flatten")
    m.wrap(L.SeriesBuffer, "add", "tick:series_add")
    m.wrap(C.AutonomyCore, "_publish", "tick:core_publish(status dict)")
    m.wrap(L.RunLogger, "sample", "tick:logger_sample")
    m.wrap(A.App, "app_snapshot", "app_snapshot")
    m.wrap(A.App, "world_json", "world_json")
    if tel:
        orig = T.TelemetryServer._timed

        def timed(self, ch, fn):
            c0 = time.thread_time()
            r = orig(self, ch, fn)
            e = tel_cpu.setdefault(ch, [0, 0.0])
            e[0] += 1
            e[1] += time.thread_time() - c0
            return r
        tel_cpu = {}
        T.TelemetryServer._timed = timed
    app.start_dashboard()
    app.start_telemetry()
    app.command("start")

    if a.pin:
        import psutil
        psutil.Process().cpu_affinity(list(range(a.pin)))
    dt = 1.0 / a.hz
    client = gs = None
    cl_out = None
    t_start_clients = 1.5
    ticks, over = [], 0
    nxt = time.perf_counter()
    t_begin = time.perf_counter()
    thr0 = None
    cpu0 = w0 = None
    started = False
    t_end = t_begin + a.warmup + a.seconds
    while time.perf_counter() < t_end:
        if not started and time.perf_counter() - t_begin >= a.warmup:
            started = True
            ticks.clear()
            over = 0
            if a.mode == "c":
                client = subprocess.Popen([sys.executable, __file__, "--role", "http-client", "--base", f"http://127.0.0.1:{wp}", "--seconds", str(a.seconds)],
                                          stdout=subprocess.PIPE, text=True)
            elif a.mode in "gh":
                gsp = free_port()
                gs = subprocess.Popen([sys.executable, os.path.join(ROOT, "ground_station.py"), "--rover", f"127.0.0.1:{tp}", "--port", str(gsp)],
                                      stdout=subprocess.DEVNULL)
                time.sleep(2.0)
                client = subprocess.Popen([sys.executable, __file__, "--role", "http-client", "--base", f"http://127.0.0.1:{gsp}", "--seconds", str(a.seconds)]
                                          + (["--graphs"] if a.mode == "h" else []), stdout=subprocess.PIPE, text=True)
            elif a.mode in "de":
                client = subprocess.Popen([sys.executable, __file__, "--role", "tel-client", "--port", str(tp), "--seconds", str(a.seconds),
                                           "--channels", "" if a.mode == "d" else "hello"], stdout=subprocess.PIPE, text=True)
            if a.pin:
                import psutil
                others = list(range(a.pin, psutil.cpu_count()))
                for pr in (client, gs):
                    if pr is not None and others:
                        psutil.Process(pr.pid).cpu_affinity(others)
            time.sleep(0.5)                       # the client connects; not part of the measurement window start precisely, fine (0.5 s of 30)
            thr0 = thread_cpu()
            m.d.clear()
            if tel:
                tel_cpu.clear()
                app.telemetry.encode_ms.clear()
                for c in app.telemetry.clients:
                    for ch in c.sent_bytes:
                        c.sent_bytes[ch] = c.sent_msgs[ch] = c.dropped[ch] = 0
            cpu0, w0 = time.process_time(), time.perf_counter()
            nxt = time.perf_counter()
        io.advance(dt)
        t0 = time.perf_counter()
        app.tick()
        e = time.perf_counter() - t0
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
    cpu = time.process_time() - cpu0
    thr1 = thread_cpu()
    thr = {k: round(thr1[k] - thr0.get(k, 0.0), 3) for k in thr1}
    out = dict(mode=a.mode, label=MODES[a.mode], hz=a.hz, stage=a.stage, depth=a.depth, seconds=round(wall, 1), ticks=len(ticks),
               tick_ms=dict(mean=round(sum(ticks) / len(ticks), 3), p50=round(pct(ticks, 0.5), 3), p95=round(pct(ticks, 0.95), 3), max=round(max(ticks), 3)),
               overruns=over, rover_cpu_s_per_s=round(cpu / wall, 3),
               thread_cpu_s_per_s={k: round(v / wall, 4) for k, v in sorted(thr.items(), key=lambda kv: -kv[1]) if v / wall >= 0.0005},
               view_cpu=m.report(wall))
    if tel:
        st = app.telemetry.stats()
        out["telemetry"] = {ch: dict(msgs=c["msgs"], kB_per_s=round(c["bytes"] / wall / 1000, 2), dropped=c["dropped"],
                                     encode_cpu_ms_per_msg=round(tel_cpu[ch][1] * 1000 / tel_cpu[ch][0], 3) if ch in tel_cpu else None,
                                     encode_wall_ms_per_msg=c["encode_ms"],
                                     encode_calls=tel_cpu[ch][0] if ch in tel_cpu else 0)
                            for ch, c in st["channels"].items() if c["bytes"] or ch in tel_cpu}
        out["telemetry_total_kB_per_s"] = round(sum(c["bytes"] for c in st["channels"].values()) / wall / 1000, 1)
        out["telemetry_errors"] = st["errors"]
    if client is not None:
        try:
            cl_out = json.loads(client.communicate(timeout=a.seconds + 30)[0])
        except Exception as e:
            cl_out = dict(error=repr(e))
            client.kill()
        out["client"] = cl_out
    if gs is not None:
        gs.terminate()
    print("RESULT " + json.dumps(out), flush=True)
    app.shutdown()
    os._exit(0)


# ====================================================================================================== driver
def drive(a):
    results = collections.defaultdict(list)
    modes = list(a.modes)
    for rep in range(a.repeats):
        for md in (modes if rep % 2 == 0 else modes[::-1]):                # alternate the order: drift / thermal effects do not favour one mode
            cmd = [sys.executable, __file__, "--role", "rover", "--mode", md, "--seconds", str(a.seconds), "--hz", str(a.hz), "--stage", str(a.stage),
                   "--warmup", str(a.warmup), "--pin", str(a.pin)] + (["--depth"] if a.depth else [])
            print(f"[bench] rep {rep + 1}/{a.repeats} mode {md} ...", file=sys.stderr, flush=True)
            p = subprocess.run(cmd, capture_output=True, text=True, timeout=a.seconds + a.warmup + 120)
            line = [ln for ln in p.stdout.splitlines() if ln.startswith("RESULT ")]
            if not line:
                print(f"[bench] mode {md} failed:\n{p.stdout[-800:]}\n{p.stderr[-800:]}", file=sys.stderr)
                continue
            results[md].append(json.loads(line[0][7:]))
    if a.json:
        with open(a.json, "w") as f:
            json.dump(results, f, indent=1)
    print("| mode | tick mean ms | p50 | p95 | max | overruns | rover CPU s/s | runs |")
    print("|---|---|---|---|---|---|---|---|")
    for md in modes:
        rs = results.get(md, [])
        if not rs:
            continue
        mean = lambda f: round(sum(f(r) for r in rs) / len(rs), 2)           # noqa: E731
        print(f"| {md} {MODES[md]} | {mean(lambda r: r['tick_ms']['mean'])} | {mean(lambda r: r['tick_ms']['p50'])} | {mean(lambda r: r['tick_ms']['p95'])} | "
              f"{mean(lambda r: r['tick_ms']['max'])} | {mean(lambda r: r['overruns'])} | {mean(lambda r: r['rover_cpu_s_per_s'])} | {len(rs)} |")


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--role", choices=["rover", "http-client", "tel-client", "driver"], default="")
    ap.add_argument("--mode", choices=sorted(MODES), default="a")
    ap.add_argument("--all", action="store_true", help="run every mode in turn (driver)")
    ap.add_argument("--modes", default="abcdefgh")
    ap.add_argument("--repeats", type=int, default=3)
    ap.add_argument("--seconds", type=float, default=30.0)
    ap.add_argument("--warmup", type=float, default=3.0, help="seconds of ticks before the measured window")
    ap.add_argument("--hz", type=float, default=20.0, help="control rate (the simulator's own rate in main_sim.py is 20)")
    ap.add_argument("--stage", type=int, default=5)
    ap.add_argument("--depth", action="store_true", help="simulated depth camera on (adds the depth channel / depth.jpg)")
    ap.add_argument("--json", default="", help="driver: write every run's full JSON here")
    ap.add_argument("--base", default="")
    ap.add_argument("--graphs", action="store_true", help="http-client: also poll /api/series (the Sensors tab)")
    ap.add_argument("--pin", type=int, default=0, help="confine the rover process to this many CPU cores (viewers use the rest)")
    ap.add_argument("--port", type=int, default=0)
    ap.add_argument("--channels", default="")
    a = ap.parse_args()
    if a.role == "http-client":
        print(json.dumps(run_http_client(a.base, a.seconds, a.graphs)))
    elif a.role == "tel-client":
        print(json.dumps(run_tel_client(a.port, a.seconds, [c for c in a.channels.split(",") if c])))
    elif a.role == "rover":
        run_rover(a)
    else:
        if not a.all:
            a.role = "rover"
            return run_rover(a)
        a.modes = a.modes
        drive(a)


if __name__ == "__main__":
    main()

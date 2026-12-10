#!/usr/bin/env python3
"""Run a world in headless Webots with the autonomy core streaming its telemetry, and measure what arrives (PLAN_v9 part 2, WEBOTS_ROS.md).

    python tools/webots_run.py --world lunar_arena --secs 60 --telemetry
    python tools/webots_run.py --secs 120 --telemetry --overrides '{"telemetry": {"camera_hz": 5}}' --env MY_VAR=1 --json out.json     # for the fault runner

What it does: a temp copy of the world (worlds/*.wbt is never written), Webots headless (flags in `webots_run:` of config/robot.yaml), the
controller env (adapters/webots_env.py), waits until the telemetry port answers, reads the stream with ros_bridge.client (pure Python, the same
client the ROS bridge uses) for `--secs` of SIMULATED time (the controller ends the run itself and closes Webots), prints the rates per channel
(per wall second and per simulated second, next to the configured rate), the pose track against the supervisor truth and the controller's errors.
The same stream feeds `python -m ros_bridge.node` (ROS_BRIDGE.md): use `--keep-open` to leave Webots running for it.
Exit code 0 = the run completed (clean end, no controller error); 1 = timeout / Webots died / controller error; 2 = Webots or the world is missing.
It stops ONLY the Webots process tree it started. The shared token (`security.token_env`) is read from the environment by the client and the
controller and is never printed.
"""
import argparse
import bisect
import json
import math
import os
import sys
import threading
import time

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, ROOT)
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import webots_launch as L  # noqa: E402
from autonomy import auth  # noqa: E402

CHANNEL_RATE_KEY = {"state": "state_hz", "app": "app_hz", "viz": "viz_hz", "scan": "scan_hz", "grid": "grid_hz", "camera": "camera_hz", "depth": "depth_hz"}


class StreamStats:
    """Collects every telemetry message (called on the client's reader thread): per channel count / bytes / first and last arrival (wall) and
    rover time `t`, plus the pose and the supervisor truth from `state`. summary() is safe to call from another thread."""

    def __init__(self):
        self.lock = threading.Lock()
        self.ch = {}
        self.poses = []            # (t, x, y, yaw) from state.st.pose (the EKF pose the rover believes)
        self.truths = []           # (t, x, y, yaw) from state.st.truth (Webots supervisor)
        self.hello = None
        self.last_wall = None

    def on_message(self, h, payload):
        now = time.monotonic()
        name = h.get("ch")
        with self.lock:
            c = self.ch.setdefault(name, dict(n=0, bytes=0, w0=now, w1=now, t0=h.get("t"), t1=h.get("t")))
            c["n"] += 1
            c["bytes"] += len(payload) if payload else 0
            c["w1"], c["t1"] = now, h.get("t")
            self.last_wall = now
            if name == "hello":
                self.hello = h
            elif name == "state":
                st = h.get("st") or {}
                t = h.get("t")
                p, tr = st.get("pose"), st.get("truth")
                if p:
                    self.poses.append((t, p["x"], p["y"], p["yaw"]))
                if tr:
                    self.truths.append((t, tr[0], tr[1], tr[2]))

    def arena_bounds(self):
        a = (((self.hello or {}).get("cfg") or {}).get("sim") or {}).get("arena") or {}
        w, hh, cx, cy = a.get("w", 9.0), a.get("h", 5.0), a.get("cx", 4.5), a.get("cy", 2.5)
        return (cx - w / 2, cy - hh / 2, cx + w / 2, cy + hh / 2)

    def summary(self):
        with self.lock:
            rates = (self.hello or {}).get("rates") or {}
            chans = {}
            for name, c in self.ch.items():
                dw, ds = c["w1"] - c["w0"], (c["t1"] - c["t0"]) if c["t0"] is not None and c["t1"] is not None else 0.0
                cfg_hz = rates.get(CHANNEL_RATE_KEY.get(name, ""))
                per_wall = (c["n"] - 1) / dw if dw > 0 and c["n"] > 1 else None
                chans[name] = dict(n=c["n"], bytes=c["bytes"], wall_s=round(dw, 2), sim_s=round(ds, 2),
                                   per_wall_s=None if per_wall is None else round(per_wall, 2),
                                   per_sim_s=round((c["n"] - 1) / ds, 2) if ds > 0 and c["n"] > 1 else None,
                                   cfg_hz=cfg_hz, ratio=None if (per_wall is None or not cfg_hz) else round(per_wall / cfg_hz, 2),
                                   kB_per_wall_s=round(c["bytes"] / 1024.0 / dw, 1) if dw > 0 and c["bytes"] else None)
            return dict(channels=chans, pose=self.pose_summary(), arena=self.arena_bounds())

    def pose_summary(self):
        P = self.poses
        if not P:
            return None
        x0, y0, xmin, ymin, xmax, ymax = P[0][1], P[0][2], *self.arena_bounds()
        path = sum(math.hypot(b[1] - a[1], b[2] - a[2]) for a, b in zip(P, P[1:]))
        out = dict(n=len(P), first=[round(P[0][1], 3), round(P[0][2], 3)], last=[round(P[-1][1], 3), round(P[-1][2], 3)], path_m=round(path, 2),
                   max_from_start_m=round(max(math.hypot(p[1] - x0, p[2] - y0) for p in P), 2),
                   inside_arena=all(xmin <= p[1] <= xmax and ymin <= p[2] <= ymax for p in P))
        T = self.truths
        if T:
            tt = [q[0] for q in T]
            errs = []
            for p in P:                                                     # truth sample nearest in rover time (both lists are in time order)
                k = bisect.bisect_left(tt, p[0])
                j = min((i for i in (k - 1, k) if 0 <= i < len(T)), key=lambda i: abs(tt[i] - p[0]))
                errs.append(math.hypot(p[1] - T[j][1], p[2] - T[j][2]))
            out.update(truth_n=len(T), truth_last=[round(T[-1][1], 3), round(T[-1][2], 3)], truth_err_mean_m=round(sum(errs) / len(errs), 3),
                       truth_err_max_m=round(max(errs), 3), truth_path_m=round(sum(math.hypot(b[1] - a[1], b[2] - a[2]) for a, b in zip(T, T[1:])), 2))
        return out


def print_table(res, out=print):
    out(f"{'channel':8} {'n':>6} {'per wall s':>10} {'per sim s':>10} {'cfg Hz':>7} {'ratio':>6} {'kB/s':>8}")
    for name, c in sorted(res["channels"].items()):
        f = lambda v: "-" if v is None else str(v)       # noqa: E731
        out(f"{name:8} {c['n']:6d} {f(c['per_wall_s']):>10} {f(c['per_sim_s']):>10} {f(c['cfg_hz']):>7} {f(c['ratio']):>6} {f(c['kB_per_wall_s']):>8}")
    p = res.get("pose")
    if p:
        out(f"pose: {p['n']} samples, {p['first']} -> {p['last']}, path {p['path_m']} m, max {p['max_from_start_m']} m from the start, inside arena {p['inside_arena']}")
        if "truth_err_mean_m" in p:
            out(f"truth: mean error {p['truth_err_mean_m']} m, max {p['truth_err_max_m']} m (EKF pose vs Webots supervisor), truth path {p['truth_path_m']} m")


def run(a, out=print):
    """One run; returns the result dict (also written to --json). Raises FileNotFoundError when Webots or the world is missing."""
    ov = None
    if a.overrides:
        text = a.overrides
        if text.startswith("@"):
            with open(text[1:], encoding="utf-8") as fh:
                text = fh.read()
        ov = json.loads(text)
    env = {}
    for kv in a.env or []:
        k, sep, v = kv.partition("=")
        if not sep or not k:
            raise SystemExit(f"--env expects KEY=VAL, got {kv!r}")
        env[k] = v
    rc = dict(L.run_config(), **({"telemetry_port": a.telemetry_port} if a.telemetry_port else {}))
    wr = L.WebotsRun("run", world=a.world, secs=0 if a.keep_open else a.secs, telemetry=a.telemetry, dashboard=a.dashboard or None, overrides=ov, env=env, stage=a.stage,
                     protos=a.protos, render=a.render, rc=rc, realtime=getattr(a, "realtime", False))
    stats, client, res = StreamStats(), None, dict(ok=False, world=os.path.basename(wr.world), secs=a.secs, telemetry=a.telemetry)
    out(f"[webots_run] {os.path.basename(wr.exe)} {' '.join(wr.command()[1:-1])} <copy of {a.world or wr.rc['world']}>  (run folder {wr.dir})")
    t_start = time.time()
    try:
        wr.start()
        res["startup_s"] = round(wr.started_s, 1)
        out(f"[webots_run] ready after {wr.started_s:.1f} s" + (f", telemetry {wr.host}:{wr.telemetry_port}" if a.telemetry else ""))
        if a.telemetry:
            from ros_bridge.client import TelemetryClient
            from autonomy.config import load_config
            client = TelemetryClient(wr.host, wr.telemetry_port, stats.on_message, token=auth.get_token(load_config(profile="webots").get("security"))).start()
        limit = a.timeout or (wr.secs * float(wr.rc["wall_per_sim_s"]) if wr.secs else None)
        if a.keep_open:
            out("[webots_run] --keep-open: Webots keeps running until Ctrl-C" + (f" or {a.timeout:.0f} s" if a.timeout else "") + " (only the process tree started here is stopped)")
            limit = a.timeout                                                   # None = until Ctrl-C; an explicit --timeout still applies
        deadline = None if limit is None else time.time() + limit
        code = None
        while code is None:
            code = wr.wait(1.0)
            if deadline is not None and time.time() > deadline:
                break
        res["exit_code"], res["ended_by"] = code, "controller" if code is not None else "timeout"
        if code is None:
            out(f"[webots_run] TIMEOUT after {limit:.0f} s of wall time: stopping Webots")
        time.sleep(0.2)
    except KeyboardInterrupt:
        res["ended_by"] = "interrupted"
    except (FileNotFoundError, MemoryError, RuntimeError) as e:
        res["error"] = str(e)
        out(f"[webots_run] ERROR: {e}")
    finally:
        if client is not None:
            client.stop()
        res["stopped"] = wr.stop()
        res["wall_s"] = round(time.time() - t_start, 1)
    res.update(stats.summary())
    res["controller_errors"] = wr.controller_problems()
    res["log_dir"] = wr.log_dir
    res["ok"] = res.get("ended_by") == "controller" and res.get("exit_code") == 0 and not res["controller_errors"] and "error" not in res
    print_table(res, out)
    for e in res["controller_errors"][:10]:
        out(f"[webots_run] controller error: {e}")
    out(f"[webots_run] {'OK' if res['ok'] else 'NOT OK'}: ended by {res.get('ended_by')} (exit {res.get('exit_code')}), {res['wall_s']} s wall")
    if a.json:
        with open(a.json, "w", encoding="utf-8") as fh:
            json.dump(res, fh, indent=1)
    if not a.keep_files:
        wr.cleanup()
    return res


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--world", default=None, help="worlds/<name>.wbt or a path (default webots_run.world)")
    ap.add_argument("--secs", type=float, default=60.0, help="simulated seconds, then the controller ends the run (0 = until Ctrl-C)")
    ap.add_argument("--telemetry", action="store_true", help="stream the telemetry and measure it")
    ap.add_argument("--stage", type=int, default=None)
    ap.add_argument("--overrides", default=None, help="config overrides as JSON text, or @file.json (merged last: they win)")
    ap.add_argument("--env", action="append", metavar="KEY=VAL", help="extra environment variable for Webots and the controller (repeatable)")
    ap.add_argument("--telemetry-port", type=int, default=None, help="fixed telemetry port (default webots_run.telemetry_port: 0 = a free one; 8770 = what the ROS bridge expects)")
    ap.add_argument("--dashboard", action="store_true", help="also run the controller's web dashboard (free port)")
    ap.add_argument("--protos", default=None, help="folder with Rosbot.proto")
    ap.add_argument("--render", action="store_true", help="a real 3D view (flags_render) instead of --no-rendering")
    ap.add_argument("--timeout", type=float, default=None, help="wall seconds before giving up (default secs * webots_run.wall_per_sim_s)")
    ap.add_argument("--keep-open", action="store_true", help="no simulated-time limit: leave Webots running (e.g. for python -m ros_bridge.node) until Ctrl-C or --timeout")
    ap.add_argument("--realtime", action="store_true", help="run at real time instead of as fast as possible (needed by the ROS nodes)")
    ap.add_argument("--json", default=None, help="write the result as JSON here")
    ap.add_argument("--keep-files", action="store_true", help="keep the run folder (world copy, controller logs)")
    a = ap.parse_args(argv)
    try:
        res = run(a)
    except FileNotFoundError as e:
        print(f"[webots_run] {e}", file=sys.stderr)
        return 2
    return 0 if res["ok"] else 1


if __name__ == "__main__":
    sys.exit(main())

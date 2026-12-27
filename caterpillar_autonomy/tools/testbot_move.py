#!/usr/bin/env python3
"""First moves of the small test bot, for the owner to run with a hand on the power switch (robot.yaml bots.testbot, docs/TESTBOT.md).

    python3 tools/testbot_move.py --raised     # wheels in the air: watch that each move turns the wheels the named way
    python3 tools/testbot_move.py --floor      # on open FLAT floor (the LiDAR sees no drops or low things): small turns, 0.3 m forward and back

Every command goes through the program's own safety layer. A hard wall-clock limit (--limit s), Ctrl+C, a closed terminal or a crash send
STOP; the motor board also stops by itself 300 ms after the last command. --floor ends at the first thing that is not right: LiDAR or IMU
stale, something too near, or a move the IMU / LiDAR do not show. No camera and no position are needed: these moves are relative."""
import argparse
import math
import os
import signal
import sys
import tempfile
import threading
import time

import numpy as np

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, ROOT)

V_MPS, W_RAD_S = 0.06, 0.5
MOVES = (("turn left", 0.0, W_RAD_S, 1.0), ("turn right", 0.0, -W_RAD_S, 1.0), ("forward", V_MPS, 0.0, 2.0), ("back", -V_MPS, 0.0, 2.0),
         ("forward", V_MPS, 0.0, 5.0), ("back", -V_MPS, 0.0, 5.0))            # 0.1 m first, then 0.3 m
ROOM_M, AHEAD_M = 0.35, 0.8          # --floor: nothing this near all round / straight ahead before a straight move


def sector(xy, ahead):
    """Nearest return (m) in a 30 deg sector ahead (or behind), inf without one."""
    if xy is None or not len(xy):
        return math.inf
    x = xy[:, 0] if ahead else -xy[:, 0]
    m = (x > 0) & (np.abs(xy[:, 1]) < 0.27 * x)
    return float(np.median(np.sort(np.hypot(xy[m, 0], xy[m, 1]))[:5])) if m.any() else math.inf


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    g = ap.add_mutually_exclusive_group(required=True)
    g.add_argument("--raised", action="store_true", help="the wheels are off the ground")
    g.add_argument("--floor", action="store_true", help="on open flat floor, somebody at the power switch")
    ap.add_argument("--limit", type=float, default=90.0)
    ap.add_argument("--max-pwm", type=int, default=150)
    a = ap.parse_args()
    os.environ["CATERPILLAR_BOT"] = "testbot"
    os.environ.setdefault("CATERPILLAR_DATA_DIR", tempfile.mkdtemp(prefix="move_"))
    from autonomy.config import load_config
    from autonomy.app import App
    from adapters.hardware import HardwareIO
    if input("Power cut-off in reach and " + ("wheels in the air" if a.raised else "1 m of flat floor free all round, no drop") + "? Type yes: ").strip() != "yes":
        return 1
    ov = {"dashboard": {"enabled": False}, "hardware": {"pwm_max": min(max(a.max_pwm, 0), 200)}}
    cfg = load_config(profile="hardware", overrides=ov)
    io = HardwareIO(cfg).connect()
    if io.motor is None or io.sensor_link is None:
        print("STOP: motor or sensor board missing: " + "; ".join(io.problems))
        io.close()
        return 1

    def kill(why, code=2):                       # from any thread or signal: zero first, then end the process
        print(f"STOP: {why}", flush=True)
        try:
            for _ in range(3):
                io.motor.emergency_stop()
                time.sleep(0.03)
        finally:
            os._exit(code)

    for s in (signal.SIGINT, signal.SIGTERM, signal.SIGHUP):
        signal.signal(s, lambda n, f: kill(f"signal {n}"))
    timer = threading.Timer(a.limit, kill, (f"wall-clock limit of {a.limit:.0f} s",))
    timer.daemon = True
    timer.start()
    app = None
    try:
        app = App(cfg, io, profile="hardware", overrides=ov)
        threading.Thread(target=app.run_forever, daemon=True).start()
        time.sleep(4.0)
        core = app.core

        def problem(straight=0):
            scan = core.safety.scan
            now = core.t_prev or 0.0
            if core.estop or core.safety.info.get("limit") in ("manual", "link lost", "estop"):
                return "E-stop, CH5 manual or motor link lost"
            if scan is None or now - scan.t > 0.5:
                return "LiDAR stale"
            if core.imu.raw is None:
                return "no IMU"
            if a.floor:
                near = float(np.min(np.hypot(scan.xy[:, 0], scan.xy[:, 1]))) if len(scan.xy) else math.inf
                if near < ROOM_M:
                    return f"something {near:.2f} m from the LiDAR"
                if straight and sector(scan.xy, straight > 0) < AHEAD_M - 0.2:
                    return f"not enough room {'ahead' if straight > 0 else 'behind'}"
            return ""

        for name, v, w, sec in MOVES:
            why = problem(int(np.sign(v)))
            if why:
                kill(f"before '{name}': {why}")
            yaw0, d0, seen = float(core.imu.raw), sector(core.safety.scan.xy, True), []
            print(f"{name} ({sec:.0f} s) ...", flush=True)
            t0 = time.time()
            while time.time() - t0 < sec:
                app.command("drive", {"v": v, "w": w, "sec": 0.3})
                time.sleep(0.1)
                why = problem()
                limit = core.safety.info.get("limit") or ""
                if why or "blocked" in limit or "obstacle" in limit:
                    kill(f"during '{name}': {why or limit}")
                seen.append(limit)
            app.command("stop")
            time.sleep(1.0)
            turned = math.degrees(math.atan2(math.sin(core.imu.raw - yaw0), math.cos(core.imu.raw - yaw0)))
            closer = d0 - sector(core.safety.scan.xy, True)
            print(f"  IMU turned {turned:+.0f} deg, the surface ahead came {closer:+.2f} m nearer {sorted(set(filter(None, seen))) or ''}", flush=True)
            if a.floor and w and turned * math.copysign(1.0, w) < 5.0:
                kill(f"'{name}' did not show on the IMU: check motor power, turn direction and pwm_min")
            if a.floor and v and math.isfinite(closer) and closer * math.copysign(1.0, v) < 0.3 * abs(v) * sec:
                kill(f"'{name}' did not show on the LiDAR (or there is no surface ahead to measure it): check by eye before going on")
            if a.floor and v and abs(turned) > 25.0:
                kill(f"'{name}' turned {turned:+.0f} deg: not a straight drive")
        print("done: " + ("now check that every wheel turned the named way" if a.raised else "all moves shown by the sensors"))
        return 0
    finally:
        timer.cancel()
        try:
            io.motor.emergency_stop()
        finally:
            if app is not None:
                app.shutdown()
            else:
                io.close()


if __name__ == "__main__":
    rc = main()
    sys.stdout.flush()
    os._exit(rc)

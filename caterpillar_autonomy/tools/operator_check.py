#!/usr/bin/env python3
"""Does the rover obey the operator? Start, stop, E-stop, release, start again, drive by hand, retry; through the ROS stack in Webots (flat 9x5 zone world).

    python3 tools/operator_check.py --out DIR --nav native|explorer --seed 1

Judged on the TRUTH of the simulator (the rover's real speed), not on what the software says. Exit code 1 when a check fails."""
import argparse
import math
import os
import sys
import time

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(ROOT, "tools"))
import zone_eval as Z  # noqa: E402

PORT = 8765


def cmd(name, arg=None):
    return Z._api(PORT, "/api/cmd", {"name": name, "arg": arg})


def state():
    for _ in range(20):
        try:
            return Z._api(PORT, "/api/state", timeout=10)
        except Exception:
            time.sleep(0.2)
    raise RuntimeError("no answer from the website")


def speed(sec):
    """True speed (m/s) and turn rate (rad/s) over `sec` of simulator time."""
    a = state()
    while True:
        time.sleep(0.1)
        b = state()
        if b["t"] - a["t"] >= sec:
            break
    dt = b["t"] - a["t"]
    return math.hypot(b["truth"][0] - a["truth"][0], b["truth"][1] - a["truth"][1]) / dt, abs(Z.wrap(b["truth"][2] - a["truth"][2])) / dt


def wait_moving(limit):
    t0 = state()["t"]
    while state()["t"] - t0 < limit:
        v, w = speed(0.5)
        if v > 0.05 or w > 0.1:
            return True
    return False


def checks(out):
    def add(name, ok, info=""):
        out.append((name, bool(ok), info))
        print(f"  {'ok  ' if ok else 'FAIL'} {name} {info}", flush=True)
    # zone_eval has pressed Start already
    add("Start: the rover drives", wait_moving(15))
    cmd("stop")
    time.sleep(1.2)
    v, w = speed(1.5)
    s = state()
    add("Stop: it stands and stays standing", v < 0.01 and w < 0.03 and s["mission"] == "STOPPED", f"{v:.3f} m/s {w:.3f} rad/s {s['mission']}")
    cmd("start")
    add("Start again", wait_moving(15))
    a, t0 = state(), time.time()
    cmd("estop")
    time.sleep(0.6)
    v, w = speed(1.0)
    b = state()
    add("E-stop while driving", v < 0.01 and w < 0.03 and b["estop"], f"{v:.3f} m/s, rolled on {math.hypot(b['truth'][0] - a['truth'][0], b['truth'][1] - a['truth'][1]):.3f} m")
    cmd("drive", dict(v=0.15, w=0.0, sec=1.5))
    v, w = speed(1.2)
    add("E-stop holds against a drive command", v < 0.01 and w < 0.03, f"{v:.3f} m/s")
    cmd("clear_estop")
    v, w = speed(2.0)
    add("Release: it does not start by itself", v < 0.01 and w < 0.03, f"{v:.3f} m/s {state()['mission']}")
    cmd("drive", dict(v=0.12, w=0.0, sec=1.5))
    v, w = speed(1.2)
    add("Drive by hand", v > 0.04, f"{v:.3f} m/s")
    time.sleep(1.5)
    v, w = speed(1.0)
    add("... ends by itself", v < 0.01 and w < 0.03, f"{v:.3f} m/s")
    cmd("start")
    add("Start after an E-stop", wait_moving(15))
    cmd("stop")
    time.sleep(1.0)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--out", required=True)
    ap.add_argument("--nav", default="native", choices=("native", "explorer"))
    ap.add_argument("--seed", type=int, default=1)
    a = ap.parse_args()
    a.out = os.path.abspath(a.out)
    os.makedirs(a.out, exist_ok=True)
    a.cycles, a.render, a.poll, a.sim_limit, a.wall, a.label = 1, False, 0.3, 1.0, 900.0, "_operator"
    res, api, started = [], Z._api, []

    def hook(port, path, *x, **k):                       # zone_eval presses Start; then the checks run in its place
        r = api(port, path, *x, **k)
        if path == "/api/cmd" and not started:
            started.append(1)
            try:
                checks(res)
            except Exception as e:
                res.append(("checks ran to the end", False, repr(e)))
        return r

    Z._api = hook
    rec = Z.run_one(Z.parse_case("flat:9x5"), a.seed, a, {})
    ok = len(res) >= 9 and all(r[1] for r in res)
    print(f"{'PASS' if ok else 'FAIL'} operator checks {a.nav} s{a.seed}: {sum(r[1] for r in res)} of {len(res)}" + (f" ({rec.get('error')})" if rec.get("error") else ""), flush=True)
    return 0 if ok else 1


if __name__ == "__main__":
    sys.exit(main())

#!/usr/bin/env python3
"""Bench test of the small test bot (robot.yaml bots.testbot): the real program on the real boards, NO MOTOR BATTERY (or wheels in the air).

    python tools/testbot_bench.py            # sensors, drive, stop, e-stop, mission start; about 60 s
    python tools/testbot_bench.py --still    # sensors only, not one drive command

Prints one line per check and ends with 1 when one failed. Settings and maps go to a throw-away folder. PWM is capped at --max-pwm (default 90 of 255)."""
import argparse
import math
import os
import re
import sys
import tempfile
import threading
import time

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, ROOT)
os.environ["CATERPILLAR_BOT"] = "testbot"
os.environ.setdefault("CATERPILLAR_DATA_DIR", tempfile.mkdtemp(prefix="bench_"))


WAYS = (("forward", 0.10, 0.0), ("back", -0.10, 0.0), ("left", 0.0, 0.5), ("right", 0.0, -0.5))
SIGN = {"forward": lambda l, r: l > 0 and r > 0, "back": lambda l, r: l < 0 and r < 0, "left": lambda l, r: l < 0 < r, "right": lambda l, r: r < 0 < l}


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--still", action="store_true")
    ap.add_argument("--max-pwm", type=int, default=90)
    ap.add_argument("--seconds", type=float, default=15.0, help="length of the sensor check")
    a = ap.parse_args()
    from adapters.hardware import HardwareIO
    from autonomy.app import App
    from autonomy.config import load_config
    ov = {"dashboard": {"enabled": False}, "hardware": {"pwm_max": min(max(a.max_pwm, 0), 255)}}
    cfg = load_config(profile="hardware", overrides=ov)
    bad = []

    def check(name, ok, text):
        print(("PASS  " if ok else "FAIL  ") + f"{name}: {text}", flush=True)
        if not ok:
            bad.append(name)

    t0 = time.time()
    io = HardwareIO(cfg).connect()
    check("connect", io.motor is not None and io.sensor_link is not None, f"{io.used} in {time.time() - t0:.1f} s")
    for p in io.problems:
        print("note  " + p)
    if io.motor is None or io.sensor_link is None:
        io.close()
        return 1
    tx, rx = [], []                                        # (time, line)
    link = io.motor.link
    write, on_line = link.write_line, link.on_line
    link.write_line = lambda s: (tx.append((time.time(), s)), write(s))[1]
    link.on_line = lambda s: (rx.append((time.time(), s)), on_line(s))[1]
    drives = lambda since: [(t, *map(int, m.groups())) for t, s in list(tx) if t >= since and (m := re.match(r"DRIVE,(\d+),(-?\d+),(-?\d+)", s))]     # noqa: E731
    if not a.still:                                        # the directions, without the core: no battery, so nothing moves
        from autonomy.types import DriveCommand
        for name, v, w in WAYS:
            t1 = time.time()
            while time.time() - t1 < 0.6:
                io.apply(DriveCommand(v, w))
                time.sleep(0.05)
            d = drives(t1)
            l, r = d[-1][2:] if d else (0, 0)
            check(f"motor {name}", SIGN[name](l, r), f"left {l} right {r}")
        io.apply(DriveCommand())
        time.sleep(0.5)
        tx.clear()
        rx.clear()
    app = App(cfg, io, profile="hardware", overrides=ov)
    threading.Thread(target=app.run_forever, daemon=True).start()
    try:
        time.sleep(3.0)
        n0, i0, t0, yaw = len(io.stream.scan_times), io.stream.imu_times[-1] if io.stream.imu_times else 0, time.time(), []
        while time.time() - t0 < a.seconds:
            time.sleep(0.2)
            yaw.append(float(app.core.ekf.x[2]))
        h = io.stream.health(cfg["hardware"]["lidar_baud"])
        check("LiDAR", h["scan_hz"] > 4 and h["pts_last"] > 100, f"{h['scan_hz']} turns/s, {h['pts_last']} points, bad lines {h['bad_lines']}, link {100 * h['link_load']:.0f} % full")
        check("IMU", h["imu_hz"] > 20, f"{h['imu_hz']} Hz, gyro calibration {h['imustat'].get('gyro')}/3")
        x = app.core.ekf.x
        drift = math.degrees(max(yaw) - min(yaw))
        check("standing still", drift < 3.0, f"heading moved {drift:.2f} deg in {a.seconds:.0f} s, position ({x[0]:.2f}, {x[1]:.2f}) +-{app.core.ekf.pos_std:.2f} m")
        check("no drive before Start", not drives(0), f"{len(tx)} lines sent, all STOP / HELLO")
        rc = [s for _, s in rx if s.startswith("RC,")]
        check("motor board", len(rc) > 10, f"{len(rc)} RC lines, CH5 {io.motor.rc[0]}, errors {io.motor.errs}")
        if a.still:
            return int(bool(bad))
        for name, v, w in WAYS:
            t1 = time.time()
            while time.time() - t1 < 1.5:
                app.command("drive", {"v": v, "w": w, "sec": 0.3})
                time.sleep(0.1)
            d = drives(t1 + 0.8)
            si = app.core.safety.info                      # what the safety layer did to the last command
            why = f"{si['limit']} (clearance {si.get('clearance')})" if si.get("limit") else ""
            app.command("stop")
            t2 = time.time()
            time.sleep(1.0)
            late = [q for q in drives(t2) if q[2] or q[3]]
            last = (late[-1][0] - t2) if late else 0.0
            l, r = (d[-1][2], d[-1][3]) if d else (0, 0)
            held = not SIGN[name](l, r) and bool(why)               # the safety layer may hold it: something stands close to the LiDAR on the bench
            check("drive " + name, (SIGN[name](l, r) or held) and last < 0.6, f"left {l} right {r}, zero {last:.2f} s after Stop" + (f". HELD: {why}" if held else ""))
        acks = sum(s.startswith("ACK,DRIVE") for _, s in rx)
        n = len(drives(0))
        check("answers", n > 0 and acks >= 0.95 * n, f"{acks} of {n} DRIVE commands acknowledged, errors {io.motor.errs} {io.motor.last_err}")
        t1 = time.time()
        app.command("start")
        time.sleep(4.0)
        d = [q for q in drives(t1) if q[2] or q[3]]
        print(f"note  mission start: state {app.core.mission.state}, {len(d)} drive commands, last {d[-1][2:] if d else None}")
        t2 = time.time()
        app.command("estop")
        time.sleep(1.0)
        late = [q for q in drives(t2) if q[2] or q[3]]
        check("E-STOP", (late[-1][0] - t2 if late else 0.0) < 0.3, f"last motor command {(late[-1][0] - t2 if late else 0.0):.2f} s after it")
        app.command("start")
        time.sleep(1.5)
        check("E-STOP stays", not [q for q in drives(t2 + 0.5) if q[2] or q[3]], "Start does nothing while it is on")
    finally:
        app.shutdown()
    t = time.time()
    check("quit", bool(tx) and tx[-1][1].startswith("STOP"), f"last line to the motors: {tx[-1][1]}")
    print(f"{'ALL PASS' if not bad else 'FAILED: ' + ', '.join(bad)}")
    return int(bool(bad))


if __name__ == "__main__":
    rc_ = main()
    sys.stdout.flush()
    os._exit(rc_)

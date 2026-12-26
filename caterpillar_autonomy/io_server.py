#!/usr/bin/env python3
"""Hardware host for the ROS 2 stack: runs the simulator or the real rover's devices and serves them to the ROS nodes (docs/ROS2_DESIGN.md).

    python io_server.py --source sim                    # kinematic simulator
    python io_server.py --source hw --stage 5           # the REAL rover: wheels up, power cut-off in reach (or motor power off)
    python io_server.py --source hw --max-pwm 51        # bench: no PWM above 20 % leaves this machine

Nothing moves until the brain commands it (GUI Start). Ctrl+C stops the motors and exits. Webots does not use this script: its
controller runs the same IoServer (environment CATERPILLAR_IO_SERVER=1).
"""
import argparse
import json
import os
import signal
import sys
import time

ROOT = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, ROOT)

from autonomy.config import deep_merge, load_config                    # noqa: E402
from autonomy.ioserver import IoServer                     # noqa: E402
from autonomy.ros_profile import ros_overrides             # noqa: E402
from autonomy.runinfo import start_lines                   # noqa: E402


def build(args, log=print):
    """-> (cfg, adapter, profile, stage, clock)."""
    if args.source == "sim":
        from autonomy.sim.kinsim import SimIO
        ov = ros_overrides("sim", clean=args.clean)
        stage = args.stage if args.stage is not None else 6
        cfg = load_config(profile="webots", stage=stage, overrides=ov)
        log("\n".join(start_lines(cfg)))
        return cfg, SimIO(cfg, seed=args.seed), "webots", stage, "source"
    from adapters.hardware import HardwareIO
    ov = ros_overrides("hw")
    ov = deep_merge(ov, json.loads(os.environ.get("CATERPILLAR_OVERRIDES") or "{}"))       # the same as the ROS nodes read (caterpillar_ros/common.py), e.g. the ports
    ov.setdefault("hardware", {})
    for flag, key in ((args.motor_port, "motor_port"), (args.lidar, "lidar_port"), (args.imu_port, "imu_port"), (args.mech_port, "mechanism_port")):
        if flag:
            ov["hardware"][key] = flag
    cfg = load_config(profile="hardware", stage=args.stage, overrides=ov)
    log("\n".join(start_lines(cfg)))
    io = HardwareIO(cfg, log=log).connect()
    for p in io.problems:
        log("[warn] " + p)
    return cfg, io, "hardware", int(cfg["stage"]), "wall"


def load_mask(cfg):
    try:
        from autonomy.selfmask import SelfMask, selfmask_cfg
        if not selfmask_cfg(cfg)["enabled"]:
            return None
        m = SelfMask(cfg, lambda *a, **k: None)
        m.load()
        return m
    except Exception as e:
        print(f"[warn] self mask not loaded: {e!r}", flush=True)
        return None


def tap_motor_lines(io, path, log):
    """Every line to and from the motor board, with the wall time, into `path` (a new file each run): the proof of what was sent."""
    motor = getattr(io, "motor", None)
    if motor is None:
        log("[io_server] no motor board: nothing to tap")
        return
    os.makedirs(os.path.dirname(os.path.abspath(path)), exist_ok=True)
    f = open(path, "w", buffering=1, encoding="utf-8")
    link = motor.link
    write, on_line = link.write_line, link.on_line

    def tx(s):
        print(f"{time.time():.3f} TX {s}", file=f)
        return write(s)

    def rx(s):
        print(f"{time.time():.3f} RX {s}", file=f)
        return on_line(s)

    link.write_line, link.on_line = tx, rx
    log(f"[io_server] motor serial lines are logged to {path}")


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--source", choices=["sim", "hw"], default="sim")
    ap.add_argument("--stage", type=int, default=None)
    ap.add_argument("--host", default=None, help="where the ROS nodes listen (default ros.link.host = 127.0.0.1)")
    ap.add_argument("--seed", type=int, default=0)
    ap.add_argument("--clean", action="store_true", help="sim: no rocks or craters")
    ap.add_argument("--speed", type=float, default=1.0, help="sim: faster or slower than real time")
    ap.add_argument("--max-pwm", type=int, default=None, help="bench: cap every motor PWM")
    ap.add_argument("--duration", type=float, default=0.0, help="stop after this many seconds (0 = run until Ctrl+C)")
    ap.add_argument("--status-s", type=float, default=5.0, help="print a status line this often (0 = never)")
    ap.add_argument("--stop-file", default=None, help="exit cleanly when this file appears (the start script's way to stop us)")
    ap.add_argument("--tap-file", default=None, help="log every motor board serial line here")
    ap.add_argument("--log-file", default=None, help="also write every io_server log line here, with the wall time (a new file each run)")
    ap.add_argument("--slow-cycle-s", type=float, default=0.2, help="log a cycle (read + publish + apply) that takes longer than this (0 = never)")
    ap.add_argument("--motor-port"), ap.add_argument("--lidar"), ap.add_argument("--imu-port"), ap.add_argument("--mech-port")
    args = ap.parse_args(argv)

    log_file = open(args.log_file, "w", buffering=1, encoding="utf-8") if args.log_file else None

    def log(m):
        print(m, flush=True)
        if log_file is not None:
            print(f"{time.time():.3f} {m}", file=log_file)

    cfg, io, profile, stage, clock = build(args, log)
    if args.tap_file:
        tap_motor_lines(io, args.tap_file, log)
    srv = IoServer(io, cfg, args.source, profile, stage, clock=clock, host=args.host, max_pwm=args.max_pwm, mask=load_mask(cfg), log=log)
    srv.start()
    stop = []
    for s in (signal.SIGINT, signal.SIGTERM) + ((signal.SIGBREAK,) if hasattr(signal, "SIGBREAK") else ()):
        signal.signal(s, lambda *a: stop.append(1))
    hz = float(srv.lc["io_hz"])
    period = 1.0 / hz
    dt_sim = period
    log(f"[io_server] source {args.source}, profile {profile}, stage {stage}, {hz:g} Hz -> {srv.lc['host'] if args.host is None else args.host} "
        f"ports {srv.lc['ports']}. Ctrl+C stops.")
    t0 = nxt = time.monotonic()
    last_status, last_counts = t0, dict(srv.counts)
    try:
        while not stop:
            if args.source == "sim":
                io.advance(dt_sim)
            t_cycle = time.monotonic()
            srv.step()
            now = time.monotonic()
            if args.slow_cycle_s and now - t_cycle > args.slow_cycle_s:
                tm = " ".join(f"{k} {v:.3f}" for k, v in srv.timing.items())
                log(f"[io_server] slow cycle: {now - t_cycle:.3f} s ({tm}); the brain times the state out after "
                    f"{srv.lc['state_timeout_s']:g} s")
            if args.status_s and now - last_status >= args.status_s:
                span = now - last_status
                rates = " ".join(f"{k} {(srv.counts[k] - last_counts[k]) / span:.1f}/s" for k in srv.counts)
                up = ",".join(r for r, c in srv.connected().items() if c) or "none"
                g = srv.gate.status
                log(f"[io_server] nodes: {up} | {rates} | gate v={g['v']} w={g['w']} {g['limit']}")
                last_status, last_counts = now, dict(srv.counts)
            if args.duration and now - t0 >= args.duration:
                break
            if args.stop_file and os.path.exists(args.stop_file):
                break
            nxt += period / (args.speed if args.source == "sim" else 1.0)
            if nxt < now:
                nxt = now
            else:
                time.sleep(nxt - now)
    finally:
        srv.close()
        try:
            io.close()
        except Exception as e:
            log(f"[io_server] close failed: {e!r}")
        log("[io_server] stopped: motors zeroed, devices closed")
    return 0


if __name__ == "__main__":
    sys.exit(main())

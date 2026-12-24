"""Drift self-tuning of the pose filter: measure, then PROPOSE values (never applied, never written to user_overrides.yaml).

    python tools/ekf_tune.py --sim [--seeds 2] [--stage 3] [--out report.md]   # kinematic simulator, tags may fix the pose
    python tools/ekf_tune.py --replay recordings/<run>                          # a recorded run (nothing moves)

The rover is driven on a fixed pattern in the simulator while the camera stays on, so tag fixes happen; the per-source dead-reckoning tracks
and the filter are compared between fixes (autonomy/ekf_tune.py). Settings: `ekf_tune:` in config/robot.yaml. UNVERIFIED on the rover.
"""
import argparse
import dataclasses
import math
import os
import sys

ROOT = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..")
sys.path.insert(0, ROOT)
import tests  # noqa: F401,E402  (throw-away config / data folders: this tool must never touch the real ones)
from autonomy.config import load_config  # noqa: E402
from autonomy.core import AutonomyCore  # noqa: E402
from autonomy.ekf_tune import DriftCollector, analyse  # noqa: E402
from autonomy.types import DriveCommand  # noqa: E402


def sim_fixes(stage, seed, seconds, speed, turn, leg_m, dt, min_interval_m, cfg_over=None):
    """Drive legs of leg_m with a 90 degree turn between them for `seconds` of simulated time; returns (fixes, cfg)."""
    from autonomy.sim.kinsim import SimIO
    from tests.harness import test_overrides
    ov = test_overrides(None, False, True)
    for k, val in (cfg_over or {}).items():
        ov.setdefault(k, {}).update(val)
    cfg = load_config(profile="webots", stage=stage, overrides=ov)
    io = SimIO(cfg, seed=seed, start=None)
    core = AutonomyCore(cfg)
    core.start(0.0)
    col = DriftCollector(min_interval_m, run=seed)
    leg, turn_left = 0.0, 0.0
    while io.t < seconds:
        io.advance(dt)
        fr = io.read_frame()
        core.step(fr)                                                      # the core's command is ignored: the pattern is ours
        col.observe(core, io.t)
        if turn_left > 0.0:
            cmd = DriveCommand(v=0.0, w=turn)
            turn_left -= turn * dt
        else:
            cmd = DriveCommand(v=speed, w=0.0)
            leg += speed * dt
            if leg >= leg_m:
                leg, turn_left = 0.0, math.pi / 2
        io.apply(cmd)
    return col.fixes, cfg


def replay_fixes(path, min_interval_m):
    from autonomy.recorder import RecordingReader
    from tools.replay import build_cfg
    rd = RecordingReader(path)
    cfg = build_cfg(rd.meta, {})
    core = AutonomyCore(cfg)
    col = DriftCollector(min_interval_m)
    started = False
    for fr, rec in rd:
        if not started and rec.get("mission") not in (None, "STOPPED", "IDLE"):
            core.start(fr.t)
            started = True
        core.step(fr)
        col.observe(core, fr.t)
    return col.fixes, cfg


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--sim", action="store_true")
    ap.add_argument("--replay", default=None)
    ap.add_argument("--seeds", type=int, default=None)
    ap.add_argument("--stage", type=int, default=None)
    ap.add_argument("--seconds", type=float, default=None)
    ap.add_argument("--out", default=None)
    a = ap.parse_args()
    if not a.sim and not a.replay:
        ap.error("give --sim or --replay REC")
    if a.replay:
        probe = load_config(profile="webots", stage=1)
        fixes, cfg = replay_fixes(a.replay, probe["ekf_tune"]["min_interval_m"])
    else:
        t = load_config(profile="webots", stage=1)["ekf_tune"]
        sm = t["sim"]
        fixes, cfg = [], None
        for seed in range(a.seeds or int(sm["seeds"])):
            fx, cfg = sim_fixes(a.stage or int(sm["stage"]), seed, a.seconds or float(sm["seconds"]), float(sm["speed"]), float(sm["turn"]),
                                float(sm["leg_m"]), float(sm["dt"]), float(t["min_interval_m"]))
            fixes += fx
    text = analyse(fixes, cfg).text()
    print(text)
    if a.out:
        with open(a.out, "w", encoding="utf-8") as fh:
            fh.write(text)


if __name__ == "__main__":
    main()

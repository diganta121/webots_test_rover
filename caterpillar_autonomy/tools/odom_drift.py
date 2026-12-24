"""Drift per 10 m of each odometry source, in the kinematic simulator (Track B drift table).

The rover is driven by this script on a fixed pattern (the core only watches; the camera is blinded so no tag corrects anything).
The core's own dead-reckoning tracks (cmd / enc / imu) and its filter (ekf) are compared with the simulator truth, for stages with
different inputs: stage 1 = camera only (commanded speed), 2 = + IMU, 3 = + wheel encoders.

    python tools/odom_drift.py [--seeds 3] [--metres 10] [--out docs/ODOMETRY_DRIFT.md]

Simulated only: UNVERIFIED on the real rover (sand slip, encoder losses and IMU bias differ).
"""
import argparse
import dataclasses
import math
import os
import sys

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), ".."))
import tests  # noqa: F401,E402  (redirects the config / data folders to temp ones)
from tests.harness import test_overrides  # noqa: E402
from autonomy.config import load_config  # noqa: E402
from autonomy.core import AutonomyCore  # noqa: E402
from autonomy.sim.kinsim import SimIO  # noqa: E402
from autonomy.types import DriveCommand  # noqa: E402


def one_run(stage, seed, metres, v, w_turn, leg_m, dt, overrides=None):
    """Drive legs of leg_m metres with a 90 degree turn between them until `metres` are driven. Returns the final errors."""
    ov = test_overrides(None, False, True)
    for k, val in (overrides or {}).items():
        ov.setdefault(k, {}).update(val)
    cfg = load_config(profile="webots", stage=stage, overrides=ov)
    t_end = cfg["odom_drift"]["t_end_s"]
    io = SimIO(cfg, seed=seed, start=None)
    core = AutonomyCore(cfg)
    core.start(0.0)
    driven, leg, turn_left = 0.0, 0.0, 0.0
    while io.t < t_end and driven < metres:
        io.advance(dt)
        fr = io.read_frame()
        fr = dataclasses.replace(fr, image=None, image_new=False)          # no tag may correct the pose
        core.step(fr)                                                      # the core's command is ignored: the pattern is ours
        if turn_left > 0.0:
            cmd = DriveCommand(v=0.0, w=w_turn)
            turn_left -= w_turn * dt
        else:
            cmd = DriveCommand(v=v, w=0.0)
            leg += v * dt
            driven += v * dt
            if leg >= leg_m:
                leg, turn_left = 0.0, math.pi / 2
        io.apply(cmd)
    tr = core.tracks
    truth = tr["truth"]
    out = {}
    for k in ("cmd", "enc", "imu", "ekf"):
        if core.track_seen.get(k):
            out[k] = (math.hypot(tr[k][0] - truth[0], tr[k][1] - truth[1]), abs(math.degrees((tr[k][2] - truth[2] + math.pi) % (2 * math.pi) - math.pi)))
    out["pos_std"] = float(core.ekf.pos_std)
    out["driven"] = driven
    out["src"] = core.odow.src
    return out


def main():
    D = load_config(profile="webots")["odom_drift"]
    ap = argparse.ArgumentParser()
    ap.add_argument("--seeds", type=int, default=D["seeds"])
    ap.add_argument("--metres", type=float, default=D["metres"])
    ap.add_argument("--leg", type=float, default=D["leg_m"])
    ap.add_argument("--speed", type=float, default=D["speed_mps"])
    ap.add_argument("--turn", type=float, default=D["turn_rate_rad_s"])
    ap.add_argument("--dt", type=float, default=D["dt_s"])
    ap.add_argument("--out", default=None)
    a = ap.parse_args()
    rows = []
    for stage, label in ((1, "stage 1: camera only (no IMU, no wheels)"), (2, "stage 2: + IMU"), (3, "stage 3: + wheel encoders")):
        res = [one_run(stage, s, a.metres, a.speed, a.turn, a.leg, a.dt) for s in range(a.seeds)]
        rows.append((label, res))
    lines = [f"# Odometry drift per {a.metres:g} m (kinematic simulator, {a.seeds} seeds, no tag fixes; UNVERIFIED on the rover)", "",
             "Error = distance between the source's own dead-reckoning track (or the filter) and the simulator truth after the drive; mean over seeds.",
             "`pos_std` is what the filter claims at the end: it must not be far below the filter's error.", "",
             "| inputs | cmd track (m) | imu track (m) | enc track (m) | ekf error (m) | ekf yaw (deg) | pos_std claimed (m) | source at the end |", "|---|---|---|---|---|---|---|---|"]
    for label, res in rows:
        def mean(k, i=0):
            v = [r[k][i] for r in res if k in r]
            return f"{sum(v) / len(v):.2f}" if v else "n/a"
        std = sum(r["pos_std"] for r in res) / len(res)
        src = ",".join(sorted({str(r["src"]) for r in res}))
        lines.append(f"| {label} | {mean('cmd')} | {mean('imu')} | {mean('enc')} | {mean('ekf')} | {mean('ekf', 1)} | {std:.2f} | {src} |")
    text = "\n".join(lines) + "\n"
    print(text)
    if a.out:
        with open(a.out, "w", encoding="utf-8") as fh:
            fh.write(text)


if __name__ == "__main__":
    main()

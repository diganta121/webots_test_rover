"""Drift per 10 m of each odometry source, in the kinematic simulator (Track B drift table).

The rover is driven by this script on a fixed pattern (the core only watches; the camera is blinded so no tag corrects anything).
The core's own dead-reckoning tracks (cmd / enc / imu) and its filter (ekf) are compared with the simulator truth, for stages with
different inputs: stage 1 = camera only (commanded speed), 2 = + IMU, 3 = + wheel encoders.

    python tools/odom_drift.py [--seeds 3] [--metres 10] [--out docs/ODOMETRY_DRIFT.md]

    python tools/odom_drift.py --hills [--preset medium] [--slip 0.2] [--seeds 1]      the same question on hills
    python tools/odom_drift.py --fusion [--seeds 2]     wheels alone / + front / + rear / + both cameras / + LiDAR (autonomy/odomfuse.py) on a textured floor;
                                                        --slip 0.3: the wheels count 30 % more than the rover drives; --dead: one encoder side stops half way

Simulated only: UNVERIFIED on the real rover (sand slip, encoder losses and IMU bias differ).
"""
import argparse
import dataclasses
import math
import os
import sys

import numpy as np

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


def fusion_run(cams, lidar, seed, metres, v, w_turn, leg_m, dt, slip=0.0, dead=False):
    """As one_run with IMU and encoders; cams: () | ("front",) ... the sources handed to the fusion. The rear picture is rendered by a second simulator."""
    from adapters.rear_camera import RearTags
    from autonomy.vision import CameraModel
    ov = test_overrides(None, False, True)
    for k, val in {"features": {"lidar": bool(lidar), "vo": "front" in cams, "yolo": False, "slam": False}, "vo": {"enabled": "front" in cams, "use_for_odometry": True, "downscale": 2},
                   "sim": {"floor_texture": True}, "odometry": {"fuse": {"enabled": True, "steer": True}}, "yolo": {"enabled": False}, "ekf": {"wall_fix": False}}.items():
        ov.setdefault(k, {}).update(val)
    cfg = load_config(profile="webots", stage=5, overrides=ov)
    io, core, rear, rsim = SimIO(cfg, seed=seed, start=None), AutonomyCore(cfg), None, None
    core.detector.observe = lambda *a, **k: []                               # no tag may correct the pose
    if "rear" in cams:
        rear = RearTags(cfg)
        rc = load_config(profile="webots", stage=5, overrides={**ov, "camera": {k: rear.cfg["camera"][k] for k in ("x_m", "y_m", "z_m", "pitch_deg", "width", "height", "hfov_rad")},
                                                                "sim": {"floor_texture": True, "camera_true": {"yaw_deg": 180.0}}})
        rsim = SimIO(rc, seed=seed, start=None).sim
        rsim.cam = CameraModel.from_config(rear.cfg)
        rsim.truth_markers = {}
    core.start(0.0)
    driven, leg, turn_left, n, vo, off, used = 0.0, 0.0, 0.0, 0, None, np.zeros(4), 0
    while io.t < cfg["odom_drift"]["t_end_s"] and driven < metres:
        io.advance(dt)
        fr = io.read_frame()
        if fr.wheels is not None:
            r = np.array(fr.wheels, float)
            fr = dataclasses.replace(fr, wheels=tuple(r * (1.0 + slip)), wheel_pos=(float(r[0] + r[2]) / 2 * (1.0 + slip), float(r[1] + r[3]) / 2 * (1.0 + slip)))
            if dead and driven > 0.5 * metres:
                off = r if not off.any() else off
                w = tuple(off * (1.0 + slip))
                fr = dataclasses.replace(fr, wheels=w, wheel_pos=((w[0] + w[2]) / 2, (w[1] + w[3]) / 2))
        n += 1
        if rear is not None and n % 2 == 0:
            rsim.x, rsim.y, rsim.yaw = io.sim.x, io.sim.y, io.sim.yaw
            vo = rear.motion(rsim.render_camera(), fr.t)
        if vo is not None:
            fr.aux["rear_vo"] = vo
        core.step(fr)
        used += bool(core.fuse is not None and core.fuse.fresh_t == core.t_prev)
        if turn_left > 0.0:
            cmd = DriveCommand(v=0.0, w=w_turn)
            turn_left -= w_turn * dt
        else:
            cmd = DriveCommand(v=v, w=0.0)
            leg, driven = leg + v * dt, driven + v * dt
            if leg >= leg_m:
                leg, turn_left = 0.0, math.pi / 2
        io.apply(cmd)
    truth = core.tracks["truth"]
    return math.hypot(core.tracks["ekf"][0] - truth[0], core.tracks["ekf"][1] - truth[1]), float(core.ekf.pos_std), used / max(n, 1), core.ekf.kind


def true_route(cfg, terrain, stops):
    """Way points round the rocks from the TRUE ground (only this script knows it)."""
    from autonomy.terrain import classes as K, fastpath
    from autonomy.terrain.elevation import ElevationMap
    from autonomy.terrain.traversability import Traversability
    e = ElevationMap(cfg)
    X, Y = np.meshgrid(e.ox + (np.arange(e.nx) + 0.5) * e.res, e.oy + (np.arange(e.ny) + 0.5) * e.res)
    e.h[:], e.seen[:], e.var[:], e.n[:] = np.asarray(terrain.height(X, Y)), (X > 0) & (X < 9) & (Y > 0) & (Y < 5), 1e-5, 9
    e._dirty()
    tr = Traversability(cfg)
    tr.update(e)
    C = K.classify(e, tr, cfg["terrain"])
    for q in terrain.rocks:
        C[np.hypot(X - q["x"], Y - q["y"]) < q["r"] + 0.05] = K.OBSTACLE
    out = []
    for a, b in zip(stops[:-1], stops[1:]):
        r = fastpath.plan(C, e.res, (e.ox, e.oy), a, b, cfg, 0.40, blocked=~e.seen, mode="optimal")
        if not r["ok"]:
            raise SystemExit(f"no way {a} -> {b}: {r['why']}")
        out += [tuple(p) for p in np.asarray(r["path"])[1:]]
    return out


def hills_run(variant, seed, preset="medium", slip=0.0, secs=60.0):
    """The script drives the simulator over hills by its true pose; the core only watches. variant: wheels | flat (floor model everywhere, no wheels-first rule:
    the fusion of 2026-12-24) | new. Returns (error over time, claimed std at the end, p95 ms of the fusion step)."""
    import time
    from adapters.rear_camera import RearTags
    from autonomy.vision import CameraModel
    start = dict(x=1.2, y=2.6, yaw=0.0)
    ov = test_overrides(start, False, True)
    fuse = {"enabled": variant != "wheels", "steer": True}
    if variant == "flat":
        fuse.update(level_deg=90.0, level_change_deg=99.0, sigma_rel_per_deg=0.0, max_slip_factor=4.0, q_slip=0.6)
    for k, val in {"features": {"lidar": False, "vo": variant != "wheels", "yolo": False, "slam": False}, "vo": {"enabled": variant != "wheels", "use_for_odometry": True},
                   "depth": {"enabled": True}, "sim": {"floor_texture": True, "terrain": {"enabled": True, "preset": preset}}, "odometry": {"fuse": fuse},
                   "yolo": {"enabled": False}, "ekf": {"wall_fix": False, "learn_scale": False}}.items():
        ov.setdefault(k, {}).update(val)
    cfg = load_config(profile="webots", stage=5, overrides=ov)
    io, core = SimIO(cfg, seed=seed, start=start), AutonomyCore(cfg)
    core.detector.observe = lambda *a, **k: []
    if variant == "flat":
        import collections
        core._ground_level, core._vo_depth = (lambda ahead: True), collections.deque(maxlen=0)
    rear = rsim = None
    if variant != "wheels":
        rear = RearTags(cfg)
        rc = load_config(profile="webots", stage=5, overrides={**ov, "camera": {k: rear.cfg["camera"][k] for k in ("x_m", "y_m", "z_m", "pitch_deg", "width", "height", "hfov_rad")},
                                                                "sim": {"floor_texture": True, "camera_true": {"yaw_deg": 180.0}, "terrain": {"enabled": True, "preset": preset}}})
        rsim = SimIO(rc, seed=seed, start=start).sim
        rsim.cam, rsim.truth_markers = CameraModel.from_config(rear.cfg), {}
    ms = []
    if core.fuse is not None:
        inner = core._fuse_step

        def timed(*a):
            t0 = time.perf_counter()
            r = inner(*a)
            ms.append((time.perf_counter() - t0) * 1000.0)
            return r
        core._fuse_step = timed
        if variant == "flat":
            st = core.fuse.step
            core.fuse.step = lambda *a, **k: st(*a, **{**k, "base_ok": False})
    core.start(0.0)
    r0, extra = np.zeros(4), np.zeros(4)
    way, i, n, vo, err = true_route(cfg, io.sim.terrain, [(1.2, 2.6), (8.0, 3.0), (1.2, 2.0), (8.0, 1.2)]), 0, 0, None, []
    while io.t < secs and i < len(way):
        io.advance(0.064)
        fr = io.read_frame()
        if fr.wheels is not None and slip:                                   # the wheels spin between 15 and 35 s
            r = np.array(fr.wheels, float)
            r0 = r if n == 0 else r0
            extra = extra + slip * (r - r0) if 15.0 < io.t < 35.0 else extra
            r0, r = r, r + extra
            fr = dataclasses.replace(fr, wheels=tuple(r), wheel_pos=(float(r[0] + r[2]) / 2, float(r[1] + r[3]) / 2))
        n += 1
        if rear is not None and n % 2 == 0:
            for k, val in io.sim.__dict__.items():
                if isinstance(val, (int, float)) and not isinstance(val, bool):
                    setattr(rsim, k, val)
            vo = rear.motion(rsim.render_camera(), fr.t)
        if vo is not None:
            fr.aux["rear_vo"] = vo
        core.step(fr)
        x, y, yaw = io.sim.x, io.sim.y, io.sim.yaw
        dx, dy = way[i][0] - x, way[i][1] - y
        if math.hypot(dx, dy) < 0.2:
            i += 1
        e = (math.atan2(dy, dx) - yaw + math.pi) % (2 * math.pi) - math.pi
        io.apply(DriveCommand(v=0.25 if abs(e) < 0.6 else 0.0, w=max(-0.6, min(0.6, 1.5 * e))))
        err.append((io.t, math.hypot(core.ekf.x[0] - x, core.ekf.x[1] - y)))
    return np.array(err), float(core.ekf.pos_std), float(np.quantile(ms, 0.95)) if ms else 0.0, None if core.fuse is None else core.fuse.status(core.t_prev)


def hills_table(a):
    print(f"| {a.preset}, wheels {100 * a.slip:+.0f} % from 15 to 35 s | error at the end (m) | largest (m) | claimed std (m) | fusion p95 (ms) |\n|---|---|---|---|---|", flush=True)
    for v, name in (("wheels", "wheels + IMU"), ("flat", "fusion with the floor model (2026-12-24)"), ("new", "fusion with depth, wheels first")):
        r = [hills_run(v, s, a.preset, a.slip) for s in range(a.seeds)]
        print(f"| {name} | {np.mean([q[0][-1, 1] for q in r]):.2f} | {max(q[0][:, 1].max() for q in r):.2f} | {np.mean([q[1] for q in r]):.2f} | {np.mean([q[2] for q in r]):.2f} |", flush=True)
        if r[0][3]:
            print("   ", {k: (q["ratio"], q["state"][:44]) for k, q in r[0][3]["sources"].items()}, "slip", r[0][3]["slip"], flush=True)


def fusion_table(a):
    rows = [("wheels + IMU", (), False), ("+ front camera", ("front",), False), ("+ rear camera", ("rear",), False), ("+ both cameras", ("front", "rear"), False),
            ("+ both cameras + LiDAR", ("front", "rear"), True)]
    out = [f"# Drift of the pose filter per {a.metres:g} m, simulator, {a.seeds} seeds, no tag / wall fixes, wheels count {100 * a.slip:.0f} % too much{', encoders dead for the second half' if a.dead else ''}",
           "", "| sources | filter | error (m), mean (max) | claimed std (m) |", "|---|---|---|---|"]
    for name, cams, lidar in rows:
        r = [fusion_run(cams, lidar, s, a.metres, a.speed, a.turn, a.leg, a.dt, a.slip, a.dead) for s in range(a.seeds)]
        out.append(f"| {name} | {r[0][3]} | {np.mean([q[0] for q in r]):.2f} ({max(q[0] for q in r):.2f}) | {np.mean([q[1] for q in r]):.2f} |")
        print(out[-1], f"fresh {np.mean([q[2] for q in r]):.2f}", flush=True)
    return "\n".join(out) + "\n"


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
    ap.add_argument("--fusion", action="store_true")
    ap.add_argument("--slip", type=float, default=0.0)
    ap.add_argument("--dead", action="store_true")
    ap.add_argument("--hills", action="store_true", help="wheels / floor-model fusion / depth fusion on hilly ground (--preset, --slip)")
    ap.add_argument("--preset", default="medium")
    a = ap.parse_args()
    if a.hills:
        return hills_table(a)
    if a.fusion:
        text = fusion_table(a)
        if a.out:
            with open(a.out, "a", encoding="utf-8") as fh:
                fh.write("\n" + text)
        return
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

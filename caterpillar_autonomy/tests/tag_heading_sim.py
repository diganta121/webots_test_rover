"""Drives the REAL tag code of the core (AutonomyCore._use_tags, the pose filter, the IMU heading) along a given true path with modelled sensors; no pictures, so
minutes of driving take seconds. Used by tests/test_tag_heading.py.
Sensor model = measured in two realistic Webots runs of 2026-12-25 (18 cm tags, 484 sightings at 3-8 m against the truth): bearing 0.5 deg scatter + a constant
0.5 deg, range 2.5 % scatter + 1.5 % too long. The tag's own angle: 6 deg scatter, and at a distance the well-known flip (seen from the other side of head-on)."""
import math

import numpy as np

from autonomy.config import deep_merge, load_config
from autonomy.core import AutonomyCore
from autonomy.mathutil import wrap
from autonomy.types import TagObs

ARENA = {"world": {"arena_file": "config/arena_2026_zones.yaml"}, "competition": {"no_walls": True}, "yolo": {"enabled": False}, "vision": {"tag_size_m": 0.18},
         "features": {"lidar": False}, "mission": {"zones": {"enabled": True}}, "memory": {"use_saved_layout": False, "load_map": False, "autosave": False},
         "terrain": {"enabled": False}, "depth": {"enabled": False}, "runtime": {"vision_worker": "inline", "deterministic": True}}
FLIP = 0.35                      # share of far sightings whose angle is flipped


def make_core(**over):
    core = AutonomyCore(load_config(profile="webots", stage=6, overrides=deep_merge(ARENA, over)))
    m = core.mission
    m.running, m.idx, m.plan = True, 0, [dict(kind="goto_waypoint", target="w:z_dig_0", cycle=0, phase="dig")]
    core.start_fix, core.pose_found = None, True
    assert m.zone.active
    return core


def sight(core, pose, rng, t, hfov=1.05, rmax=6.0, bear_bias=math.radians(0.5), misread=0.0, only=None, noise=1.0):
    out = []
    for i, m in core.cfg["markers"].items():
        if only is not None and i not in only:
            continue
        dx, dy = m["x"] - pose[0], m["y"] - pose[1]
        r, b = math.hypot(dx, dy), wrap(math.atan2(dy, dx) - pose[2])
        va = wrap(m["normal_yaw"] - math.atan2(-dy, -dx))                          # where the rover stands as seen from the tag, 0 = head-on
        if not 0.7 < r < rmax or abs(b) > hfov / 2 or abs(va) > math.radians(68):
            continue
        r2, b2 = r * (1.0 + noise * (0.015 + rng.normal(0, 0.025))), b + noise * (bear_bias + rng.normal(0, math.radians(0.5)))
        nh = wrap(m["normal_yaw"] - pose[2]) + noise * rng.normal(0, math.radians(min(1.5 + 0.8 * r / 0.18 * 0.25, 8.0))) + misread
        if noise and r > 1.0 and rng.random() < FLIP * min((r - 1.0) / 2.0, 1.0):
            nh -= 2.0 * va
        out.append(TagObs(id=i, t=t, p_robot=(r2 * math.cos(b2), r2 * math.sin(b2)), normal_heading=wrap(nh), range_m=r2, bearing=b2, quality=60.0, err=0.2, view_angle=abs(va)))
    return out


def run(core, t, x, y, yaw, seed=0, drift_deg_min=0.0, start_err=(0.0, 0.0, 0.0), scale=1.03, cam_hz=8.0, start_sigma=(0.1, 0.05), misread_at=(), side_seen=0.5, **kw):
    """The true path at the control rate -> array (t, position error, heading error deg, std the filter claims, tags in view, x, y)."""
    rng, out = np.random.default_rng(seed), []
    core.ekf.init_pose(x[0] + start_err[0], y[0] + start_err[1], wrap(yaw[0] + start_err[2]), *start_sigma, t[0])
    imu, d = core.imu, math.radians(drift_deg_min) / 60.0
    raw0, cam, stride = 0.7, t[0], {}
    for k in range(len(t)):
        dt = 0.05 if k == 0 else t[k] - t[k - 1]
        c, s = math.cos(yaw[k - 1]), math.sin(yaw[k - 1])
        dx, dy = (0.0, 0.0) if k == 0 else (x[k] - x[k - 1], y[k] - y[k - 1])
        dl = side_seen * (-s * dx + c * dy)                                         # sideways sliding, as far as the cameras see it
        ds, dth = (c * dx + s * dy) / scale, (0.0 if k == 0 else wrap(yaw[k] - yaw[k - 1]))
        still = abs(ds) < 1e-5 and abs(dth) < 1e-5
        core.v_prev, core.w_prev = ds / dt, dth / dt
        core.t_prev = t[k]
        imu.update(yaw[k] + raw0 + d * (t[k] - t[0]) + rng.normal(0, 0.002), True, t[k])
        if hasattr(core, "_heading_still"):
            core._heading_still(t[k], dt, still)
        if imu.offset is None:
            imu.zero_world(core.ekf.x[2], weight=1.0, t=t[k])
        core.hist.step(t[k], ds, imu.delta, dl)
        th = float(core.ekf.x[2]) + imu.delta / 2
        core.pose_error.moved(ds * math.cos(th) - dl * math.sin(th), ds * math.sin(th) + dl * math.cos(th), "enc")
        if hasattr(core, "_filter_step"):
            core._filter_step(t[k], dt, ds, imu.delta, 1.0, dl)
        else:                                                                     # the code before 2026-12-25
            core.ekf.predict(ds, imu.delta, 1.0, dt, dl)
            core.ekf.update_yaw(imu.world_yaw, sigma=imu.drift_sigma(t[k]) * math.sqrt(max(0.05 / dt, 1.0)))
        n = 0
        if t[k] >= cam:
            cam = t[k] + 1.0 / cam_hz
            obs = sight(core, (x[k], y[k], yaw[k]), rng, t[k], misread=math.radians(30) if any(abs(t[k] - q) < 0.5 / cam_hz for q in misread_at) else 0.0, **kw)
            n = len(obs)
            if obs:
                core._use_tags(obs, obs, core.hist.delta(t[k]), t[k])
        e = core.ekf.x
        out.append((t[k], math.hypot(e[0] - x[k], e[1] - y[k]), math.degrees(wrap(e[2] - yaw[k])), core.ekf.pos_std, n, x[k], y[k]))
    return np.array(out)


def stand(secs, x, y, yaw, dt=0.05):
    t = np.arange(0, secs, dt)
    return t, np.full(len(t), x), np.full(len(t), y), np.full(len(t), yaw)


def legs(points, v=0.25, w=0.5, pause=0.0, dt=0.05):
    """Straight legs with turns on the spot between them, `pause` s of standing at each point."""
    X, Y, A = [points[0][0]], [points[0][1]], [math.atan2(points[1][1] - points[0][1], points[1][0] - points[0][0])]
    for (x0, y0), (x1, y1) in zip(points[:-1], points[1:]):
        a = math.atan2(y1 - y0, x1 - x0)
        n = max(int(abs(wrap(a - A[-1])) / (w * dt)), 1)
        a0, da = A[-1], wrap(a - A[-1])
        for i in range(n):
            X.append(X[-1]); Y.append(Y[-1]); A.append(wrap(a0 + da * (i + 1) / n))      # noqa: E702
        m = max(int(math.hypot(x1 - x0, y1 - y0) / (v * dt)), 1)
        for i in range(m):
            X.append(x0 + (x1 - x0) * (i + 1) / m); Y.append(y0 + (y1 - y0) * (i + 1) / m); A.append(a)      # noqa: E702
        for i in range(int(pause / dt)):
            X.append(X[-1]); Y.append(Y[-1]); A.append(A[-1])      # noqa: E702
    return np.arange(len(X)) * dt, np.array(X), np.array(Y), np.array(A)

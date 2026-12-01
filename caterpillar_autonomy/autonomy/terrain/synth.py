"""Synthetic 2.5D scenes + a ray-cast depth renderer (tests and tools only; not used by the core).

A Scene is a heightfield z = h(x, y) built from pieces that add up: a base plane, ramps (with a plateau after them), boxes /
steps (rectangles raised by h), discs (rocks: h > 0, holes: h < 0). render_depth() marches every pixel ray over the heightfield
and refines the crossing by bisection, so the depth is exact to ~1e-6 m for planes and vertical faces alike.

Robot pose: world position of the ground contact point (x, y, z), yaw, and the attitude as ZYX Euler angles (pitch_up, roll):
R_world_robot = Rz(yaw) Ry(-pitch_up) Rx(roll). imu_attitude() converts that to the ImuMount convention the cloud code expects.
"""
from __future__ import annotations

import math

import numpy as np

from ..types import DepthFrame
from .cloud import mount_rotation, mount_translation, rot_x, rot_y, rot_z, attitude_from_up


class Scene:
    def __init__(self, base=(0.0, 0.0, 0.0)):
        self.base = tuple(float(v) for v in base)        # z = a x + b y + c
        self.parts = []

    def ramp(self, x0, x1, y0, y1, slope_deg, plateau=True):
        """Rises along +x from x0 to x1 (inside y0..y1); after x1 it stays at the top (plateau) or drops back (plateau=False)."""
        self.parts.append(("ramp", float(x0), float(x1), float(y0), float(y1), math.tan(math.radians(slope_deg)), bool(plateau)))
        return self

    def box(self, x0, x1, y0, y1, h):
        self.parts.append(("box", float(x0), float(x1), float(y0), float(y1), float(h)))
        return self

    def disc(self, x, y, r, h):
        self.parts.append(("disc", float(x), float(y), float(r), float(h)))
        return self

    def height(self, x, y):
        x = np.asarray(x, np.float64)
        y = np.asarray(y, np.float64)
        a, b, c = self.base
        z = a * x + b * y + c
        for p in self.parts:
            k = p[0]
            if k == "ramp":
                _, x0, x1, y0, y1, g, plat = p
                iny = (y >= y0) & (y <= y1)
                d = np.clip(x - x0, 0.0, x1 - x0)
                if not plat:
                    d = np.where(x > x1, 0.0, d)
                z = z + np.where(iny, d * g, 0.0)
            elif k == "box":
                _, x0, x1, y0, y1, h = p
                z = z + np.where((x >= x0) & (x <= x1) & (y >= y0) & (y <= y1), h, 0.0)
            elif k == "disc":
                _, cx, cy, r, h = p
                z = z + np.where((x - cx) ** 2 + (y - cy) ** 2 <= r * r, h, 0.0)
        return z

    def bounds_z(self, x_rng=(-10, 10), y_rng=(-10, 10)):
        """Conservative (min, max) height for the march limits."""
        a, b, c = self.base
        corners = [a * x + b * y + c for x in x_rng for y in y_rng]
        lo, hi = min(corners), max(corners)
        for p in self.parts:
            if p[0] == "ramp":
                hi += max(p[5] * (p[2] - p[1]), 0.0)
                lo += min(p[5] * (p[2] - p[1]), 0.0)
            else:
                hi += max(p[-1], 0.0)
                lo += min(p[-1], 0.0)
        return lo - 0.01, hi + 0.01


def robot_rotation(yaw=0.0, pitch_up=0.0, roll=0.0):
    return rot_z(yaw) @ rot_y(-pitch_up) @ rot_x(roll)


def imu_attitude(yaw=0.0, pitch_up=0.0, roll=0.0):
    """(roll, pitch) in the ImuMount convention for a robot with these ZYX Euler angles."""
    R = robot_rotation(yaw, pitch_up, roll)
    return attitude_from_up(R.T @ np.array([0.0, 0.0, 1.0]))


def camera_pose(robot_xyz, yaw, mount, pitch_up=0.0, roll=0.0):
    """World camera centre and rotation optical -> world."""
    Rwr = robot_rotation(yaw, pitch_up, roll)
    C = np.asarray(robot_xyz, float) + Rwr @ mount_translation(mount)
    return C, Rwr @ mount_rotation(mount)


def intrinsics(w=848, h=480, hfov_deg=87.0):
    fx = (w / 2.0) / math.tan(math.radians(hfov_deg) / 2.0)
    return fx, fx, (w - 1) / 2.0, (h - 1) / 2.0


def render_depth(scene, C, R_wo, w=212, h=120, hfov_deg=87.0, rng_lim=(0.1, 6.0), dt=0.01, noise=None, seed=0, t=0.0,
                 intr=None, chunk=60000):
    """z-depth image (float32 m, 0 = no return) of the heightfield seen from camera centre C with rotation optical -> world R_wo.
    noise = (a, b): Gaussian sigma a + b z^2 added (D435-like)."""
    fx, fy, cx, cy = intr if intr is not None else intrinsics(w, h, hfov_deg)
    uu, vv = np.meshgrid(np.arange(w, dtype=np.float64), np.arange(h, dtype=np.float64))
    Dc = np.stack([((uu - cx) / fx).ravel(), ((vv - cy) / fy).ravel(), np.ones(w * h)], 1)
    D = Dc @ np.asarray(R_wo, float).T                       # world direction per unit z-depth
    lo, hi = scene.bounds_z((C[0] - 8, C[0] + 8), (C[1] - 8, C[1] + 8))
    out = np.zeros(w * h, np.float64)
    for s0 in range(0, w * h, chunk):
        Dk = D[s0:s0 + chunk]
        out[s0:s0 + chunk] = _march(scene, np.asarray(C, float), Dk, lo, hi, rng_lim, dt)
    d = out.astype(np.float32)
    if noise is not None:
        r = np.random.default_rng(seed)
        a, b = noise
        d = np.where(d > 0, d + r.normal(0, 1, d.shape).astype(np.float32) * (a + b * d * d), 0.0).astype(np.float32)
    return DepthFrame(t=t, depth=d.reshape(h, w), fx=fx, fy=fy, cx=cx, cy=cy)


def _march(scene, C, D, lo, hi, rng_lim, dt):
    n = len(D)
    dz = D[:, 2]
    with np.errstate(divide="ignore", invalid="ignore"):
        t_in = np.where(dz < -1e-9, (C[2] - hi) / -dz, np.where(C[2] <= hi, 0.0, np.inf))
        t_out = np.where(dz < -1e-9, (C[2] - lo) / -dz, np.inf)
    t0 = np.maximum(t_in, rng_lim[0])
    t1 = np.minimum(t_out, rng_lim[1])
    res = np.zeros(n)
    act = np.nonzero(t0 < t1)[0]
    tc = t0[act]
    prev = np.full(len(act), np.nan)                          # nan = first sample of this ray
    while len(act):
        P = C[None, :] + tc[:, None] * D[act]
        below = P[:, 2] <= scene.height(P[:, 0], P[:, 1])
        hit = below & np.isfinite(prev)                        # below at the first sample = surface nearer than rng_min: no return
        if hit.any():
            a, b = prev[hit], tc[hit]
            Db = D[act[hit]]
            for _ in range(32):                                # bisection: exact crossing (planes, vertical faces)
                m = 0.5 * (a + b)
                Pm = C[None, :] + m[:, None] * Db
                bm = Pm[:, 2] <= scene.height(Pm[:, 0], Pm[:, 1])
                b = np.where(bm, m, b)
                a = np.where(bm, a, m)
            res[act[hit]] = b
        go = (~below) & (tc < t1[act])
        act, prev = act[go], tc[go]
        tc = np.minimum(prev + dt, t1[act])
    return res


def demo_scene():
    """Ramp + step + box + hole in front of a robot at the origin facing +x (used by tools/terrain_debug_png.py and tests)."""
    s = Scene()
    s.ramp(1.0, 2.0, -1.6, -0.5, 10.0)          # 10 deg ramp up to a 0.176 m plateau, right side
    s.box(1.2, 1.5, -0.1, 0.2, 0.15)             # 15 cm box ahead
    s.box(2.2, 3.5, 0.6, 1.6, 0.08)              # 8 cm step (platform), left
    s.disc(2.0, 0.0, 0.25, -0.20)                # 20 cm deep hole
    return s

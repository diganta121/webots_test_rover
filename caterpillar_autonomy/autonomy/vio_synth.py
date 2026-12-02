"""Synthetic RGB-D renderer + trajectories for testing the RGB-D VIO (autonomy/vio.py). Tests and tools only, never the rover.

The scene: a sand-like noise-textured ground (flat, optionally a ramp starting at x0 with a slope angle), a few textured boxes,
a dark featureless sky. A pinhole camera (optical frame: x right, y down, z forward) at the rover mount renders, per pixel,
  gray   uint8   texture * shade + Gaussian noise (mip-mapped texture: far ground blurs instead of aliasing / shimmering)
  depth  float32 metres along the optical axis (z), 0 = invalid (outside [min_m, max_m]); optional D435-like noise
         sigma = 0.001 z^2 + 0.002
pixel-registered (same size), like the RealSense IR1 + depth pair.

Trajectories are planar (x, y, yaw) segments of constant (v, w); the terrain sets z and pitch from a front and a rear
contact point (wheelbase), so driving onto the ramp pitches the rover the way a real one would. Gyro samples (200 Hz) are
the exact camera angular velocity in the CAMERA frame (+ optional noise / bias).

    python -m autonomy.vio_synth            # prints the drift table of the standard sequences (same as tests/test_vio.py)

Frames: world = x right / forward of the start, y left, z up; robot x fwd, y left, z up; camera optical x right, y down, z fwd.
"""
from __future__ import annotations

import math
import time

import cv2
import numpy as np

_TEX_CACHE = {}


def rot_x(a):
    c, s = math.cos(a), math.sin(a)
    return np.array([[1, 0, 0], [0, c, -s], [0, s, c]], float)


def rot_y(a):
    c, s = math.cos(a), math.sin(a)
    return np.array([[c, 0, s], [0, 1, 0], [-s, 0, c]], float)


def rot_z(a):
    c, s = math.cos(a), math.sin(a)
    return np.array([[c, -s, 0], [s, c, 0], [0, 0, 1]], float)


def pose_mat(R, p):
    T = np.eye(4)
    T[:3, :3], T[:3, 3] = R, p
    return T


def robot_pose(x, y, z, roll, pitch, yaw):
    """4x4 pose of the robot in the world (ZYX: yaw, then pitch about +y (+ = nose DOWN), then roll about +x)."""
    return pose_mat(rot_z(yaw) @ rot_y(pitch) @ rot_x(roll), (x, y, z))


def sand_texture(seed=0, n=2048):
    """Periodic sand-like noise (n x n cells): fine grain + medium patches + large brightness waves. float32, mean 128."""
    key = (seed, n)
    if key in _TEX_CACHE:
        return _TEX_CACHE[key]
    rs = np.random.default_rng(seed)
    f = np.fft.fftfreq(n)
    r2 = f[None, :] ** 2 + f[:, None] ** 2
    out = np.zeros((n, n))
    for sigma, w in ((0.8, 1.0), (4.0, 0.8), (25.0, 0.5)):
        g = np.exp(-2 * (math.pi * sigma) ** 2 * r2)                  # periodic Gaussian blur (FFT): the tile wraps seamlessly
        b = np.real(np.fft.ifft2(np.fft.fft2(rs.standard_normal((n, n))) * g))
        out += w * b / (b.std() + 1e-12)
    out = 128.0 + 34.0 * out / out.std()
    tex = np.clip(out, 5, 250).astype(np.float32)
    pyr = [tex]
    while pyr[-1].shape[0] > 8:
        pyr.append(cv2.pyrDown(pyr[-1]))
    _TEX_CACHE[key] = pyr
    return pyr


def _bilinear(img, gx, gy):
    n0, n1 = img.shape
    x0, y0 = np.floor(gx), np.floor(gy)
    fx, fy = (gx - x0).astype(np.float32), (gy - y0).astype(np.float32)
    x0 = x0.astype(np.int64) % n1
    y0 = y0.astype(np.int64) % n0
    x1, y1 = (x0 + 1) % n1, (y0 + 1) % n0
    a = img[y0, x0] * (1 - fx) + img[y0, x1] * fx
    b = img[y1, x0] * (1 - fx) + img[y1, x1] * fx
    return a * (1 - fy) + b * fy


def sample_texture(pyr, a, b, footprint, cell):
    """Trilinear (mip-mapped) sample of the periodic texture at world coordinates (a, b) [m] for a pixel footprint [m]."""
    lev = np.clip(np.log2(np.maximum(footprint, 1e-9) / cell), 0, len(pyr) - 1.001)
    out = np.empty(a.shape, np.float32)
    l0 = np.floor(lev).astype(int)
    fr = (lev - l0).astype(np.float32)
    for k in np.unique(l0):
        m = l0 == k
        s0 = cell * 2 ** k
        s1 = s0 * 2
        v0 = _bilinear(pyr[k], a[m] / s0 - 0.5, b[m] / s0 - 0.5)
        v1 = _bilinear(pyr[k + 1], a[m] / s1 - 0.5, b[m] / s1 - 0.5)
        out[m] = v0 * (1 - fr[m]) + v1 * fr[m]
    return out


class Scene:
    """Ground (flat + optional ramp) and boxes. boxes: list of (x0, x1, y0, y1, z0, z1) in world metres."""

    def __init__(self, seed=0, boxes=None, ramp=None, cell=0.004, sky=40.0, min_m=0.28, max_m=8.0):
        self.pyr = sand_texture(seed)
        self.cell, self.sky, self.min_m, self.max_m = cell, sky, min_m, max_m
        self.boxes = list(boxes) if boxes is not None else []
        self.planes = [(np.array([0.0, 0.0, 1.0]), 0.0, 1.0)]           # (normal up, offset c: n.X = c, shade)
        self.ramp = ramp
        if ramp is not None:                                            # (x0, slope_deg): z = (x - x0) tan(a) for x > x0
            x0, a = ramp[0], math.radians(ramp[1])
            self.planes.append((np.array([-math.sin(a), 0.0, math.cos(a)]), -x0 * math.sin(a), 0.93))

    def ground_z(self, x):
        z = 0.0
        if self.ramp is not None:
            z = max(0.0, (x - self.ramp[0]) * math.tan(math.radians(self.ramp[1])))
        return z

    def render_clean(self, T_wc, intr):
        """Noise-free render: gray float32 (H, W), depth float64 metres along the optical axis (0 = no surface)."""
        w, h, fx, fy, cx, cy = intr
        w, h = int(w), int(h)
        u, v = np.meshgrid(np.arange(w, dtype=np.float64), np.arange(h, dtype=np.float64))
        dc = np.stack([(u - cx) / fx, (v - cy) / fy, np.ones_like(u)], -1).reshape(-1, 3)
        R, o = T_wc[:3, :3], T_wc[:3, 3]
        d = dc @ R.T                                                    # world ray directions; parameter t = optical depth
        n = len(d)
        tbest = np.full(n, np.inf)
        shade = np.ones(n, np.float32)
        cosi = np.ones(n)
        dn = np.linalg.norm(d, axis=1)
        # ground: the region above is the intersection of the half-spaces above each plane -> the ray leaves at the FIRST crossing
        for nrm, c, sh in self.planes:
            nd = d @ nrm
            t = np.where(nd < -1e-9, (c - o @ nrm) / np.where(nd < -1e-9, nd, -1.0), np.inf)
            t = np.where(t > 0, t, np.inf)
            m = t < tbest
            tbest[m] = t[m]
            shade[m] = sh
            cosi[m] = -nd[m] / dn[m]
        X = o + d * np.where(np.isfinite(tbest), tbest, 0.0)[:, None]
        ta, tb = X[:, 0].copy(), X[:, 1].copy()
        Rcw, pix_all = R.T, None
        for bi, (x0, x1, y0, y1, z0, z1) in enumerate(self.boxes):
            corners = np.array([[a, b, c] for a in (x0, x1) for b in (y0, y1) for c in (z0, z1)])
            Pc = (corners - o) @ Rcw.T                                # box corners in the camera frame: cull to their image bbox
            if (Pc[:, 2] <= 0.02).all():
                continue
            # frustum cull (each side plane is a half-space through the optical centre: all corners outside one = invisible)
            if ((fx * Pc[:, 0] + cx * Pc[:, 2] < 0).all() or (fx * Pc[:, 0] + (cx - w) * Pc[:, 2] > 0).all()
                    or (fy * Pc[:, 1] + cy * Pc[:, 2] < 0).all() or (fy * Pc[:, 1] + (cy - h) * Pc[:, 2] > 0).all()):
                continue
            if (Pc[:, 2] > 0.02).all():
                pu, pv = fx * Pc[:, 0] / Pc[:, 2] + cx, fy * Pc[:, 1] / Pc[:, 2] + cy
                u0, u1 = max(int(math.floor(pu.min())), 0), min(int(math.ceil(pu.max())), w - 1)
                v0, v1 = max(int(math.floor(pv.min())), 0), min(int(math.ceil(pv.max())), h - 1)
                if u0 > u1 or v0 > v1:
                    continue
                idx = (np.arange(v0, v1 + 1)[:, None] * w + np.arange(u0, u1 + 1)[None, :]).ravel()
            else:
                if pix_all is None:
                    pix_all = np.arange(n)
                idx = pix_all
            dd = d[idx]
            lo, hi = np.array([x0, y0, z0]), np.array([x1, y1, z1])
            with np.errstate(divide="ignore", invalid="ignore"):
                inv = 1.0 / dd
                t0, t1 = (lo - o) * inv, (hi - o) * inv
                tmin_a = np.nan_to_num(np.minimum(t0, t1), nan=-np.inf)
                tmax_a = np.nan_to_num(np.maximum(t0, t1), nan=np.inf)
            axis = np.argmax(tmin_a, axis=1)
            tmin, tmax = tmin_a.max(axis=1), tmax_a.min(axis=1)
            hit = (tmax >= tmin) & (tmin > 1e-6) & (tmin < tbest[idx])
            if not hit.any():
                continue
            hi_idx = idx[hit]
            tbest[hi_idx] = tmin[hit]
            P = o + dd[hit] * tmin[hit][:, None]
            ax = axis[hit]
            # in-face texture coordinates (offset per box so boxes do not continue the ground pattern)
            ta[hi_idx] = np.where(ax == 0, P[:, 1], P[:, 0]) + 3.7 * (bi + 1)
            tb[hi_idx] = np.where(ax == 2, P[:, 1], P[:, 2]) + 5.3 * (bi + 1)
            shade[hi_idx] = np.array([0.72, 0.86, 1.05], np.float32)[ax]
            cosi[hi_idx] = np.abs(dd[hit][np.arange(len(ax)), ax]) / np.linalg.norm(dd[hit], axis=1)
        ok = np.isfinite(tbest)
        gray = np.full(n, self.sky, np.float32)
        if ok.any():
            rng_m = tbest[ok] * np.linalg.norm(dc[ok], axis=1)
            foot = rng_m / fx / np.sqrt(np.maximum(cosi[ok], 0.05))      # pixel footprint on the surface (geometric mean of both axes)
            gray[ok] = sample_texture(self.pyr, ta[ok], tb[ok], foot, self.cell) * shade[ok]
        return gray.reshape(h, w), np.where(ok, tbest, 0.0).reshape(h, w)

    def add_noise(self, gray, depth, noise=1.5, depth_noise=False, rng=None):
        """Sensor noise on a clean render: gray + N(0, noise) -> uint8; depth + N(0, 0.001 z^2 + 0.002) (D435-like), range cut."""
        rng = rng if rng is not None else np.random.default_rng(0)
        g = gray + rng.normal(0.0, noise, gray.shape).astype(np.float32) if noise > 0 else gray
        ok = depth > 0
        if depth_noise:
            depth = np.where(ok, depth + rng.normal(0.0, 1.0, depth.shape) * (0.001 * depth ** 2 + 0.002), 0.0)
        depth = np.where((depth >= self.min_m) & (depth <= self.max_m), depth, 0.0)
        return np.clip(g, 0, 255).astype(np.uint8), depth.astype(np.float32)

    def render(self, T_wc, intr, noise=1.5, depth_noise=False, rng=None):
        """gray uint8 (H, W), depth float32 metres (0 = invalid). T_wc = 4x4 pose of the optical frame in the world."""
        g, d = self.render_clean(T_wc, intr)
        return self.add_noise(g, d, noise, depth_noise, rng)


# ---------------------------------------------------------------------------- camera mount / intrinsics

from .vio import mount_matrix  # noqa: E402  (one definition of the mount: the VIO and the renderer must agree)


def d435_intr(width=424, height=240, hfov_deg=87.0):
    fx = (width / 2.0) / math.tan(math.radians(hfov_deg) / 2.0)
    return (width, height, fx, fx, width / 2.0 - 0.5, height / 2.0 - 0.5)


# ---------------------------------------------------------------------------- trajectories

class Trajectory:
    """Planar segments [(v m/s, w rad/s, duration s), ...] from (x0, y0, yaw0); z / pitch / roll from the scene terrain
    under a front and a rear contact point (wheelbase)."""

    def __init__(self, segments, start=(0.0, 0.0, 0.0), scene=None, wheelbase=0.6):
        self.segs, self.scene, self.wb = list(segments), scene, wheelbase
        self.knots = []                                   # (t0, x, y, yaw, v, w, dur)
        t, x, y, th = 0.0, float(start[0]), float(start[1]), float(start[2])
        for v, w, dur in self.segs:
            self.knots.append((t, x, y, th, v, w, dur))
            x, y, th = self._adv(x, y, th, v, w, dur)
            t += dur
        self.duration = t
        self.length = sum(abs(v) * dur for v, w, dur in self.segs)
        self.turn = sum(abs(w) * dur for v, w, dur in self.segs)

    @staticmethod
    def _adv(x, y, th, v, w, dt):
        if abs(w) < 1e-12:
            return x + v * dt * math.cos(th), y + v * dt * math.sin(th), th
        th2 = th + w * dt
        return x + v / w * (math.sin(th2) - math.sin(th)), y - v / w * (math.cos(th2) - math.cos(th)), th2

    def planar(self, t):
        t = min(max(t, 0.0), self.duration)
        for t0, x, y, th, v, w, dur in reversed(self.knots):
            if t >= t0 or t0 == 0.0:
                return self._adv(x, y, th, v, w, min(t - t0, dur))
        return self.knots[0][1:4]

    def pose(self, t):
        x, y, th = self.planar(t)
        z, pitch = 0.0, 0.0
        if self.scene is not None and self.scene.ramp is not None:
            c, s = math.cos(th), math.sin(th)
            zf = self.scene.ground_z(x + c * self.wb / 2)
            zr = self.scene.ground_z(x - c * self.wb / 2)
            z = (zf + zr) / 2
            pitch = -math.atan2(zf - zr, self.wb)       # nose UP on an uphill = negative rotation about +y
        return robot_pose(x, y, z, 0.0, pitch, th)


def gyro_samples(traj, M, t0, t1, rate=200.0, noise_dps=0.0, bias_dps=(0.0, 0.0, 0.0), rng=None, phase=0.0):
    """Camera-frame angular velocity samples [(t, wx, wy, wz) rad/s] at `rate` Hz in [t0, t1]."""
    rng = rng if rng is not None else np.random.default_rng(1)
    h = 1e-4
    out = []
    k0 = math.ceil((t0 - phase) * rate - 1e-9)
    k1 = math.floor((t1 - phase) * rate + 1e-9)
    b = np.radians(np.asarray(bias_dps, float))
    for k in range(k0, k1 + 1):
        t = phase + k / rate
        Ra = (traj.pose(t - h) @ M)[:3, :3]
        Rb = (traj.pose(t + h) @ M)[:3, :3]
        rv, _ = cv2.Rodrigues(Ra.T @ Rb)
        wv = rv.ravel() / (2 * h) + b
        if noise_dps > 0:
            wv = wv + np.radians(noise_dps) * rng.standard_normal(3)
        out.append((t, float(wv[0]), float(wv[1]), float(wv[2])))
    return out


# ---------------------------------------------------------------------------- standard scenes / sequences

def default_boxes():
    return [(2.0, 2.4, 1.0, 1.4, 0.0, 0.35), (3.5, 3.8, -1.3, -0.9, 0.0, 0.25), (6.0, 6.5, 0.6, 1.1, 0.0, 0.4),
            (1.0, 1.3, -1.6, -1.2, 0.0, 0.3), (-1.0, -0.6, 1.2, 1.6, 0.0, 0.3), (-1.2, -0.8, -1.4, -1.0, 0.0, 0.3)]


SEQUENCES = {
    # name: (segments, start, ramp)
    "straight5": ([(0.25, 0.0, 20.0)], (0.0, 0.0, 0.0), None),
    "pivot360": ([(0.0, math.radians(30.0), 12.0)], (0.0, 0.0, 0.0), None),
    "arc": ([(0.2, 0.2 / 2.0, 0.5 * math.pi * 2.0 / 0.2)], (0.0, 0.0, 0.0), None),   # r = 2 m, 90 deg
    "slope10": ([(0.2, 0.0, 20.0)], (0.0, 0.0, 0.0), (1.2, 10.0)),
    "static60": ([(0.0, 0.0, 60.0)], (0.0, 0.0, 0.0), None),
}


def make_sequence(name, seed=0):
    segs, start, ramp = SEQUENCES[name]
    scene = Scene(seed=seed, boxes=default_boxes(), ramp=ramp)
    return scene, Trajectory(segs, start, scene)


def yaw_of(R):
    return math.atan2(R[1, 0], R[0, 0])


def run_variants(scene, traj, intr, variants, fps=30.0, depth_noise=True, noise=1.5, gyro_noise_dps=0.01,
                 gyro_bias_dps=(0.0, 0.0, 0.0), render_dcfg=None, max_frames=None, seed=0, keep=False, frames=None):
    """Render traj ONCE per frame and run every variant on it. variants: {name: dict(vio=RgbdVio, gyro=bool,
    depth_mask=None | f(depth) -> depth)}. render_dcfg = the TRUE camera mount (default: the first vio's cfg["depth"]).
    frames: optional pre-rendered list of (gray, depth) (timing runs). Each variant integrates its robot-frame steps from the
    true start pose. Returns {name: dict(pos_err, yaw_err_deg, length, turn_deg, drift_pct, yaw_per10m, fail, modes, ms, ...)}."""
    from .vio import integrate_gyro
    rng = np.random.default_rng(seed)
    first = next(iter(variants.values()))["vio"]
    M_true = mount_matrix(render_dcfg or first.cfg.get("depth", {}))
    n = int(round(traj.duration * fps)) + 1
    if max_frames:
        n = min(n, max_frames)
    if frames is not None:
        n = min(n, len(frames))
    st = {k: dict(T=traj.pose(0.0).copy(), fail=0, modes={}, ms=[], track=[]) for k in variants}
    t_prev, last_pose, clean = None, None, None
    for k in range(n):
        t = k / fps
        T_wc = traj.pose(t) @ M_true
        if frames is not None:
            gray, depth = frames[k]
        else:
            if last_pose is None or not np.allclose(T_wc, last_pose, atol=1e-12):
                clean = scene.render_clean(T_wc, intr)          # a parked camera: render once, fresh noise every frame
                last_pose = T_wc
            gray, depth = scene.add_noise(clean[0], clean[1], noise, depth_noise, rng)
        gR = None
        if t_prev is not None and any(v.get("gyro", True) for v in variants.values()):
            gR = integrate_gyro(gyro_samples(traj, M_true, t_prev - 0.01, t + 0.01, noise_dps=gyro_noise_dps,
                                             bias_dps=gyro_bias_dps, rng=rng), t_prev, t)
        for name, var in variants.items():
            s = st[name]
            d = var["depth_mask"](depth) if var.get("depth_mask") else depth
            r = var["vio"].update(gray, d, intr, t, gR if var.get("gyro", True) else None)
            if t_prev is not None:
                s["ms"].append(r["ms"])
                s["modes"][r["mode"]] = s["modes"].get(r["mode"], 0) + 1
                if r["ok"]:
                    s["T"] = s["T"] @ r["T_robot"]
                else:
                    s["fail"] += 1
            if keep:
                s["track"].append((t, s["T"].copy(), traj.pose(t)))
        t_prev = t
    T_true = traj.pose((n - 1) / fps)
    frac = min(1.0, (n - 1) / fps / max(traj.duration, 1e-9))
    L = traj.length * frac
    out = {}
    for name, s in st.items():
        T_est = s["T"]
        pos_err = float(np.linalg.norm(T_est[:3, 3] - T_true[:3, 3]))
        dy = yaw_of(T_est) - yaw_of(T_true)
        yaw_err = math.degrees(math.atan2(math.sin(dy), math.cos(dy)))
        out[name] = dict(pos_err=pos_err, yaw_err_deg=yaw_err, length=L, turn_deg=math.degrees(traj.turn) * frac,
                         drift_pct=100.0 * pos_err / L if L > 0.01 else None,
                         yaw_per10m=abs(yaw_err) * 10.0 / L if L > 0.5 else None, fail=s["fail"], modes=s["modes"], ms=s["ms"],
                         frames=n, est=T_est, truth=T_true, track=s["track"])
    return out


def run_sequence(vio, scene, traj, dcfg, intr, use_gyro=True, depth_mask=None, **kw):
    """One variant (see run_variants); dcfg = the TRUE mount used for rendering."""
    kw.setdefault("render_dcfg", dcfg)
    return run_variants(scene, traj, intr, {"v": dict(vio=vio, gyro=use_gyro, depth_mask=depth_mask)}, **kw)["v"]


def default_dcfg():
    return dict(x_m=0.5, y_m=0.0, z_m=0.37, pitch_deg=20.0, roll_deg=0.0, yaw_deg=0.0)


def table(width=424, height=240, names=None, max_width=None):
    """The drift table of the standard sequences, with and without the gyro prior (prints and returns rows)."""
    from .vio import RgbdVio
    dcfg = default_dcfg()
    intr = d435_intr(width, height)
    vc = {} if max_width is None else {"max_width": max_width}
    rows = []
    for name in names or list(SEQUENCES):
        scene, traj = make_sequence(name)
        t0 = time.perf_counter()
        res = run_variants(scene, traj, intr, {g: dict(vio=RgbdVio({"depth": dcfg, "vio": vc}), gyro=g) for g in (True, False)})
        wall = time.perf_counter() - t0
        for g, r in res.items():
            ms = np.array(r["ms"]) if r["ms"] else np.zeros(1)
            row = dict(seq=name, res=f"{width}x{height}", gyro=g, length_m=round(r["length"], 2), turn_deg=round(r["turn_deg"], 1),
                       pos_err_cm=round(100 * r["pos_err"], 2), drift_pct=None if r["drift_pct"] is None else round(r["drift_pct"], 3),
                       yaw_err_deg=round(r["yaw_err_deg"], 3), yaw_per10m=None if r["yaw_per10m"] is None else round(r["yaw_per10m"], 3),
                       fail=r["fail"], modes=r["modes"], p50_ms=round(float(np.percentile(ms, 50)), 2),
                       p95_ms=round(float(np.percentile(ms, 95)), 2), wall_s=round(wall, 1))
            rows.append(row)
            print(row, flush=True)
    return rows


if __name__ == "__main__":
    import argparse
    ap = argparse.ArgumentParser()
    ap.add_argument("--width", type=int, default=424)
    ap.add_argument("--height", type=int, default=240)
    ap.add_argument("--seq", nargs="*")
    ap.add_argument("--max-width", type=int)
    a = ap.parse_args()
    table(a.width, a.height, a.seq, a.max_width)

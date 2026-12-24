"""Depth image -> point cloud in the ROBOT frame (x forward, y left, z up), gravity alignment, attitude source choice.

Camera mount (PLAN_v7 section 2): `x_m, y_m, z_m` (camera optical centre in the robot frame, z = height above the ground contact
plane), `pitch_deg` (+ = DOWN), `roll_deg` (+ = left side up, about the robot x axis), `yaw_deg` (CCW +). The rotation optical ->
robot is  R = Rz(yaw) * Ry(pitch_down) * Rx(roll) * R0  with R0 the level forward-looking camera (optical z -> robot x, optical
x (right) -> robot -y, optical y (down) -> robot -z). With roll = yaw = 0 this is exactly the math of depth.DepthProcessor.

Robot attitude (roll, pitch) uses the convention of imu.ImuMount.attitude: pitch = asin(forward_z) (> 0 nose up), roll =
asin(left_z) (> 0 left side up). align_gravity rotates the cloud about the robot origin (the ground contact point) into the
LEVEL robot frame: x = the horizontal projection of the robot's forward axis, z = gravity up.

Everything is vectorised numpy (no open3d). Ray tables are cached per (image size, stride, intrinsics, mount).
"""
from __future__ import annotations

import math
from dataclasses import dataclass, field
from typing import NamedTuple, Optional, Tuple

import numpy as np


@dataclass
class Cloud:
    pts: np.ndarray                 # float32 (N, 3) robot frame, z up; gravity-aligned when aligned=True
    rng: np.ndarray                 # float32 (N,) z-depth along the optical axis (m): what the D435 noise model uses
    t: float = 0.0                  # capture time
    src: str = "depth"
    aligned: bool = False
    att_src: str = "none"           # realsense | bno055 | plane | static | none
    origin: np.ndarray = field(default_factory=lambda: np.zeros(3, np.float32))   # camera centre in the same frame as pts
    att: Tuple[float, float] = (0.0, 0.0)      # (roll, pitch) used by align_gravity (rad)
    n_valid: int = 0                # valid pixels before the voxel filter
    valid_frac: float = 0.0         # valid fraction of the (strided) image
    _err: Optional[tuple] = field(default=None, repr=False, compare=False)      # height_error(): (key, answer)

    _cols: Optional[np.ndarray] = field(default=None, repr=False, compare=False)

    def columns(self):
        """x, y, z as three contiguous arrays (long clouds: twice as fast to work with as the columns of `pts`)."""
        if self._cols is None:
            self._cols = np.ascontiguousarray(self.pts.T)
        return self._cols

    def height_error(self, a: float, b: float, att: float):
        """(horizontal distance of each point from the camera, height noise = height_sigma(a, b) + att * that distance). The local and the global map
        ask for the same cloud: computed once."""
        if self._err is None or self._err[0] != (a, b, att):
            x, y, _ = self.columns()
            hd = np.hypot(x - self.origin[0], y - self.origin[1])
            self._err = ((a, b, att), hd, (height_sigma(self, a, b) + att * hd).astype(np.float64))
        return self._err[1], self._err[2]


# ----------------------------------------------------------------------------- rotations
def rot_x(a):
    c, s = math.cos(a), math.sin(a)
    return np.array([[1, 0, 0], [0, c, -s], [0, s, c]], float)


def rot_y(a):
    c, s = math.cos(a), math.sin(a)
    return np.array([[c, 0, s], [0, 1, 0], [-s, 0, c]], float)


def rot_z(a):
    c, s = math.cos(a), math.sin(a)
    return np.array([[c, -s, 0], [s, c, 0], [0, 0, 1]], float)


R0 = np.array([[0.0, 0.0, 1.0], [-1.0, 0.0, 0.0], [0.0, -1.0, 0.0]])     # optical (x right, y down, z fwd) -> robot (level camera)


def _m(mount, k, default=0.0):
    try:
        v = mount.get(k, default)
    except AttributeError:
        v = getattr(mount, k, default)
    return float(default if v is None else v)


def mount_rotation(mount) -> np.ndarray:
    """3x3 rotation optical frame -> robot frame for a mount dict (pitch_deg + down, roll_deg, yaw_deg)."""
    return (rot_z(math.radians(_m(mount, "yaw_deg"))) @ rot_y(math.radians(_m(mount, "pitch_deg")))
            @ rot_x(math.radians(_m(mount, "roll_deg"))) @ R0)


def mount_translation(mount) -> np.ndarray:
    return np.array([_m(mount, "x_m"), _m(mount, "y_m"), _m(mount, "z_m")], float)


def level_rotation(roll, pitch) -> np.ndarray:
    """Robot frame -> level robot frame for an attitude in the ImuMount convention (asin of forward_z / left_z)."""
    u = up_from_attitude(roll, pitch)
    p = math.atan2(u[0], math.hypot(u[1], u[2]))
    r = math.atan2(u[1], u[2])
    return rot_y(-p) @ rot_x(r)


def up_from_attitude(roll, pitch) -> np.ndarray:
    """World 'up' expressed in the robot frame for ImuMount roll / pitch (sin of each = the z of the forward / left axis)."""
    sp, sr = math.sin(pitch), math.sin(roll)
    return np.array([sp, sr, math.sqrt(max(1.0 - sp * sp - sr * sr, 1e-9))])


def attitude_from_up(u) -> Tuple[float, float]:
    """(roll, pitch) in the ImuMount convention from the world up vector expressed in the robot frame."""
    u = np.asarray(u, float)
    u = u / max(np.linalg.norm(u), 1e-12)
    return math.asin(max(-1.0, min(1.0, u[1]))), math.asin(max(-1.0, min(1.0, u[0])))


# ----------------------------------------------------------------------------- cloud
_RAY_CACHE = {}


def _rays(h, w, s, fx, fy, cx, cy, R):
    """Robot-frame direction of each strided pixel per unit z-depth: p = ray * z + t. Cached (the mount changes rarely)."""
    key = (h, w, s, round(fx, 4), round(fy, 4), round(cx, 4), round(cy, 4), tuple(np.round(R, 9).ravel()))
    r = _RAY_CACHE.get(key)
    if r is None:
        u = np.arange(0, w, s, dtype=np.float64)
        v = np.arange(0, h, s, dtype=np.float64)
        xn = ((u - cx) / fx)[None, :].repeat(len(v), 0)
        yn = ((v - cy) / fy)[:, None].repeat(len(u), 1)
        r = [(R[i, 0] * xn + R[i, 1] * yn + R[i, 2]).astype(np.float32) for i in range(3)]
        if len(_RAY_CACHE) > 16:
            _RAY_CACHE.clear()
        _RAY_CACHE[key] = r
    return r


_VOX_TAB = None
_VOX_BITS = 20


def voxel_downsample(pts, rng, voxel_m):
    """Centroid per voxel, O(N) (hash table with key check: a hash collision keeps both points, never merges two voxels).
    Returns (pts, rng) float32."""
    global _VOX_TAB
    n = len(pts)
    if voxel_m <= 0 or n == 0:
        return pts, rng
    q = np.floor(pts / voxel_m).astype(np.int64)
    key = ((q[:, 0] + (1 << 15)) << 34) | ((q[:, 1] + (1 << 15)) << 17) | (q[:, 2] + (1 << 15))     # +-32k voxels per axis
    hsh = ((key * np.int64(-7046029254386353131)) >> np.int64(64 - _VOX_BITS)) & ((1 << _VOX_BITS) - 1)
    if _VOX_TAB is None:
        _VOX_TAB = np.zeros(1 << _VOX_BITS, np.int64)
    idx = np.arange(n, dtype=np.int64)
    _VOX_TAB[hsh] = idx                                  # last writer wins; every slot read below was written in this call
    w = _VOX_TAB[hsh]
    rep = np.where(key[w] == key, w, idx)                # same voxel -> the winner; a collision loser stays its own voxel
    is_rep = rep == idx
    pos = np.cumsum(is_rep) - 1
    inv = pos[rep]
    m = int(is_rep.sum())
    cnt = np.bincount(inv, minlength=m).astype(np.float64)
    out = np.empty((m, 3), np.float32)
    for k in range(3):
        out[:, k] = np.bincount(inv, weights=pts[:, k], minlength=m) / cnt
    r = (np.bincount(inv, weights=rng, minlength=m) / cnt).astype(np.float32)
    return out, r


def depth_to_cloud(fr, mount, voxel_m: float = 0.0, rng_lim: tuple = (0.3, 6.0), stride: int = 1, src: str = "depth",
                   depth_scale: float = 0.001) -> Cloud:
    """DepthFrame (z-depth image, float metres or uint16 * depth_scale) -> Cloud in the robot frame (not gravity-aligned).
    rng_lim = (min, max) z-depth (m); stride = pixel step; voxel_m > 0 = centroid voxel filter."""
    s = max(int(stride), 1)
    d = fr.depth[::s, ::s]
    if d.dtype.kind in "ui":
        d = d.astype(np.float32) * np.float32(depth_scale)
    elif d.dtype != np.float32:
        d = d.astype(np.float32)
    H, W = fr.depth.shape[:2]
    R = mount_rotation(mount)
    t = mount_translation(mount).astype(np.float32)
    rx, ry, rz = _rays(H, W, s, fr.fx, fr.fy, fr.cx, fr.cy, R)
    with np.errstate(invalid="ignore"):
        ok = (d > rng_lim[0]) & (d < rng_lim[1])          # nan compares False
    at = np.flatnonzero(ok)                                # one index list instead of the same mask searched four times
    z = d.ravel()[at]
    pts = np.empty((len(z), 3), np.float32)
    for k, ray in enumerate((rx, ry, rz)):
        pts[:, k] = ray.ravel()[at] * z + t[k]
    n_valid = len(z)
    if voxel_m and voxel_m > 0:
        pts, z = voxel_downsample(pts, z, float(voxel_m))
    return Cloud(pts=pts, rng=z, t=float(getattr(fr, "t", 0.0)), src=src, aligned=False, att_src="none", origin=t.copy(),
                 n_valid=n_valid, valid_frac=n_valid / max(d.size, 1))


def no_return_endpoints(fr, mount, roll: float, pitch: float, range_m: float, stride: int = 8, depth_scale: float = 0.001) -> np.ndarray:
    """Gravity-aligned robot-frame endpoints at z-depth `range_m` of the pixels that gave NO depth up to range_m: invalid (0 / nan) or at /
    beyond the range, every `stride` pixels. Such a pixel saw free space up to range_m (the STVL clears along it and marks nothing).
    Pixels closer than the range with a valid depth are cloud points, not here. Returns float32 (N, 3); (roll, pitch) = the cloud's attitude."""
    s = max(int(stride), 1)
    d = fr.depth[::s, ::s]
    if d.dtype.kind in "ui":
        d = d.astype(np.float32) * np.float32(depth_scale)
    elif d.dtype != np.float32:
        d = d.astype(np.float32)
    with np.errstate(invalid="ignore"):
        free = ~(d > 0.0) | (d >= float(range_m))              # nan and 0 compare False: invalid
    if not free.any():
        return np.zeros((0, 3), np.float32)
    H, W = fr.depth.shape[:2]
    R = mount_rotation(mount)
    t = mount_translation(mount).astype(np.float32)
    rx, ry, rz = _rays(H, W, s, fr.fx, fr.fy, fr.cx, fr.cy, R)
    z = float(range_m)
    pts = np.empty((int(free.sum()), 3), np.float32)
    pts[:, 0] = rx[free] * z + t[0]
    pts[:, 1] = ry[free] * z + t[1]
    pts[:, 2] = rz[free] * z + t[2]
    L = level_rotation(roll, pitch).astype(np.float32)
    return np.ascontiguousarray(pts @ L.T, dtype=np.float32)


def align_gravity(c: Cloud, roll: float, pitch: float, src: str) -> Cloud:
    """Rotate a robot-frame cloud about the robot origin into the level robot frame (z = gravity up). roll / pitch = robot
    attitude (ImuMount convention, rad). Returns a new Cloud (aligned=True, att_src=src)."""
    if c.aligned:
        raise ValueError("cloud is already gravity-aligned")
    L = level_rotation(roll, pitch).astype(np.float32)
    pts = c.pts @ L.T if len(c.pts) else c.pts
    return Cloud(pts=np.ascontiguousarray(pts, dtype=np.float32), rng=c.rng, t=c.t, src=c.src, aligned=True, att_src=src,
                 origin=(L @ c.origin).astype(np.float32), att=(float(roll), float(pitch)), n_valid=c.n_valid,
                 valid_frac=c.valid_frac)


def height_sigma(c: Cloud, a: float, b: float, pts=None, rng=None) -> np.ndarray:
    """Height noise of each point (m). The D435 error is along the viewing ray (sigma_z = a + b z^2, z = depth): its vertical part
    is sigma_z * |u_z| (u = unit ray in a gravity-aligned cloud), so a floor point seen at a shallow angle is far better in height
    than in range, a vertical face (horizontal ray) hardly moves in height. Never below a."""
    P = c.pts if pts is None else pts
    r = c.rng if rng is None else rng
    if len(P) == 0:
        return np.zeros(0, np.float32)
    o = c.origin.astype(np.float32)
    X = c.columns() if pts is None else P.T
    dx, dy, dz = X[0] - o[0], X[1] - o[1], X[2] - o[2]
    uz = np.abs(dz) / np.maximum(np.sqrt(dx * dx + dy * dy + dz * dz), 1e-6)
    sz = np.float32(a) + np.float32(b) * r * r
    return np.maximum(sz * uz, np.float32(a)).astype(np.float32)


# ----------------------------------------------------------------------------- attitude sources
class Attitude(NamedTuple):
    roll: float                     # rad, ImuMount convention
    pitch: float
    src: str                        # realsense | bno055 | plane | static
    disagree_deg: float = 0.0       # largest roll / pitch difference between the chosen source and another available one
    other: str = ""                 # the source it disagrees with ("" = none / within the limit)
    all: Optional[dict] = None      # every available source: {name: (roll, pitch)}


def attitude_from_cam_gravity(g_cam, mount) -> Tuple[float, float]:
    """Unit gravity (DOWN) in the camera optical frame -> robot (roll, pitch) through the mount."""
    g_r = mount_rotation(mount) @ np.asarray(g_cam, float)
    return attitude_from_up(-g_r)


def fit_floor_plane(c: Cloud, x_rng=(0.4, 2.0), max_tilt_deg=20.0, thr=0.02, iters=40, seed=0):
    """RANSAC + SVD plane through the near floor of an UNALIGNED robot-frame cloud. Returns (roll, pitch, rms, n) or None.
    The plane gives the attitude relative to the TERRAIN (on a ramp it reads level): it is the third choice only."""
    p = c.pts
    if len(p) < 100:
        return None
    sel = (p[:, 0] > x_rng[0]) & (p[:, 0] < x_rng[1]) & (np.abs(p[:, 2]) < 0.1 + math.tan(math.radians(max_tilt_deg)) * p[:, 0])
    P = p[sel].astype(np.float64)
    if len(P) < 100:
        return None
    if len(P) > 4000:
        P = P[np.linspace(0, len(P) - 1, 4000).astype(int)]
    rs = np.random.default_rng(seed)
    best, best_in = None, 0
    for _ in range(iters):
        i = rs.choice(len(P), 3, replace=False)
        n = np.cross(P[i[1]] - P[i[0]], P[i[2]] - P[i[0]])
        nn = np.linalg.norm(n)
        if nn < 1e-9:
            continue
        n /= nn
        if n[2] < 0:
            n = -n
        if n[2] < math.cos(math.radians(max_tilt_deg)):
            continue
        inl = int((np.abs((P - P[i[0]]) @ n) < thr).sum())
        if inl > best_in:
            best, best_in = (n, P[i[0]]), inl
    if best is None or best_in < 80:
        return None
    n, p0 = best
    Q = P[np.abs((P - p0) @ n) < thr]
    cen = Q.mean(axis=0)
    n = np.linalg.eigh((Q - cen).T @ (Q - cen))[1][:, 0]
    if n[2] < 0:
        n = -n
    rms = float(np.sqrt(np.mean(((Q - cen) @ n) ** 2)))
    roll, pitch = attitude_from_up(n)
    return roll, pitch, rms, len(Q)


def attitude_for(frame, core=None, cloud: Optional[Cloud] = None, cfg=None, mount=None, tc=None) -> Attitude:
    """Robot roll / pitch for this frame. Order: RealSense IMU (frame.aux['cam_gravity'] through the mount) -> BNO055
    (core.imu.roll / .pitch, mount-corrected by ImuMount) -> RANSAC floor plane on the near rows of `cloud` -> static (0, 0).
    `disagree_deg` / `other`: the largest difference between the chosen source and the other IMU source (and the plane when it was
    computed); the caller logs it when > terrain.attitude.disagree_deg. tc = terrain_cfg(cfg) when the caller has it already."""
    from . import terrain_cfg
    tc = (tc if tc is not None else terrain_cfg(cfg))["attitude"]
    if mount is None:
        mount = (cfg or {}).get("depth", {}) if cfg is not None else {}
    t = float(getattr(frame, "t", 0.0) or 0.0)
    max_age = float(tc["max_age_s"])
    have = {}
    aux = getattr(frame, "aux", None) or {}
    g = aux.get("cam_gravity")
    if g is not None:
        try:
            tg, gx, gy, gz = g
            if abs(t - float(tg)) <= max_age and math.isfinite(gx + gy + gz) and (gx * gx + gy * gy + gz * gz) > 0.25:
                have["realsense"] = attitude_from_cam_gravity((gx, gy, gz), mount)
        except (TypeError, ValueError):
            pass
    imu = getattr(core, "imu", None) if core is not None else None
    if imu is not None and getattr(imu, "sample", None) is not None:
        fresh = getattr(imu, "fresh", None)
        ok = True
        if callable(fresh):
            try:
                ok = bool(fresh(t))
            except Exception:
                ok = True
        if ok:
            have["bno055"] = (float(imu.roll), float(imu.pitch))
    if tc.get("plane", True) and cloud is not None and not cloud.aligned and not have:
        f = fit_floor_plane(cloud, tuple(tc["plane_rng"]), float(tc["plane_max_deg"]))
        if f is not None:
            have["plane"] = (f[0], f[1])
    src = next((k for k in ("realsense", "bno055", "plane") if k in have), "static")
    roll, pitch = have.get(src, (0.0, 0.0))
    dmax, other = 0.0, ""
    for k, (r2, p2) in have.items():
        if k == src:
            continue
        d = math.degrees(max(abs(r2 - roll), abs(p2 - pitch)))
        if d > dmax:
            dmax, other = d, k
    if dmax <= float(tc["disagree_deg"]):
        other = ""
    return Attitude(float(roll), float(pitch), src, round(dmax, 2), other, have)


def cloud_for_frame(fr, cfg, frame=None, core=None):
    """Convenience for the core: depth frame -> aligned cloud with the configured stride / voxel / range and the best attitude.
    Returns (aligned Cloud, Attitude)."""
    from . import terrain_cfg
    tc = terrain_cfg(cfg)
    mount = cfg["depth"]
    c = depth_to_cloud(fr, mount, float(tc["voxel_m"]), (float(tc["min_range_m"]), float(tc["max_range_m"])), int(tc["stride"]))
    att = attitude_for(frame if frame is not None else fr, core, c, cfg, mount, tc)
    return align_gravity(c, att.roll, att.pitch, att.src), att

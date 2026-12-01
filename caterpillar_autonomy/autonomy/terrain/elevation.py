"""2.5D elevation map (world-fixed, arena sized) and the robot-centric LOCAL map (odometry frame) for the safety layer.

ElevationMap: cells like OccupancyGrid (origin = lidar.grid_origin, size = lidar.grid_size_m, res = terrain.res_m), row = y, col = x:
cell (ix, iy) covers [ox + ix res, ox + (ix+1) res) x [oy + iy res, ...). Layers (ny, nx):
    h      float32  fused height (m, world z; the start floor = 0)
    var    float32  its variance (m^2), inf where unseen
    n      float32  points that went into the cell (all time)
    hmin, hmax float32  lowest / highest frame measurement since the last replace
    last_t float64  time the cell was last measured (float64: monotonic seconds need the precision)
    seen   bool
Per frame and cell: the measurement is the inverse-variance mean of its points, or the TOP when the points spread more than
split_m + 3 sigma (a vertical edge: the cell holds a box face). sigma(point) = a + b z^2 (D435 noise) + att_sigma * horizontal
distance; the cell variance adds (pose_std * |slope|)^2 (a pose error on a slope is a height error).
Fusion: Kalman; a measurement above the gate (Mahalanobis) replaces at once (obstacle appeared / moved), one below the gate
replaces after `low_frames` consecutive frames (obstacle left; a single low reading is often a mixed pixel). Every `clear.every`
frames, rays that pass clearly BELOW a stored top lower it (ray clearing). `rev` is bumped on every change.

The robot's own ground height in the world (z0) is unknown with a 2D pose: it is found by matching each new frame against the map
(median of map - frame over the overlap), limited per frame; the first frame anchors z0 = 0 (or the pose's z when given).

LocalMap: an ElevationMap in the ODOMETRY frame (core.hist poses: no tag fixes, no SLAM jumps), a +-half_m square that scrolls
with the robot, cells forgotten after keep_s. A drifting world pose cannot smear a rock under the bumper, and the ground right in
front of / under the bumper (the D435 blind zone < 0.3 m) stays known from earlier frames: known_age() says how old.
"""
from __future__ import annotations

import json
import math
import time

import numpy as np

from . import terrain_cfg
from .cloud import height_sigma


def _cfg_get(cfg, *keys, default=None):
    try:
        v = cfg
        for k in keys:
            v = v[k]
        return v
    except (KeyError, TypeError, IndexError):
        return default


class ElevationMap:
    def __init__(self, cfg=None, res=None, origin=None, size=None):
        self.tc = terrain_cfg(cfg)
        self.res = float(res if res is not None else self.tc["res_m"])
        ox, oy = origin if origin is not None else _cfg_get(cfg, "lidar", "grid_origin", default=(-0.5, -0.5))
        w, h = size if size is not None else _cfg_get(cfg, "lidar", "grid_size_m", default=(10.0, 6.0))
        self.ox, self.oy = float(ox), float(oy)
        self.nx, self.ny = int(round(float(w) / self.res)), int(round(float(h) / self.res))
        self._alloc()
        self.rev = 0
        self.frames = 0
        self.z0 = None                  # robot ground height (world z) at the last integrate
        self.stats = dict(ms=0.0, pts=0, cells=0, replaced=0, cleared=0, z0=0.0, z_match=0)

    # ------------------------------------------------------------------ layers
    def _alloc(self):
        shp = (self.ny, self.nx)
        self.h = np.zeros(shp, np.float32)
        self.var = np.full(shp, np.inf, np.float32)
        self.n = np.zeros(shp, np.float32)
        self.hmin = np.zeros(shp, np.float32)
        self.hmax = np.zeros(shp, np.float32)
        self.last_t = np.full(shp, -np.inf, np.float64)
        self.seen = np.zeros(shp, bool)
        self.low_n = np.zeros(shp, np.int8)

    LAYERS = ("h", "var", "n", "hmin", "hmax", "last_t", "seen", "low_n")

    def clear(self):
        self._alloc()
        self.z0 = None
        self._dirty()

    def _dirty(self):
        self.rev += 1

    @classmethod
    def blank(cls, res, origin, shape, tc=None):
        m = cls.__new__(cls)
        m.tc = tc if tc is not None else terrain_cfg(None)
        m.res = float(res)
        m.ox, m.oy = float(origin[0]), float(origin[1])
        m.ny, m.nx = int(shape[0]), int(shape[1])
        m._alloc()
        m.rev, m.frames, m.z0 = 0, 0, None
        m.stats = dict(ms=0.0, pts=0, cells=0, replaced=0, cleared=0, z0=0.0, z_match=0)
        return m

    def copy(self):
        m = ElevationMap.blank(self.res, (self.ox, self.oy), (self.ny, self.nx), self.tc)
        for k in self.LAYERS:
            setattr(m, k, getattr(self, k).copy())
        m.rev, m.frames, m.z0, m.stats = self.rev, self.frames, self.z0, dict(self.stats)
        return m

    # ------------------------------------------------------------------ geometry helpers
    def world_to_cell(self, x, y):
        return (np.floor((np.asarray(x) - self.ox) / self.res).astype(int), np.floor((np.asarray(y) - self.oy) / self.res).astype(int))

    def cell_to_world(self, ix, iy):
        return self.ox + (np.asarray(ix) + 0.5) * self.res, self.oy + (np.asarray(iy) + 0.5) * self.res

    def height(self, x, y):
        """(mean, var) at world points (scalars or arrays); nan where unseen / outside."""
        ix, iy = self.world_to_cell(x, y)
        ix, iy = np.atleast_1d(ix), np.atleast_1d(iy)
        inb = (ix >= 0) & (ix < self.nx) & (iy >= 0) & (iy < self.ny)
        hh = np.full(ix.shape, np.nan, np.float64)
        vv = np.full(ix.shape, np.nan, np.float64)
        ixc, iyc = np.clip(ix, 0, self.nx - 1), np.clip(iy, 0, self.ny - 1)
        ok = inb & self.seen[iyc, ixc]
        hh[ok] = self.h[iyc[ok], ixc[ok]]
        vv[ok] = self.var[iyc[ok], ixc[ok]]
        if np.ndim(x) == 0:
            return float(hh[0]), float(vv[0])
        return hh.reshape(np.shape(x)), vv.reshape(np.shape(x))

    def known_age(self, t):
        """Seconds since each cell was last measured (inf = never)."""
        return np.where(self.seen, float(t) - self.last_t, np.inf)

    def slope(self):
        """|grad h| per cell (unseen neighbours count as flat)."""
        hh = np.where(self.seen, self.h, 0.0).astype(np.float32)
        gy, gx = np.gradient(hh, self.res)
        g = np.hypot(gx, gy)
        g[~self.seen] = 0.0
        return g

    # ------------------------------------------------------------------ integrate one cloud
    def integrate(self, cloud, pose, pose_std: float = 0.0, t=None, z0=None):
        """Add one gravity-aligned robot-frame cloud. pose = (x, y, yaw[, z]) of the robot in THIS map's frame at cloud.t;
        z0 = robot ground height (world z) when known (else pose[3], else matched against the map)."""
        t0 = time.perf_counter()
        tc, fu = self.tc, self.tc["fuse"]
        t = float(cloud.t if t is None else t)
        P = cloud.pts
        if len(P) == 0:
            return
        x, y, yaw = float(pose[0]), float(pose[1]), float(pose[2])
        if z0 is None and len(pose) > 3:
            z0 = float(pose[3])
        c, s = math.cos(yaw), math.sin(yaw)
        px, py, pz = P[:, 0], P[:, 1], P[:, 2]
        wx = x + c * px - s * py
        wy = y + s * px + c * py
        ix = np.floor((wx - self.ox) / self.res).astype(np.int32)
        iy = np.floor((wy - self.oy) / self.res).astype(np.int32)
        inb = (ix >= 0) & (ix < self.nx) & (iy >= 0) & (iy < self.ny)
        if not inb.all():
            ix, iy, pz, px, py = ix[inb], iy[inb], pz[inb], px[inb], py[inb]
            rng = cloud.rng[inb]
        else:
            rng = cloud.rng
        if len(ix) == 0:
            return
        o = cloud.origin
        nz = tc["noise"]
        sig = (height_sigma(cloud, float(nz["a"]), float(nz["b"]), np.stack([px, py, pz], 1), rng)
               + math.radians(float(tc["att_sigma_deg"])) * np.hypot(px - o[0], py - o[1])).astype(np.float64)
        lin = iy.astype(np.int64) * self.nx + ix
        N = self.nx * self.ny
        cnt = np.bincount(lin, minlength=N)
        cells = np.nonzero(cnt)[0]
        k = cnt[cells].astype(np.float64)
        w = 1.0 / (sig * sig)
        sw = np.bincount(lin, weights=w, minlength=N)[cells]
        mean = np.bincount(lin, weights=w * pz, minlength=N)[cells] / sw
        zmax = np.full(N, -np.inf, np.float32)
        np.maximum.at(zmax, lin, pz)
        zmin = np.full(N, np.inf, np.float32)
        np.minimum.at(zmin, lin, pz)
        zmax, zmin = zmax[cells].astype(np.float64), zmin[cells].astype(np.float64)
        sig_c = np.bincount(lin, weights=sig, minlength=N)[cells] / k
        edge = (zmax - zmin) > float(fu["split_m"]) + 3.0 * sig_c
        m = np.where(edge, zmax, mean)
        r = np.where(edge, sig_c ** 2, sig_c ** 2 / np.minimum(k, float(fu["n_cap"])))
        cy, cx = np.divmod(cells, self.nx)
        seen = self.seen[cy, cx]
        mn = int(fu.get("min_pts_new", 1))
        if mn > 1:                                                # a never-seen cell needs a few points (one stray pixel is not ground)
            keep = seen | (k >= mn)
            if not keep.all():
                cells, k, mean, zmax, zmin, sig_c, edge, m, r, cy, cx, seen = (a[keep] for a in (
                    cells, k, mean, zmax, zmin, sig_c, edge, m, r, cy, cx, seen))
        # robot ground height: anchor, explicit, or matched against what the map already holds
        if z0 is None:
            prev = 0.0 if self.z0 is None else self.z0
            z0 = prev
            if fu["z_match"] and self.z0 is not None:
                ov = seen & (~edge) & (self.var[cy, cx] < 0.03 ** 2)
                if int(ov.sum()) >= int(fu["z_match_min_cells"]):
                    dz = float(np.median(self.h[cy[ov], cx[ov]] - m[ov]))
                    step = float(fu["z_match_max_step_m"])
                    z0 = float(np.clip(dz, prev - step, prev + step))
                    self.stats["z_match"] = int(ov.sum())
        self.z0 = float(z0)
        m = m + self.z0
        if pose_std > 0:
            r = r + (float(pose_std) * self.slope()[cy, cx]) ** 2
        r = np.maximum(r, float(fu["var_min"]))
        # fuse
        h0 = self.h[cy, cx].astype(np.float64)
        v0 = self.var[cy, cx].astype(np.float64)
        if float(fu["q_per_s"]) > 0:
            dt = np.where(seen, np.clip(t - self.last_t[cy, cx], 0.0, 60.0), 0.0)
            v0 = v0 + float(fu["q_per_s"]) * dt
        with np.errstate(invalid="ignore"):
            d2 = np.where(seen, (m - h0) ** 2 / (v0 + r), 0.0)
        g2 = float(fu["gate"]) ** 2
        up = seen & (d2 > g2) & (m > h0)
        down = seen & (d2 > g2) & (m < h0)
        low = self.low_n[cy, cx].astype(np.int16) + 1
        down_now = down & (low >= int(fu["low_frames"]))
        down_wait = down & ~down_now
        replace = (~seen) | up | down_now
        kal = seen & ~replace & ~down_wait
        with np.errstate(invalid="ignore"):
            K = np.where(kal, v0 / (v0 + r), 0.0)
        hn = np.where(replace, m, np.where(kal, h0 + K * (m - h0), h0))
        vn = np.where(replace, r, np.where(kal, (1.0 - K) * v0, v0))
        vn = np.maximum(vn, float(fu["var_min"]))
        self.h[cy, cx] = hn
        self.var[cy, cx] = vn
        hmin0, hmax0 = self.hmin[cy, cx], self.hmax[cy, cx]
        self.hmin[cy, cx] = np.where(replace, m, np.where(kal, np.minimum(hmin0, m), hmin0))
        self.hmax[cy, cx] = np.where(replace, m, np.where(kal, np.maximum(hmax0, m), hmax0))
        self.low_n[cy, cx] = np.where(down_wait, np.minimum(low, 100), 0).astype(np.int8)
        upd = ~down_wait
        self.last_t[cy[upd], cx[upd]] = t
        self.n[cy, cx] += k.astype(np.float32)
        self.seen[cy, cx] = True
        self.stats["replaced"] = int((up | down_now).sum())
        self.frames += 1
        every = int(tc["clear"]["every"])
        self.stats["cleared"] = 0
        if every > 0 and self.frames % every == 0:
            self.stats["cleared"] = self._clear_rays(cloud, (x, y, yaw), inb)
        self._dirty()
        self.stats.update(ms=round((time.perf_counter() - t0) * 1e3, 3), pts=int(len(ix)), cells=int(len(cells)), z0=round(self.z0, 4))

    def _clear_rays(self, cloud, pose, inb):
        """Cells whose stored top lies clearly ABOVE a ray that passed over them to a farther point: the top is gone (or was wrong).
        Lowers them to the ray height (an upper bound) with a large variance. Returns the number of cells lowered."""
        cl = self.tc["clear"]
        P = cloud.pts[inb] if not inb.all() else cloud.pts
        nr = int(cl["rays"])
        if len(P) == 0:
            return 0
        if len(P) > nr:
            P = P[np.linspace(0, len(P) - 1, nr).astype(int)]
        x, y, yaw = pose
        c, s = math.cos(yaw), math.sin(yaw)
        o = cloud.origin
        O = np.array([x + c * o[0] - s * o[1], y + s * o[0] + c * o[1], float(o[2]) + self.z0])
        E = np.stack([x + c * P[:, 0] - s * P[:, 1], y + s * P[:, 0] + c * P[:, 1], P[:, 2] + self.z0], 1)
        L = np.hypot(E[:, 0] - O[0], E[:, 1] - O[1])
        step = self.res
        ns = int(np.ceil(L.max() / step)) + 1
        f = (np.arange(ns) * step)[None, :] / np.maximum(L, 1e-6)[:, None]          # fraction along each ray
        stop = 1.0 - 1.5 * self.res / np.maximum(L, 1e-6)                           # skip the end cell (+ half a cell)
        ok = (f > 0) & (f < stop[:, None])
        X = O[0] + (E[:, 0] - O[0])[:, None] * f
        Y = O[1] + (E[:, 1] - O[1])[:, None] * f
        Z = O[2] + (E[:, 2] - O[2])[:, None] * f
        ix = np.floor((X[ok] - self.ox) / self.res).astype(np.int64)
        iy = np.floor((Y[ok] - self.oy) / self.res).astype(np.int64)
        z = Z[ok]
        inb2 = (ix >= 0) & (ix < self.nx) & (iy >= 0) & (iy < self.ny)
        ix, iy, z = ix[inb2], iy[inb2], z[inb2]
        if len(z) == 0:
            return 0
        sd = np.sqrt(np.minimum(self.var[iy, ix], 1.0))
        under = self.seen[iy, ix] & (self.h[iy, ix] > z + float(cl["margin_m"]) + 3.0 * sd)
        if not under.any():
            return 0
        lin = iy[under] * self.nx + ix[under]
        zr = np.full(self.nx * self.ny, np.inf)
        np.minimum.at(zr, lin, z[under])
        cells = np.unique(lin)
        cy, cx = np.divmod(cells, self.nx)
        newh = zr[cells]
        self.h[cy, cx] = newh
        self.hmax[cy, cx] = np.minimum(self.hmax[cy, cx], newh)
        self.hmin[cy, cx] = np.minimum(self.hmin[cy, cx], newh)
        self.var[cy, cx] = np.maximum(self.var[cy, cx], float(cl["margin_m"]) ** 2)
        self.low_n[cy, cx] = 0
        return int(len(cells))

    # ------------------------------------------------------------------ robot-centric crop
    def local(self, pose, half_m: float):
        """Robot-centric crop with ROBOT-frame axes (x forward = columns, y left = rows), origin (-half, -half), same res, nearest
        cell. Heights stay in this map's z (`crop.z_ref` = the robot ground height z0)."""
        n = int(round(2.0 * half_m / self.res))
        out = ElevationMap.blank(self.res, (-half_m, -half_m), (n, n), self.tc)
        r = -half_m + (np.arange(n) + 0.5) * self.res
        RX, RY = np.meshgrid(r, r)
        x, y, yaw = float(pose[0]), float(pose[1]), float(pose[2])
        c, s = math.cos(yaw), math.sin(yaw)
        ix = np.floor((x + c * RX - s * RY - self.ox) / self.res).astype(np.int64)
        iy = np.floor((y + s * RX + c * RY - self.oy) / self.res).astype(np.int64)
        ok = (ix >= 0) & (ix < self.nx) & (iy >= 0) & (iy < self.ny)
        ixo, iyo = ix[ok], iy[ok]
        for k in self.LAYERS:
            getattr(out, k)[ok] = getattr(self, k)[iyo, ixo]
        out.z0 = self.z0
        out.z_ref = 0.0 if self.z0 is None else float(self.z0)
        out.rev = self.rev
        return out

    # ------------------------------------------------------------------ persistence
    def save(self, path, sig=None):
        np.savez_compressed(path, h=self.h, var=self.var, n=self.n, hmin=self.hmin, hmax=self.hmax, last_t=self.last_t, seen=self.seen,
                            res=self.res, ox=self.ox, oy=self.oy, nx=self.nx, ny=self.ny,
                            sig=json.dumps(sig if sig is not None else {}, sort_keys=True, default=str))

    def load(self, path, sig=None, log=None) -> bool:
        """Load a saved map. Different grid / arena signature or a corrupt file -> ignored, False (invariant 6: never raises).
        last_t is not meaningful across runs (monotonic clock): loaded cells get last_t = -inf (known, age unknown = inf)."""
        try:
            with np.load(path, allow_pickle=False) as d:
                if int(d["nx"]) != self.nx or int(d["ny"]) != self.ny or abs(float(d["res"]) - self.res) > 1e-9 \
                        or abs(float(d["ox"]) - self.ox) > 1e-9 or abs(float(d["oy"]) - self.oy) > 1e-9:
                    raise ValueError("grid size / origin / resolution differ")
                if sig is not None:
                    saved = json.loads(str(d["sig"]))
                    want = json.loads(json.dumps(sig, sort_keys=True, default=str))
                    if saved != want:
                        raise ValueError("arena signature differs")
                layers = {k: d[k] for k in ("h", "var", "n", "hmin", "hmax", "seen")}
            for k, v in layers.items():
                if v.shape != (self.ny, self.nx):
                    raise ValueError(f"layer {k} has shape {v.shape}")
            if not np.isfinite(layers["h"][layers["seen"]]).all():
                raise ValueError("non-finite heights")
            for k, v in layers.items():
                getattr(self, k)[:] = v
            self.last_t[:] = -np.inf
            self.low_n[:] = 0
            self._dirty()
            return True
        except Exception as e:                                   # noqa: BLE001  (corrupt / foreign file: ignore, keep going)
            if log is not None:
                try:
                    log(f"elevation map {path} ignored: {e!r}", "WARN", "terrain")
                except Exception:
                    pass
            return False


# ----------------------------------------------------------------------------- local map
def _compose(a, b):
    c, s = math.cos(a[2]), math.sin(a[2])
    return (a[0] + c * b[0] - s * b[1], a[1] + s * b[0] + c * b[1], a[2] + b[2])


class LocalMap:
    """Robot-centric rolling elevation map in the ODOMETRY frame. Feed it odometry poses (core.hist.pose_at(cloud.t)) or
    increments (move()). The safety layer reads crop(): robot-frame axes, no world pose involved."""

    def __init__(self, cfg=None):
        self.tc = terrain_cfg(cfg)
        lc = self.tc["local"]
        self.half = float(lc["half_m"])
        self.keep_s = float(lc["keep_s"])
        self.res = float(lc["res_m"])
        self.odo = (0.0, 0.0, 0.0)
        side = 2.0 * self.half
        self.map = ElevationMap(cfg, res=self.res, origin=(-self.half, -self.half), size=(side, side))
        self.shifts = 0

    @property
    def rev(self):
        return self.map.rev

    def move(self, dx, dy, dyaw):
        """Odometry increment since the last call, in the robot frame of the last call."""
        self.odo = _compose(self.odo, (dx, dy, dyaw))

    def _recenter(self, odo):
        m = self.map
        cx = m.ox + m.nx * m.res / 2.0
        cy = m.oy + m.ny * m.res / 2.0
        if abs(odo[0] - cx) < self.half / 3.0 and abs(odo[1] - cy) < self.half / 3.0:
            return
        sx = int(round((odo[0] - cx) / m.res))
        sy = int(round((odo[1] - cy) / m.res))
        for k in ElevationMap.LAYERS:
            a = getattr(m, k)
            b = np.empty_like(a)
            fill = {"var": np.inf, "last_t": -np.inf, "seen": False}.get(k, 0)
            b[...] = fill
            ys, yd = (slice(sy, None), slice(0, m.ny - sy)) if sy >= 0 else (slice(0, m.ny + sy), slice(-sy, None))
            xs, xd = (slice(sx, None), slice(0, m.nx - sx)) if sx >= 0 else (slice(0, m.nx + sx), slice(-sx, None))
            if abs(sx) < m.nx and abs(sy) < m.ny:
                b[yd, xd] = a[ys, xs]
            setattr(m, k, b)
        m.ox += sx * m.res
        m.oy += sy * m.res
        self.shifts += 1
        m._dirty()

    def expire(self, t):
        m = self.map
        old = m.seen & (m.last_t < float(t) - self.keep_s) & np.isfinite(m.last_t)
        if old.any():
            m.seen[old] = False
            m.var[old] = np.inf
            m._dirty()

    def add(self, cloud, odo=None, t=None, z0=None):
        """Add an aligned cloud captured at odometry pose `odo` (None = the pose integrated by move())."""
        odo = self.odo if odo is None else tuple(float(v) for v in odo[:3])
        t = float(cloud.t if t is None else t)
        self._recenter(odo)
        self.expire(t)
        self.map.integrate(cloud, odo, 0.0, t, z0)

    def crop(self, odo=None, half_m=None):
        """Robot-frame ElevationMap around the robot (x forward = columns, y left = rows). Heights relative to the robot's ground
        (h - z0): flat ground under the robot reads 0."""
        odo = self.odo if odo is None else odo
        c = self.map.local(odo, self.half if half_m is None else float(half_m))
        if c.z0 is not None:
            c.h = c.h - np.float32(c.z0)
            c.hmin = c.hmin - np.float32(c.z0)
            c.hmax = c.hmax - np.float32(c.z0)
            c.z_ref = 0.0
        return c

    def points(self, t, odo=None, half_m=None):
        """Seen cells as robot-frame arrays: x, y, h (relative to the robot ground), var, age (s)."""
        c = self.crop(odo, half_m)
        iy, ix = np.nonzero(c.seen)
        x, y = c.cell_to_world(ix, iy)
        return x, y, c.h[iy, ix], c.var[iy, ix], float(t) - c.last_t[iy, ix]

    def known_age(self, t, odo=None, half_m=None):
        return self.crop(odo, half_m).known_age(t)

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
import copy
import math
import os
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
        self.loaded = False             # load() found a map: the floor height is matched against it from the first frame on
        self.load_why = ""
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
        # path length (odometry, m) at which a cell was NEWLY measured or replaced since the last pose fix; nan = committed (anchor() moves
        # only the cells that have a stamp). Not in LAYERS: the robot-centric crops and the local map do not use it.
        self.ds = np.full(shp, np.nan, np.float32)
        self.anchor_dist = None
        self.edge_n = np.zeros(shp, np.int8)     # pictures that showed a step at this cell WITHIN one picture, minus those that showed none (0..5): _see_edges
        self.close = np.zeros(shp, bool)         # measured from within fuse.confirm_range_m at least once in this run
        # height the pictures behind a cell could be wrong by because of the rover's rocking or a picture that did not fit the map (m, only kept
        # when track_tilt: the local map). Fused like h, so a good picture lowers it. The safety judge does not call a step a thing while it is
        # within what this can fake (runtime._tilt_doubt).
        self.terr = np.zeros(shp, np.float32)

    # working state, class-level so that blank() / copy() have it too
    _att_last, _att_rate = None, 0.0            # _tilt_sigma: (t, roll, pitch) of the last picture, tilt rate (rad/s)
    _look_t = None                              # time of the last picture that counted for low_frames
    _clean = None                               # despeckled(): (rev, map)
    skip_bad = True                             # a picture that does not fit the map is not written (the safety layer's local map takes every one)
    _z_pose = _z_dist = None                    # _ground_height: where / at which path length z0 was last updated
    _z_var, _z_since = 0.0, 0.0                 # ... its variance, the way driven since the last match
    LAYERS = ("h", "var", "n", "hmin", "hmax", "last_t", "seen", "low_n", "terr")
    track_tilt = False                          # LocalMap switches it on: integrate() then keeps the `terr` layer
    _fit_off = 0.0                              # this picture was written although it did not fit the map: by how much (m); set by _ground_height

    def clear(self):
        self._alloc()
        self.z0 = self._z_pose = None
        self.loaded = False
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
        m.rev, m.frames, m.z0, m.loaded, m.load_why = 0, 0, None, False, ""
        m.edge_n = None                          # not known for crops: every step counts (copy() brings it along)
        m.stats = dict(ms=0.0, pts=0, cells=0, replaced=0, cleared=0, z0=0.0, z_match=0)
        return m

    def copy(self):
        m = ElevationMap.blank(self.res, (self.ox, self.oy), (self.ny, self.nx), self.tc)
        for k in self.LAYERS:
            setattr(m, k, getattr(self, k).copy())
        m.ds, m.anchor_dist, m.close, m.edge_n = self.ds.copy(), self.anchor_dist, self.close.copy(), self.edge_n.copy()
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

    def remembered(self):
        """Seen cells that were loaded from a file and not measured again in this run (last_t is -inf: the monotonic clock of the
        saved run means nothing now). Their age is inf."""
        return self.seen & ~np.isfinite(self.last_t)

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

    # ------------------------------------------------------------------ real steps and seams
    def _see_edges(self, cy, cx, m, edge, near):
        """Remember where ONE picture shows a step. A stone, a ledge or a wall shows its step in a single picture. A seam (two visits whose heights
        differ by a few cm) never does, it exists only between pictures; read as steps, seams closed every way over the hills of `medium`
        (Webots 2026-12-25). classes.classify calls a step a thing only where a picture has shown it."""
        P = np.full((self.ny + 2, self.nx + 2), np.nan, np.float32)
        P[cy + 1, cx + 1] = m
        lim = float(self.tc["fuse"]["edge_min_m"])
        with np.errstate(invalid="ignore"):
            d = np.zeros(len(m), bool)
            for dy, dx in ((0, 1), (0, -1), (1, 0), (-1, 0), (1, 1), (1, -1), (-1, 1), (-1, -1)):
                d |= np.abs(P[cy + 1 + dy, cx + 1 + dx] - m) > lim * (1.0 if dy == 0 or dx == 0 else 1.4)
        d |= edge
        n = self.edge_n[cy, cx]
        self.edge_n[cy, cx] = np.where(d, np.minimum(n + 1, 5), np.where(near, np.maximum(n - 1, 0), n)).astype(np.int8)

    # ------------------------------------------------------------------ the rover's own height
    def _tilt_sigma(self, cloud, t):
        """Tilt uncertainty of a picture (rad): tilt_sigma_deg standing or rolling smoothly, plus the tilt rate times tilt_lag_s when it rocks."""
        fu, last = self.tc["fuse"], self._att_last
        if last is None or t - last[0] > 0.02:
            if last is not None and t - last[0] < 1.0:
                self._att_rate = max(abs(cloud.att[0] - last[1]), abs(cloud.att[1] - last[2])) / (t - last[0])
            self._att_last = (t, cloud.att[0], cloud.att[1])
        return math.hypot(math.radians(float(fu["tilt_sigma_deg"])), self._att_rate * float(fu["tilt_lag_s"]))

    def _ground_height(self, cloud, x, y, yaw, dist, seen, edge, cy, cx, m, tilt_s):
        """-> (height of the ground under the rover, height correction of every cell for a small tilt error of this picture).
        Height: predicted from the distance driven times the pitch (gravity), corrected by matching the frame with
        the map. The uncertainty grows ONLY with the distance driven, so a rover that stands cannot change its height (Webots 2026-12-24: matched ten
        times a second in front of a wall it had crept up 0.3 m), and a match that disagrees more than the uncertainty allows is not used.
        Tilt: a picture taken while the rover rocks over a stone is 1-2 deg off (attitude and picture are not from the same instant) = 5-10 cm at 3 m,
        rows of false steps. The same match solves for it; gravity is the prior (_tilt_sigma), so the map cannot bend away from level."""
        fu = self.tc["fuse"]
        if self.z0 is None and not self.loaded:                  # the first frame of a new map defines height 0 here
            self._z_pose, self._z_dist, self._z_var, self._z_since = (x, y), dist, 0.0, 0.0
            return 0.0, 0.0
        z = 0.0 if self.z0 is None else self.z0
        if self._z_pose is None:                                 # a map from a file: anything until the first match
            self._z_var, self._z_since = 1.0, math.inf
        else:
            d = (x - self._z_pose[0]) * math.cos(yaw) + (y - self._z_pose[1]) * math.sin(yaw)
            if dist is not None and self._z_dist is not None:    # a pose correction is not driving: at most what the odometry says
                lim = 1.2 * abs(float(dist) - self._z_dist)
                d = min(max(d, -lim), lim)
            z += math.tan(float(cloud.att[1])) * d
            self._z_var += float(fu["z_drift_m"]) ** 2 * abs(d)
            self._z_since += abs(d)
        self._z_pose, self._z_dist = (x, y), dist
        moved = self._z_since >= float(fu["z_match_every_m"])
        rx, ry = (cx + 0.5) * self.res + self.ox - x, (cy + 0.5) * self.res + self.oy - y
        # floor cells only: beside a wall the map height changes by a metre from one cell to the next
        ov = (seen & (np.hypot(rx, ry) <= float(fu["z_match_range_m"])) & (~edge) & (self.var[cy, cx] < 0.03 ** 2)
              & (self.slope()[cy, cx] < float(fu["z_match_max_slope"])))
        n = int(ov.sum())
        self.stats["z_match"] = n
        if n < int(fu["z_match_min_cells"]):
            return z, 0.0
        q = self.h[cy[ov], cx[ov]] - m[ov] - z
        s0, vz = float(fu["z_match_sigma_m"]), max(self._z_var, 1e-10) if moved else 1e-10
        if vz > 0.1 ** 2:                                        # height unknown (map from a file): start the robust fit at the median
            z, q = z + float(np.median(q)), q - float(np.median(q))
            vz = 0.03 ** 2
        A = np.column_stack([np.ones(n), rx[ov], ry[ov]])
        vt = max(tilt_s ** 2, 1e-10)
        prior = np.diag([1.0 / vz, 1.0 / vt, 1.0 / vt])
        p = np.zeros(3)
        for _ in range(4):                                       # Huber weights: a stone or a hole that is new does not pull the floor
            w = np.minimum(1.0, 0.02 / np.maximum(np.abs(q - A @ p), 1e-6)) / (s0 ** 2 * 10.0)      # / 10: neighbouring cells are not independent
            N = (A * w[:, None]).T @ A + prior
            p = np.linalg.solve(N, A.T @ (w * q))
        lim = 3.0 * math.sqrt(vt)
        med = float(np.median(q))
        off = abs(med) > max(0.04, 3.0 * math.sqrt(vz + s0 ** 2))
        if off or max(abs(p[1]), abs(p[2])) > lim:
            # The picture does not fit the map. The map was measured from many places, this height from one: the map wins. Kept, a wrong height painted the
            # whole far side 13 cm too high over the good floor and closed every way (Webots floor5, t = 480 s, on a slope with 12 deg of roll).
            agree = float(np.mean(np.abs(q - med) < 0.03))
            if moved:
                self._z_since = 0.0
                if agree >= float(fu["z_match_agree"]):          # most of the floor says the same: that is the height
                    self._z_var = (2.0 * s0) ** 2
                    return z + med, 0.0
                self._z_var += (2.0 * s0) ** 2                   # unsure: a later match may move it further
            self.stats["skipped"] = self.stats.get("skipped", 0) + 1
            if self.skip_bad:
                return None, 0.0
            self._fit_off = max(abs(med), max(abs(float(p[1])), abs(float(p[2]))) * float(fu["z_match_range_m"]))     # written anyway: how wrong it may be
            return z, 0.0
        if moved:
            self._z_since = 0.0
            self._z_var = float(np.linalg.inv(N)[0, 0]) + 0.1 * s0 ** 2
        return z + float(p[0]), p[1] * rx + p[2] * ry

    # ------------------------------------------------------------------ lone wrong cells
    def despeckled(self):
        """This map with every lone outlier levelled: a cell more than speck_m off the median of its seen neighbours while NO neighbour is off in the
        same direction. One 5 cm cell alone is a stray reading (a far cell read once), never a stone the rover has to respect: that covers several
        cells, and what stands up close is seen by the safety layer from the picture itself. A view (other arrays shared); cached until the map changes."""
        if self._clean is not None and self._clean[0] == self.rev:
            return self._clean[1]
        lim = float(self.tc["fuse"]["speck_m"])
        pad = np.pad(np.where(self.seen, self.h, np.nan).astype(np.float32), 1, constant_values=np.nan)
        nb = np.stack([pad[1 + dy:1 + dy + self.ny, 1 + dx:1 + dx + self.nx] for dy in (-1, 0, 1) for dx in (-1, 0, 1) if dx or dy], 0)
        cand = self.seen & (np.isfinite(nb).sum(0) >= 3)
        iy, ix = np.nonzero(cand)
        c = nb[:, iy, ix]
        med = np.nanmedian(c, axis=0) if len(iy) else np.zeros(0, np.float32)
        d = self.h[iy, ix] - med
        with np.errstate(invalid="ignore"):
            friend = ((c - med) * np.sign(d) > np.maximum(0.5 * lim, 0.5 * np.abs(d))).any(0)
        bad = (np.abs(d) > lim) & ~friend
        out = copy.copy(self)
        out.h = self.h.copy()
        out.h[iy[bad], ix[bad]] = med[bad]
        out._clean = None
        self._clean = (self.rev, out)
        return out

    # ------------------------------------------------------------------ integrate one cloud
    def integrate(self, cloud, pose, pose_std: float = 0.0, t=None, z0=None, dist=None):
        """Add one gravity-aligned robot-frame cloud. pose = (x, y, yaw[, z]) of the robot in THIS map's frame at cloud.t;
        z0 = robot ground height (world z) when known (else pose[3], else matched against the map).
        dist = path length driven so far (odometry, m): new / replaced cells are stamped with it so that anchor() can move them by their
        share of a later pose correction (None = no stamping: the cells stay where they are)."""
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
        # a picture taken while the rover rocks: the attitude belongs to another instant. What it says far away is worth nothing: not used.
        tilt_s = self._tilt_sigma(cloud, t)
        hd = np.hypot(px - o[0], py - o[1])
        sig = sig + tilt_s * hd
        if tilt_s * 4.0 > float(fu["tilt_max_err_m"]):
            ok = tilt_s * hd <= float(fu["tilt_max_err_m"])
            if not ok.any():
                return
            ix, iy, pz, px, py, rng, sig = ix[ok], iy[ok], pz[ok], px[ok], py[ok], rng[ok], sig[ok]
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
        # what rocking can add to the height of a cell (m): attitude rate x how far the attitude may be from the picture in time x distance from the camera
        te_c = np.bincount(lin, weights=self._att_rate * float(self.tc["local"].get("tilt_doubt_lag_s", 0.12)) * np.hypot(px - o[0], py - o[1]),
                           minlength=N)[cells] / k
        edge = (zmax - zmin) > float(fu["split_m"]) + 3.0 * sig_c
        m = np.where(edge, zmax, mean)
        r = np.where(edge, sig_c ** 2, sig_c ** 2 / np.minimum(k, float(fu["n_cap"])))
        cy, cx = np.divmod(cells, self.nx)
        seen = self.seen[cy, cx]
        mn = int(fu.get("min_pts_new", 1))
        if mn > 1:                                                # a never-seen cell needs a few points (one stray pixel is not ground)
            keep = seen | (k >= mn)
            if not keep.all():
                cells, k, mean, zmax, zmin, sig_c, edge, m, r, cy, cx, seen, te_c = (a[keep] for a in (
                    cells, k, mean, zmax, zmin, sig_c, edge, m, r, cy, cx, seen, te_c))
        # robot ground height: anchor, explicit, or matched against what the map already holds
        self._fit_off = 0.0
        if z0 is None:
            if fu["z_match"]:
                z0, tilt = self._ground_height(cloud, x, y, yaw, dist, seen, edge, cy, cx, m, tilt_s)
                if z0 is None:                                  # does not fit the map: nothing of it is written
                    self.frames += 1
                    return
                m = m + tilt
            else:
                z0 = self.z0 or 0.0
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
        look = self._look_t is None or not 0.0 <= t - self._look_t < float(fu["low_every_s"])      # pictures right after each other share their error
        if look:
            self._look_t = t
        near = np.hypot((cx + 0.5) * self.res + self.ox - x, (cy + 0.5) * self.res + self.oy - y) <= float(fu["confirm_range_m"])
        self.close[cy, cx] |= near
        self._see_edges(cy, cx, m, edge, near)
        # something higher is believed at once when it is near; from far away (a single noisy reading at 3-4 m is 10 cm off) on the second look
        low = self.low_n[cy, cx].astype(np.int16) + (1 if look else 0)
        up_wait = up & ~near & (low < int(fu["low_frames"]))
        up &= ~up_wait
        down_now = down & (low >= int(fu["low_frames"]))
        down_wait = down & ~down_now
        replace = (~seen) | up | down_now
        kal = seen & ~replace & ~down_wait & ~up_wait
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
        self.low_n[cy, cx] = np.where(down_wait | up_wait, np.minimum(low, 100), 0).astype(np.int8)
        upd = ~down_wait & ~up_wait
        self.last_t[cy[upd], cx[upd]] = t
        if self.track_tilt:
            te_c = te_c + self._fit_off
            t_old = self.terr[cy, cx]
            self.terr[cy, cx] = np.where(replace, te_c, np.where(kal, (1.0 - K) * t_old + K * te_c, t_old))
        self.n[cy, cx] += k.astype(np.float32)
        self.seen[cy, cx] = True
        if dist is not None:
            rp = replace
            self.ds[cy[rp], cx[rp]] = np.float32(dist)
        self.stats["replaced"] = int((up | down_now).sum())
        self.frames += 1
        every = int(tc["clear"]["every"])
        self.stats["cleared"] = 0
        if every > 0 and self.frames % every == 0:
            self.stats["cleared"] = self._clear_rays(cloud, (x, y, yaw), inb, tilt_s)
        self._dirty()
        self.stats.update(ms=round((time.perf_counter() - t0) * 1e3, 3), pts=int(len(ix)), cells=int(len(cells)), z0=round(self.z0, 4))

    def _clear_rays(self, cloud, pose, inb, tilt_s=0.0):
        """Cells whose stored top lies clearly ABOVE a ray that passed over them to a farther point: the top is gone (or was wrong).
        Lowers them to the ray height (an upper bound) with a large variance. Returns the number of cells lowered."""
        cl = self.tc["clear"]
        if tilt_s * 3.0 > float(self.tc["fuse"]["tilt_max_err_m"]):      # rocking: the rays point somewhere else than we think (they cut the far floor 10 cm down)
            return 0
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
        z = Z[ok] + 3.0 * tilt_s * (f * L[:, None])[ok]           # the lowest the ray can surely be said to have passed below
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

    # ------------------------------------------------------------------ pose corrections
    @staticmethod
    def _fill_nearest(v, ok, iters):
        """v (float, nan where unknown): nan cells take the value of a filled 4-neighbour, `iters` times (nearest-source fill)."""
        v = v.copy()
        v[~ok] = np.nan
        for _ in range(int(iters)):
            nan = np.isnan(v)
            if not nan.any():
                break
            nb = np.full_like(v, np.nan)
            for ax, sh in ((0, 1), (0, -1), (1, 1), (1, -1)):
                r = np.roll(v, sh, axis=ax)
                if ax == 0:
                    r[0 if sh == 1 else -1, :] = np.nan
                else:
                    r[:, 0 if sh == 1 else -1] = np.nan
                nb = np.where(np.isnan(nb), r, nb)
            v = np.where(nan, nb, v)
        return v

    def _vacate(self, m):
        self.seen[m] = False
        self.var[m] = np.inf
        self.h[m] = self.hmin[m] = self.hmax[m] = 0.0
        self.n[m] = 0.0
        self.last_t[m] = -np.inf
        self.low_n[m] = 0
        self.ds[m] = np.nan

    def anchor(self, p_pre, p_post, dist, max_jump_m=1.0, sigma_k=0.0, min_move_m=0.0, min_move_rad=0.0):
        """An accepted tag / wall / start fix: the pose is now `p_post` where the filter said `p_pre` (x, y, yaw, world). The cells measured
        since the previous fix (stamped by integrate(dist=...)) are moved by the share w of the correction that belongs to them: w = the path
        driven since the previous fix up to their measurement / the path between the two fixes (as Map3D.anchor). Cells from before the
        previous fix do not move. A jump above max_jump_m drops those cells (the old position was nonsense) and nothing else.
        The move is an INVERSE resample: every destination cell reads its source cell (nearest), so no hole and no doubled ridge is made by
        the rotation / sub-cell shift. Where a moved cell lands on a committed one the two are fused (agree) or the newer measurement wins.
        A correction below min_move_m and min_move_rad moves nothing. The cells' variance grows by (sigma_k w jump)^2.
        Returns dict(moved, dropped, jump)."""
        d_prev, self.anchor_dist = self.anchor_dist, float(dist)
        out = dict(moved=0, dropped=0, jump=0.0)
        self.ds[~self.seen] = np.nan
        op = np.isfinite(self.ds)
        if not op.any():
            return out
        jump = math.hypot(float(p_post[0]) - float(p_pre[0]), float(p_post[1]) - float(p_pre[1]))
        dyaw = math.atan2(math.sin(float(p_post[2]) - float(p_pre[2])), math.cos(float(p_post[2]) - float(p_pre[2])))
        out["jump"] = jump
        if not (math.isfinite(jump) and math.isfinite(dyaw)) or jump > float(max_jump_m):
            out["dropped"] = int(op.sum())
            self._vacate(op)
            self._dirty()
            return out
        if jump < max(1e-4, min_move_m) and abs(dyaw) < max(1e-5, min_move_rad):
            self.ds[:] = np.nan                                   # nothing worth moving: they are committed as they are (they lie right to within a cell)
            return out
        span = float(dist) - d_prev if d_prev is not None else 0.0
        w_cell = np.ones(self.ds.shape, np.float64) if span < 0.05 else np.clip((self.ds.astype(np.float64) - d_prev) / span, 0.0, 1.0)
        reach = int(min(60, math.ceil(jump / self.res) + 3))
        w_field = self._fill_nearest(np.where(op, w_cell, np.nan), op, reach)
        w_field = np.where(np.isnan(w_field), float(np.nanmean(w_cell[op])), w_field)
        iy, ix = np.mgrid[0:self.ny, 0:self.nx]
        X, Y = self.ox + (ix + 0.5) * self.res, self.oy + (iy + 0.5) * self.res
        W = w_field
        for _ in range(3):                                         # the weight belongs to the SOURCE cell: iterate the inverse map
            dxp = X - float(p_pre[0]) - W * (float(p_post[0]) - float(p_pre[0]))
            dyp = Y - float(p_pre[1]) - W * (float(p_post[1]) - float(p_pre[1]))
            c, s = np.cos(-W * dyaw), np.sin(-W * dyaw)
            sx, sy = float(p_pre[0]) + c * dxp - s * dyp, float(p_pre[1]) + s * dxp + c * dyp
            six = np.floor((sx - self.ox) / self.res).astype(np.int64)
            siy = np.floor((sy - self.oy) / self.res).astype(np.int64)
            inb = (six >= 0) & (six < self.nx) & (siy >= 0) & (siy < self.ny)
            W = np.where(inb, w_field[np.clip(siy, 0, self.ny - 1), np.clip(six, 0, self.nx - 1)], W)
        valid = inb & op[np.clip(siy, 0, self.ny - 1), np.clip(six, 0, self.nx - 1)]
        dy, dx = np.nonzero(valid)
        sy_, sx_ = siy[valid], six[valid]
        mv = {k: getattr(self, k)[sy_, sx_].astype(np.float64) for k in ("h", "var", "n", "hmin", "hmax", "last_t")}
        mv["var"] = mv["var"] + (float(sigma_k) * W[valid] * jump) ** 2
        self._vacate(op)
        cs = self.seen[dy, dx]                                     # committed cells the moved ones land on
        gate = float(self.tc["fuse"]["gate"])
        h_c, v_c = self.h[dy, dx].astype(np.float64), self.var[dy, dx].astype(np.float64)
        with np.errstate(invalid="ignore", divide="ignore"):
            agree = cs & (np.abs(mv["h"] - h_c) <= gate * np.sqrt(mv["var"] + v_c))
            kal = (v_c * mv["h"] + mv["var"] * h_c) / (v_c + mv["var"])
            kv = mv["var"] * v_c / (mv["var"] + v_c)
        # onto empty ground, or where the two disagree: the NEWER measurement. "The higher one wins" ratcheted the floor upwards, a little noise at
        # every one of 2900 fixes, and the height matching followed it: 25 cm too high on the far side (Webots 2026-12-24)
        take = ~cs | (cs & ~agree & (mv["last_t"] >= self.last_t[dy, dx]))
        fuse = cs & agree
        sel = take | fuse
        hn = np.where(fuse, kal, mv["h"])
        vn = np.where(fuse, kv, mv["var"])
        nn = mv["n"] + np.where(cs, self.n[dy, dx], 0.0)
        mn = np.where(cs, np.minimum(mv["hmin"], self.hmin[dy, dx]), mv["hmin"])
        mx = np.where(cs, np.maximum(mv["hmax"], self.hmax[dy, dx]), mv["hmax"])
        lt = np.where(cs, np.maximum(mv["last_t"], self.last_t[dy, dx]), mv["last_t"])
        d_, c_ = dy[sel], dx[sel]
        self.h[d_, c_], self.var[d_, c_], self.n[d_, c_] = hn[sel], vn[sel], nn[sel]
        self.hmin[d_, c_], self.hmax[d_, c_], self.last_t[d_, c_] = mn[sel], mx[sel], lt[sel]
        self.seen[d_, c_] = True
        self.low_n[d_, c_] = 0
        self.ds[:] = np.nan
        out["moved"] = int(sel.sum())
        self._dirty()
        return out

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
        np.savez_compressed(path, version=np.int64(1), h=self.h, var=self.var, n=self.n, hmin=self.hmin, hmax=self.hmax, last_t=self.last_t, seen=self.seen, edge_n=self.edge_n,
                            res=self.res, ox=self.ox, oy=self.oy, nx=self.nx, ny=self.ny,
                            sig=json.dumps(sig if sig is not None else {}, sort_keys=True, default=str))

    def load(self, path, sig=None, log=None) -> bool:
        """Load a saved map. Different grid / arena signature or a corrupt file -> ignored, False (invariant 6: never raises).
        last_t is not meaningful across runs (monotonic clock): loaded cells get last_t = -inf (known, age unknown = inf)."""
        self.load_why = "corrupt"
        try:
            if not os.path.exists(path):
                self.load_why = "missing"
                raise FileNotFoundError(path)
            with np.load(path, allow_pickle=False) as d:
                if "version" in d.files and int(d["version"]) != 1:
                    self.load_why = "foreign"
                    raise ValueError(f"file version {int(d['version'])}")
                if int(d["nx"]) != self.nx or int(d["ny"]) != self.ny or abs(float(d["res"]) - self.res) > 1e-9 \
                        or abs(float(d["ox"]) - self.ox) > 1e-9 or abs(float(d["oy"]) - self.oy) > 1e-9:
                    self.load_why = "foreign"
                    raise ValueError("grid size / origin / resolution differ")
                if sig is not None:
                    saved = json.loads(str(d["sig"]))
                    want = json.loads(json.dumps(sig, sort_keys=True, default=str))
                    if saved != want:
                        self.load_why = "foreign"
                        raise ValueError("arena signature differs")
                layers = {k: d[k] for k in ("h", "var", "n", "hmin", "hmax", "seen")}
                layers["edge_n"] = d["edge_n"] if "edge_n" in d else np.where(d["seen"], 5, 0)      # an older file: its steps are believed
            for k, v in layers.items():
                if v.shape != (self.ny, self.nx):
                    raise ValueError(f"layer {k} has shape {v.shape}")
            sn = layers["seen"].astype(bool)
            for k in ("h", "var", "n", "hmin", "hmax"):
                if not np.isfinite(layers[k][sn]).all():
                    raise ValueError(f"non-finite {k}")
            if (layers["var"][sn] <= 0).any() or (layers["n"][sn] < 0).any():
                raise ValueError("impossible variance / count")
            for k, v in layers.items():
                getattr(self, k)[:] = v
            self.var[~self.seen] = np.inf
            self.last_t[:] = -np.inf
            self.low_n[:] = 0
            self.ds[:] = np.nan
            self.anchor_dist = None
            self.z0 = None
            self.loaded = bool(self.seen.any())
            self.load_why = ""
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
        self.map.skip_bad = False
        self.map.track_tilt = True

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

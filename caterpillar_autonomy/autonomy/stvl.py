"""Spatio-temporal voxel layer (STVL), after the ROS costmap plugin of the same name, in plain numpy (v8 MAP).

What it is: a SPARSE 3-D voxel set in the WORLD frame. Every voxel remembers WHEN it was last marked. Three things change it:
  marking   the gravity-aligned depth cloud (and the LiDAR scan, a ring of points at the LiDAR height) marks voxels with the frame time;
  clearing  FRUSTUM ray-casting: the free space between the sensor and what it hit is observed to be free, so the voxels along those rays are
            removed (a box that was moved away, a person who walked past, a stale hit from a drifted pose);
  decay     a voxel not seen again for stvl.decay_s seconds expires (0 = persistent).
Read out: voxels inside a height band (the rover bumps into things between band[0] and band[1] above the floor; the floor itself and the
ceiling do not matter) are projected to a 2-D cost layer (bool mask on the occupancy grid's cells -> planning) and to robot-frame stop
points near the rover (safety extra "stvl"). The mesh exporter (terrain/mesh.py) turns the voxel set into a surface mesh.

Storage: two parallel numpy arrays, `keys` (int64, sorted: x / y / z voxel index packed in 21 bits each = +-1,000,000 voxels per axis) and `t`
(float64 mark time). Membership / update / removal are np.searchsorted on the sorted keys: no Python loop over voxels. A frame marks
~hundreds-thousands of voxels (the floor is excluded by the height test, which grows with the depth noise), so a merge is a few ms.

Invariants kept (CLAUDE.md): it only ADDS stop points to the safety supervisor, never removes one and never drives; it is built only when
stvl.enabled (zero cost off); the planner layer bumps grid.rev only when the mask changed.
"""
import math
import time

import numpy as np

_B = 1 << 20                      # index offset: negative voxel indices pack as positive
_M = (1 << 21) - 1


def pack(ix, iy, iz):
    return ((np.asarray(ix, np.int64) + _B) << 42) | ((np.asarray(iy, np.int64) + _B) << 21) | (np.asarray(iz, np.int64) + _B)


def unpack(k):
    k = np.asarray(k, np.int64)
    return ((k >> 42) & _M) - _B, ((k >> 21) & _M) - _B, (k & _M) - _B


DEFAULTS = {
    "enabled": False,
    "res_m": 0.05,                 # voxel edge
    "decay_s": 30.0,               # a voxel not marked again within this time expires (0 = never: a static map)
    "max_voxels": 300000,          # hard cap: the oldest voxels go first (memory / time bound)
    "mark_min_z_m": 0.06,          # only points at least this far above the floor (+ sigma_k x height noise) are marked: the floor is not an obstacle
    "mark_max_z_m": 1.6,           # ... and not higher than this (the rover does not care about the ceiling)
    "sigma_k": 2.5,
    "min_pts": 2,                  # depth: a voxel needs this many points in ONE frame to be marked (one stray pixel is not an obstacle)
    "band_m": [0.06, 0.60],        # the height band that becomes the 2-D layer / stop points (the rover body + the arm's reach over it)
    "min_voxels": 1,               # voxels stacked in the band over one cell for it to count
    "max_range_m": 4.0,            # depth points farther than this are not marked (noise ~ z^2)
    "clear": {"enabled": True, "rays": 300, "margin_m": 0.10, "every": 1, "free_stride": 2},   # frustum clearing: at most `rays` rays per frame (for the
                                   # valid points and, separately, the no-return pixels), every N frames; free_stride = pixel step of the no-return rays
    "lidar": {"enabled": True, "z_m": 0.20},     # the LiDAR ring is marked / clears at this height above the floor
    "safety": {"enabled": True, "radius_m": 2.0, "max_pts": 600},
    "confirm_frames": 10,          # PLANNER layer only: a voxel must have been marked in this many frames to close a route (1 = every voxel). Noise
                                   # voxels beside a real surface (pose / range error) are seen a few times, the surface itself hundreds; with decay_s 0 they
                                   # pile up and narrow a passage. The safety stop points (near_points) always use every voxel.
    "planner": True,               # the layer is added to the occupancy grid's occupied set (A*, potential field)
}


def stvl_cfg(cfg):
    out = {k: (dict(v) if isinstance(v, dict) else v) for k, v in DEFAULTS.items()}
    for k, v in ((cfg.get("stvl") if cfg is not None else None) or {}).items():
        if isinstance(v, dict) and isinstance(out.get(k), dict):
            out[k].update(v)
        else:
            out[k] = v
    return out


class Stvl:
    def __init__(self, cfg=None):
        self.c = stvl_cfg(cfg)
        self.res = float(self.c["res_m"])
        self.keys = np.zeros(0, np.int64)
        self.t = np.zeros(0, np.float64)
        self.n = np.zeros(0, np.int32)  # in how many frames each voxel was marked (parallel to keys / t)
        self.n_frames = 0
        self._calls = 0                 # clear_rays calls: moves the ray subset and the sample grid of each ray (see there)
        self.rev = 0
        self.stats = dict(ms_mark=0.0, ms_clear=0.0, ms_total=0.0, marked=0, cleared=0, voxels=0, frames=0)

    # ------------------------------------------------------------------ basic set operations
    def __len__(self):
        return len(self.keys)

    def _vox(self, pts):
        return np.floor(np.asarray(pts, np.float64) / self.res).astype(np.int64)

    def _keys_of(self, pts):
        q = self._vox(pts)
        return pack(q[:, 0], q[:, 1], q[:, 2])

    def _merge(self, new_keys, t):
        """Mark `new_keys` (unique, sorted) with time t: existing voxels get the new time, the others are inserted. Returns how many are new."""
        if len(new_keys) == 0:
            return 0
        if len(self.keys) == 0:
            self.keys, self.t, self.n = new_keys.copy(), np.full(len(new_keys), float(t)), np.ones(len(new_keys), np.int32)
            return len(new_keys)
        pos = np.searchsorted(self.keys, new_keys)
        pc = np.minimum(pos, len(self.keys) - 1)
        have = self.keys[pc] == new_keys
        self.t[pc[have]] = float(t)
        self.n[pc[have]] += 1
        fresh = new_keys[~have]
        if len(fresh):
            keys = np.concatenate([self.keys, fresh])
            tt = np.concatenate([self.t, np.full(len(fresh), float(t))])
            nn = np.concatenate([self.n, np.ones(len(fresh), np.int32)])
            o = np.argsort(keys, kind="stable")
            self.keys, self.t, self.n = keys[o], tt[o], nn[o]
        return int(len(fresh))

    def _remove(self, gone_keys, before_t=None):
        """Remove the voxels in `gone_keys` (unique, sorted). before_t: only those marked BEFORE this time (a frame never clears what it just marked)."""
        if len(gone_keys) == 0 or len(self.keys) == 0:
            return 0
        pos = np.searchsorted(self.keys, gone_keys)
        pc = np.minimum(pos, len(self.keys) - 1)
        hit = self.keys[pc] == gone_keys
        idx = pc[hit]
        if before_t is not None:
            idx = idx[self.t[idx] < float(before_t)]
        if len(idx) == 0:
            return 0
        keep = np.ones(len(self.keys), bool)
        keep[idx] = False
        self.keys, self.t, self.n = self.keys[keep], self.t[keep], self.n[keep]
        return int(len(idx))

    def clear_all(self):
        self.keys, self.t, self.n = np.zeros(0, np.int64), np.zeros(0, np.float64), np.zeros(0, np.int32)
        self.rev += 1

    # ------------------------------------------------------------------ marking
    def mark(self, pts_world, t, min_pts=1):
        """Mark the voxels of world points (N, 3). With min_pts > 1 a voxel needs that many points in this call."""
        if len(pts_world) == 0:
            return 0
        k = self._keys_of(pts_world)
        if min_pts > 1:
            u, cnt = np.unique(k, return_counts=True)
            u = u[cnt >= int(min_pts)]
        else:
            u = np.unique(k)
        return self._merge(u, t)

    def clear_rays(self, origin, hits_world, t, max_rays=300, margin_m=0.1):
        """Frustum clearing: the voxels on the segment origin -> hit (stopping `margin_m` short of the hit) are free. At most `max_rays` of
        the hits (evenly thinned). Returns the number of voxels removed. Voxels marked at time t (this frame) are kept."""
        n = len(hits_world)
        if n == 0 or len(self.keys) == 0:
            return 0
        self._calls += 1
        off = ((self._calls * 0.6180339887498949) % 1.0)          # golden-ratio offset: a different subset / sample grid every call
        if n > max_rays:
            # max_rays evenly spread rays of the n, shifted by `off` ray spacings each call: a fixed subset would never clear the voxels of
            # the other rays while the view stays the same (one stale voxel keeps the planner blocked for ever)
            spacing = n / float(max_rays)
            idx = np.minimum(np.floor(np.arange(int(max_rays)) * spacing + off * spacing).astype(int), n - 1)
            hits_world = hits_world[idx]
        o = np.asarray(origin, np.float64)
        d = np.asarray(hits_world, np.float64) - o[None, :]
        dist = np.sqrt((d * d).sum(1))
        step = self.res * 0.9
        smax = int(math.ceil(float(dist.max()) / step)) if len(dist) else 0
        if smax < 1:
            return 0
        # the sample grid moves a little from call to call (golden-ratio offset): a ray that only GRAZES a voxel (a chord shorter than the
        # step) is sampled in some calls instead of never; a fixed grid left a voxel of a removed box in the map for ever
        s = (np.arange(1, smax + 1) * step + off * step)[None, :]            # distance along each ray
        ok = s < (dist[:, None] - float(margin_m))
        if not ok.any():
            return 0
        f = s / np.maximum(dist[:, None], 1e-9)
        px = o[0] + d[:, 0][:, None] * f
        py = o[1] + d[:, 1][:, None] * f
        pz = o[2] + d[:, 2][:, None] * f
        pts = np.stack([px[ok], py[ok], pz[ok]], 1)
        return self._remove(np.unique(self._keys_of(pts)), before_t=t)

    def expire(self, t):
        """Decay: drop the voxels not marked for decay_s, and the oldest ones beyond max_voxels."""
        d = float(self.c["decay_s"])
        n0 = len(self.keys)
        if d > 0 and n0:
            keep = self.t >= float(t) - d
            if not keep.all():
                self.keys, self.t, self.n = self.keys[keep], self.t[keep], self.n[keep]
        cap = int(self.c["max_voxels"])
        if len(self.keys) > cap:
            order = np.argsort(self.t)[len(self.keys) - cap:]
            order.sort()
            self.keys, self.t, self.n = self.keys[order], self.t[order], self.n[order]
        return n0 - len(self.keys)

    # ------------------------------------------------------------------ sensors
    @staticmethod
    def _to_world(p, pose):
        x, y, yaw = float(pose[0]), float(pose[1]), float(pose[2])
        c, s = math.cos(yaw), math.sin(yaw)
        out = np.empty((len(p), 3), np.float64)
        out[:, 0] = x + c * p[:, 0] - s * p[:, 1]
        out[:, 1] = y + s * p[:, 0] + c * p[:, 1]
        out[:, 2] = p[:, 2]
        return out

    @staticmethod
    def _clear_ends(origin, w, max_range):
        """Clearing endpoints of one frame. A point within max_range is its own endpoint; a point beyond it is moved onto its ray at
        max_range: the free space the camera DID see up to max_range is cleared (a box removed from the view stays otherwise, when the
        floor behind it is beyond max_range). Far points are never MARKED (update_depth marks only points within max_range)."""
        d = np.linalg.norm(w - origin[None, :], axis=1)
        far = d > float(max_range)
        out = w.copy()
        if far.any():
            f = float(max_range) / np.maximum(d[far], 1e-9)
            out[far] = origin[None, :] + (w[far] - origin[None, :]) * f[:, None]
        return out

    def update_depth(self, cloud, pose, t, noise=(0.001, 0.0055), free=None):
        """One depth frame. cloud = terrain.cloud.Cloud, gravity aligned (z up from the floor under the robot origin, robot frame); pose = the
        robot's world pose (x, y, yaw) AT CAPTURE TIME. free = (N, 3) gravity-aligned endpoints of the NO-RETURN pixels at max_range_m
        (terrain.cloud.no_return_endpoints): free space the camera saw, cleared but never marked. Order: clear the frustum, mark, expire."""
        t0 = time.perf_counter()
        c = self.c
        self.n_frames += 1
        if len(cloud.pts) == 0:
            self.expire(t)
            return
        p = cloud.pts
        w = self._to_world(p, pose)
        o = self._to_world(np.asarray(cloud.origin, np.float64)[None, :], pose)[0]
        cl = c["clear"]
        cleared = 0
        t1 = time.perf_counter()
        if cl.get("enabled", True) and self.n_frames % max(int(cl.get("every", 1)), 1) == 0:
            ends = self._clear_ends(o, w, float(c["max_range_m"]))
            rays, margin = int(cl.get("rays", 300)), float(cl.get("margin_m", 0.1))
            cleared = self.clear_rays(o, ends, t, rays, margin)
            if free is not None and len(free):
                # the thinning of clear_rays keeps `rays` of each set: the far-away no-return rays get their own budget
                cleared += self.clear_rays(o, self._to_world(np.asarray(free, np.float64), pose), t, rays, margin)
        t2 = time.perf_counter()
        # obstacle test: above the floor by mark_min_z + sigma_k x the HEIGHT noise of that point (the D435 error grows with range^2)
        a, b = noise
        from .terrain.cloud import height_sigma
        sig = height_sigma(cloud, a, b).astype(np.float64)
        sel = (p[:, 2] >= float(c["mark_min_z_m"]) + float(c["sigma_k"]) * sig) & (p[:, 2] <= float(c["mark_max_z_m"])) & (cloud.rng <= float(c["max_range_m"]))
        marked = self.mark(w[sel], t, int(c["min_pts"])) if sel.any() else 0
        self.expire(t)
        t3 = time.perf_counter()
        self.rev += 1
        self.stats.update(ms_clear=round((t2 - t1) * 1e3, 2), ms_mark=round((t3 - t2) * 1e3, 2), ms_total=round((t3 - t0) * 1e3, 2),
                          marked=marked, cleared=cleared, voxels=len(self.keys), frames=self.n_frames)

    def update_lidar(self, scan_xy, pose, t):
        """One LiDAR scan (robot-frame points (N, 2)): mark the ring at the LiDAR height, clear along the beams. Same expiry."""
        lc = self.c["lidar"]
        if not lc.get("enabled", True) or len(scan_xy) == 0:
            return
        z = float(lc.get("z_m", 0.2))
        p = np.concatenate([np.asarray(scan_xy, np.float64), np.full((len(scan_xy), 1), z)], 1)
        w = self._to_world(p, pose)
        o = np.array([float(pose[0]), float(pose[1]), z])
        cl = self.c["clear"]
        if cl.get("enabled", True):
            self.clear_rays(o, w, t, int(cl.get("rays", 300)), float(cl.get("margin_m", 0.1)))
        self.mark(w, t, 1)
        self.expire(t)
        self.rev += 1
        self.stats["voxels"] = len(self.keys)

    # ------------------------------------------------------------------ read-outs
    def band_cells(self, min_frames=1):
        """(ix, iy) voxel-column indices of the cells that hold >= min_voxels voxels inside the height band, and their voxel counts.
        min_frames: only voxels marked in at least that many frames count (the planner layer passes ``confirm_frames``)."""
        if len(self.keys) == 0:
            return np.zeros(0, np.int64), np.zeros(0, np.int64)
        ix, iy, iz = unpack(self.keys)
        lo, hi = self.c["band_m"]
        zc = (iz + 0.5) * self.res
        m = (zc >= float(lo)) & (zc <= float(hi))
        if min_frames > 1:
            m &= self.n >= int(min_frames)
        if not m.any():
            return np.zeros(0, np.int64), np.zeros(0, np.int64)
        col = (ix[m] << 24) ^ (iy[m] & 0xFFFFFF)                   # unique per (ix, iy) for |idx| < 2^23
        u, inv, cnt = np.unique(col, return_inverse=True, return_counts=True)
        first = np.zeros(len(u), np.int64)
        first[inv] = np.arange(len(inv))
        good = cnt >= int(self.c["min_voxels"])
        return ix[m][first[good]], iy[m][first[good]]

    def band_points(self, min_frames=1):
        """World (x, y) of the centres of the band cells, (N, 2)."""
        ix, iy = self.band_cells(min_frames)
        return np.stack([(ix + 0.5) * self.res, (iy + 0.5) * self.res], 1) if len(ix) else np.zeros((0, 2))

    def layer_mask(self, grid):
        """The band cells on the occupancy grid's cells: bool (ny, nx)."""
        m = np.zeros((grid.ny, grid.nx), bool)
        p = self.band_points(int(self.c.get("confirm_frames", 1)))
        if len(p):
            gx = np.floor((p[:, 0] - grid.ox) / grid.res).astype(int)
            gy = np.floor((p[:, 1] - grid.oy) / grid.res).astype(int)
            ok = (gx >= 0) & (gx < grid.nx) & (gy >= 0) & (gy < grid.ny)
            m[gy[ok], gx[ok]] = True
        return m

    def near_points(self, pose, radius=None, max_pts=None):
        """Robot-frame (forward, left) stop points of the band cells within `radius` of the rover (safety extra)."""
        sc = self.c["safety"]
        radius = float(sc["radius_m"] if radius is None else radius)
        max_pts = int(sc["max_pts"] if max_pts is None else max_pts)
        p = self.band_points()
        if not len(p):
            return np.zeros((0, 2))
        x, y, yaw = float(pose[0]), float(pose[1]), float(pose[2])
        dx, dy = p[:, 0] - x, p[:, 1] - y
        m = np.hypot(dx, dy) <= radius
        dx, dy = dx[m], dy[m]
        if len(dx) > max_pts:
            sel = np.linspace(0, len(dx) - 1, max_pts).astype(int)
            dx, dy = dx[sel], dy[sel]
        c, s = math.cos(yaw), math.sin(yaw)
        return np.stack([c * dx + s * dy, -s * dx + c * dy], 1)

    def voxel_centres(self):
        """(N, 3) world centres of all voxels (mesh export, viewers)."""
        if len(self.keys) == 0:
            return np.zeros((0, 3))
        ix, iy, iz = unpack(self.keys)
        return (np.stack([ix, iy, iz], 1) + 0.5) * self.res

    def snapshot(self, t_now, max_points):
        """For viewers (telemetry `stvl` channel): world voxel centres (n, 3) float32 and the AGE of each voxel (t_now - mark time, s, float32),
        n <= max_points, plus the total voxel count. Over the cap every k-th voxel is kept (keys are sorted, so the thinning is spatially even
        and the same set is kept while the layer does not change). Returns None when the key / time arrays changed length mid-read (the layer is
        updated by the control thread; the caller tries again next cycle)."""
        keys, tm = self.keys, self.t
        if len(keys) != len(tm):
            return None
        total = len(keys)
        if total > int(max_points) > 0:
            sel = np.linspace(0, total - 1, int(max_points)).astype(np.int64)
            keys, tm = keys[sel], tm[sel]
        if len(keys) == 0:
            return dict(xyz=np.zeros((0, 3), np.float32), age=np.zeros(0, np.float32), total=total)
        ix, iy, iz = unpack(keys)
        xyz = ((np.stack([ix, iy, iz], 1) + 0.5) * self.res).astype(np.float32)
        age = np.maximum(float(t_now) - tm, 0.0).astype(np.float32)
        return dict(xyz=xyz, age=age, total=total)

    def status(self):
        return dict(self.stats, voxels=len(self.keys), res_m=self.res, decay_s=float(self.c["decay_s"]))

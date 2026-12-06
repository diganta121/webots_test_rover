"""Self-detection masks: parts of the rover that the LiDAR or the depth camera see (arm, bucket, mast, wheel guards, cables) must not
become obstacles. The footprint box (robot.length_m x width_m) is already removed from the LiDAR (lidar_proc.filter_scan); this covers
everything that sticks out of it and everything in the depth image.

Calibration (self-test "Self-detection mask", tools/selfmask_cal.py) with the rover STANDING STILL in open space:
  * LiDAR: per 1-degree bin (sensor angle) the returns of many scans. A bin is SELF when it has a return closer than
    selfmask.lidar_max_m in at least selfmask.min_frac of the scans and that range is steady (spread below selfmask.lidar_tol_m).
    The mask stores the self range per bin; later returns at or inside that range (+ lidar_tol_m) are dropped.
  * Depth: per pixel (on a coarse grid of selfmask.depth_cell px) the depth over many frames. A cell is SELF when it is valid and
    closer than selfmask.depth_max_m in at least min_frac of the frames, steady within depth_tol_m. Its pixels are invalidated
    (set to 0) before any depth processing (obstacles, craters, terrain, VIO).
  * Floor is never self: the depth cell must be CLOSER than the floor plane would be at that pixel (depth.z_m / pitch_deg, margin
    depth_floor_margin_m), otherwise the near floor at the bottom of the image would be masked.
  * With motion allowed (optional second capture after a small pivot): a candidate that is still there at the same sensor angle /
    pixel after the pivot is the rover; one that moved is the world and is dropped (`combine_*`). Without the pivot the operator must
    make sure nothing stands within lidar_max_m / depth_max_m.
Check: `check(scan or frame)` reports the share of returns the mask removes and whether self returns appear OUTSIDE the mask (a
moved arm, a new cable) -> problems list.

The masks live in <data dir>/self_mask.npz (runtime calibration data, like the learned map). A missing or corrupt file = no mask
(logged), never a start-up failure (CLAUDE.md invariant 6).
"""
import json
import math
import os
import warnings

import numpy as np

DEFAULTS = dict(
    enabled=True,            # apply the stored masks (no file = nothing to apply)
    file="self_mask.npz",
    dir="",                  # "" = the memory folder (without the per-arena part)
    lidar_bin_deg=2.0,
    lidar_max_m=1.2,         # self returns are closer than this to the LiDAR
    lidar_tol_m=0.04,        # spread allowed across scans, and the margin added when applying
    depth_cell=8,            # px: depth mask resolution (cells of depth_cell x depth_cell pixels)
    depth_max_m=0.9,         # self pixels are closer than this to the camera
    depth_tol_m=0.03,
    depth_floor_margin_m=0.08,   # a cell is self only when this much (or 10 %) closer than the floor plane
    min_frac=0.8,            # share of scans / frames that must show the return
    min_scans=20,
    min_frames=15,
    live_check=True,         # watch for NEW fixed-to-the-rover returns while driving (problems list)
    live_min_travel_m=0.6,   # the rover must have driven this far while a return stayed at the same sensor angle / range
    live_min_hits=25,
)


def selfmask_cfg(cfg):
    c = dict(DEFAULTS)
    c.update((cfg or {}).get("selfmask", {}) or {})
    return c


def mask_dir(cfg):
    """Where the mask file lives: selfmask.dir, else the memory folder WITHOUT its per-arena part (the mask belongs to the rover, not to an
    arena). Tests that give their own memory.dir stay isolated."""
    root = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
    d = str(((cfg or {}).get("selfmask") or {}).get("dir") or "")
    if not d:
        d = str(((cfg or {}).get("memory") or {}).get("dir") or os.environ.get("CATERPILLAR_DATA_DIR") or "data")
        if os.path.basename(os.path.normpath(d)).startswith("arena_"):
            d = os.path.dirname(os.path.normpath(d))
    return d if os.path.isabs(d) else os.path.join(root, d)


def sensor_angles(xy, lc):
    """Robot-frame LiDAR points -> (sensor angle rad, range m) using the mount (x_m, y_m, yaw_deg, mirror)."""
    dx, dy = xy[:, 0] - lc["x_m"], xy[:, 1] - lc["y_m"]
    a = np.arctan2(dy, dx) - math.radians(lc.get("yaw_deg", 0.0))
    if lc.get("mirror"):
        a = -a
    return np.arctan2(np.sin(a), np.cos(a)), np.hypot(dx, dy)


class SelfMask:
    def __init__(self, cfg, log=None):
        self.cfg = cfg
        self.c = selfmask_cfg(cfg)
        self.log = log or (lambda *a, **k: None)
        self.lidar_r = None          # float32[nbins]: self range per bin (inf = not self)
        self.depth = None            # bool[h_cells, w_cells]
        self.depth_shape = None      # (h, w) of the image the depth mask was made for
        self.meta = {}
        self._dcache = None
        self._watch = {}
        self.stats = dict(lidar_removed=0, depth_removed=0)

    # ------------------------------------------------------------------ persistence
    def path(self):
        return os.path.join(mask_dir(self.cfg), self.c["file"])

    def load(self):
        p = self.path()
        if not os.path.exists(p):
            return False
        try:
            z = np.load(p, allow_pickle=False)
            self.lidar_r = z["lidar_r"] if "lidar_r" in z.files and z["lidar_r"].size else None
            self.depth = z["depth"].astype(bool) if "depth" in z.files and z["depth"].size else None
            self.depth_shape = tuple(int(v) for v in z["depth_shape"]) if "depth_shape" in z.files and z["depth_shape"].size else None
            self.meta = json.loads(str(z["meta"])) if "meta" in z.files else {}
            self._dcache = None
            return True
        except Exception as e:                                   # noqa: BLE001  persistence must never stop the rover
            self.log(f"self mask: {p} unreadable ({e!r}); running without it", "WARN", "config")
            self.lidar_r = self.depth = None
            self._dcache = None
            return False

    def save(self):
        p = self.path()
        os.makedirs(os.path.dirname(p), exist_ok=True)
        np.savez(p, lidar_r=self.lidar_r if self.lidar_r is not None else np.zeros(0, np.float32),
                 depth=self.depth if self.depth is not None else np.zeros((0, 0), bool),
                 depth_shape=np.array(self.depth_shape or (), int), meta=json.dumps(self.meta))
        return p

    # ------------------------------------------------------------------ LiDAR
    def _nbins(self):
        return int(round(360.0 / float(self.c["lidar_bin_deg"])))

    def _bins(self, ang):
        n = self._nbins()
        return np.clip(((ang + math.pi) / (2 * math.pi) * n).astype(int), 0, n - 1)

    def _limit(self, a, r=None):
        """Range limit per point: the self range of its bin plus the margin; -1 where the bin is not self (nothing is dropped)."""
        sr = self.lidar_r[self._bins(a)]
        return np.where(np.isfinite(sr), sr + float(self.c["lidar_tol_m"]), -1.0)

    def calibrate_lidar(self, scans, lc):
        """scans: list of robot-frame xy arrays (rover standing still). Returns the number of self bins."""
        c = self.c
        n = self._nbins()
        per = [[] for _ in range(n)]
        for xy in scans:
            if xy is None or not len(xy):
                continue
            a, r = sensor_angles(np.asarray(xy, float), lc)
            near = r < float(c["lidar_max_m"])
            b = self._bins(a[near])
            best = np.full(n, np.inf)
            np.minimum.at(best, b, r[near])
            for k in np.nonzero(np.isfinite(best))[0]:
                per[k].append(best[k])
        m = max(len(scans), 1)
        out = np.full(n, np.inf, np.float32)
        for k, v in enumerate(per):
            if len(v) >= float(c["min_frac"]) * m:
                v = np.asarray(v)
                if np.percentile(v, 90) - np.percentile(v, 10) <= float(c["lidar_tol_m"]) * 2:
                    out[k] = float(np.percentile(v, 90))
        self.lidar_r = out
        self.meta["lidar_scans"] = int(m)
        return int(np.isfinite(out).sum())

    def apply_scan_xy(self, xy, lc):
        """Robot-frame points -> the points that are NOT self returns."""
        if self.lidar_r is None or xy is None or not len(xy) or not self.c["enabled"]:
            return xy
        a, r = sensor_angles(xy, lc)
        keep = ~(r <= self._limit(a))
        self.stats["lidar_removed"] = int((~keep).sum())
        return xy[keep]

    def lidar_keep(self, xy, lc):
        """Boolean keep-mask for robot-frame points (for callers that filter parallel arrays)."""
        if self.lidar_r is None or xy is None or not len(xy) or not self.c["enabled"]:
            return np.ones(0 if xy is None else len(xy), bool)
        a, r = sensor_angles(xy, lc)
        keep = ~(r <= self._limit(a))
        self.stats["lidar_removed"] = int((~keep).sum())
        return keep

    # ------------------------------------------------------------------ depth
    def floor_depth(self, shape, intr, mount):
        """Z-depth (m) of the floor plane at every pixel (inf above the horizon). intr = (fx, fy, cx, cy) in pixels of `shape`,
        mount = depth.z_m / depth.pitch_deg (pitch + = down). A pixel is self only when it is nearer than this."""
        h, w = shape
        fx, fy, cx, cy = intr
        th = math.radians(float(mount.get("pitch_deg", 0.0)))
        yn = (np.arange(h, dtype=np.float32) - cy) / fy
        den = math.sin(th) + yn * math.cos(th)                                  # downward component of the ray per unit z-depth
        with np.errstate(divide="ignore"):
            col = np.where(den > 1e-6, float(mount.get("z_m", 0.0)) / den, np.inf)
        return np.repeat(col[:, None], w, axis=1).astype(np.float32)

    def calibrate_depth(self, frames, intr=None, mount=None):
        """frames: depth images in metres (float, 0 / nan = invalid), rover standing still. intr = (fx, fy, cx, cy) and mount (the
        depth.* config) make the floor exclusion work; without them every near steady cell counts. Returns the number of self cells."""
        c = self.c
        frames = [np.asarray(f, np.float32) for f in frames if f is not None]
        if not frames:
            return 0
        shape = frames[0].shape
        k = int(c["depth_cell"])
        lim = np.full(shape, float(c["depth_max_m"]), np.float32)
        if intr is not None and mount is not None:
            fl = self.floor_depth(shape, intr, mount)
            lim = np.minimum(lim, fl - np.maximum(float(c["depth_floor_margin_m"]), 0.1 * np.where(np.isfinite(fl), fl, 0.0)))
        near_cnt, vals = None, []
        for d in frames:
            if d.shape != shape:
                continue
            ok = np.isfinite(d) & (d > 0) & (d < lim)                            # a valid return nearer than the floor / the self range
            dd = np.where(ok, d, np.inf)
            hc, wc = shape[0] // k, shape[1] // k
            nearest = dd[:hc * k, :wc * k].reshape(hc, k, wc, k).min(axis=(1, 3))
            near = np.isfinite(nearest)
            near_cnt = near.astype(int) if near_cnt is None else near_cnt + near
            vals.append(np.where(near, nearest, np.nan))
        m = len(vals)
        v = np.stack(vals)
        with warnings.catch_warnings():
            warnings.simplefilter("ignore", RuntimeWarning)                      # all-NaN cells (nothing near there) are the normal case
            spread = np.nanpercentile(v, 90, axis=0) - np.nanpercentile(v, 10, axis=0)
        self.depth = (near_cnt >= float(c["min_frac"]) * m) & (np.nan_to_num(spread, nan=9.0) <= float(c["depth_tol_m"]) * 3)
        self.depth_shape = shape
        self._dcache = None
        self.meta["depth_frames"] = m
        return int(self.depth.sum())

    @staticmethod
    def combine_lidar(a, b, tol):
        """Two bin arrays (before / after a pivot): self only where both have it at the same range."""
        with np.errstate(invalid="ignore"):
            both = np.isfinite(a) & np.isfinite(b) & (np.abs(a - b) <= 2.0 * tol)
        return np.where(both, np.maximum(a, b), np.inf).astype(np.float32)

    def combine_depth(self, other):
        """Keep the depth cells that are self in BOTH captures (a pivot moves the world across the image, not the rover's parts)."""
        if self.depth is not None and other is not None and other.shape == self.depth.shape:
            self.depth = self.depth & other
            self._dcache = None
        return int(self.depth.sum()) if self.depth is not None else 0

    def depth_mask(self, h, w):
        """bool[h, w] pixel mask for an image of this size (cached per size)."""
        ck = (h, w)
        if self._dcache is not None and self._dcache[0] == ck:
            return self._dcache[1]
        k = int(self.c["depth_cell"])
        sh = self.depth_shape if self.depth_shape is not None else (h, w)
        ys = np.minimum((np.arange(h) * sh[0] / h / k).astype(int), self.depth.shape[0] - 1)
        xs = np.minimum((np.arange(w) * sh[1] / w / k).astype(int), self.depth.shape[1] - 1)
        m = self.depth[ys[:, None], xs[None, :]]
        # cells only cover whole k x k blocks: pixels past the last block (the image edge) are not masked
        m[int(sh[0] // k * k * h / sh[0]):, :] = False
        m[:, int(sh[1] // k * k * w / sh[1]):] = False
        self._dcache = (ck, m)
        return m

    def apply_depth(self, d):
        """Depth image (any dtype) -> a copy with the self pixels set to 0 (invalid). Same array when there is no mask."""
        if self.depth is None or d is None or not self.c["enabled"] or not self.depth.any():
            return d
        h, w = d.shape
        m = self.depth_mask(h, w)
        out = d.copy()
        out[m] = 0
        self.stats["depth_removed"] = int(m.sum())
        return out

    # ------------------------------------------------------------------ check
    def check_scan(self, xy, lc):
        """Returns that are close (< lidar_max_m) but NOT masked: something new on the rover, or an obstacle very close."""
        if xy is None or not len(xy):
            return dict(near_unmasked=0)
        a, r = sensor_angles(xy, lc)
        near = r < float(self.c["lidar_max_m"])
        masked = np.zeros(len(r), bool) if self.lidar_r is None else (r <= self._limit(a))
        return dict(near_unmasked=int((near & ~masked).sum()), masked=int(masked.sum()))

    def watch(self, xy, lc, travel_m):
        """Live check (called per scan with the rover's cumulative path length): a near return that is NOT in the mask but stays at the
        same sensor angle and range while the rover drives is fixed to the rover (a moved arm, a new cable). Returns [(deg, range m)]
        of the persistent ones (empty most of the time)."""
        c = self.c
        if not c.get("live_check", True) or xy is None or not len(xy):
            self._watch.clear()
            return []
        a, r = sensor_angles(xy, lc)
        near = (r < float(c["lidar_max_m"])) & ~(r <= self._limit(a) if self.lidar_r is not None else np.zeros(len(r), bool))
        seen = {}
        if near.any():
            b = self._bins(a[near])
            best = np.full(self._nbins(), np.inf)
            np.minimum.at(best, b, r[near])
            seen = {int(k): float(best[k]) for k in np.nonzero(np.isfinite(best))[0]}
        tol = float(c["lidar_tol_m"])
        for k in list(self._watch):
            if k not in seen:
                del self._watch[k]
        out = []
        for k, rr in seen.items():
            w = self._watch.get(k)
            if w is None or abs(w[0] - rr) > tol:
                self._watch[k] = [rr, 1, travel_m]
                continue
            w[1] += 1
            if w[1] >= int(c["live_min_hits"]) and travel_m - w[2] >= float(c["live_min_travel_m"]):
                out.append((math.degrees((k + 0.5) / self._nbins() * 2 * math.pi - math.pi), rr))
        return out

    def status(self):
        return dict(lidar_bins=int(np.isfinite(self.lidar_r).sum()) if self.lidar_r is not None else None,
                    depth_cells=int(self.depth.sum()) if self.depth is not None else None, **self.stats, enabled=bool(self.c["enabled"]))

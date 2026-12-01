"""Depth camera processing (Intel RealSense, Webots RangeFinder or the kinematic simulator).

From a depth image and the depth camera pose on the robot this produces
  * obstacles : nearest raised point per azimuth bin between obstacle_min_h and obstacle_max_h above the floor
                (a pseudo-LiDAR scan in the robot frame; feeds the safety corridor and the map)
  * craters   : cells where the floor is more than crater_min_depth BELOW the expected floor (negative obstacles that a
                2D LiDAR cannot see)
  * edges     : a DROP-OFF (the arena is a raised platform; beyond its edge the hall floor is far below). A pixel that sees the floor
                more than edge_min_drop_m below the expected floor means the ray passed the platform edge; the edge is NEARER than
                where the ray crosses the floor height, so that crossing point is used (conservative). Cells need edge_min_pts.
Floor extrinsics (z_m, pitch_deg) are fitted from a flat empty floor with fit_floor() (self-test "Depth floor calibration").
"""
import math

import numpy as np


class DepthResult:
    def __init__(self):
        self.obstacles = np.zeros((0, 2))
        self.scan = np.zeros((0, 2))      # finer pseudo-scan for SLAM when the depth camera is the range sensor (depth.scan_bin_deg)
        self.craters = np.zeros((0, 2))
        self.edges = np.zeros((0, 2))
        self.min_range = None
        self.valid_frac = 0.0
        self.floor_residual = None        # median height of 'floor-like' points (should be ~0 when calibrated)
        self.t = 0.0


class DepthProcessor:
    def __init__(self, cfg):
        self.cfg = cfg
        self.c = cfg["depth"]

    def _geom(self):
        c = self.c
        return c["x_m"], c["y_m"], c["z_m"], math.radians(c["pitch_deg"])

    def points_robot(self, fr, stride=None):
        """Valid pixels -> (fwd, left, height, range, valid fraction) in the robot frame."""
        c = self.c
        s = stride or c["stride"]
        d = fr.depth[::s, ::s].astype(np.float32)
        h, w = d.shape
        u = (np.arange(w) * s)[None, :].repeat(h, 0)
        v = (np.arange(h) * s)[:, None].repeat(w, 1)
        ok = np.isfinite(d) & (d > c["min_range_m"]) & (d < c["max_range_m"])
        z = d[ok]
        xc = (u[ok] - fr.cx) / fr.fx * z
        yc = (v[ok] - fr.cy) / fr.fy * z
        cx_, cy_, cz_, th = self._geom()
        ct, st = math.cos(th), math.sin(th)
        fwd_h = z * ct - yc * st
        down_h = z * st + yc * ct
        return fwd_h + cx_, -xc + cy_, cz_ - down_h, z, ok.sum() / max(d.size, 1)

    def process(self, fr, t=0.0):
        c = self.c
        res = DepthResult()
        res.t = t
        x, y, hgt, rng, frac = self.points_robot(fr)
        res.valid_frac = float(frac)
        if len(x) == 0:
            return res
        res.min_range = float(rng.min())
        floorish = np.abs(hgt) < 0.05
        if floorish.sum() > 50:
            res.floor_residual = float(np.median(hgt[floorish]))
        m = (hgt > c["obstacle_min_h"]) & (hgt < c["obstacle_max_h"])           # raised obstacles
        if m.any():
            xm, ym = x[m], y[m]
            dist = np.hypot(xm, ym)
            b = np.round(np.degrees(np.arctan2(ym, xm)) / c["az_bin_deg"]).astype(int)
            order = np.lexsort((dist, b))
            b_s = b[order]
            first = np.concatenate([[True], b_s[1:] != b_s[:-1]])
            idx = order[first]
            res.obstacles = np.stack([xm[idx], ym[idx]], 1)
            sb = float(c.get("scan_bin_deg", 1.0) or 0.0)
            if sb > 0:
                b2 = np.round(np.degrees(np.arctan2(ym, xm)) / sb).astype(int)
                o2 = np.lexsort((dist, b2))
                f2 = np.concatenate([[True], b2[o2][1:] != b2[o2][:-1]])
                res.scan = np.stack([xm[o2[f2]], ym[o2[f2]]], 1)
        cm = (hgt < -c["crater_min_depth"]) & (hgt > -0.8) & (rng < c["crater_max_range_m"])   # floor far below expected
        if cm.any():
            cell = c["crater_cell_m"]
            ix, iy = np.floor(x[cm] / cell).astype(int), np.floor(y[cm] / cell).astype(int)
            keys, counts = np.unique(np.stack([ix, iy], 1), axis=0, return_counts=True)
            keep = keys[counts >= c["crater_min_pts"]]
            if len(keep):
                res.craters = (keep + 0.5) * cell
        if c.get("edge_detect", True):
            res.edges = self._edges(x, y, hgt)
        return res

    def _edges(self, x, y, hgt):
        c = self.c
        drop = hgt < -float(c.get("edge_min_drop_m", 0.15))
        if not drop.any():
            return np.zeros((0, 2))
        cx_, cy_, cz_, _ = self._geom()
        f = cz_ / (cz_ - hgt[drop])                              # fraction of the ray where it crosses the floor height (0..1)
        ex, ey = cx_ + f * (x[drop] - cx_), cy_ + f * (y[drop] - cy_)
        near = np.hypot(ex, ey) < float(c.get("edge_max_range_m", 2.5))
        if not near.any():
            return np.zeros((0, 2))
        cell = float(c.get("edge_cell_m", 0.1))
        ix, iy = np.floor(ex[near] / cell).astype(int), np.floor(ey[near] / cell).astype(int)
        keys, counts = np.unique(np.stack([ix, iy], 1), axis=0, return_counts=True)
        keep = keys[counts >= int(c.get("edge_min_pts", 3))]
        return (keep + 0.5) * cell if len(keep) else np.zeros((0, 2))

    def fit_floor(self, fr, v_min_frac=0.55, rng=(0.4, 3.0)):
        """Fit the floor plane to the lower image rows (RANSAC + SVD). Returns dict(z_m, pitch_deg, rms, n) or None."""
        d = fr.depth
        h, w = d.shape
        v0 = int(h * v_min_frac)
        sub = d[v0::2, ::2]
        u = (np.arange(0, w, 2))[None, :].repeat(sub.shape[0], 0)
        v = (np.arange(v0, h, 2))[:, None].repeat(sub.shape[1], 1)
        ok = np.isfinite(sub) & (sub > rng[0]) & (sub < rng[1])
        if ok.sum() < 200:
            return None
        z = sub[ok]
        P = np.stack([(u[ok] - fr.cx) / fr.fx * z, (v[ok] - fr.cy) / fr.fy * z, z], 1)
        best, best_in = None, 0
        rs = np.random.default_rng(0)
        for _ in range(60):
            i = rs.choice(len(P), 3, replace=False)
            n = np.cross(P[i[1]] - P[i[0]], P[i[2]] - P[i[0]])
            if np.linalg.norm(n) < 1e-9:
                continue
            n /= np.linalg.norm(n)
            inl = np.abs(P @ n - n @ P[i[0]]) < 0.02
            if inl.sum() > best_in:
                best, best_in = (n, P[i[0]]), int(inl.sum())
        if best is None or best_in < 100:
            return None
        n, p0 = best
        Q = P[np.abs(P @ n - n @ p0) < 0.02]
        cen = Q.mean(axis=0)
        n = np.linalg.svd(Q - cen)[2][-1]
        if n[1] > 0:
            n = -n                                        # normal pointing up (camera y axis points down)
        height = float(abs(n @ cen))
        pitch = math.degrees(math.atan2(-n[2], -n[1]))
        rms = float(np.sqrt(np.mean((Q @ n - n @ cen) ** 2)))
        return dict(z_m=round(height, 3), pitch_deg=round(pitch, 2), rms=round(rms, 4), n=int(len(Q)))


def colorize(depth, max_m=4.0):
    import cv2
    d = np.nan_to_num(depth, nan=0.0)
    g = np.clip(d / max_m * 255.0, 0, 255).astype(np.uint8)
    out = cv2.applyColorMap(255 - g, cv2.COLORMAP_TURBO)
    out[d <= 0.01] = (20, 20, 20)
    return out

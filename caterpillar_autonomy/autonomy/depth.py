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
They are also re-fitted LIVE (depth.floor_fit): a wrong mount tilt would otherwise show a flat floor as hundreds of craters.
"""
import math
from collections import deque

import numpy as np

from .ground import GroundModel, sort_in_groups


class DepthResult:
    def __init__(self):
        self.obstacles = np.zeros((0, 2))
        self.scan = np.zeros((0, 2))      # finer pseudo-scan for SLAM when the depth camera is the range sensor (depth.scan_bin_deg)
        self.craters = np.zeros((0, 2))
        self.edges = np.zeros((0, 2))
        self.min_range = None
        self.valid_frac = 0.0
        self.floor_residual = None        # median height of 'floor-like' points (should be ~0 when calibrated)
        self.floor_fit = None             # live floor plane in use: dict(z_m, pitch_deg, dz_m, dpitch_deg) vs the config, None = config
        self.points = None                # (N, 4) float32 x, y, height above the local ground, local ground level (robot frame): only when want_points (persistent 3D map)
        self.t = 0.0


class DepthProcessor:
    def __init__(self, cfg):
        self.cfg = cfg
        self.c = cfg["depth"]
        floor_fit = self.c.get("floor_fit") or {}
        self._frames = 0
        self._fits = deque(maxlen=max(1, int(floor_fit.get("window", 5))))          # accepted live fits: (z_m, pitch_deg)
        self._live = None                                                           # (z_m, pitch_deg) in use, None = the configured one
        self.want_points = False                                                    # the core switches it on when map3d needs the per-point heights

    def _geom(self):
        c = self.c
        z, pitch = self._live if self._live is not None else (c["z_m"], c["pitch_deg"])
        return c["x_m"], c["y_m"], z, math.radians(pitch)

    def _update_floor(self, fr):
        """Re-fit the floor every depth.floor_fit.every_n frames; accept only a plausible, flat plane near the configured mount."""
        ff = self.c.get("floor_fit") or {}
        if not ff.get("enabled", False):
            self._live = None
            return
        self._frames += 1
        if (self._frames - 1) % max(1, int(ff["every_n"])) != 0:
            return
        fit = self.fit_floor(fr, ff["v_min_frac"], (ff["range_min_m"], ff["range_max_m"]),
                             prior_pitch_deg=self.c["pitch_deg"], max_angle_deg=ff["max_pitch_dev_deg"],
                             prior_z_m=self.c["z_m"], max_z_dev_m=ff["max_z_dev_m"])
        if (fit is None or fit["rms"] > ff["max_rms_m"] or abs(fit["pitch_deg"] - self.c["pitch_deg"]) > ff["max_pitch_dev_deg"]
                or abs(fit["z_m"] - self.c["z_m"]) > ff["max_z_dev_m"]):
            return                                                    # keep the last accepted plane (or the configured one)
        self._fits.append((fit["z_m"], fit["pitch_deg"]))
        self._live = (float(np.median([f[0] for f in self._fits])), float(np.median([f[1] for f in self._fits])))

    def _stride(self, fr):
        """The pixel step: about depth.target_rows picture rows are kept (160 x 120 -> 80 x 60, 320 x 240 -> 80 x 60, the Webots 106 x 60 -> every pixel).
        2026-12-24: the real D435i under ROS arrives as 160 x 120 and depth.stride 4 cut it to 40 x 30, where a rock is found at 2.5 m far less often.
        Without depth.target_rows (0 / missing): depth.stride, but every pixel of a small picture (under 120 rows)."""
        rows = fr.depth.shape[0]
        target = int(self.c.get("target_rows", 0) or 0)
        if target > 0:
            return max(1, rows // target)
        return 1 if rows < 120 else int(self.c["stride"])

    def points_robot(self, fr, stride=None):
        """Valid pixels -> (fwd, left, height, range, valid fraction) in the robot frame. The projection is
        terrain.cloud.depth_to_cloud (one copy of the camera math; it also honours depth.roll_deg / yaw_deg when set)."""
        from .terrain.cloud import depth_to_cloud
        c = self.c
        if self._live is not None:                          # judge heights against the live floor plane, not the configured mount
            c = dict(c, z_m=self._live[0], pitch_deg=self._live[1])
        cl = depth_to_cloud(fr, c, 0.0, (c["min_range_m"], c["max_range_m"]), stride or self._stride(fr))
        p = cl.pts
        return p[:, 0], p[:, 1], p[:, 2], cl.rng, cl.valid_frac

    def above_ground(self, fr):
        """(N, 3) points in the robot frame whose z is the height above the ground they stand on (GroundModel), not above the wheels:
        the obstacle cloud for Nav2. Its map is flat, so on a slope the plain cloud turned bare ground into walls."""
        self._update_floor(fr)
        x, y, hgt, _, _ = self.points_robot(fr)
        if len(x):
            hgt = hgt - GroundModel(self.c).level(x, y, hgt, self._stride(fr) / fr.fy, self._live[0] if self._live is not None else self.c["z_m"])[0]
        return np.stack([x, y, hgt], 1).astype(np.float32)

    def process(self, fr, t=0.0):
        c = self.c
        res = DepthResult()
        res.t = t
        self._update_floor(fr)
        if self._live is not None:
            res.floor_fit = dict(z_m=round(self._live[0], 3), pitch_deg=round(self._live[1], 2),
                                 dz_m=round(self._live[0] - c["z_m"], 3), dpitch_deg=round(self._live[1] - c["pitch_deg"], 2))
        x, y, hgt, rng, frac = self.points_robot(fr)
        res.valid_frac = float(frac)
        if len(x) == 0:
            return res
        res.min_range = float(rng.min())
        floorish = np.abs(hgt) < 0.05
        if floorish.sum() > 50:
            res.floor_residual = float(np.median(hgt[floorish]))
        # Compare each point with the robust floor level in adjacent spatial
        # chunks. This follows gradual terrain changes without letting a crater
        # define its own baseline. Global plane height remains the fallback.
        crater_depth = float(c.get("crater_min_depth", 0.20))        # robot.yaml owns the value (0.20: ignore camera noise)
        local_floor = self._chunk_floor(
            x, y, hgt, float(c.get("crater_floor_chunk_m", 0.4)),
            float(c.get("crater_floor_fit_band_m", 0.18)))
        local_height = hgt - local_floor
        # Use the same local terrain reference for raised obstacles, preventing
        # a gradual ground rise from filling the learned-obstacle map.
        off = None
        if (c.get("ground") or {}).get("enabled", False):             # the ground followed outward from the wheels (ground.py)
            level, off = GroundModel(c).level(x, y, hgt, self._stride(fr) / fr.fy, self._live[0] if self._live is not None else c["z_m"])
            above = hgt - level
            m = (above > c["obstacle_min_h"]) & (above < c["obstacle_max_h"])
        else:
            level, above = local_floor, local_height
            m = (local_height > c["obstacle_min_h"]) & (local_height < c["obstacle_max_h"])
            if m.any() and float(c.get("slope_ok_deg", 0.0)) > 0.0:
                gentle = self._gentle(x, y, hgt, m, float(c["slope_ok_deg"]))
                m &= ~gentle
                above = np.where(gentle, 0.0, above)                  # sloping ground is ground, not an obstacle, for the 3D map too
        if self.want_points:                                          # the result of the lines above, kept for the 3D map (no second above_ground(): it updates the floor fit)
            res.points = np.stack([x, y, above, level], 1).astype(np.float32)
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
        cm = (local_height < -crater_depth) & (local_height > -0.8) & (rng < c["crater_max_range_m"])
        if cm.any():
            cell = c["crater_cell_m"]
            ix, iy = np.floor(x[cm] / cell).astype(int), np.floor(y[cm] / cell).astype(int)
            keys, counts = np.unique(np.stack([ix, iy], 1), axis=0, return_counts=True)
            keep = keys[counts >= c["crater_min_pts"]]
            if len(keep):
                res.craters = (keep + 0.5) * cell
        if c.get("edge_detect", True):
            res.edges = self._edges(x, y, hgt, off)
        return res

    @staticmethod
    def _gentle(x, y, hgt, cand, ok_deg, az_deg=2.0, cell=0.02, back=0.36, noise=0.03):
        """Candidate obstacle points that are only sloping ground: along the line of sight the ground in front of them was seen and rises to
        them no steeper than ok_deg (+ noise). A rock has a steep face, so its points never pass. Ground in front not seen = not gentle."""
        r = np.hypot(x, y)
        ia = np.round(np.degrees(np.arctan2(y, x)) / az_deg).astype(int)
        ia -= ia.min()
        ir = (r / cell).astype(int)
        g = hgt - math.tan(math.radians(ok_deg)) * r                 # rises along the line of sight only where the ground is steeper than ok_deg
        grid = np.full((int(ia.max()) + 1, int(ir.max()) + 1), np.inf)
        np.minimum.at(grid, (ia, ir), g)
        a, k, gc = ia[cand], ir[cand], g[cand]
        low, near = np.full(len(a), np.inf), np.zeros(len(a), int)
        for j in range(int(round(back / cell)) + 1):
            v = np.where(k - j >= 0, grid[a, np.maximum(k - j, 0)], np.inf)
            low = np.minimum(low, v)
            near += (j * cell >= 0.06) & np.isfinite(v)
        out = np.zeros(len(x), bool)
        out[np.flatnonzero(cand)] = (near >= 2) & (gc - low <= noise)
        return out

    @staticmethod
    def _chunk_floor(x, y, hgt, chunk_m, fit_band_m=0.18):
        """Estimate local terrain from neighboring chunks, excluding raised objects and deep returns."""
        chunk_m = max(0.1, float(chunk_m))
        fit_band_m = max(0.05, float(fit_band_m))
        if len(x) == 0:
            return np.zeros(0)
        ix = np.floor(x / chunk_m).astype(np.int64)
        iy = np.floor(y / chunk_m).astype(np.int64)
        ix, iy = ix - ix.min() + 1, iy - iy.min() + 1                      # a table of chunks with an empty border: every chunk has 8 neighbours
        nx, span = int(ix.max()) + 2, int(iy.max()) + 2
        chunk = ix * span + iy
        # Only near-floor returns can define the floor. Without this band, a
        # marker board or rock spanning neighboring chunks can lift the local
        # baseline and make the surrounding flat floor look like a crater.
        near = np.abs(hgt) <= fit_band_m
        medians = np.full(nx * span, np.nan)
        if near.any():
            grp, h_near = chunk[near], hgt[near]
            order = sort_in_groups(grp, h_near, nx * span)                 # by chunk, then by height
            grp, h_near = grp[order], h_near[order]
            first = np.flatnonzero(np.concatenate([[True], grp[1:] != grp[:-1]]))
            count = np.diff(np.concatenate([first, [len(grp)]]))
            lo, hi = first + (count - 1) // 2, first + count // 2           # median = mean of the two middle values
            medians[grp[first]] = 0.5 * (h_near[lo] + h_near[hi])
        # Per chunk (a few hundred, never per point): median of the 8 neighbouring chunk medians, if there are >= 3.
        at = np.flatnonzero(np.bincount(chunk, minlength=nx * span))
        around = np.sort(medians[at[None, :] + np.array([dx * span + dy for dx in (-1, 0, 1) for dy in (-1, 0, 1) if dx or dy])[:, None]], axis=0)
        n = np.isfinite(around).sum(0)                                     # nan sorts last
        col = np.arange(len(at))
        base = np.zeros(nx * span)
        base[at] = np.where(n >= 3, 0.5 * (around[np.maximum(n - 1, 0) // 2, col] + around[np.minimum(n // 2, 7), col]), 0.0)
        return base[chunk]

    def _edges(self, x, y, hgt, off=None):
        c = self.c
        drop = hgt < -float(c.get("edge_min_drop_m", 0.15))
        if off is not None:
            drop &= off                                          # a slope followed all the way down is not a drop-off (a pit is: its wall is too steep)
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

    def fit_floor(self, fr, v_min_frac=0.55, rng=(0.4, 3.0), prior_pitch_deg=None, max_angle_deg=8.0, prior_z_m=None, max_z_dev_m=0.10):
        """Fit the floor plane to the lower image rows (RANSAC + SVD). Returns dict(z_m, pitch_deg, rms, n) or None.
        prior_pitch_deg: only planes whose normal is within max_angle_deg of a level floor seen from a camera with this pitch count as
        hypotheses, and (prior_z_m) only planes this camera height +- max_z_dev_m: in a cluttered room (table legs, cabinet fronts, a
        table top just below the camera) the biggest plane is NOT the floor."""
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
        rs = np.random.default_rng(0)
        # all hypotheses at once, counted on at most 1500 of the points (the refit below uses every point)
        S = P if len(P) <= 1500 else P[rs.choice(len(P), 1500, replace=False)]
        i = rs.integers(0, len(P), ((self.c.get("floor_fit") or {}).get("ransac_iters", 200), 3))
        A = P[i[:, 0]]
        N = np.cross(P[i[:, 1]] - A, P[i[:, 2]] - A)
        ln = np.linalg.norm(N, axis=1)
        ok = ln > 1e-9
        N, A = N[ok] / ln[ok, None], A[ok]
        N = np.where(N[:, 1:2] > 0, -N, N)                       # normal pointing up (camera y axis points down)
        if prior_pitch_deg is not None:                          # only floor-like planes: near a level floor seen from a camera pitched down by th
            th = math.radians(prior_pitch_deg)
            ok = N @ np.array([0.0, -math.cos(th), -math.sin(th)]) >= math.cos(math.radians(max_angle_deg))
            N, A = N[ok], A[ok]
        D = np.einsum("ij,ij->i", N, A)
        if prior_z_m is not None:                                # not a level plane at the wrong height (a table top)
            ok = np.abs(np.abs(D) - prior_z_m) <= max_z_dev_m
            N, A, D = N[ok], A[ok], D[ok]
        if not len(N):
            return None
        votes = (np.abs(S @ N.T - D) < 0.02).sum(axis=0)
        j = int(np.argmax(votes))
        if votes[j] * len(P) / len(S) < 100:
            return None
        best = N[j], A[j]
        n, p0 = best
        Q = P[np.abs(P @ n - n @ p0) < 0.02]
        cen = Q.mean(axis=0)
        n = np.linalg.eigh((Q - cen).T @ (Q - cen))[1][:, 0]        # 3x3: an SVD of all points took up to 0.5 s a fit
        if n[1] > 0:
            n = -n                                        # normal pointing up (camera y axis points down)
        height = float(abs(n @ cen))
        pitch = math.degrees(math.atan2(-n[2], -n[1]))
        rms = float(np.sqrt(np.mean((Q @ n - n @ cen) ** 2)))
        return dict(z_m=round(height, 3), pitch_deg=round(pitch, 2), roll_deg=round(math.degrees(math.asin(max(-1.0, min(1.0, float(n[0]))))), 2), rms=round(rms, 4), n=int(len(Q)))


def colorize(depth, max_m=4.0):
    import cv2
    d = np.nan_to_num(depth, nan=0.0)
    g = np.clip(d / max_m * 255.0, 0, 255).astype(np.uint8)
    out = cv2.applyColorMap(255 - g, cv2.COLORMAP_TURBO)
    out[d <= 0.01] = (20, 20, 20)
    return out

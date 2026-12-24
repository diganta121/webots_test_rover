"""The ground surface in one depth frame, grown outward from what is surely ground (uneven sand, slopes, a camera angle a few degrees off).

Why (rover log and recording of 2026-12-22): a single flat floor plane near depth.pitch_deg judged every height. The setting was 9 deg off,
the plane could only move 8 deg, and on sand no single plane fits anyway: bare ground was reported as an obstacle, dips as drop-offs.

Method: the points are sorted into a fan of cells, directions x distances (`az_deg`, `cell_m`).
  * a cell can be ground when its points lie flat (no steep face in it);
  * sure ground = such cells within `obstacle_min_h` of the floor plane in use. It grows into every neighbour (ahead, beside, over gaps up to
    `gap_m`) that lies no higher or lower than a slope of `max_slope_deg` allows: hills, side slopes and a wrong camera angle are followed,
    a rock or a wall is not, because its face is too steep to step onto;
  * a wide flat area that is not connected (all ground in view is on a slope, the plane found nothing) is also ground when a slope of
    `reach_deg` from the wheels gets there and no larger sure ground is in view;
  * everything else stands on the ground in FRONT of it: height above that = obstacle. Deep points that are not on the
    followed ground are drop-offs (depth.py): 16 of 18 simulated pits are found (tools/ground_bench.py).
No learning, no memory: one frame in, one frame out.
"""
import math

import numpy as np


def _shift(a, da, dk, fill):
    """a[i - da, k - dk] with `fill` outside."""
    out = np.full_like(a, fill)
    na, nk = a.shape
    if abs(da) < na and abs(dk) < nk:
        out[max(da, 0):na + min(da, 0), max(dk, 0):nk + min(dk, 0)] = a[max(-da, 0):na - max(da, 0), max(-dk, 0):nk - max(dk, 0)]
    return out


def sort_in_groups(group, h, n_groups):
    """np.lexsort((h, group)) for group numbers 0..n_groups - 1, faster: by height, then a stable (radix) sort of the small numbers."""
    by_h = np.argsort(h)
    return by_h[np.argsort(group[by_h].astype(np.int16 if n_groups <= 32767 else np.int64), kind="stable")]


class GroundModel:
    def __init__(self, c):
        g = c.get("ground") or {}
        self.az, self.cell = float(g.get("az_deg", 3.0)), float(g.get("cell_m", 0.08))
        self.slope = math.tan(math.radians(float(g.get("max_slope_deg", 22.0))))
        self.reach = math.tan(math.radians(float(g.get("reach_deg", 15.0))))
        self.coarse = math.tan(math.radians(float(g.get("coarse_slope_deg", 10.0))))
        self.noise, self.face = float(g.get("noise_m", 0.02)), float(g.get("face_m", 0.05))
        self.gap, self.area = float(g.get("gap_m", 0.25)), float(g.get("min_area_m2", 0.4))
        self.min_h, self.drop = float(c.get("obstacle_min_h", 0.06)), float(c.get("edge_min_drop_m", 0.15))

    @staticmethod
    def _links(low, flat, steps):
        """Which neighbours are close enough in height: [(cells, the neighbour each one looks at, step allowed)] per step (da, dk, height limit)."""
        na, nk = low.shape
        out = []
        for da, dk, lim in steps:
            if abs(da) >= na or abs(dk) >= nk:
                continue
            dst = (slice(max(da, 0), na + min(da, 0)), slice(max(dk, 0), nk + min(dk, 0)))
            src = (slice(max(-da, 0), na - max(da, 0)), slice(max(-dk, 0), nk - max(dk, 0)))
            with np.errstate(invalid="ignore"):
                ok = (np.abs(low[dst] - low[src]) <= (lim[:, dst[1]] if np.ndim(lim) == 2 else lim)) & flat[dst]
            if ok.any():
                out.append((dst, src, ok))
        return out

    @staticmethod
    def _grow(seed, links, free=None):
        """Grow `seed` over the links (within `free`): a neighbour joins when the step onto it is no steeper than the slope limit. The result is
        everything that can be reached, whatever the order of the steps."""
        G = seed.copy()
        if free is not None:
            links = [(dst, src, ok & free[dst]) for dst, src, ok in links]
        n = np.count_nonzero(G)
        for _ in range(200):
            for dst, src, ok in links:
                G[dst] |= G[src] & ok
            m = np.count_nonzero(G)
            if m == n:
                break
            n = m
        return G

    def level(self, x, y, h, row_rad=0.0, cam_z=1.0):
        """Points in the robot frame (h = height above the floor plane in use) -> (ground level under each point, True where the point is
        not on the ground that was followed from the rover, or drops off within half a metre).
        row_rad: angle between two used image rows, cam_z: camera height. A coarse picture (Webots: 30 rows) sees the ground only every 0.2-0.6 m:
        it is followed over that distance too, but only at coarse_slope_deg, so that a rock is not taken for the next piece of ground."""
        r = np.hypot(x, y)
        a = np.round(np.degrees(np.arctan2(y, x)) / self.az).astype(int)
        k = (r / self.cell).astype(int)
        a0 = int(a.min())
        a = a - a0
        na, nk = int(a.max()) + 1, int(k.max()) + 1
        key = a * nk + k
        order = sort_in_groups(key, h, na * nk)                     # low / high level of every cell (10 % / 90 % of its points)
        ks, hs = key[order], h[order]
        first = np.flatnonzero(np.concatenate([[True], ks[1:] != ks[:-1]]))
        n = np.diff(np.concatenate([first, [len(ks)]]))
        low, high = np.full(na * nk, np.nan), np.full(na * nk, np.nan)
        low[ks[first]] = hs[first + (0.1 * (n - 1)).astype(int)]
        high[ks[first]] = hs[first + (0.9 * (n - 1)).astype(int)]
        low, high = low.reshape(na, nk), high.reshape(na, nk)
        rc = (np.arange(nk) + 0.5) * self.cell
        side = rc * math.radians(self.az)                           # width of a cell across the line of sight
        with np.errstate(invalid="ignore"):
            flat = (high - low) <= self.face + self.slope * self.cell
            sure = flat & (np.abs(low) <= self.min_h)
            can = flat & (np.abs(low) <= self.reach * rc + self.min_h)
        steps = [(s * i, 0, self.slope * i * side[None, :] + self.noise) for s in (-1, 1) for i in (1, 2)]
        steps += [(s * i, d * j, self.slope * np.hypot(i * side[None, :], j * self.cell) + self.noise)
                  for s in (-1, 1) for d in (-1, 1) for i, j in ((1, 1),)]
        steps += [(0, d * j, self.slope * j * self.cell + self.noise) for d in (-1, 1) for j in range(1, max(1, int(self.gap / self.cell)) + 1)]
        wide = []
        if row_rad > 0.0:
            far = np.minimum(1.3 * rc ** 2 * row_rad / max(cam_z, 0.1), 0.8)       # spacing of the rows on level ground
            j0 = max(1, int(self.gap / self.cell))
            for j in range(j0 + 1, int(far.max() / self.cell) + 1):
                lim = np.where(far >= j * self.cell, self.coarse * j * self.cell + self.noise, -1.0)[None, :]          # -1: no such step here
                wide += [(0, j, lim), (0, -j, lim)]
        # single cells at the plane's height are not sure ground (the foot of a wall far off, one row of a hidden dip)
        A = np.broadcast_to(side * self.cell, low.shape)
        links = self._links(low, flat, steps + wide)
        G = self._grow(sure, links)
        have = float(A[G & (rc < 2.5)].sum())
        rest = can & ~G
        for _ in range(3):                                          # wide flat areas that are not connected
            if not rest.any():
                break
            i, j = np.unravel_index(np.argmax(np.where(rest, 1000.0 - rc, -1.0)), rest.shape)      # the nearest one first
            s = np.zeros_like(G)
            s[i, j] = True
            s = self._grow(s, links, ~G)
            size = float(A[s & (rc < 2.5)].sum())
            if size >= self.area and size > have:
                G |= s
                have += size
            rest &= ~s
        # ground level everywhere: the last ground in front in the same direction, else from the directions beside it, else the wheels
        idx = np.maximum.accumulate(np.where(G, np.arange(nk), -1), axis=1)
        L = np.where(idx >= 0, np.take_along_axis(np.where(G, low, 0.0), np.maximum(idx, 0), axis=1), np.nan)
        for _ in range(int(round(30.0 / self.az))):
            miss = np.isnan(L)
            if not miss.any():
                break
            l1, l2 = _shift(L, 1, 0, np.nan), _shift(L, -1, 0, np.nan)
            L = np.where(miss, np.where(np.isnan(l1), l2, np.where(np.isnan(l2), l1, 0.5 * (l1 + l2))), L)
        L = np.where(np.isnan(L), 0.0, L)
        top = L.copy()                                              # highest ground within 0.5 m in front
        for j in range(1, int(0.5 / self.cell) + 1):
            top = np.fmax(top, _shift(L, 0, j, np.nan))
        return L[a, k], ~G[a, k] | (h < top[a, k] - self.drop)

"""Position from the arena's own outer walls. The tags are only in the start zone, but the excavation zone is beside a wall whose place is
known from the arena size. A long straight line of range points that lies where a wall can be (within the pose error) gives the distance to
that wall, which corrects x or y. Solid walls only: a depth camera sees THROUGH clear acrylic (arena_edge.walls: acrylic turns this off)."""
import math

import numpy as np


def find_wall(pts, pose, cov, W, H, max_range=4.5, min_len=1.2, min_pts=12, tol=0.07, max_tilt_deg=9.0):
    """pts: (N, 2) range points in the robot frame. -> (axis 0/1, the robot's coordinate on that axis, points used, heading correction in rad
    or None when the piece of wall is too short to tell) or None."""
    pts = np.asarray(pts, float)
    pts = pts[np.hypot(pts[:, 0], pts[:, 1]) < max_range] if len(pts) else pts
    if len(pts) < min_pts:
        return None
    c, s = math.cos(pose[2]), math.sin(pose[2])
    rel = np.stack([c * pts[:, 0] - s * pts[:, 1], s * pts[:, 0] + c * pts[:, 1]], 1)        # world axes, robot at the origin
    best = None
    for axis, wall, side in ((0, 0.0, -1), (0, W, 1), (1, 0.0, -1), (1, H, 1)):
        gate = 3.0 * math.sqrt(max(float(cov[axis][axis]), 0.0)) + 0.15
        d, along = side * rel[:, axis], rel[:, 1 - axis]                                     # distance towards this wall
        expect = side * (wall - pose[axis])
        m = np.abs(d - expect) < gate + 0.3
        if m.sum() < min_pts:
            continue
        dm, am = d[m], along[m]
        # the line: the offset + small tilt with the most points (pairs of points far apart, then a least squares fit)
        o = np.argsort(am)
        k = max(len(o) // 3, 1)
        i, j = np.meshgrid(o[:k][:: max(k // 12, 1)], o[-k:][:: max(k // 12, 1)])
        i, j = i.ravel(), j.ravel()
        ok = am[j] - am[i] > 0.6
        if not ok.any():
            continue
        i, j = i[ok], j[ok]
        sl = (dm[j] - dm[i]) / (am[j] - am[i])
        ok = np.abs(sl) < math.tan(math.radians(max_tilt_deg))
        if not ok.any():
            continue
        sl, b = sl[ok], dm[i][ok] - sl[ok] * am[i][ok]
        inl = np.abs(dm[None, :] - sl[:, None] * am[None, :] - b[:, None]) < tol
        q = inl[int(np.argmax(inl.sum(1)))]
        if q.sum() < min_pts or np.ptp(am[q]) < min_len or np.diff(np.sort(am[q])).max() > 0.6:
            continue
        a1, b1 = np.polyfit(am[q], dm[q], 1)
        if (d > a1 * along + b1 + 0.25).sum() > 0.1 * q.sum():                               # things behind it: not the outer wall
            continue
        dist = b1 / math.sqrt(1.0 + a1 * a1)                                                 # perpendicular distance: free of the heading error
        if abs(dist - expect) > gate or dist <= 0.0:
            continue
        if best is None or q.sum() > best[2]:
            turn = math.atan(a1) * (side if axis == 0 else -side)
            best = (axis, wall - side * dist, int(q.sum()), turn if np.ptp(am[q]) > 1.6 else None)
    return best


def one_line(pts, tol=0.07, frac=0.85):
    """Direction (rad, frame of pts) of the straight line that nearly all points lie on, or None."""
    p = np.asarray(pts, float)
    if len(p) < 8:
        return None
    for _ in range(3):                                                                       # drop the few points off the line, fit again
        c = p.mean(0)
        _, _, v = np.linalg.svd(p - c, full_matrices=False)
        off = np.abs((np.asarray(pts, float) - c) @ v[1])
        q = np.asarray(pts, float)[off < max(2.0 * tol, 0.5 * float(np.median(off)) + tol)]
        if len(q) < 8:
            return None
        p = q
    c = p.mean(0)
    _, _, v = np.linalg.svd(p - c, full_matrices=False)
    ok = np.abs((np.asarray(pts, float) - c) @ v[1]) < tol
    return math.atan2(v[0, 1], v[0, 0]) if ok.mean() >= frac else None


class WallFix:
    """Uses a wall only after three agreeing looks in a row, at most 5 times per second."""

    def __init__(self, W, H):
        self.W, self.H, self.n, self.t, self._last = float(W), float(H), 0, -9.0, {}

    def update(self, pts, ekf, perr, t, sigma=0.05):
        if t - self.t < 0.2 or not ekf.initialised:
            return None
        self.t = t
        cov = perr.cov(ekf)
        r = find_wall(pts, ekf.x, cov, self.W, self.H)
        if r is None:
            return None
        axis, val, _, turn = r
        res = val - float(ekf.x[axis])
        n, r0, t0 = self._last.get(axis, (0, 0.0, -9.0))
        n = n + 1 if t - t0 < 1.0 and abs(res - r0) < 0.12 else 1
        self._last[axis] = (n, res, t)
        if n < 3:
            return None
        ekf.P[axis, axis] += perr.S[axis, axis]                                               # only this axis: the other one is not measured here
        H = np.zeros((1, 3))
        H[0, axis] = 1.0
        ekf._update(np.array([val]), np.array([[2.5 * sigma ** 2]]), H, [])                  # neighbouring frames share their error
        perr.wall_fix(axis, val, sigma)
        self._last[axis] = (n, val - float(ekf.x[axis]), t)
        self.n += 1
        return axis, res, turn

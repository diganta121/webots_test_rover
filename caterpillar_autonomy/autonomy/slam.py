"""2D LiDAR SLAM with a closed loop.

  LikelihoodField   distance transform of the occupied cells (learned map + PRIOR map of arena walls / known rocks / tag poles)
  ScanMatcher       correlative scan-to-map matching (coarse-to-fine grid search). Gives an absolute pose measurement
                    with per-axis sigmas (a flat optimum along one axis = degenerate geometry = large sigma on that axis).
  detect_circles    rocks and tag poles in a scan -> landmark observations for the pose filter
  PoseGraph         SE(2) pose graph, Gauss-Newton: odometry edges, loop-closure edges, absolute priors (tag fixes, map matches)
  Slam              keyframes, loop-closure search, optimisation, map rebuild from the corrected keyframes (background thread)

Range weighting: far returns are noisier, so they count less in matching and add weaker hits to the map; the map is
refined as the rover gets closer and, after a loop closure, rebuilt from the optimised keyframe poses.
"""
import math
import time
import threading

import cv2
import numpy as np

from .mathutil import wrap


# ----------------------------------------------------------------------------- SE(2) helpers
def compose(a, b):
    c, s = math.cos(a[2]), math.sin(a[2])
    return np.array([a[0] + c * b[0] - s * b[1], a[1] + s * b[0] + c * b[1], wrap(a[2] + b[2])])


def inverse(a):
    c, s = math.cos(a[2]), math.sin(a[2])
    return np.array([-(c * a[0] + s * a[1]), -(-s * a[0] + c * a[1]), wrap(-a[2])])


def relative(a, b):
    return compose(inverse(a), b)


def bilinear(F, x, y):
    h, w = F.shape
    x = np.clip(x, 0, w - 1.001)
    y = np.clip(y, 0, h - 1.001)
    x0, y0 = x.astype(int), y.astype(int)
    fx, fy = x - x0, y - y0
    return (F[y0, x0] * (1 - fx) * (1 - fy) + F[y0, x0 + 1] * fx * (1 - fy) + F[y0 + 1, x0] * (1 - fx) * fy + F[y0 + 1, x0 + 1] * fx * fy)


# ----------------------------------------------------------------------------- likelihood field + matcher
class LikelihoodField:
    def __init__(self, occ, res, origin, cap=1.0):
        free = (~occ).astype(np.uint8)
        d = cv2.distanceTransform(free, cv2.DIST_L2, 3).astype(np.float32) * res
        self.d = np.minimum(d, cap)
        self.res, self.ox, self.oy = res, origin[0], origin[1]
        self.n_occ = int(occ.sum())
        self._score = {}                  # sigma -> exp(-d^2 / 2 sigma^2), float32 (precomputed once per field)

    def sample(self, wx, wy):
        return bilinear(self.d, (wx - self.ox) / self.res - 0.5, (wy - self.oy) / self.res - 0.5)

    def score_field(self, sigma):
        g = self._score.get(sigma)
        if g is None:
            g = self._score[sigma] = np.exp(-0.5 * (self.d / sigma) ** 2).astype(np.float32)
        return g

    def sample_score(self, wx, wy, sigma):
        """Per-point match score exp(-d^2/2s^2), bilinear, in C (cv2.remap: ~20x faster than numpy fancy indexing,
        and it releases the GIL). Works for any array shape up to 2-D."""
        g = self.score_field(sigma)
        mx = ((wx - self.ox) / self.res - 0.5).astype(np.float32)
        my = ((wy - self.oy) / self.res - 0.5).astype(np.float32)
        shp = mx.shape
        if mx.ndim == 1:
            mx, my = mx[None, :], my[None, :]
        out = cv2.remap(g, mx, my, cv2.INTER_LINEAR, borderMode=cv2.BORDER_REPLICATE)
        return out.reshape(shp)


class ScanMatcher:
    LEVELS = ((0.06, 0.03), (0.02, 0.01), (0.007, 0.004))

    def __init__(self, c):
        self.sigma = c["match_sigma_m"]

    def _score(self, field, pose, pts, w):
        c, s = math.cos(pose[2]), math.sin(pose[2])
        wx = pose[0] + c * pts[:, 0] - s * pts[:, 1]
        wy = pose[1] + s * pts[:, 0] + c * pts[:, 1]
        return float((w * field.sample_score(wx, wy, self.sigma)).sum() / w.sum())

    def match(self, field, pose0, pts, w=None, win_xy=0.25, win_th=0.14):
        """Returns (pose, score, sigmas(sx, sy, syaw)). pts in the robot frame (N, 2)."""
        pose0 = np.asarray(pose0, float)
        if w is None:
            w = np.ones(len(pts))
        best, best_s = pose0.copy(), -1.0
        rxy, rth = win_xy, win_th
        g = field.score_field(self.sigma)
        wn = (w / w.sum()).astype(np.float32)
        ox, oy, res = field.ox, field.oy, field.res
        px = pts[:, 0].astype(np.float32)
        py = pts[:, 1].astype(np.float32)
        for sxy, sth in self.LEVELS:
            nxy, nth = int(round(rxy / sxy)), max(int(round(rth / sth)), 1)
            offs = np.arange(-nxy, nxy + 1) * sxy
            DX, DY = np.meshgrid(offs, offs)
            cand = np.stack([DX.ravel(), DY.ravel()], 1)
            base = best.copy()
            # all rotations x all translations x all points in ONE remap call (cells, not metres)
            ths = base[2] + np.arange(-nth, nth + 1) * sth
            c, s = np.cos(ths).astype(np.float32)[:, None], np.sin(ths).astype(np.float32)[:, None]
            rx = c * px[None, :] - s * py[None, :]                                  # (T, N)
            ry = s * px[None, :] + c * py[None, :]
            cx = ((base[0] + cand[:, 0] - ox) / res - 0.5).astype(np.float32)       # (C,)
            cy = ((base[1] + cand[:, 1] - oy) / res - 0.5).astype(np.float32)
            mx = (cx[None, :, None] + rx[:, None, :] / res).reshape(-1, len(px))   # (T*C, N)
            my = (cy[None, :, None] + ry[:, None, :] / res).reshape(-1, len(px))
            sc = cv2.remap(g, mx, my, cv2.INTER_LINEAR, borderMode=cv2.BORDER_REPLICATE) @ wn
            i = int(np.argmax(sc))
            if sc[i] > best_s:
                ti, ci = divmod(i, len(cand))
                best_s = float(sc[i])
                best = np.array([base[0] + cand[ci, 0], base[1] + cand[ci, 1], wrap(ths[ti])])
            rxy, rth = 2.5 * sxy, 2.5 * sth
        s0 = self._score(field, best, pts, w)

        def drop(dx, dy, dth):            # how peaked is the optimum along one axis? flat = degenerate
            return s0 - 0.5 * (self._score(field, best + [dx, dy, dth], pts, w) + self._score(field, best - [dx, dy, dth], pts, w))
        h = 0.10
        dx, dy, dt_ = drop(h, 0, 0), drop(0, h, 0), drop(0, 0, 0.05)
        base = 0.02 + 0.12 * (1.0 - s0)
        sig = (base if dx > 0.04 else 1.0, base if dy > 0.04 else 1.0, 0.01 + 0.06 * (1.0 - s0) if dt_ > 0.03 else 0.5)
        return best, s0, sig


# ----------------------------------------------------------------------------- whole-map localisation (moved by hand, autonomy/map_keep.py)
def scan_fit(occupied_L, res, origin, pose, pts, tol, occ_min=0.5, free_max=-0.2):
    """How a scan (robot frame) fits a log-odds map at `pose`: (share of the points within tol of a mapped hit, share that lies on floor the map
    knows as free, mapped hit cells). Points on unknown cells are neither: an unexplored corner is no contradiction. None without points."""
    occ = occupied_L > occ_min
    n_occ = int(occ.sum())
    if len(pts) == 0:
        return None
    c, s = math.cos(pose[2]), math.sin(pose[2])
    ix = ((pose[0] + c * pts[:, 0] - s * pts[:, 1] - origin[0]) / res).astype(int)
    iy = ((pose[1] + s * pts[:, 0] + c * pts[:, 1] - origin[1]) / res).astype(int)
    ok = (ix >= 0) & (iy >= 0) & (iy < occ.shape[0]) & (ix < occ.shape[1])
    if not ok.any():
        return 0.0, 0.0, n_occ
    k = max(int(round(tol / res)), 0)
    near = cv2.dilate(occ.astype(np.uint8), np.ones((2 * k + 1, 2 * k + 1), np.uint8))
    hit = near[iy[ok], ix[ok]] > 0
    free = ~hit & (occupied_L[iy[ok], ix[ok]] < free_max)
    return float(hit.sum()) / len(pts), float(free.sum()) / len(pts), n_occ


def global_match(L, res, origin, pts, yaw_hint=None, yaw_span=math.pi, step_deg=4.0, sigma=0.08, occ_min=0.5, free_max=-0.2,
                 min_sep_m=0.35, min_sep_rad=math.radians(20.0), peaks=6):
    """Where on the whole map does this scan fit (no start guess)? L: log-odds grid; pts: robot frame (N, 2). The rover can only stand on floor the
    map knows as free. yaw_hint +- yaw_span: the heading the IMU carried along (None = all headings).
    Returns dict(pose, score, second) - second = the best score of a clearly DIFFERENT pose (0 = there is none): the caller accepts only a clear
    winner - or None (too little map or scan)."""
    occ = L > occ_min
    free = L < free_max
    if int(occ.sum()) < 30 or len(pts) < 20 or not free.any():
        return None
    field = LikelihoodField(occ, res, origin, cap=0.5)
    G = field.score_field(sigma)
    reach = int(math.ceil(float(np.hypot(pts[:, 0], pts[:, 1]).max()) / res)) + 1
    padded = cv2.copyMakeBorder(G, reach, reach, reach, reach, cv2.BORDER_CONSTANT, value=0)
    step = math.radians(step_deg)
    if yaw_hint is None or yaw_span >= math.pi:
        yaws = np.arange(-math.pi, math.pi - step / 2, step)
    else:
        n = int(math.ceil(yaw_span / step))
        yaws = float(yaw_hint) + np.arange(-n, n + 1) * step
    S = np.zeros((len(yaws),) + G.shape, np.float32)
    w = np.float32(1.0 / len(pts))
    for k, th in enumerate(yaws):
        c, s = math.cos(th), math.sin(th)
        ix = np.round((c * pts[:, 0] - s * pts[:, 1]) / res).astype(int) + reach
        iy = np.round((s * pts[:, 0] + c * pts[:, 1]) / res).astype(int) + reach
        T = np.zeros((2 * reach + 1, 2 * reach + 1), np.float32)
        np.add.at(T, (iy, ix), w)
        S[k] = cv2.matchTemplate(padded, T, cv2.TM_CCORR)
    S[:, ~free] = 0.0
    matcher = ScanMatcher(dict(match_sigma_m=sigma))
    rr = int(math.ceil(min_sep_m / res))
    found = []
    for _ in range(peaks):
        k, i, j = np.unravel_index(int(np.argmax(S)), S.shape)
        if S[k, i, j] < 0.25:
            break
        start = (origin[0] + (j + 0.5) * res, origin[1] + (i + 0.5) * res, wrap(float(yaws[k])))
        pose, score, _sig = matcher.match(field, start, pts, None, 2 * res, step)
        found.append((float(score), pose))
        near = np.array([abs(wrap(float(a - yaws[k]))) < min_sep_rad for a in yaws])
        S[near, max(i - rr, 0):i + rr + 1, max(j - rr, 0):j + rr + 1] = 0.0
    if not found:
        return None
    found.sort(key=lambda q: -q[0])
    score, pose = found[0]
    other = [s for s, p in found[1:] if math.hypot(p[0] - pose[0], p[1] - pose[1]) > min_sep_m or abs(wrap(p[2] - pose[2])) > min_sep_rad]
    return dict(pose=(float(pose[0]), float(pose[1]), float(pose[2])), score=score, second=max(other, default=0.0))


# ----------------------------------------------------------------------------- landmark (circle) detection
def detect_circles(pts, gap=0.12, r_min=0.04, r_max=0.35, min_pts=3, max_pts=45):
    """Rocks / tag poles in a scan: (x, y, r, n) in the robot frame. Straight segments (walls) are rejected."""
    if len(pts) < min_pts:
        return []
    order = np.argsort(np.arctan2(pts[:, 1], pts[:, 0]))
    P = pts[order]
    gaps = np.hypot(*(P[1:] - P[:-1]).T) > gap
    cuts = np.concatenate([[0], np.nonzero(gaps)[0] + 1, [len(P)]])
    out = []
    for a, b in zip(cuts[:-1], cuts[1:]):
        Q = P[a:b]
        if not (min_pts <= len(Q) <= max_pts):
            continue
        ext = float(np.hypot(*(Q[-1] - Q[0])))
        if ext < 0.05 or ext > 0.75:
            continue
        A = np.c_[2 * Q[:, 0], 2 * Q[:, 1], np.ones(len(Q))]          # algebraic circle fit (Kasa)
        bb = (Q ** 2).sum(axis=1)
        try:
            sol, *_ = np.linalg.lstsq(A, bb, rcond=None)
        except np.linalg.LinAlgError:
            continue
        cx, cy = sol[0], sol[1]
        r = math.sqrt(max(sol[2] + cx * cx + cy * cy, 0))
        res = np.abs(np.hypot(Q[:, 0] - cx, Q[:, 1] - cy) - r).max()
        near = Q[np.argmin(np.hypot(*Q.T))]
        chord = Q[-1] - Q[0]
        cn = np.hypot(*chord) or 1e-6
        sag = float(np.abs((Q[:, 0] - Q[0, 0]) * chord[1] - (Q[:, 1] - Q[0, 1]) * chord[0]).max() / cn)   # bulge off the chord
        if not (r_min <= r <= r_max) or res > 0.03 or np.hypot(cx, cy) < np.hypot(*near) - 0.02:
            if ext > 0.18 and sag < 0.012:
                continue                                       # straight segment: a wall, not a rock
            r = min(max(ext / 2.0, r_min), r_max)              # poor fit: near-side arc + radius along the line of sight
            d = np.hypot(*near) or 1e-3
            cx, cy = near[0] + near[0] / d * r, near[1] + near[1] / d * r
            if ext > 2.4 * r_max or len(Q) < 4:
                continue
        out.append((float(cx), float(cy), float(r), len(Q)))
    return out


# ----------------------------------------------------------------------------- pose graph
def _solve(H, b):
    """Dense solve for small graphs; sparse (banded + loop edges) once the graph has more than ~60 keyframes."""
    if len(b) > 180:
        try:
            from scipy.sparse import csc_matrix
            from scipy.sparse.linalg import spsolve
            return spsolve(csc_matrix(H), b)
        except ImportError:
            pass
    return np.linalg.solve(H, b)


try:                                   # imported when the module loads: the first import takes ~0.4 s and landed inside a control tick
    from scipy.sparse import coo_matrix as _coo
    from scipy.sparse.linalg import spsolve as _spsolve
except ImportError:
    _coo = _spsolve = None


def _solve_coo(rows, cols, vals, b):
    """Solve H dx = b with H given as COO triplets (duplicates add up). Sparse with scipy, dense otherwise / for small graphs."""
    n = len(b)
    if n > 60 and _coo is not None:
        return _spsolve(_coo((vals, (rows, cols)), shape=(n, n)).tocsc(), b)
    H = np.bincount(rows * n + cols, weights=vals, minlength=n * n).reshape(n, n)
    return np.linalg.solve(H, b)


class PoseGraph:
    def __init__(self):
        self.edges = []        # (i, j, z(3), info(3))
        self.priors = []       # (i, z(3), info(3))
        self.last_error = 0.0

    def add_edge(self, i, j, z, info):
        self.edges.append((i, j, np.asarray(z, float), np.asarray(info, float)))

    def add_prior(self, i, z, info):
        self.priors.append((i, np.asarray(z, float), np.asarray(info, float)))

    def optimize(self, poses, iters=8, anchor0=True):
        """Gauss-Newton. The normal equations are assembled with numpy in one go and solved sparse: the first version built a DENSE
        (3n x 3n) matrix with a Python loop over every edge and prior on every iteration, inside the control tick; with a few hundred
        keyframes + the tag priors one optimisation took 0.7 s (tools/fuzz_core.py --gen 2, random motion). Same maths:
        optimize_reference() is the old code, tests/test_slam_speed.py compares them."""
        x = np.array(poses, float).copy()
        n = len(x)
        if n == 0:
            return x
        E = len(self.edges)
        I = np.array([e[0] for e in self.edges], int) if E else np.zeros(0, int)
        J = np.array([e[1] for e in self.edges], int) if E else np.zeros(0, int)
        Z = np.array([e[2] for e in self.edges], float).reshape(E, 3)
        W = np.array([e[3] for e in self.edges], float).reshape(E, 3)
        Pn = len(self.priors)
        PI = np.array([p[0] for p in self.priors], int) if Pn else np.zeros(0, int)
        PZ = np.array([p[1] for p in self.priors], float).reshape(Pn, 3)
        PW = np.array([p[2] for p in self.priors], float).reshape(Pn, 3)
        k3 = np.arange(3)
        for _ in range(iters):
            rows, cols, vals = [], [], []
            b = np.zeros(3 * n)
            err_sum = 0.0
            if E:
                c, s = np.cos(x[I, 2]), np.sin(x[I, 2])
                dx_, dy_ = x[J, 0] - x[I, 0], x[J, 1] - x[I, 1]
                e = np.stack([c * dx_ + s * dy_ - Z[:, 0], -s * dx_ + c * dy_ - Z[:, 1],
                              (x[J, 2] - x[I, 2] - Z[:, 2] + np.pi) % (2 * np.pi) - np.pi], 1)
                Ji = np.zeros((E, 3, 3))
                Ji[:, 0, 0], Ji[:, 0, 1], Ji[:, 1, 0], Ji[:, 1, 1] = -c, -s, s, -c
                Ji[:, 0, 2], Ji[:, 1, 2], Ji[:, 2, 2] = -s * dx_ + c * dy_, -c * dx_ - s * dy_, -1.0
                Jj = np.zeros((E, 3, 3))
                Jj[:, 0, 0], Jj[:, 0, 1], Jj[:, 1, 0], Jj[:, 1, 1], Jj[:, 2, 2] = c, s, -s, c, 1.0
                WJi, WJj = W[:, :, None] * Ji, W[:, :, None] * Jj
                blocks = ((I, I, np.einsum("eki,ekj->eij", Ji, WJi)), (I, J, np.einsum("eki,ekj->eij", Ji, WJj)),
                          (J, I, np.einsum("eki,ekj->eij", Jj, WJi)), (J, J, np.einsum("eki,ekj->eij", Jj, WJj)))
                for A, B, M in blocks:
                    rows.append((3 * A[:, None, None] + k3[None, :, None]).repeat(3, 2).ravel())
                    cols.append((3 * B[:, None, None] + k3[None, None, :]).repeat(3, 1).ravel())
                    vals.append(M.ravel())
                We = W * e
                b += np.bincount((3 * I[:, None] + k3).ravel(), np.einsum("eki,ek->ei", Ji, We).ravel(), 3 * n)
                b += np.bincount((3 * J[:, None] + k3).ravel(), np.einsum("eki,ek->ei", Jj, We).ravel(), 3 * n)
                err_sum += float((e * We).sum())
            if Pn:
                pe = np.stack([x[PI, 0] - PZ[:, 0], x[PI, 1] - PZ[:, 1], (x[PI, 2] - PZ[:, 2] + np.pi) % (2 * np.pi) - np.pi], 1)
                idx = (3 * PI[:, None] + k3).ravel()
                rows.append(idx)
                cols.append(idx)
                vals.append(PW.ravel())
                b += np.bincount(idx, (PW * pe).ravel(), 3 * n)
                err_sum += float((pe * PW * pe).sum())
            diag = np.full(3 * n, 1e-6)
            if anchor0 and not Pn:
                diag[:3] += 1e4
            rows.append(np.arange(3 * n))
            cols.append(np.arange(3 * n))
            vals.append(diag)
            dx = -_solve_coo(np.concatenate(rows), np.concatenate(cols), np.concatenate(vals), b)
            x += dx.reshape(n, 3)
            x[:, 2] = (x[:, 2] + np.pi) % (2 * np.pi) - np.pi
            self.last_error = err_sum
            if np.abs(dx).max() < 1e-5:
                break
        return x

    def optimize_reference(self, poses, iters=8, anchor0=True):
        """The original dense, looped Gauss-Newton (kept as the reference for tests/test_slam_speed.py)."""
        x = np.array(poses, float).copy()
        n = len(x)
        for _ in range(iters):
            H = np.zeros((3 * n, 3 * n))
            b = np.zeros(3 * n)
            err_sum = 0.0
            for i, j, z, info in self.edges:
                c, s = math.cos(x[i, 2]), math.sin(x[i, 2])
                Rt = np.array([[c, s], [-s, c]])
                d = x[j, :2] - x[i, :2]
                e = np.array([*(Rt @ d - z[:2]), wrap(x[j, 2] - x[i, 2] - z[2])])
                dRt = np.array([[-s, c], [-c, -s]])
                Ji = np.zeros((3, 3))
                Jj = np.zeros((3, 3))
                Ji[:2, :2] = -Rt
                Ji[:2, 2] = dRt @ d
                Ji[2, 2] = -1
                Jj[:2, :2] = Rt
                Jj[2, 2] = 1
                Wm = np.diag(info)
                ii, jj = slice(3 * i, 3 * i + 3), slice(3 * j, 3 * j + 3)
                H[ii, ii] += Ji.T @ Wm @ Ji
                H[ii, jj] += Ji.T @ Wm @ Jj
                H[jj, ii] += Jj.T @ Wm @ Ji
                H[jj, jj] += Jj.T @ Wm @ Jj
                b[ii] += Ji.T @ Wm @ e
                b[jj] += Jj.T @ Wm @ e
                err_sum += float(e @ Wm @ e)
            for i, z, info in self.priors:
                e = np.array([*(x[i, :2] - z[:2]), wrap(x[i, 2] - z[2])])
                Wm = np.diag(info)
                ii = slice(3 * i, 3 * i + 3)
                H[ii, ii] += Wm
                b[ii] += Wm @ e
                err_sum += float(e @ Wm @ e)
            if anchor0 and not self.priors:
                H[:3, :3] += np.eye(3) * 1e4
            H += np.eye(3 * n) * 1e-6
            dx = -_solve(H, b)
            x += dx.reshape(n, 3)
            x[:, 2] = (x[:, 2] + np.pi) % (2 * np.pi) - np.pi
            self.last_error = err_sum
            if np.abs(dx).max() < 1e-5:
                break
        return x


# ----------------------------------------------------------------------------- SLAM manager
class Slam:
    def __init__(self, cfg, log=None):
        self.cfg, self.c = cfg, cfg["slam"]
        self.log = log or (lambda *a, **k: None)
        self.matcher = ScanMatcher(self.c)
        self.nodes = []           # dict(pose, applied, odo, pts, w, t)
        self.graph = PoseGraph()
        self.field = None
        self._field_scan = -1
        self._pv = -1
        self.last = dict(score=0.0, accepted=False, sig=None, n_pts=0)
        self.rebuilding = False
        self.rebuilt = None
        self.sync = bool((cfg.get("runtime") or {}).get("deterministic", False))      # tests: no wall-clock dependence (runtime.deterministic)
        self.stats = dict(matches=0, accepted=0, rejected=0, loops=0, keyframes=0, optimisations=0)

    # ------------------------------------------------------------------ preparation
    def prep_points(self, xy, lidar_xy=(0.0, 0.0)):
        """Subsample and range-limit the scan; weights fall with range (far points are noisier)."""
        c = self.c
        if len(xy) == 0:
            return xy, np.zeros(0)
        r = np.hypot(xy[:, 0] - lidar_xy[0], xy[:, 1] - lidar_xy[1])
        keep = (r > 0.2) & (r < c["max_match_range_m"])
        xy, r = xy[keep], r[keep]
        if len(xy) > c["max_points"]:
            idx = np.linspace(0, len(xy) - 1, c["max_points"]).astype(int)
            xy, r = xy[idx], r[idx]
        w = 1.0 / (1.0 + (r / c["range_w0_m"]) ** 2)
        return xy, w

    def update_field(self, grid):
        if self.field is None or grid.scans - self._field_scan >= self.c["field_every_scans"] or grid.prior_version != self._pv:
            self.field = LikelihoodField(grid.visible_occupied(), grid.res, (grid.ox, grid.oy))
            self._field_scan, self._pv = grid.scans, grid.prior_version

    # ------------------------------------------------------------------ per scan
    def match_scan(self, t, pose, sigma_pos, sigma_yaw, xy, grid, lidar_xy=(0.0, 0.0), min_points=None):
        """Scan-to-map match around `pose` (filter estimate). Returns dict(z=(x,y,yaw), sig, score) or None."""
        c = self.c
        pts, w = self.prep_points(xy, lidar_xy)
        self.last = dict(score=0.0, accepted=False, sig=None, n_pts=len(pts))
        if len(pts) < (c["min_points"] if min_points is None else min_points):
            return None
        self.update_field(grid)
        if self.field.n_occ < 30:
            return None
        win_xy = float(np.clip(3.0 * sigma_pos + 0.06, 0.12, c["max_window_m"]))
        win_th = float(np.clip(3.0 * sigma_yaw + 0.03, 0.06, c["max_window_rad"]))
        pose_m, score, sig = self.matcher.match(self.field, pose, pts, w, win_xy, win_th)
        self.stats["matches"] += 1
        ok = score >= c["min_score"]
        jump = math.hypot(*(pose_m[:2] - np.asarray(pose[:2])))
        if jump > 0.95 * win_xy and score < c["min_score"] + 0.15:      # optimum at the window edge: likely a wrong local optimum
            ok = False
        self.last = dict(score=round(score, 3), accepted=ok, sig=tuple(round(s, 3) for s in sig), n_pts=len(pts), jump=round(jump, 3),
                         window=round(win_xy, 2))
        self.stats["accepted" if ok else "rejected"] += 1
        return dict(z=pose_m, sig=sig, score=score) if ok else None

    # ------------------------------------------------------------------ keyframes + loop closure
    def maybe_keyframe(self, t, pose, xy, lidar_xy=(0.0, 0.0), prior=None, min_points=None):
        """Add a keyframe when we moved far enough. Returns True if added. `pose` = current best estimate."""
        c = self.c
        pose = np.asarray(pose, float)
        if self.nodes:
            last = self.nodes[-1]["pose"]
            if math.hypot(*(pose[:2] - last[:2])) < c["kf_dist_m"] and abs(wrap(pose[2] - last[2])) < c["kf_angle_rad"]:
                return False
        pts, w = self.prep_points(xy, lidar_xy)
        if len(pts) < (c["min_points"] if min_points is None else min_points):
            return False
        node = dict(pose=pose.copy(), applied=pose.copy(), odo=pose.copy(), pts=pts, w=w, t=t)
        self.nodes.append(node)
        k = len(self.nodes) - 1
        self.stats["keyframes"] += 1
        if k > 0:
            prev = self.nodes[k - 1]
            rel = relative(prev["odo"], node["odo"])
            d = math.hypot(rel[0], rel[1])
            sx = c["odo_sigma_xy"] + c["odo_sigma_rel"] * d
            sth = c["odo_sigma_th"] + c["odo_sigma_th_rel"] * abs(rel[2])
            self.graph.add_edge(k - 1, k, rel, [1 / sx ** 2, 1 / sx ** 2, 1 / sth ** 2])
        if prior is not None:
            z, sig = prior
            self.graph.add_prior(k, z, [1 / max(sig[0], 0.01) ** 2, 1 / max(sig[1], 0.01) ** 2, 1 / max(sig[2], 0.005) ** 2])
        return True

    def add_prior_now(self, z, sig, pose_now):
        """Absolute constraint (tag fix / map match) on the newest keyframe, transformed from the current pose."""
        if not self.nodes:
            return
        n = self.nodes[-1]
        T_node_now = relative(n["odo"], np.asarray(pose_now, float))
        z_node = compose(np.asarray(z, float), inverse(T_node_now))
        self.graph.add_prior(len(self.nodes) - 1, z_node, [1 / max(sig[0], 0.01) ** 2, 1 / max(sig[1], 0.01) ** 2, 1 / max(sig[2], 0.005) ** 2])

    def move_since(self, first, T, until=None):
        """A correction: the keyframes from index `first` on (before `until`) were placed with a pose that was wrong by the world transform T. They (and their
        priors) move by it; older ones stay. The odometry edge across the border is taken anew."""
        first, end = max(int(first), 0), len(self.nodes) if until is None else min(int(until), len(self.nodes))
        if first >= end:
            return 0

        def inside(i):
            return first <= i < end
        for n in self.nodes[first:end]:
            for key in ("pose", "applied", "odo"):
                n[key] = compose(T, n[key])
        g = self.graph
        g.edges = [(i, j, relative(self.nodes[i]["odo"], self.nodes[j]["odo"]) if inside(i) != inside(j) else z, info) for i, j, z, info in g.edges]
        g.priors = [(i, compose(T, z) if inside(i) else z, info) for i, z, info in g.priors]
        self.field = None
        return end - first

    def _world_pts(self, node):
        c, s = math.cos(node["pose"][2]), math.sin(node["pose"][2])
        p = node["pts"]
        return np.stack([node["pose"][0] + c * p[:, 0] - s * p[:, 1], node["pose"][1] + s * p[:, 0] + c * p[:, 1]], 1)

    def find_loop(self):
        """Try to close a loop for the newest keyframe against an old one nearby. Returns a correction dict or None."""
        c = self.c
        if not c["loop_closure"] or len(self.nodes) < c["loop_min_gap"] + 2:
            return None
        k = len(self.nodes) - 1
        nk = self.nodes[k]
        linked = {e[0] for e in self.graph.edges if e[1] == k} | {e[1] for e in self.graph.edges if e[0] == k}
        cands = [j for j in range(0, k - c["loop_min_gap"]) if j not in linked and
                 math.hypot(*(self.nodes[j]["pose"][:2] - nk["pose"][:2])) < c["loop_radius_m"]]
        best = None
        t_end = self._loop_deadline()
        lim = float(c.get("loop_max_sigma_m", 0.5))
        for j in cands[-6:]:
            if time.perf_counter() > t_end:                 # the rest get their chance at the next keyframe
                self.stats["loop_budget_cut"] = self.stats.get("loop_budget_cut", 0) + 1
                break                                    # runs in the control tick: up to 6 matches took 124 ms (fuzz_core --gen 2)
            P = np.vstack([self._world_pts(self.nodes[q]) for q in range(max(0, j - 1), min(k - 1, j + 2))])
            lo, hi = P.min(axis=0) - 1.0, P.max(axis=0) + 1.0
            res = 0.05
            wd, hd = int((hi[0] - lo[0]) / res) + 1, int((hi[1] - lo[1]) / res) + 1
            if wd * hd > 4_000_000:
                continue
            occ = np.zeros((hd, wd), np.uint8)
            ix, iy = ((P[:, 0] - lo[0]) / res).astype(int), ((P[:, 1] - lo[1]) / res).astype(int)
            occ[np.clip(iy, 0, hd - 1), np.clip(ix, 0, wd - 1)] = 1
            field = LikelihoodField(cv2.dilate(occ, np.ones((2, 2), np.uint8)) > 0, res, lo)
            pose_m, score, sig = self.matcher.match(field, nk["pose"], nk["pts"], nk["w"], 0.45, 0.25)
            if sig[0] > lim or sig[1] > lim:                 # flat optimum along a wall: it would slide the pose, not close a loop
                self.stats["loop_degenerate"] = self.stats.get("loop_degenerate", 0) + 1
                continue
            if score >= c["loop_min_score"] and (best is None or score > best[0]):
                best = (score, j, pose_m, sig)
        if best is None:
            return None
        score, j, pose_m, sig = best
        rel = relative(self.nodes[j]["pose"], pose_m)
        info = 1.0 / np.array([0.03 + 0.12 * (1 - score)] * 2 + [0.02 + 0.08 * (1 - score)]) ** 2
        self.graph.add_edge(j, k, rel, info)
        self.stats["loops"] += 1
        new = self.graph.optimize(np.array([n["pose"] for n in self.nodes]))
        self.stats["optimisations"] += 1
        for n, p in zip(self.nodes, new):
            n["pose"] = p
        T = compose(self.nodes[k]["pose"], inverse(self.nodes[k]["applied"]))     # world correction for the newest keyframe
        for n in self.nodes:
            n["applied"] = n["pose"].copy()
        self.log(f"loop closure keyframe {k} <-> {j}, score {score:.2f}, correction ({T[0]:+.2f}, {T[1]:+.2f}, {math.degrees(T[2]):+.1f} deg)", "INFO", "slam")
        return dict(T=T, score=score, j=j, k=k, sigma=0.04 + 0.1 * (1 - score))

    def optimize_all(self):
        """Periodic optimisation (priors from tags / map matches keep the graph anchored even without loops)."""
        if len(self.nodes) < 3 or not (self.graph.priors or self.graph.edges):
            return None
        new = self.graph.optimize(np.array([n["pose"] for n in self.nodes]), iters=5)
        self.stats["optimisations"] += 1
        for n, p in zip(self.nodes, new):
            n["pose"] = p
        k = len(self.nodes) - 1
        T = compose(self.nodes[k]["pose"], inverse(self.nodes[k]["applied"]))
        for n in self.nodes:
            n["applied"] = n["pose"].copy()
        return T

    def _loop_deadline(self):
        """perf_counter() value after which the loop-closure search stops trying candidates (inf in deterministic mode: the wall clock must not decide)."""
        if self.sync:
            return float("inf")
        return time.perf_counter() + float(self.c.get("loop_budget_ms", 60.0)) / 1000.0

    # ------------------------------------------------------------------ map rebuild (background)
    def rebuild_async(self, make_grid):
        if self.rebuilding or not self.nodes:
            return
        self.rebuilding = True
        snap = [(n["pose"].copy(), n["pts"]) for n in self.nodes]

        def work():
            try:
                from .mathutil import Pose2D
                g = make_grid()
                for pose, pts in snap:
                    g.integrate(Pose2D(*pose), pts, free=True)
                self.rebuilt = g
                self.log(f"map rebuilt from {len(snap)} keyframes", "INFO", "slam")
            except Exception as e:
                self.log(f"map rebuild failed: {e!r}", "ERROR", "slam")
            finally:
                self.rebuilding = False
        if self.sync:                      # deterministic: the rebuilt grid is swapped in at the same tick on every run
            work()
        else:
            threading.Thread(target=work, daemon=True, name="slam-rebuild").start()

    def take_rebuilt(self):
        g, self.rebuilt = self.rebuilt, None
        return g

    def trajectory(self):
        return [(float(n["pose"][0]), float(n["pose"][1])) for n in self.nodes]

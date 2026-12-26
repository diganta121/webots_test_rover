"""Time-optimal routes over ground of different speed.

The rover drives slower on worse ground, so the quickest way is not the shortest one: it bends where the ground changes, exactly like light at a
glass surface (Snell: sin a1 / v1 = sin a2 / v2). A grid search that steps to 8 neighbours cannot do that, its headings are multiples of 45 deg.
Here the travel time T to the goal is computed for the whole map from the eikonal equation

        |grad T| = 1 / v(x, y)

(fast sweeping, Godunov upwind differences) and the route follows -grad T from the start. Fermat's principle, and with it Snell's law, holds by
construction; tests/test_fastpath.py checks the angles and the times against the exact solution.

  fastest   v = terrain.speed_factor of the ground class x robot.v_max_mps
  optimal   the same time plus a risk price per metre (terrain.route.risk, clearance): takes a slightly longer way over better ground

Obstacles, craters and occupied grid cells are grown by the rover's radius first (too steep ground is not: its slope is measured over the footprint). Isotropic: up and down a slope cost the
same. Pure functions, no state, no clock.
"""
import math

import cv2
import numpy as np

from . import classes as K

INF = np.inf
BIG = 1e12
_DIAGS = {}


def _diagonals(ny, nx):
    """Flat indices (padded array) of the cells on each anti-diagonal, for the four sweep directions. Cells on one anti-diagonal do not depend on
    each other, so a whole diagonal is updated at once."""
    key = (ny, nx)
    if key not in _DIAGS:
        iy, ix = np.mgrid[0:ny, 0:nx]
        out = []
        for fy, fx in ((0, 0), (0, 1), (1, 0), (1, 1)):
            d = (ny - 1 - iy if fy else iy) + (nx - 1 - ix if fx else ix)
            order = np.argsort(d.ravel(), kind="stable")
            flat = ((iy + 1) * (nx + 2) + ix + 1).ravel()[order]
            out.append(np.split(flat, np.cumsum(np.bincount(d.ravel()))[:-1]))
        if len(_DIAGS) > 4:
            _DIAGS.clear()
        _DIAGS[key] = out
    return _DIAGS[key]


def travel_time(slow, goal, res, max_iter=40, tol=1e-4, near_cells=3.0):
    """T (ny, nx): least time from every cell centre to `goal` = (col, row) in cells (float). slow: time per metre, inf = blocked."""
    ny, nx = slow.shape
    W = nx + 2
    F = np.full((ny + 2, W), INF)
    F[1:-1, 1:-1] = slow * res
    F = F.ravel()
    T = np.full(F.shape, BIG)                               # a large number instead of inf: no nan in the differences, and faster
    gx, gy = goal
    c, r = int(round(gx)), int(round(gy))
    if not (0 <= c < nx and 0 <= r < ny) or not np.isfinite(slow[r, c]):
        return np.full((ny, nx), INF)
    # exact times close to the goal (straight lines on even ground): the first-order scheme is worst at the point source
    k = int(math.ceil(near_cells))
    yy, xx = np.mgrid[max(0, r - k):min(ny, r + k + 1), max(0, c - k):min(nx, c + k + 1)]
    box, dist = slow[yy, xx], np.hypot(xx - gx, yy - gy)
    near = dist <= near_cells
    if np.isfinite(box[near]).all() and np.ptp(box[near]) < 1e-9:
        T[((yy + 1) * W + xx + 1)[near]] = dist[near] * res * box[near]
    else:
        T[(r + 1) * W + c + 1] = math.hypot(c - gx, r - gy) * res * slow[r, c]
    sweeps = []
    for diag in _diagonals(ny, nx):
        ds = [d[np.isfinite(F[d])] for d in diag]
        sweeps.append([(d, d - 1, d + 1, d - W, d + W, F[d], 2.0 * F[d] ** 2) for d in ds if len(d)])
    for _ in range(max_iter):
        before = T.copy()
        for sw in sweeps:
            for d, left, right, up, down, h, hh in sw:
                x = np.minimum(T.take(left), T.take(right))
                y = np.minimum(T.take(up), T.take(down))
                diff = x - y
                # both neighbours count when they differ by less than one cell's time, else the wave comes along one axis
                t = np.where(np.abs(diff) < h, 0.5 * (x + y + np.sqrt(np.maximum(hh - diff * diff, 0.0))), np.minimum(x, y) + h)
                T[d] = np.minimum(T.take(d), t)
        if float((before - T).max()) < tol:
            break
    T[T >= 0.5 * BIG] = INF
    return T.reshape(ny + 2, W)[1:-1, 1:-1]


def _gradient(T):
    """Upwind gradient per cell (per cell width), pointing to larger T; 0 in blocked cells."""
    P = np.pad(T, 1, constant_values=INF)
    c = P[1:-1, 1:-1]
    ok = np.isfinite(c)
    out = []
    for lo, hi in ((P[1:-1, :-2], P[1:-1, 2:]), (P[:-2, 1:-1], P[2:, 1:-1])):
        with np.errstate(invalid="ignore"):
            use_lo = lo <= hi
            best = np.where(use_lo, lo, hi)
            g = np.where(ok & (best < c), (c - np.where(np.isfinite(best), best, 0.0)) * np.where(use_lo, 1.0, -1.0), 0.0)
        out.append(g)
    return out


def descend(T, start, goal, step=0.4, max_len=None):
    """Route (N, 2) in cells from start to goal along -grad T, or None. start / goal = (col, row), float."""
    ny, nx = T.shape
    gx, gy = _gradient(T)
    norm = np.hypot(gx, gy)
    with np.errstate(invalid="ignore", divide="ignore"):
        ux, uy = np.where(norm > 0, gx / norm, 0.0), np.where(norm > 0, gy / norm, 0.0)
    free = np.isfinite(T)
    x, y = float(start[0]), float(start[1])
    pts = [(x, y)]
    n_max = int((max_len or 6 * (nx + ny)) / step)
    grid_steps = 0                                          # after a stall (two equally good ways): follow single cells for a while
    for _ in range(n_max):
        if math.hypot(x - goal[0], y - goal[1]) <= 1.0:
            pts.append((float(goal[0]), float(goal[1])))
            return np.array(pts)
        ix, iy = int(math.floor(x)), int(math.floor(y))
        vx = vy = 0.0
        for j, i in ((iy, ix), (iy, ix + 1), (iy + 1, ix), (iy + 1, ix + 1)):          # bilinear, free cells only
            if 0 <= j < ny and 0 <= i < nx and free[j, i]:
                w = (1 - abs(x - i)) * (1 - abs(y - j))
                vx += w * ux[j, i]
                vy += w * uy[j, i]
        n = math.hypot(vx, vy)
        nxt = None
        if n > 1e-6:
            q = (x - step * vx / n, y - step * vy / n)
            j, i = int(round(q[1])), int(round(q[0]))
            if 0 <= j < ny and 0 <= i < nx and free[j, i]:
                nxt = q
        cj, ci = int(round(y)), int(round(x))
        if grid_steps == 0 and (nxt is None or (len(pts) > 4 and math.hypot(nxt[0] - pts[-3][0], nxt[1] - pts[-3][1]) < 1.2 * step)):
            grid_steps = 6                                  # blocked corner, or going to and fro on the ridge between two equally quick ways
        if grid_steps:
            grid_steps -= 1
            best = (T[cj, ci] if 0 <= cj < ny and 0 <= ci < nx and free[cj, ci] else INF, None)
            for dj in (-1, 0, 1):
                for di in (-1, 0, 1):
                    j, i = cj + dj, ci + di
                    if (dj or di) and 0 <= j < ny and 0 <= i < nx and free[j, i] and T[j, i] < best[0]:
                        if dj and di and not (free[cj, i] and free[j, ci]):
                            continue                                                     # no cutting across a blocked corner
                        best = (T[j, i], (float(i), float(j)))
            nxt = best[1]
            if nxt is None:
                return None
        x, y = nxt
        pts.append((x, y))
    return None


def route_time(path, slow, res):
    """Time (or cost) along a route given in cells, sampled finely; inf when it touches a blocked cell."""
    P = np.asarray(path, float)
    if len(P) < 2:
        return 0.0
    seg = np.diff(P, axis=0)
    L = np.hypot(seg[:, 0], seg[:, 1])
    tot = 0.0
    for p, d, l in zip(P[:-1], seg, L):
        n = max(1, int(math.ceil(l / 0.2)))
        q = p + d * ((np.arange(n) + 0.5) / n)[:, None]
        i, j = np.rint(q[:, 0]).astype(int), np.rint(q[:, 1]).astype(int)
        if (i < 0).any() or (j < 0).any() or (i >= slow.shape[1]).any() or (j >= slow.shape[0]).any():
            return INF
        tot += float(slow[j, i].sum()) * l / n * res
    return tot


def simplify(path, slow, res, tol=0.002):
    """Fewer points, same time: a shortcut is taken only when it costs at most `tol` more than the piece it replaces and hits nothing."""
    P = np.asarray(path, float)
    if len(P) < 3:
        return P
    cum = np.concatenate([[0.0], np.cumsum([route_time(P[k:k + 2], slow, res) for k in range(len(P) - 1)])])
    out, i = [0], 0
    while i < len(P) - 1:
        lo, hi, j = i + 1, len(P) - 1, i + 1
        k = 2
        while i + k <= hi and route_time(P[[i, i + k]], slow, res) <= (cum[i + k] - cum[i]) * (1 + tol) + 1e-9:
            j, k = i + k, k * 2
        for s in range(min(hi, i + k), j, -max(1, (min(hi, i + k) - j) // 12)):
            if route_time(P[[i, s]], slow, res) <= (cum[s] - cum[i]) * (1 + tol) + 1e-9:
                j = s
                break
        out.append(j)
        i = j
    return P[out]


def slowness(cls, res, cfg, radius_m, blocked=None, mode="fastest", extra=None):
    """(time per metre, cost per metre) on the class grid; inf = not drivable. blocked: more impassable cells (bool). radius_m: rover radius.
    extra: more cost per metre, in shares of the time on easy ground (places where the rover was stopped, ladder.py); never a wall."""
    tc = cfg["terrain"]
    sp, rt = tc["speed_factor"], tc["route"]
    v = float(cfg["robot"]["v_max_mps"])
    fac = np.array([sp["unknown"], sp["easy"], sp["medium"], sp["hard"], 0.0, 0.0, 0.0], float)
    steep = cls == K.STEEP                                  # forbidden for the rover's centre only: the slope is already a mean over its footprint
    bad = np.isin(cls, (K.OBSTACLE, K.CRATER))
    if blocked is not None:
        bad = bad | np.asarray(blocked, bool)
    d = cv2.distanceTransform((~bad).astype(np.uint8), cv2.DIST_L2, 5) * res if bad.any() else np.full(cls.shape, 1e3, np.float32)
    lethal = bad | steep | (d <= radius_m)
    speed = np.maximum(fac[cls] * v, float(sp["min_mps"]))
    time = np.where(lethal, INF, 1.0 / speed)
    more = 0.0 if extra is None else np.asarray(extra, float) / v
    if mode == "fastest":
        return time, time + more
    rk = rt["risk"]
    risk = np.array([rk["unknown"], 0.0, rk["medium"], rk["hard"], 0.0, 0.0, 0.0], float)[cls]
    clr = float(rt["clearance_m"])
    near = np.clip(1.0 - (d - radius_m) / clr, 0.0, 1.0) if clr > 0 else 0.0
    k = float(rt.get("steep_gain", 0.0))                   # the centre stays off steep ground, but a corner of the body would hang over it: dearer, never closed
    if k > 0.0 and steep.any():
        ds = cv2.distanceTransform((~steep).astype(np.uint8), cv2.DIST_L2, 5) * res
        near = near + k * np.clip(1.0 - ds / (radius_m + float(rt.get("steep_margin_m", 0.1))), 0.0, 1.0)
    return time, time + (risk + float(rt["clearance_gain"]) * near) / v + more


def _areas(cost):
    """Labels of the connected drivable areas (4 neighbours, as the travel time spreads); 0 = not drivable."""
    return cv2.connectedComponents(np.isfinite(cost).astype(np.uint8), connectivity=4)[1]


def nearest_reachable(cls, res, origin, start, goal, cfg, radius_m, blocked=None, mode=None, gain_m=0.4, extra=None):
    """The reachable point (world metres) nearest to a goal no way leads to, or None when no reachable point is at least gain_m nearer than the start.
    Among points about equally near (0.3 m) the one next to the rover."""
    _time, cost = slowness(cls, res, cfg, radius_m, blocked, mode or cfg["terrain"]["route"]["mode"], extra)
    ny, nx = cls.shape
    s = ((start[0] - origin[0]) / res - 0.5, (start[1] - origin[1]) / res - 0.5)
    jj, ii = np.nonzero(np.isfinite(cost))
    if not len(jj):
        return None
    k = int(np.argmin(np.hypot(ii - s[0], jj - s[1])))
    if math.hypot(ii[k] - s[0], jj[k] - s[1]) * res > radius_m + 0.15:
        return None
    lab = _areas(cost)
    jj, ii = np.nonzero(lab == lab[jj[k], ii[k]])
    x, y = origin[0] + (ii + 0.5) * res, origin[1] + (jj + 0.5) * res
    d = np.hypot(x - goal[0], y - goal[1])
    if d.min() > math.dist(start, goal) - gain_m:
        return None
    near = np.nonzero(d <= d.min() + 0.3)[0]
    q = near[int(np.argmin(np.hypot(x[near] - start[0], y[near] - start[1])))]
    return float(x[q]), float(y[q])


def turn_time(angle, rt):
    """Seconds a turn from the rover's heading to the first piece of the way costs: up to turn_free_deg Pure Pursuit bends into it while driving
    (a third of the price), above that it turns on the spot. 2.65 s per 90 deg in Webots (148 turns, 2026-12-25)."""
    a = np.abs((np.asarray(angle, float) + math.pi) % (2 * math.pi) - math.pi)
    k = float(rt.get("turn_s_per_90deg", 0.0)) / (0.5 * math.pi)
    return k * np.where(a > math.radians(float(rt.get("turn_free_deg", 45.0))), a, a / 3.0)


def _leave(T, cost, s, yaw, rt, res, n=48):
    """The point a first straight piece leads to, when the start heading is taken into account: least turn + piece + T from there. None = no better than
    following T from the start. The eikonal equation has no heading in it, so only the start is treated."""
    r = float(rt.get("turn_look_m", 0.6)) / res
    a = np.arange(n) * 2 * math.pi / n
    best, at = math.inf, None
    for k in range(n):
        q = (s[0] + r * math.cos(a[k]), s[1] + r * math.sin(a[k]))
        i, j = int(round(q[0])), int(round(q[1]))
        if not (0 <= i < T.shape[1] and 0 <= j < T.shape[0]) or not np.isfinite(T[j, i]):
            continue
        c = route_time([s, q], cost, res) + float(T[j, i]) + float(turn_time(a[k] - yaw, rt))
        if c < best:
            best, at = c, q
    return at


def smooth(path, slow, res, reach_m=0.45, step_m=0.1):
    """Corners rounded over reach_m, so that Pure Pursuit follows without stopping to turn. A point is moved only where the new place costs about the
    same; ends stay. path (N, 2) in cells."""
    P = np.asarray(path, float)
    if len(P) < 3:
        return P
    L = np.concatenate([[0.0], np.cumsum(np.hypot(*np.diff(P, axis=0).T))]) * res
    if L[-1] < 4 * step_m:
        return P
    s = np.linspace(0.0, L[-1], int(L[-1] / step_m) + 2)
    Q = np.column_stack([np.interp(s, L, P[:, 0]), np.interp(s, L, P[:, 1])])
    k = max(1, int(reach_m / step_m / 2))
    M = Q.copy()
    for i in range(1, len(Q) - 1):
        h = min(k, i, len(Q) - 1 - i)
        M[i] = Q[i - h:i + h + 1].mean(axis=0)
    ix, iy = np.clip(np.rint(M[:, 0]).astype(int), 0, slow.shape[1] - 1), np.clip(np.rint(M[:, 1]).astype(int), 0, slow.shape[0] - 1)
    ox, oy = np.clip(np.rint(Q[:, 0]).astype(int), 0, slow.shape[1] - 1), np.clip(np.rint(Q[:, 1]).astype(int), 0, slow.shape[0] - 1)
    with np.errstate(invalid="ignore"):
        bad = ~(slow[iy, ix] <= 1.3 * slow[oy, ox])
    M[bad] = Q[bad]
    a, b = route_time(M, slow, res), route_time(Q, slow, res)
    return M if np.isfinite(a) and a <= 1.03 * b + 1e-9 else P


def plan(cls, res, origin, start, goal, cfg, radius_m, blocked=None, mode=None, extra=None, yaw=None):
    """Route from start to goal (world metres). dict(ok, path (N,2) m, time_s, cost, length_m, T, mode, why). Never raises for a missing way."""
    mode = mode or cfg["terrain"]["route"]["mode"]
    time, cost = slowness(cls, res, cfg, radius_m, blocked, mode, extra)
    ny, nx = cls.shape
    to_c = lambda p: ((p[0] - origin[0]) / res - 0.5, (p[1] - origin[1]) / res - 0.5)              # noqa: E731
    s, g = to_c(start), to_c(goal)

    def free_near(p, M, r_cells=int(math.ceil((radius_m + 0.15) / res))):
        """The point itself, or the nearest cell that is finite in M (drivable; for the start: connected to the goal) when it lies inside a grown obstacle (the rover may stand close to one)."""
        i, j = int(round(p[0])), int(round(p[1]))
        if 0 <= i < nx and 0 <= j < ny and np.isfinite(M[j, i]):
            return p
        j0, j1, i0, i1 = max(0, j - r_cells), min(ny, j + r_cells + 1), max(0, i - r_cells), min(nx, i + r_cells + 1)
        jj, ii = np.nonzero(np.isfinite(M[j0:j1, i0:i1])) if j1 > j0 and i1 > i0 else ([], [])
        if not len(jj):
            return None
        q = np.argmin(np.hypot(ii + i0 - p[0], jj + j0 - p[1]))
        return float(ii[q] + i0), float(jj[q] + j0)

    out = dict(ok=False, path=None, time_s=INF, cost=INF, length_m=INF, T=None, mode=mode, why="")
    g2 = free_near(g, cost)
    if g2 is None:
        return dict(out, why="the goal is inside impassable ground")
    lab = _areas(cost)                                      # no way at all is known in a millisecond, before the travel time is computed
    if free_near(s, np.where(lab == lab[int(round(g2[1])), int(round(g2[0]))], 0.0, INF)) is None:
        return dict(out, why="no drivable way to the goal")
    T = travel_time(cost, g2, res)
    s2 = free_near(s, T)                                    # not merely free: a pocket between two obstacles is free and leads nowhere
    if s2 is None:
        return dict(out, T=T, why="no drivable way to the goal")
    via = _leave(T, cost, s2, yaw, cfg["terrain"]["route"], res) if yaw is not None and math.hypot(s2[0] - g2[0], s2[1] - g2[1]) * res > 1.2 else None
    path = descend(T, s2, g2)
    if via is not None and path is not None:
        p2 = descend(T, via, g2)
        if p2 is not None:
            p2, rt = np.vstack([[s2], p2]), cfg["terrain"]["route"]
            first = lambda P: math.atan2(*(P[min(len(P) - 1, int(0.4 / res))] - P[0])[::-1]) - yaw      # noqa: E731
            if (route_time(p2, cost, res) + float(turn_time(first(p2), rt))) < (route_time(path, cost, res) + float(turn_time(first(path), rt))) - 0.2:
                path = p2
    if path is None:
        return dict(out, T=T, why="the route could not be followed")
    path = simplify(path, cost, res)
    m = np.column_stack([origin[0] + (path[:, 0] + 0.5) * res, origin[1] + (path[:, 1] + 0.5) * res])
    return dict(out, ok=True, path=m, time_s=route_time(path, time, res), cost=route_time(path, cost, res), T=T,
                length_m=float(np.hypot(*np.diff(m, axis=0).T).sum()))

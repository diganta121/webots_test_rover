"""The live route: keeps the best way to the current goal up to date while the floor map grows (planner: fastpath.py).

`update(...)` is called by the core every tick. It hands a copy of the maps to a worker thread at most every `terrain.route.period_s` (inline in the
simulators and tests, so that runs repeat) and returns at once. `result` is the newest answer: both ways are computed, `terrain.route.mode` says
which one is driven, the other one is shown in the 3D view. Nothing here moves the rover: the navigator follows the path, the safety supervisor
decides last.
"""
import math
import threading
import time

import cv2
import numpy as np

from . import classes as K
from . import fastpath as F


def sample_mask(mask, grid, emap):
    """A bool mask of the occupancy grid on the cells of the floor map."""
    if (grid.nx, grid.ny) == (emap.nx, emap.ny) and max(abs(grid.res - emap.res), abs(grid.ox - emap.ox), abs(grid.oy - emap.oy)) < 1e-6:
        return np.asarray(mask, bool).copy()
    x = emap.ox + (np.arange(emap.nx) + 0.5) * emap.res
    y = emap.oy + (np.arange(emap.ny) + 0.5) * emap.res
    ix, iy = np.floor((x - grid.ox) / grid.res).astype(int), np.floor((y - grid.oy) / grid.res).astype(int)
    out = np.zeros((emap.ny, emap.nx), bool)
    okx, oky = (ix >= 0) & (ix < grid.nx), (iy >= 0) & (iy < grid.ny)
    out[np.ix_(oky, okx)] = np.asarray(mask, bool)[np.ix_(iy[oky], ix[okx])]
    return out


def dense(path, step=0.12):
    P = np.asarray(path, float)
    L = np.concatenate([[0.0], np.cumsum(np.hypot(*np.diff(P, axis=0).T))])
    t = np.linspace(0.0, L[-1], max(2, int(math.ceil(L[-1] / step)) + 1))
    return [(float(a), float(b)) for a, b in zip(np.interp(t, L, P[:, 0]), np.interp(t, L, P[:, 1]))]


def _rest(prev, start):
    """The part of the route `prev` still ahead of the rover, beginning where it stands; None when it is too far from it."""
    if prev is None or len(prev) < 2:
        return None
    Q = np.asarray(prev, float)
    d = np.hypot(Q[:, 0] - start[0], Q[:, 1] - start[1])
    k = int(np.argmin(d))
    if d[k] > 0.4 or len(Q) - k < 3:
        return None
    return np.vstack([[start], Q[k + 1:]])


def _bearing(Q, ahead=0.4):
    """Direction (world) of the first `ahead` metres of a way."""
    d = np.hypot(Q[:, 0] - Q[0][0], Q[:, 1] - Q[0][1])
    k = int(np.argmax(d >= ahead)) or len(Q) - 1
    return math.atan2(Q[k][1] - Q[0][1], Q[k][0] - Q[0][0])


def own_track(trail, shape, res, origin, half_m):
    """Cells within half_m of the rover's own track [(x, y), ...] (bool, floor map grid)."""
    own = np.ones(shape, np.uint8)
    for a, b in zip(trail[:-1], trail[1:]):
        if math.dist(a, b) < 0.5:
            p, q = [(int((c[0] - origin[0]) / res), int((c[1] - origin[1]) / res)) for c in (a, b)]
            cv2.line(own, p, q, 0, 1)
    if own.all():
        return np.zeros(shape, bool)
    return cv2.distanceTransform(own, cv2.DIST_L2, 5) * res <= half_m


def on_lane(path, lane, res, origin):
    """Share (0..1) of the route that lies on ground driven before."""
    if lane is None or path is None:
        return 0.0
    P = np.array(dense(path))
    i, j = ((P[:, 0] - origin[0]) / res).astype(int), ((P[:, 1] - origin[1]) / res).astype(int)
    k = (i >= 0) & (j >= 0) & (i < lane.shape[1]) & (j < lane.shape[0])
    return round(float(lane[j[k], i[k]].sum()) / len(P), 2)


def solve(cfg, modes, t, cls, last, res, origin, blocked, start, goal, radius, marks=(), yaw=None, trail=None, prev=None, lane=None, lane_bonus=0.0):
    """One answer (a dict, see Route.result). cfg = plain dict(terrain, robot); modes = which ways to compute, the driven one first. A pure function of
    its arguments: it also runs in the worker process."""
    drive, rc = modes[0], cfg["terrain"]["route"]
    ny, nx = cls.shape
    X, Y = origin[0] + (np.arange(nx) + 0.5) * res, origin[1] + (np.arange(ny) + 0.5) * res
    extra = None
    for x, y, r, k in marks:                                             # where the rover was stopped a short time ago (ladder.py): dearer, never a wall
        extra = np.zeros(cls.shape, np.float32) if extra is None else extra
        d = np.hypot(X[None, :] - x, Y[:, None] - y)
        extra = np.maximum(extra, float(rc.get("mark_cost", 4.0)) * k * np.clip(1.5 - d / r, 0.0, 1.0))
    if trail is not None and len(trail):                                 # ground the rover stood on is no stone and no hole, whatever a later picture says
        own = own_track(trail, cls.shape, res, origin, float(rc.get("trail_m", 0.18)))
        cls = np.where(own & np.isin(cls, K.IMPASSABLE), K.HARSH, cls).astype(np.uint8)
        blocked = None if blocked is None else blocked & ~own
    if lane is not None and lane.any():                                  # driven before without trouble: a little cheaper, so the route settles on it
        extra = (0.0 if extra is None else extra) - np.where(lane, np.float32(min(max(lane_bonus, 0.0), 0.5)), np.float32(0.0))
    P = lambda c, rad, m, g=goal: F.plan(c, res, origin, start, g, cfg, rad, blocked, m, extra, yaw)      # noqa: E731
    ways = {m: P(cls, radius, m) for m in modes}
    steep = False
    level = "full"
    if not ways[drive]["ok"]:
        # There is always a next move (owner 2026-12-25: no more "no path, press Retry"). In this order: slowly over the steepest ground that is allowed at
        # all; through gaps the body just fits; at last the nearest point to the goal that CAN be reached: drive there, look, plan again.
        if last is not None and last.any():
            cls = np.where(last, K.HARSH, cls).astype(np.uint8)
        tight = min(radius, float(rc.get("tight_radius_m", 0.30)))
        tries = ([("steep", radius)] if last is not None and last.any() else []) + ([("tight", tight)] if tight < radius else [])
        for name, rad in tries:
            q = P(cls, rad, drive)
            if q["ok"]:
                ways, steep, level, radius = {drive: q}, bool(last is not None and last.any()), name, rad
                break
        else:
            g2 = F.nearest_reachable(cls, res, origin, start, goal, cfg, tight, blocked, drive, float(rc.get("partial_gain_m", 0.4)), extra)
            q = None if g2 is None else P(cls, tight, drive, g2)
            if q is not None and q["ok"]:
                ways, level, radius = {drive: q}, "partial", tight
    w = ways[drive]
    time_, cost = F.slowness(cls, res, cfg, radius, blocked, w["mode"], extra)
    kept = False
    if w["ok"]:
        cells = lambda Q: (np.asarray(Q, float) - np.array(origin)) / res - 0.5                              # noqa: E731
        metres = lambda Q: np.array(origin) + (np.asarray(Q, float) + 0.5) * res                          # noqa: E731
        way = F.smooth(cells(w["path"]), cost, res)
        old = _rest(prev, start) if level != "partial" else None
        if old is not None:                                              # two ways about equally good: stay on the one being driven
            o = cells(old)
            head = 0.0 if yaw is None else F.turn_time(_bearing(old) - yaw, rc) - F.turn_time(_bearing(metres(way)) - yaw, rc)
            if F.route_time(o, cost, res) + float(head) <= (1.0 + float(rc.get("keep_gain", 0.1))) * w["cost"] + float(rc.get("keep_s", 0.5)):
                way, kept = o, True
        w = dict(w, path=metres(way), time_s=F.route_time(way, time_, res), cost=F.route_time(way, cost, res),
                 length_m=float(np.hypot(*np.diff(metres(way), axis=0).T).sum()))
        ways[drive] = w
    ends = [((p[0] - origin[0]) / res - 0.5, (p[1] - origin[1]) / res - 0.5) for p in (start, goal)]
    line_c, line_t = F.route_time(ends, cost, res), F.route_time(ends, time_, res)
    better = level != "full" or bool(w["ok"] and line_c > (1.0 + float(cfg["terrain"]["route"]["min_gain"])) * w["cost"])
    return dict(t=t, goal=goal, start=start, ok=w["ok"], why=w["why"], steep=steep, level=level, kept=kept, mode=w["mode"], path=dense(w["path"]) if w["ok"] else [],
                time_s=w["time_s"], length_m=w["length_m"], straight_s=line_t, better=better,
                on_lane=on_lane(w["path"], lane, res, origin) if w["ok"] else None,
                shown={m: (None if q["path"] is None else np.asarray(q["path"])) for m, q in ways.items()},
                times={m: q["time_s"] for m, q in ways.items()})


def _quiet():
    import signal
    signal.signal(signal.SIGINT, signal.SIG_IGN)            # Ctrl+C ends the parent, which ends this process


def _plain(x):
    """Config section as plain dicts / lists (the Cfg class and the live world object do not travel to another process)."""
    if isinstance(x, dict):
        return {k: _plain(v) for k, v in x.items()}
    return [_plain(v) for v in x] if isinstance(x, (list, tuple)) else x


class Route:
    def __init__(self, cfg, inline=False, log=None):
        self.cfg, self.inline, self.log = cfg, inline, log or (lambda *a, **k: None)
        self.result = None                      # see _solve
        self.error = ""
        self.ms = 0.0
        self._busy = False
        self._last = (-1e9, None)               # (time of the last request, its goal)
        self.marks = []                         # [(x, y, r, weight 0..1)] places that cost more for a while (ladder.py)
        self.yaw = None                         # the rover's heading (rad), when known: turning on the spot costs time
        self.trail = []                         # where the rover has been (x, y), about every 0.1 m
        self.hurry = False                      # True once: the next route at the next chance, not after period_s
        self._other_t = -1e9                    # when the way that is only shown was computed last
        self._pool = None                       # the worker process
        self._pool_fails = 0                    # in a row; a few are answered by a new process

    def clear(self):
        self.result, self._last = None, (-1e9, None)

    def update(self, t, emap, cls, seen_now, blocked, start, goal, radius_m, suspect=None, slope=None, lane=None):
        """goal None = no leg: the last route is dropped. Returns `result` (None until the first answer for this goal)."""
        if goal is None:
            self.clear()
            return None
        c = self.cfg["terrain"]["route"]
        r = self.result
        if start is not None and (not self.trail or math.dist(self.trail[-1], start) > 0.1):
            self.trail = (self.trail + [(float(start[0]), float(start[1]))])[-int(c.get("trail_n", 1500)):]
        if r is not None and math.dist(r["goal"], goal) > 0.15:
            self.result = r = None
        t0, g0 = self._last
        due = t - t0 >= float(c["period_s"]) * (0.25 if self.hurry else 1.0) or g0 is None or math.dist(g0, goal) > 0.15
        if due and not self._busy:
            self._last = (t, tuple(goal))
            self.hurry = False
            cls = np.array(cls, np.uint8)                    # copies: the maps change while the worker computes
            old = np.isin(cls, K.IMPASSABLE)
            if seen_now is not None:                          # remembered from an earlier run and not seen again: slow, but it never closes the only way
                cls[old & ~np.asarray(seen_now, bool)] = K.HARSH
            if suspect is not None:                           # not seen, may be a hole: only when needed, and slowly
                cls[np.asarray(suspect, bool) & (cls == K.UNKNOWN)] = K.HARSH
            if lane is not None:
                from ..lanes import easier
                cls = easier(cls, lane)
            last = None                                       # last resort: too steep for the planner, not yet for the safety stop
            if slope is not None:
                last = (cls == K.STEEP) & (np.nan_to_num(slope, nan=9.0) <= math.radians(float(c["stop_slope_deg"])))
            prev = r["path"] if r is not None and r["ok"] and r["level"] != "partial" else None
            job = (t, cls, last, float(emap.res), (float(emap.ox), float(emap.oy)), None if blocked is None else np.array(blocked, bool), tuple(start),
                   tuple(goal), float(radius_m), list(self.marks), self.yaw, list(self.trail), prev,
                   None if lane is None else np.array(lane, bool), float((self.cfg.get("lanes") or {}).get("bonus", 0.0)))
            self._busy = True
            if self.inline:
                self._run(job)
            else:
                threading.Thread(target=self._run, args=(job,), daemon=True, name="route").start()
        return self.result

    def _run(self, job):
        t0 = time.perf_counter()
        try:
            r = self._solve(*job)
            if self._last[1] is not None and math.dist(self._last[1], r["goal"]) <= 0.15:
                self.result = r
            self.error = ""
        except Exception as e:                               # noqa: BLE001  advisory: without a route the navigator drives as before
            self.result = None
            if not self.error:
                self.log(f"route planner failed, driving without it: {e!r}", "ERROR", "nav")
            self.error = repr(e)
        finally:
            self.ms = (time.perf_counter() - t0) * 1e3
            self._busy = False

    def _modes(self, t):
        """The driven way always; the other one is only shown: every shown_every_s."""
        drive = self.cfg["terrain"]["route"]["mode"]
        drive = drive if drive in ("fastest", "optimal") else "optimal"
        if t - self._other_t < float(self.cfg["terrain"]["route"].get("shown_every_s", 5.0)) and self.result is not None:
            return [drive]
        self._other_t = t
        return [drive, "fastest" if drive == "optimal" else "optimal"]

    def _solve(self, *job):
        cfg = dict(terrain=_plain(self.cfg["terrain"]), robot=dict(v_max_mps=float(self.cfg["robot"]["v_max_mps"])))
        args = (cfg, self._modes(job[0])) + job
        old = self.result
        if self.inline or not self.cfg["terrain"]["route"].get("own_process", True):
            r = solve(*args)
        else:
            try:
                if self._pool is None:                       # a process of its own: 0.3-1.3 s of small array steps in a thread held Python's lock and
                    import multiprocessing                   # starved the control loop (medium 2026-12-25: tick 85 ms, IMU messages 1 s late, rover held)
                    self._pool = multiprocessing.get_context("spawn").Pool(1, initializer=_quiet)
                r = self._pool.apply_async(solve, args).get(timeout=float(self.cfg["terrain"]["route"].get("solve_timeout_s", 20.0)))
                self._pool_fails = 0
            except Exception as e:                           # noqa: BLE001  the process died or hung: a new one next time; none after 3: this thread
                self._pool_fails += 1
                if self._pool_fails <= 3:
                    self.close()
                    self.log(f"route planner: worker process failed ({e!r}), starting a new one ({self._pool_fails}/3)", "WARN", "nav")
                    raise
                self.log(f"route planner: no worker process ({e!r}), planning in the main process (slower control loop)", "WARN", "nav")
                self.close()
                self.cfg["terrain"]["route"]["own_process"] = False
                r = solve(*args)
        if old is not None and math.dist(old["goal"], r["goal"]) <= 0.15:
            r["shown"] = {**{m: p for m, p in old["shown"].items() if m not in r["shown"]}, **r["shown"]}
            r["times"] = {**old["times"], **r["times"]}
        return r

    def close(self):
        """Stop the worker process."""
        pool, self._pool = self._pool, None
        if pool is not None:
            pool.terminate()

    def status(self):
        r = self.result
        if r is None:
            return dict(on=True, ok=False, error=self.error, ms=round(self.ms))
        f = lambda x: round(float(x), 1) if np.isfinite(x) else None                       # noqa: E731
        return dict(on=True, ok=r["ok"], why=r["why"], mode=r["mode"], level=r["level"], on_lane=r.get("on_lane"), better=r["better"], steep=r["steep"], time_s=f(r["time_s"]), length_m=f(r["length_m"]),
                    straight_s=f(r["straight_s"]), fastest_s=f(r["times"].get("fastest", np.nan)), optimal_s=f(r["times"].get("optimal", np.nan)), ms=round(self.ms), error=self.error)

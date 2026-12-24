"""The live route: keeps the best way to the current goal up to date while the floor map grows (planner: fastpath.py).

`update(...)` is called by the core every tick. It hands a copy of the maps to a worker thread at most every `terrain.route.period_s` (inline in the
simulators and tests, so that runs repeat) and returns at once. `result` is the newest answer: both ways are computed, `terrain.route.mode` says
which one is driven, the other one is shown in the 3D view. Nothing here moves the rover: the navigator follows the path, the safety supervisor
decides last.
"""
import math
import threading
import time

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


class Route:
    def __init__(self, cfg, inline=False, log=None):
        self.cfg, self.inline, self.log = cfg, inline, log or (lambda *a, **k: None)
        self.result = None                      # see _solve
        self.error = ""
        self.ms = 0.0
        self._busy = False
        self._last = (-1e9, None)               # (time of the last request, its goal)

    def clear(self):
        self.result, self._last = None, (-1e9, None)

    def update(self, t, emap, cls, seen_now, blocked, start, goal, radius_m, suspect=None, slope=None):
        """goal None = no leg: the last route is dropped. Returns `result` (None until the first answer for this goal)."""
        if goal is None:
            self.clear()
            return None
        c = self.cfg["terrain"]["route"]
        r = self.result
        if r is not None and math.dist(r["goal"], goal) > 0.15:
            self.result = r = None
        t0, g0 = self._last
        due = t - t0 >= float(c["period_s"]) or g0 is None or math.dist(g0, goal) > 0.15
        if due and not self._busy:
            self._last = (t, tuple(goal))
            cls = np.array(cls, np.uint8)                    # copies: the maps change while the worker computes
            old = np.isin(cls, K.IMPASSABLE)
            if seen_now is not None:                          # remembered from an earlier run and not seen again: slow, but it never closes the only way
                cls[old & ~np.asarray(seen_now, bool)] = K.HARSH
            if suspect is not None:                           # not seen, may be a hole: only when needed, and slowly
                cls[np.asarray(suspect, bool) & (cls == K.UNKNOWN)] = K.HARSH
            last = None                                       # last resort: too steep for the planner, not yet for the safety stop
            if slope is not None:
                last = (cls == K.STEEP) & (np.nan_to_num(slope, nan=9.0) <= math.radians(float(c["stop_slope_deg"])))
            job = (t, cls, last, float(emap.res), (float(emap.ox), float(emap.oy)), None if blocked is None else np.array(blocked, bool), tuple(start),
                   tuple(goal), float(radius_m))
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

    def _solve(self, t, cls, last, res, origin, blocked, start, goal, radius):
        cfg = self.cfg
        ways = {m: F.plan(cls, res, origin, start, goal, cfg, radius, blocked, m) for m in ("fastest", "optimal")}
        steep = False
        if last is not None and last.any() and not ways["optimal"]["ok"]:
            cls = np.where(last, K.HARSH, cls).astype(np.uint8)         # never give up a target: slowly over the steepest ground that is allowed at all
            again = {m: F.plan(cls, res, origin, start, goal, cfg, radius, blocked, m) for m in ("fastest", "optimal")}
            if again["optimal"]["ok"]:
                ways, steep = again, True
        mode = cfg["terrain"]["route"]["mode"]
        w = ways[mode if mode in ways else "optimal"]
        time_, cost = F.slowness(cls, res, cfg, radius, blocked, w["mode"])
        ends = [((p[0] - origin[0]) / res - 0.5, (p[1] - origin[1]) / res - 0.5) for p in (start, goal)]
        line_c, line_t = F.route_time(ends, cost, res), F.route_time(ends, time_, res)
        better = bool(w["ok"] and line_c > (1.0 + float(cfg["terrain"]["route"]["min_gain"])) * w["cost"])
        return dict(t=t, goal=goal, start=start, ok=w["ok"], why=w["why"], steep=steep, mode=w["mode"], path=dense(w["path"]) if w["ok"] else [],
                    time_s=w["time_s"], length_m=w["length_m"], straight_s=line_t, better=better,
                    shown={m: (None if q["path"] is None else np.asarray(q["path"])) for m, q in ways.items()},
                    times={m: q["time_s"] for m, q in ways.items()})

    def status(self):
        r = self.result
        if r is None:
            return dict(on=True, ok=False, error=self.error, ms=round(self.ms))
        f = lambda x: round(float(x), 1) if np.isfinite(x) else None                       # noqa: E731
        return dict(on=True, ok=r["ok"], why=r["why"], mode=r["mode"], better=r["better"], steep=r["steep"], time_s=f(r["time_s"]), length_m=f(r["length_m"]),
                    straight_s=f(r["straight_s"]), fastest_s=f(r["times"]["fastest"]), optimal_s=f(r["times"]["optimal"]), ms=round(self.ms), error=self.error)

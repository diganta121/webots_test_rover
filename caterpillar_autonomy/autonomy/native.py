"""Our own driver on OUR route (explorer mode, docs/agents/PLAN_NATIVE_NAV.md): takes over when Nav2 aborts, goes silent or dies.

Same floor map, same costs, same route as Nav2 gets (terrain/route.py); only the hands on the wheel change. Nothing is planned here. `check` moves the real
outline of the body along the route, tail and turns included, over what the floor map holds NOW: the route was made for a circle, a moment ago.
The safety supervisor comes after it as after everything else. Pure Python and numpy, no clock, no ROS; tests/test_native.py."""
import math

import numpy as np

from .lidar_proc import PathFollower
from .mathutil import clamp, wrap


class Floor:
    """What stands in the way now, on the cells of the floor map: `solid` (rock, hole, occupied; bool) may not touch the body, `steep` (bool or None) not the
    rover's centre. Made by core._floor_now with the rules of the route planner, so a cell the planner cleared is no obstacle here either."""

    def __init__(self, solid, steep, res, origin):
        self.solid, self.steep, self.res, self.origin = solid, steep, float(res), (float(origin[0]), float(origin[1]))


def _turns(a, b, step=math.radians(10.0)):
    """Headings from a to b the short way, without a."""
    d = wrap(b - a)
    n = max(1, int(math.ceil(abs(d) / step)))
    return [a + d * k / n for k in range(1, n + 1)]


def poses_along(path, pose, ahead_m, step=0.05, look_m=0.3):
    """[(x, y, yaw, metres)] the body takes: the turn on the spot into the route, then along it. path [(x, y)] starts near the rover."""
    P = np.vstack([[(pose.x, pose.y)], np.asarray(path, float).reshape(-1, 2)])
    L = np.concatenate([[0.0], np.cumsum(np.hypot(*np.diff(P, axis=0).T))])
    if L[-1] < 1e-6:
        return []
    at = lambda s: (float(np.interp(s, L, P[:, 0])), float(np.interp(s, L, P[:, 1])))      # noqa: E731
    out, yaw = [], float(pose.yaw)
    for s in np.arange(0.0, min(ahead_m, L[-1]) + 1e-9, step):
        (x, y), (u, v) = at(s), at(min(s + look_m, L[-1]))
        to = math.atan2(v - y, u - x) if math.hypot(u - x, v - y) > 0.02 else yaw
        out += [(x, y, a, float(s)) for a in _turns(yaw, to)]
        yaw = to
    return out


def sweep(path, pose, floor, half_len, half_wid, ahead_m, steep_ok=False):
    """'' when the body can follow `path` for ahead_m, else what it would touch, in words. Cells under the body now are left out: they cannot be entered again,
    and a false one must not lock the rover in."""
    way = poses_along(path, pose, ahead_m)
    if floor is None or not way:
        return ""
    A, res, (ox, oy) = np.array(way), floor.res, floor.origin
    r = math.hypot(half_len, half_wid)
    ny, nx = floor.solid.shape
    i0, i1 = max(0, int((A[:, 0].min() - r - ox) / res)), min(nx, int((A[:, 0].max() + r - ox) / res) + 1)
    j0, j1 = max(0, int((A[:, 1].min() - r - oy) / res)), min(ny, int((A[:, 1].max() + r - oy) / res) + 1)
    if i1 > i0 and j1 > j0:
        jj, ii = np.nonzero(floor.solid[j0:j1, i0:i1])
        X, Y = ox + (ii + i0 + 0.5) * res, oy + (jj + j0 + 0.5) * res

        def under(x, y, yaw):
            c, s = np.cos(yaw), np.sin(yaw)
            dx, dy = X[None, :] - x, Y[None, :] - y
            return (np.abs(c * dx + s * dy) < half_len) & (np.abs(-s * dx + c * dy) < half_wid)
        if len(X):
            now = under(np.array([[pose.x]]), np.array([[pose.y]]), np.array([[pose.yaw]]))[0]
            hit = (under(A[:, 0:1], A[:, 1:2], A[:, 2:3]) & ~now[None, :]).any(axis=1)
            if hit.any():
                return f"the body would touch a rock or a hole {A[int(np.argmax(hit)), 3]:.1f} m along the route"
    if floor.steep is not None and not steep_ok:
        F = A[A[:, 3] > half_len]
        i, j = ((F[:, 0] - ox) / res).astype(int), ((F[:, 1] - oy) / res).astype(int)
        ok = (i >= 0) & (j >= 0) & (i < nx) & (j < ny)
        bad = np.nonzero(floor.steep[j[ok], i[ok]])[0]
        if len(bad):
            return f"too steep {F[ok][bad[0], 3]:.1f} m along the route"
    return ""


class NativeDrive:
    """One leg after another on Route.result. `look()` every tick first, then `fresh`, `check()` and `cmd()` may be asked."""

    def __init__(self, cfg):
        ex, a, rb = cfg["explorer"], cfg["approach"], cfg["robot"]
        self.max_age_s = float(((cfg.get("terrain") or {}).get("route") or {}).get("max_age_s", 4.0))
        self.goal_tol_m = float(ex.get("route_goal_tol_m", 0.15))
        self.ahead_m = float((ex.get("handover") or {}).get("check_m", 1.0))
        self.a = a
        self.half_len, self.half_wid = 0.5 * float(rb["length_m"]), 0.5 * float(rb["width_m"])
        self.follower = PathFollower(cfg)
        self.reset()

    def reset(self):
        self.route, self.rest, self.pose, self.S = None, None, None, None
        self._t, self._check = None, (-1e9, None, "")
        self.err = 0.0                     # heading error being turned out (rad), for the navigator's turn guard
        self.at_end = False                # the end of a part-way route

    def look(self, t, pose, route, goal_w, S, floor=None):
        """The rover, the newest route and the goal (arena frame; S = the same in the robot frame) of this tick. floor: () -> Floor; None from it = nothing
        to check the route on, which counts as a hit."""
        self.t, self.pose, self.S, self.floor, self.rest = t, pose, S, floor, None
        r = route
        if not r or not r.get("ok") or pose is None or goal_w is None or t - r["t"] > self.max_age_s or math.dist(r["goal"], goal_w) > self.goal_tol_m:
            self.route = None
            return
        P = r["path"]
        d = [math.dist(p, (pose.x, pose.y)) for p in P]
        k = min(range(len(P)), key=d.__getitem__) if len(P) > 1 else None
        if k is None or d[k] > 0.5:
            self.route = None
            return
        self.route, self.rest = r, P[k:]

    @property
    def fresh(self):
        return self.route is not None

    @property
    def partial(self):
        return self.route is not None and self.route.get("level") == "partial"

    def check(self, every_s=0.0):
        """'' = the body can follow the route from here, else what is in the way (also: no fresh route). Asked again after every_s or for a new route."""
        if self.route is None:
            return "no fresh route"
        t0, r0, why = self._check
        if r0 != self.route["t"] or self.t - t0 >= every_s:
            floor = None if self.floor is None else self.floor()
            why = "no floor map to check the route on" if self.floor is not None and floor is None else sweep(self.rest, self.pose, floor, self.half_len, self.half_wid, self.ahead_m, bool(self.route.get("steep")))
            self._check = (self.t, self.route["t"], why)
        return why

    def cmd(self):
        """(v, w) along the fresh route."""
        a = self.a
        if self._t != self.route["t"]:
            self._t = self.route["t"]
            self.follower.set_path(list(self.rest))
        d = math.hypot(*self.S)
        v, w, done = self.follower.step(self.pose, a["v_max_mps"])
        brake = max(a["v_min_mps"], math.sqrt(2.0 * a["decel_mps2"] * max(d - 0.05, 0.0)))          # as Navigator._approach brakes into a stand-off
        if done and self.partial:
            self.at_end = True
            return 0.0, 0.0
        self.at_end = False
        tx, ty = self.follower.target
        self.err = wrap(math.atan2(ty - self.pose.y, tx - self.pose.x) - self.pose.yaw)
        if done:                                        # the path is finished, the arrival tolerance is not reached yet: the last centimetres straight at the goal
            self.err = math.atan2(self.S[1], self.S[0])
            v = 0.0 if abs(self.err) > math.radians(a["turn_only_deg"]) else min(brake, a["v_max_mps"])
            w = clamp(a["k_w"] * self.err, -a["w_turn_max_rad_s"], a["w_turn_max_rad_s"])
        elif v > 0.0 and not self.partial:
            v = min(v, brake)
        if v == 0.0 and abs(w) < a["w_min_rad_s"]:
            w = math.copysign(a["w_min_rad_s"], self.err)
        return float(v), float(w)

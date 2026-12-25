"""What the rover does when the way it follows is blocked (explorer mode): ONE ladder instead of retries inside retries (docs/PLAN_BT.md).

Before 2026-12-25: Nav2's behaviour tree tried twice, explorer.max_fails 3 times with 2 s between, then a recovery (back off, look around, clear the map), then the
mission started the same leg again. In 13 logged runs the 27 "no path" recoveries helped 0 times and the 25 "turn both ways" at a wall 0 times; what did
help was backing out 0.4 m (16 of 25). So here:

  reroute   mark the blocking spot (a cost that fades, never a wall) and take the next route when it really is another one     at most reroute_s
  back      back out back_m, only over ground known free (floor map, own trail, grid), then reroute                             back_m / speed
  look      a small turn on the spot, only on level ground: new camera view, then reroute                                      look_s
  back_far  as back, farther
  creep     a short way forward, very slowly, when the safety supervisor lets it
  look_other / the other way

A rung whose test says it cannot help is skipped at once. A rung is used once per spot; a block at the same place goes on with the next rung, so nothing is
repeated without something being different. All used = the leg is handed back (the mission then changes the approach side or drives the leg again); when the
rover comes back to the same spot the next ROUND starts with longer moves. The target is never given up here. The safety supervisor still checks every command.
Pure Python, no clock of its own; tests/test_ladder.py."""
import collections
import math

from .mathutil import wrap

RUNGS = ("reroute", "back", "look", "back_far", "creep", "look_other")


MIN_BACK_M = 0.15          # backing out less than this changes nothing


class Spot:
    __slots__ = ("x", "y", "t", "tried", "round")

    def __init__(self, x, y, t):
        self.x, self.y, self.t, self.tried, self.round = x, y, t, [], 1


class Env:
    """What the ladder may ask about the rover, all cheap. rear_free(d): True when the ground d metres behind the tail is known free."""

    def __init__(self, rear_free=None, tilt_deg=0.0, route=None, limit="", nose_down_deg=0.0, back_left_m=math.inf, lane=None, v=0.0, seen_mps=None):
        """nose_down_deg: pitch, + = the nose points down. back_left_m: what the safety supervisor still lets the rover reverse in one run."""
        self.rear_free, self.tilt_deg, self.route, self.limit = rear_free or (lambda d: False), float(tilt_deg), route, limit
        self.lane = lane              # dict(m, back_m, back_far_m, mps): the rover's own fresh track behind it is m long (lanes.py), None = no such record
        self.nose_down_deg, self.back_left_m = float(nose_down_deg), float(back_left_m)
        self.v, self.seen_mps = float(v), seen_mps      # what really goes to the motors; how fast the camera says the rover moves (None = it cannot say)


class StandWatch:
    """Told to drive, but the camera sees the rover standing: it pushes against something the safety check does not see. Easy 3, 2026-12-25: 20 s of that until
    Nav2 gave up. True once the camera has measured less than max_share of the commanded way over window_s. No camera answer, a stop or a reverse = no opinion."""

    def __init__(self, c):
        self.c = {**dict(enabled=False, window_s=5.0, max_share=0.25, min_seen=0.6, min_v_mps=0.05), **(c or {})}
        self.q = collections.deque()                                    # (t, dt, v, seen m/s or None)

    def reset(self):
        self.q.clear()

    def add(self, t, dt, v, seen):
        c = self.c
        if not c["enabled"] or v < float(c["min_v_mps"]):
            self.reset()
            return False
        self.q.append((t, dt, v, seen))
        while t - self.q[0][0] > float(c["window_s"]):
            self.q.popleft()
        if t - self.q[0][0] < 0.95 * float(c["window_s"]):
            return False
        s = [(d, q) for _, d, _, q in self.q if q is not None]
        span, told = sum(d for _, d, _, _ in self.q), sum(d * a for _, d, a, _ in self.q)
        got = sum(d for d, _ in s)
        return got >= float(c["min_seen"]) * span and abs(sum(d * q for d, q in s) / got) * span < float(c["max_share"]) * told


class BlockLadder:
    def __init__(self, c, half_len=0.25, log=None):
        self.c, self.half_len, self.log = c, float(half_len), log or (lambda *a, **k: None)
        self.reset()

    def reset(self):
        self.spots, self.marks = [], []
        self.stop()
        self.used = {}                       # rung -> [times used, times the rover got on afterwards]
        self.last = ""                       # text of the last rung (status)

    def stop(self):
        self.rung, self.why, self.spot, self._after = None, "", None, None

    @property
    def active(self):
        return self.rung is not None

    # ---------------------------------------------------------------- memory
    def _spot(self, t, p):
        c = self.c
        self.spots = [s for s in self.spots if t - s.t <= float(c["memory_s"])]
        s = min(self.spots, key=lambda s: math.hypot(s.x - p.x, s.y - p.y), default=None)
        if s is None or math.hypot(s.x - p.x, s.y - p.y) > float(c["same_spot_m"]):
            s = Spot(p.x, p.y, t)
            self.spots.append(s)
        s.t = t
        return s

    def progress(self, t, p):
        """Called while driving: the rover got away from the last spot = the rung before helped."""
        if self._after is not None:
            s, rung = self._after
            if math.hypot(p.x - s.x, p.y - s.y) > float(self.c["same_spot_m"]):
                self.used[rung][1] += 1
                self._after = None

    def live_marks(self, t):
        """[(x, y, r, weight 0..1)]: extra cost for the route planner around the places where the rover was stopped; fades to 0 in mark_ttl_s."""
        ttl = float(self.c["mark_ttl_s"])
        self.marks = [m for m in self.marks if t - m[3] < ttl]
        return [(m[0], m[1], m[2], 1.0 - (t - m[3]) / ttl) for m in self.marks]

    def _mark(self, t, p):
        d = self.half_len + float(self.c["mark_ahead_m"])
        x, y, r = p.x + d * math.cos(p.yaw), p.y + d * math.sin(p.yaw), float(self.c["mark_r_m"])
        self.marks = [m for m in self.live_marks_raw(t) if math.hypot(m[0] - x, m[1] - y) > 0.5 * r] + [(x, y, r, t)]
        self.marks = self.marks[-8:]

    def live_marks_raw(self, t):
        self.live_marks(t)
        return self.marks

    # ---------------------------------------------------------------- start / step
    def block(self, t, p, why, env, partial=False):
        """The way is blocked here. Picks the next rung for this spot. Returns None (a rung runs now) or the text why the leg is handed back.
        partial: not blocked, but at the end of a route that could only come part of the way: looking comes first."""
        s = self.spot = self._spot(t, p)
        if not partial:
            self._mark(t, p)
        self.path0 = list((env.route or {}).get("path") or [])
        return self._next(t, p, env, why, ("look", "look_other") if partial and not s.tried else ())

    def _can(self, rung, env, s):
        c = self.c
        if rung == "reroute":
            return "" if env.route is not None else "no route planner"
        if rung in ("back", "back_far"):
            if env.back_left_m < 0.1:
                return "the reverse run is used up (safety.reverse_max_m), only driving forward gives a new one"
            n = self._len(rung, s, env)
            return "" if (env.lane is not None and n <= env.lane["m"]) or env.rear_free(n) else "the ground behind is not known free"
        if rung in ("look", "look_other"):
            lim = min(float(c["look_max_tilt_deg"]) + 3.0 * (s.round - 1), 12.0)      # stuck for rounds: a little more is allowed
            return "" if env.tilt_deg <= lim else f"the rover stands {env.tilt_deg:.0f} deg inclined: turning here slides it"
        down = float(c.get("creep_max_down_deg", 8.0))
        if env.nose_down_deg > down:                                # medium 2026-12-25: blocked at the top of a 30 deg side it crept onto it and stood there 340 s
            return f"the nose points {env.nose_down_deg:.0f} deg down: forward leads farther down"
        return "" if env.limit not in ("obstacle ahead", "blind ahead") else "something is ahead"

    def _len(self, rung, s, env=None):
        n = min(float(self.c["back_far_m" if rung == "back_far" else "back_m"]) * (1.0 + 0.5 * (s.round - 1)), float(self.c["back_max_m"]))
        if env is not None and env.lane is not None:                # on its own track it goes back farther (owner 2026-12-25: 1 to 2 m)
            n = max(n, min(env.lane["m"], float(env.lane["back_far_m" if rung == "back_far" else "back_m"])))
        if env is None:
            return n
        n = min(n, env.back_left_m)
        if env.lane is not None and n > env.lane["m"] >= MIN_BACK_M and not env.rear_free(n):
            n = float(env.lane["m"])                                # later rounds ask for more than its track is long: what there is, not nothing (easy 3, 2026-12-25)
        return n

    def _next(self, t, p, env, why, first=()):
        s = self.spot
        for rung in tuple(first) + tuple(r for r in RUNGS if r not in first):
            if rung in s.tried:
                continue
            s.tried.append(rung)
            no = self._can(rung, env, s)
            if no:
                self.last = f"{rung}: skipped, {no}"
                continue
            self.rung, self.why, self.t0, self.p0, self.phase, self.blk = rung, why, t, (p.x, p.y, p.yaw), "act", 0.0
            self.back_len = self._len(rung, s, env)                     # not more than the safety supervisor will allow
            self.back_v = float(self.c["back_mps"]) if env.lane is None or self.back_len > env.lane["m"] else max(float(self.c["back_mps"]), float(env.lane["mps"]))
            self.turned, self.yaw1 = 0.0, p.yaw
            self.used.setdefault(rung, [0, 0])[0] += 1
            self.last = f"{rung} (round {s.round}): {why}"
            self.log(f"blocked ({why}): {self._words(rung, s, env)}", "INFO", "nav")
            return None
        s.tried, s.round = [], s.round + 1
        self.stop()
        return f"blocked at this spot, round {s.round - 1} of the ladder used up ({why})"

    def _words(self, rung, s, env):
        return {"reroute": "another way round this spot", "back": f"backing out {self._len('back', s, env):.2f} m over known ground",
                "back_far": f"backing out {self._len('back_far', s, env):.2f} m over known ground", "look": "a small turn to look again",
                "look_other": "a small turn the other way to look again", "creep": "creeping forward"}[rung]

    def _turn_goal(self, env, p):
        """Which way to turn: towards where the route leaves, when that is to the side; look_other = the other one."""
        a = math.radians(float(self.c["look_deg"])) * (1.0 + 0.3 * (self.spot.round - 1))
        sg = 1.0
        for q in (env.route or {}).get("path") or []:
            if math.hypot(q[0] - p.x, q[1] - p.y) > 0.4:
                sg = 1.0 if wrap(math.atan2(q[1] - p.y, q[0] - p.x) - p.yaw) >= 0 else -1.0
                break
        return a * sg * (-1.0 if self.rung == "look_other" else 1.0)

    def step(self, t, dt, p, env, blocked):
        """One control cycle. Returns ((v, w), state): state 'run' | 'go' (drive the route again) | a text (the leg is handed back)."""
        c, rung = self.c, self.rung
        el = t - self.t0
        self.blk = self.blk + dt if blocked else 0.0
        if self.phase == "route":                                      # after a move: the next route planned from here
            r = env.route
            if r is None or el > float(c["reroute_s"]) or (r.get("ok") and float(r.get("t") or -1e9) >= self.t0 + 0.1):
                return self._go()
            return (0.0, 0.0), "run"
        if rung == "reroute":
            r = env.route
            if r is not None and r.get("ok") and float(r.get("t") or -1e9) >= self.t0 + 0.1:
                if self._other_way(r["path"], p):
                    return self._go()
                return self._fail(t, p, env)                            # the same way again: nothing new, no waiting
            if el > float(c["reroute_s"]):
                return self._fail(t, p, env)
            return (0.0, 0.0), "run"
        if rung in ("back", "back_far", "creep"):
            v = -self.back_v if rung != "creep" else float(c["creep_mps"])
            goal = self.back_len if rung != "creep" else float(c["creep_m"])
            done = math.hypot(p.x - self.p0[0], p.y - self.p0[1])
            if done >= goal:
                return self._replan(t)
            if self.blk > 0.6 or el > goal / abs(v) * 1.8 + 1.0:
                return self._replan(t) if done > 0.4 * goal else self._fail(t, p, env)
            return (v, 0.0), "run"
        # look / look_other
        if el < 1e-6 or not hasattr(self, "goal") or self._goal_t0 != self.t0:
            self.goal, self._goal_t0 = self._turn_goal(env, p), self.t0
        self.turned += wrap(p.yaw - self.yaw1)
        self.yaw1 = p.yaw
        left = self.goal - self.turned
        if left * math.copysign(1.0, self.goal) < math.radians(4.0):
            return self._replan(t)
        if self.blk > 0.4 or el > float(c["look_s"]) or self.turned * math.copysign(1.0, self.goal) < -math.radians(10.0):       # refused, too slow or the wrong way
            return self._replan(t) if abs(self.turned) > 0.5 * abs(self.goal) else self._fail(t, p, env)
        return (0.0, math.copysign(float(c["look_rad_s"]), self.goal)), "run"

    def _replan(self, t):
        self.phase, self.t0 = "route", t
        return (0.0, 0.0), "run"

    def _go(self):
        s, rung = self.spot, self.rung
        self.stop()
        self._after = (s, rung)
        return (0.0, 0.0), "go"

    def _fail(self, t, p, env):
        why = self._next(t, p, env, self.why)
        return (0.0, 0.0), ("run" if why is None else why)

    def _other_way(self, path, p):
        """True when the first part of the new route really differs from the one that was blocked."""
        from .explorer import path_gap
        if not self.path0:
            return True
        cut = lambda P: [q for q in P if math.hypot(q[0] - p.x, q[1] - p.y) <= float(self.c["other_way_look_m"])] or list(P[:1])      # noqa: E731
        return path_gap(cut(self.path0), cut(path), (p.x, p.y)) >= float(self.c["other_way_m"])

    def status(self, t):
        return dict(rung=self.rung or "", last=self.last, marks=len(self.marks), spots=len(self.spots), used={k: tuple(v) for k, v in self.used.items()})

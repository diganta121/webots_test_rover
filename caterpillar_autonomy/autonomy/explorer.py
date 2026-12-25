"""Explorer mode (ROS nav:=explorer, EXPLORER.md): an outside planner drives, OUR code decides.

RTAB-Map builds the 2D grid from the depth camera and Nav2 plans and drives on it (the pattern of fazildgr8/realsense_explorer_bot,
ROS 1 rtabmap + move_base, moved to ROS 2 rtabmap_ros + Nav2). The core's Mission / Navigator keep choosing WHERE to go (waypoint,
tag stand-off, search spot) and decide arrival, failure and search. While the navigator is on an approach leg it does not drive itself
(no native A* / avoidance): it hands the goal to this object and returns the latest Nav2 velocity. The SafetySupervisor still filters
that velocity like any other navigator output (invariant 1); nothing here reaches the motors.

Goals are ROBOT-RELATIVE (the stand-off point S in the robot frame, as the navigator's TargetTracker holds it). brain_node applies them
to RTAB-Map's own map->base_link, so a constant offset between RTAB-Map's map and the core's pose cannot shift a goal.

Threads: set_cmd / on_result come from the ROS executor thread, the rest from the control thread; the caller holds app.lock for both.
"""
import math

import numpy as np

from .mathutil import wrap


class ExternalDrive:
    """Hand-over between the navigator (control thread) and the outside planner (brain_node). Pure Python: tested without ROS."""

    def __init__(self, cfg, log=None):
        self.c = cfg["explorer"]
        lc = self.c.get("ladder") or {}
        self.lad = None               # BlockLadder: what to do when the way is blocked (explorer.ladder; None = the old count of max_fails)
        if lc.get("enabled", False):
            from .ladder import BlockLadder, StandWatch
            self.lad = BlockLadder(lc, 0.5 * float((cfg.get("robot") or {}).get("length_m", 0.5)), log)
            self.stand = StandWatch(lc.get("stand"))
        self._event = None            # (text, partial) of an ended Nav2 action the ladder has not looked at yet
        self._cmd = None              # (v, w, expires_t) of the last outside velocity
        self.seq = 0                  # goal number; brain_node sends each new one
        self.goal = None              # dict(seq, x, y, yaw, key, world) of the goal to drive to (robot frame at time t)
        self.sent = None              # dict of the goal last handed to brain_node (pending() returns it once)
        self._pending = False
        self.ready = True                # False while Nav2 is not active (NavWatch): stand, count nothing, send the goal when it is back
        self.partial = False             # the route being driven ends before the goal (set by brain_node from core.route.result)
        self.fails = 0                # aborts / short arrivals on this leg
        self.retry_at = None          # time to send the goal again after a failure
        self.last_reason = ""
        self.blocked_t = 0.0          # seconds our safety has stopped Nav2's velocity on this goal (reset when free or on a new goal)
        self.held_t = 0.0             # the same, but added up while the rover stays at one spot (a free tick in between does not reset it)
        self._anchor = None           # (x, y, th) where held_t started
        self._active_t = -1e9         # last time the navigator delegated (mark)
        self._goal_t = -1e9           # time the current goal was sent
        self._last_cmd_t = -1e9       # time of the last non-zero outside velocity
        self.cancel_wanted = False    # the navigator stopped delegating: brain_node cancels the Nav2 goal
        self._clear = False           # a try failed: brain_node clears Nav2's costmaps before the next one (take_clear)
        self.results = []             # (t, seq, status text) of the last results, for the status page / run log

    # ---------------------------------------------------------------- outside planner side (brain_node)
    def set_cmd(self, v, w, t):
        """A Nav2 velocity at time t (core time). Zero clears it (Nav2 stops at the goal)."""
        if abs(v) + abs(w) < 1e-3:
            self._cmd = None
            return
        self._cmd = (float(v), float(w), float(t) + float(self.c["cmd_ttl_s"]))
        self._last_cmd_t = float(t)

    def pending(self):
        """The goal brain_node must send now (once), or None."""
        if not self._pending:
            return None
        self._pending = False
        self.sent = dict(self.goal)
        return self.sent

    def take_clear(self):
        """True once after a failed try: Nav2's costmaps must be cleared before the goal is sent again."""
        c, self._clear = self._clear, False
        return c

    def on_result(self, seq, ok, t, text=""):
        """Nav2's result for goal seq. ok = SUCCEEDED. A success is only a success when OUR navigator also sees the goal inside its
        tolerance; it then never asks again. Otherwise (abort, or 'succeeded' while ours still says too far) count a failure and
        retry after retry_s."""
        self.results = (self.results + [(round(t, 2), int(seq), ("succeeded " if ok else "failed ") + text)])[-10:]
        if self.goal is None or seq != self.goal["seq"]:
            return                                    # an old goal's result
        if not self.ready:                               # Nav2 is not up: no failure of this way
            self._cmd, self.retry_at = None, float(t) + float(self.c["retry_s"])
            return
        self._cmd = None
        if self.lad is not None:
            if not self.lad.active:                      # one failure is enough: Pure Pursuit cannot steer round anything, trying the same path again cannot help
                self._event = (("reached the nearest point, the goal is still further" if self.partial else "Nav2 is at its goal, ours is still out of tolerance")
                               if ok else f"Nav2 {text or 'aborted'}", bool(ok))
                self.last_reason = self._event[0]
                self._clear = self._clear or not ok
            return
        self.retry_at = float(t) + float(self.c["retry_s"])
        if ok and self.partial:                          # the end of a part-way route (terrain.route level "partial"): look, plan on, no failure
            self.last_reason = "reached the nearest point to the goal: looking and planning on"
            return
        self.fails += 1
        self._clear = self._clear or not ok
        self.last_reason = (f"Nav2 reached its goal but ours is still out of tolerance" if ok else f"Nav2 failed: {text or 'aborted'}")
        self.retry_at = float(t) + float(self.c["retry_s"])

    # ---------------------------------------------------------------- navigator side (control thread)
    def drive(self, t, key, S, yaw, pose, blocked=False, dt=0.0, env=None, held=False):
        """One navigator tick that delegates. key: what the leg is (target, leg number); S: goal in the robot frame; yaw: final heading
        in the robot frame or None; pose: the core's Pose2D (only for the re-send distance); blocked: OUR safety is stopping the
        velocity this tick (dt = the tick length). Nav2 plans on its own costmap, which does not see our hazards: blocked for longer
        than explorer.blocked_s is a failure, and the goal is sent again at once so Nav2 replans with the new hazards.
        Returns ((v, w), failure text or None)."""
        self._active_t = float(t)
        self.cancel_wanted = False
        if not self.ready:                              # Nav2 is not active: stand. The goal is new again when it is back
            self.goal, self._cmd, self._pending = None, None, False
            return (0.0, 0.0), None
        world = pose.to_world(S) if pose is not None else None
        new_leg = self.goal is None or self.goal["key"] != key
        if new_leg:
            self.fails, self.retry_at, self.last_reason = 0, None, ""
            self.blocked_t = self.held_t = 0.0
            self._anchor = None
            self._event = None
            if self.lad is not None:
                self.lad.stop()                         # what was tried at which spot is kept: a new leg from the same spot is no new information
        if self.lad is not None and pose is not None and env is not None:
            return self._drive_ladder(float(t), key, S, yaw, pose, bool(blocked), float(dt), env, bool(held), new_leg, world)
        moved = (not new_leg and world is not None and self.goal.get("world") is not None
                 and math.hypot(world[0] - self.goal["world"][0], world[1] - self.goal["world"][1]) > float(self.c["goal_resend_m"]))
        retry = self.retry_at is not None and t >= self.retry_at
        if blocked and not new_leg:
            self.blocked_t += float(dt)
        else:
            self.blocked_t = 0.0
        # Nav2 often sends a zero or a small turn between two blocked commands: count the blocked time until the rover really gets on
        a = self._anchor
        if pose is not None and (a is None or math.hypot(pose.x - a[0], pose.y - a[1]) > 0.15 or abs(wrap(pose.yaw - a[2])) > math.radians(45)):
            self._anchor, self.held_t = (pose.x, pose.y, pose.yaw), 0.0
        if blocked and not new_leg and pose is not None:
            self.held_t += float(dt)
        held = max(self.blocked_t, self.held_t)
        if held > float(self.c["blocked_s"]):
            self.fails += 1
            self.last_reason = f"blocked by our safety for {held:.0f} s (explorer.blocked_s)"
            self.blocked_t = self.held_t = 0.0
            self._clear = True
            self.retry_at = float(t)              # sent again in this tick: Nav2 replans with the hazards it now has
            self._cmd = None
            retry = True
        if self.fails >= int(self.c["max_fails"]):
            return (0.0, 0.0), f"{self.fails} tries failed ({self.last_reason}; explorer.max_fails {int(self.c['max_fails'])})"
        if new_leg or moved or retry:
            self.seq += 1
            self.retry_at = None
            self.blocked_t = 0.0
            self.goal = dict(seq=self.seq, x=float(S[0]), y=float(S[1]), yaw=None if yaw is None else float(wrap(yaw)), key=key,
                             world=None if world is None else (float(world[0]), float(world[1])), t=float(t))
            self._pending = True
            self._goal_t = float(t)
        if (self._cmd is None and self.retry_at is None and t - max(self._goal_t, self._last_cmd_t) > float(self.c["silent_s"])):
            return (0.0, 0.0), f"no Nav2 velocity for {t - max(self._goal_t, self._last_cmd_t):.0f} s after the goal (explorer.silent_s)"
        if self._cmd is not None and t < self._cmd[2]:
            return (self._cmd[0], self._cmd[1]), None
        return (0.0, 0.0), None

    def _send(self, t, key, S, yaw, world):
        self.seq += 1
        self.retry_at = None
        self.blocked_t = self.held_t = 0.0
        self.stand.reset()
        self.goal = dict(seq=self.seq, x=float(S[0]), y=float(S[1]), yaw=None if yaw is None else float(wrap(yaw)), key=key,
                         world=None if world is None else (float(world[0]), float(world[1])), t=float(t))
        self._pending, self._goal_t, self._event = True, float(t), None

    def _drive_ladder(self, t, key, S, yaw, pose, blocked, dt, env, held, new_leg, world):
        """drive() with explorer.ladder on: one block = one rung (autonomy/ladder.py). held = the rover is held whatever is commanded (E-STOP, link lost ...):
        no clock runs, nothing is concluded from standing still."""
        lad, c = self.lad, self.c
        if held:
            self._goal_t = max(self._goal_t, t)
            self.blocked_t = 0.0
            lad.t0 = t if lad.active else 0.0
        stands = self.stand.add(t, dt, 0.0 if held or lad.active else env.v, env.seen_mps)
        if lad.active:
            self.cancel_wanted = True                    # Nav2 must not drive while the ladder does
            self._cmd = None
            if held:
                return (0.0, 0.0), None
            cmd, state = lad.step(t, dt, pose, env, blocked)
            if state == "run":
                return cmd, None
            if state != "go":
                return (0.0, 0.0), state
            self.cancel_wanted = False
            self._send(t, key, S, yaw, world)
            return (0.0, 0.0), None
        moved = (not new_leg and self.goal.get("world") is not None and world is not None
                 and math.hypot(world[0] - self.goal["world"][0], world[1] - self.goal["world"][1]) > float(c["goal_resend_m"]))
        if new_leg or moved:
            self._send(t, key, S, yaw, world)
        lad.progress(t, pose)
        self.blocked_t = self.blocked_t + dt if blocked else 0.0
        a = self._anchor                                 # blocked with short free moments in between counts as blocked while the rover stays where it is
        if a is None or math.hypot(pose.x - a[0], pose.y - a[1]) > 0.15 or abs(wrap(pose.yaw - a[2])) > math.radians(45):
            self._anchor, self.held_t = (pose.x, pose.y, pose.yaw), 0.0
        elif blocked:
            self.held_t += dt
        why = part = None
        if self._event is not None:
            (why, part), self._event = self._event, None
        elif self.blocked_t > float(c["ladder"]["blocked_s"]) or self.held_t > 2.0 * float(c["ladder"]["blocked_s"]):
            why = "the safety check stops the rover" + (f": {env.limit}" if env.limit else "")
        elif stands:
            why = f"told to drive, but the camera sees the rover standing for {self.stand.c['window_s']:g} s"
        elif self._cmd is None and t - max(self._goal_t, self._last_cmd_t) > float(c["ladder"]["silent_s"]):
            why = f"no Nav2 velocity for {t - max(self._goal_t, self._last_cmd_t):.0f} s"
        if why:
            self.fails += 1
            self.last_reason = why
            self._clear = self._clear or not part
            self._cmd, self.blocked_t, self.held_t = None, 0.0, 0.0
            self.cancel_wanted = True
            back = lad.block(t, pose, why, env, bool(part))
            return (0.0, 0.0), back
        if self._cmd is not None and t < self._cmd[2]:
            return (self._cmd[0], self._cmd[1]), None
        return (0.0, 0.0), None

    def marks(self, t):
        """Fading costs around the places where the rover was stopped, for the route planner (Route.marks)."""
        return [] if self.lad is None else self.lad.live_marks(float(t))

    def idle(self, t):
        """The navigator did not delegate in this tick (tag in view, aligning, search, end state): cancel any running Nav2 goal."""
        if self.goal is not None and t - self._active_t > 0.0:
            self.cancel_wanted = True
            self._cmd = None
            if self.lad is not None:
                self.lad.stop()

    def active(self, t, within_s=0.3):
        return t - self._active_t <= within_s

    def status(self, t):
        g = self.goal
        return dict(active=self.active(t), seq=self.seq, fails=self.fails, reason=self.last_reason,
                    goal=None if g is None else dict(x=round(g["x"], 2), y=round(g["y"], 2), world=g["world"]),
                    driving=self._cmd is not None and t < self._cmd[2], results=list(self.results),
                    ladder=None if self.lad is None else self.lad.status(t))


# ============================================================================================================================================
# Our floor map and our route for Nav2 (pure Python, tested without ROS: tests/test_explorer.py). brain_node does the ROS part.
# ============================================================================================================================================
LETHAL_COST = 100        # Nav2 OccupancyGrid value that StaticLayer turns into LETHAL_OBSTACLE (its lethal_cost_threshold default, a costmap-level parameter)


def terrain_cost_table(cfg):
    """explorer.terrain_costs -> dict of ints. Every ground kind except 'impassable' is clamped to 0..LETHAL_COST-1: unknown / remembered / suspect
    ground is never a wall, and a value of 100 can only come from impassable ground seen in this run. 'impassable' is always LETHAL_COST."""
    c = cfg["explorer"]["terrain_costs"]
    soft = ("easy", "unknown", "medium", "hard", "suspect", "remembered")
    table = {k: int(min(max(int(c[k]), 0), LETHAL_COST - 1)) for k in soft}
    table["impassable"] = LETHAL_COST
    table["steep"] = int(min(max(int(c.get("steep", 90)), 0), LETHAL_COST - 2))
    return table


def terrain_cost_grid(classes, seen_now, suspect, table, solid=None):
    """The floor map as Nav2 occupancy values (int8 0..100, never -1): `classes` uint8 (terrain.classes: 0 unknown, 1 easy, 2 medium, 3 hard,
    4 obstacle, 5 crater, 6 too steep), `seen_now` bool (cells measured in this run), `suspect` bool or None (unseen ground that may hide a
    hole). Impassable ground seen in this run = 100 (lethal); impassable ground only remembered from a file = table['remembered'];
    unknown = table['unknown'] (table['suspect'] where suspect, never lower). `solid` bool or None: cells another sensor (the LiDAR) holds for
    occupied = 100."""
    from .terrain import classes as K
    cls = np.asarray(classes)
    seen = np.zeros(cls.shape, bool) if seen_now is None else np.asarray(seen_now, bool)
    out = np.full(cls.shape, table["unknown"], np.int16)
    out[cls == K.SMOOTH] = table["easy"]
    out[cls == K.ROUGH] = table["medium"]
    out[cls == K.HARSH] = table["hard"]
    if suspect is not None:
        out[np.asarray(suspect, bool) & (cls == K.UNKNOWN)] = max(table["suspect"], table["unknown"])
    imp = np.isin(cls, K.IMPASSABLE)
    out[imp & ~seen] = table["remembered"]
    out[imp & seen] = table["impassable"]
    # Too steep is no solid: our planner keeps the rover's centre off it, the body may pass beside it (terrain/fastpath.slowness). As a wall here, Pure
    # Pursuit refused the very routes our planner sent, 300 s at one spot (Webots medium, 2026-12-25). Slopes from stop_slope_deg are the safety stop's job.
    out[(cls == K.STEEP) & seen] = table.get("steep", table["impassable"])
    if solid is not None:
        out[np.asarray(solid, bool)] = table["impassable"]
    return np.clip(out, 0, LETHAL_COST).astype(np.int8)


def _dist_to_polyline(points, line):
    """Distance from each of `points` (n, 2) to the polyline `line` (m, 2), m >= 1."""
    if len(line) == 1:
        return np.hypot(*(points - line[0]).T)
    a, b = line[:-1], line[1:]
    ab = b - a
    L2 = np.maximum((ab ** 2).sum(axis=1), 1e-12)
    ap = points[:, None, :] - a[None, :, :]
    u = np.clip((ap * ab[None, :, :]).sum(axis=2) / L2[None, :], 0.0, 1.0)
    d = ap - u[:, :, None] * ab[None, :, :]
    return np.sqrt((d ** 2).sum(axis=2)).min(axis=1)


def path_gap(old, new, ahead_of=None):
    """Largest distance between two paths [(x, y), ...] (the two-way Hausdorff distance), over the part ahead of `ahead_of` (x, y) when given:
    each path is cut at its vertex nearest to it. Used to decide whether a new route is worth sending again (explorer.route_resend_m)."""
    A, B = np.asarray(old, float).reshape(-1, 2), np.asarray(new, float).reshape(-1, 2)
    if len(A) == 0 or len(B) == 0:
        return float("inf")
    if ahead_of is not None:
        p = np.asarray(ahead_of, float)
        A, B = A[int(np.argmin(np.hypot(*(A - p).T))):], B[int(np.argmin(np.hypot(*(B - p).T))):]
    return float(max(_dist_to_polyline(A, B).max(), _dist_to_polyline(B, A).max()))


def path_yaws(path):
    """Heading of each pose of a path [(x, y), ...]: along the next segment, the last one keeps the heading of the last segment; a repeated
    point keeps the heading before it (0 for a path without any length)."""
    yaws, last = [], 0.0
    for i, p in enumerate(path):
        q = path[i + 1] if i + 1 < len(path) else None
        if q is not None and math.hypot(q[0] - p[0], q[1] - p[1]) > 1e-9:
            last = math.atan2(q[1] - p[1], q[0] - p[0])
        yaws.append(last)
    return yaws


NAVIGATE, FOLLOW = "navigate", "follow"          # the two Nav2 actions: NavigateToPose (Smac plans) | FollowPath (OUR route)


class NavWatch:
    """Is Nav2 really active? Its lifecycle manager gives up for good when one node is late at the start (Webots 2026-12-25: the controller was, and the
    rover crept about for minutes with every goal rejected). Pure logic: update(now, active) -> "restart" when the manager must be asked again."""

    def __init__(self, cfg):
        c = cfg["explorer"]
        self.start_s, self.again_s = float(c.get("nav2_start_s", 45.0)), float(c.get("nav2_restart_s", 40.0))
        self.active, self.since, self.asked, self.restarts = False, None, None, 0

    def update(self, now, active):
        """active: True / False = the manager's answer, None = no answer (yet)."""
        if self.since is None:
            self.since = now
        if active is True:
            self.active, self.since, self.asked = True, now, None
            return None
        if active is False and self.active:                  # was up, went down: the clock starts now
            self.active, self.since = False, now
        if self.active:
            return None                                      # a missing answer alone is not a failure
        if now - self.since >= self.start_s and (self.asked is None or now - self.asked >= self.again_s):
            self.asked = now
            self.restarts += 1
            return "restart"
        return None


class ActionChooser:
    """Which Nav2 action drives the current goal, and when to send again. One goal at a time; pure Python.

    Our route (core.route.result, autonomy/terrain/route.py) goes out as FollowPath when it is fresh (terrain.route.max_age_s), ok and for this
    goal (explorer.route_goal_tol_m); otherwise NavigateToPose (the planner of the Nav2 setup). A route already followed is sent again only
    when the new one differs by more than explorer.route_resend_m (path_gap over the part ahead of the rover); a goal that changed
    (ExternalDrive.seq) is always sent again. The caller turns a Want into ROS calls through ActionSlot, which never lets two drive."""

    def __init__(self, cfg, use_route=True):
        ex = cfg["explorer"]
        self.use_route = bool(use_route)
        self.resend_m = float(ex["route_resend_m"])
        self.goal_tol_m = float(ex["route_goal_tol_m"])
        self.max_age_s = float(cfg["terrain"]["route"]["max_age_s"])
        self.cur = None                    # dict(kind, seq, send_id, path, done) of what was last decided
        self._ids = 0
        self.why = ""                      # the last decision in words (status / log)

    def reset(self):
        """The navigator stopped delegating (or the goal was dropped): the next goal is decided from scratch."""
        self.cur = None

    def fresh_route(self, t, goal, result):
        """The route path [(x, y)] when `result` may drive `goal` now, else None. goal: ExternalDrive goal dict (world = (x, y) in the arena frame)."""
        if not self.use_route or not isinstance(result, dict) or not result.get("ok") or goal is None:
            return None
        world, path = goal.get("world"), result.get("path")
        if world is None or path is None or len(path) < 2 or result.get("goal") is None or result.get("t") is None:
            return None
        if float(t) - float(result["t"]) > self.max_age_s:
            return None
        if math.hypot(world[0] - result["goal"][0], world[1] - result["goal"][1]) > self.goal_tol_m:
            return None
        return [(float(p[0]), float(p[1])) for p in path]

    def decide(self, t, goal, result, pose_xy=None):
        """Returns a Want (dict kind, seq, send_id, goal, path) when something must be sent now, else None. t: core time (the clock of result["t"])."""
        if goal is None:
            return None
        path = self.fresh_route(t, goal, result)
        cur = self.cur
        if cur is None or cur["seq"] != goal["seq"]:
            return self._start(goal, path, "new goal")
        if cur["done"]:
            return None                    # that action has ended: ExternalDrive decides (a new seq after a failure), nothing is sent behind its back
        if cur["kind"] == NAVIGATE:
            return self._start(goal, path, "fresh route, leaving NavigateToPose") if path is not None else None
        if path is None:
            return self._start(goal, None, "route gone or stale, NavigateToPose")
        gap = path_gap(cur["path"], path, pose_xy)
        if gap > self.resend_m:
            return self._start(goal, path, f"route moved {gap:.2f} m")
        return None

    def _start(self, goal, path, why):
        self._ids += 1
        kind = NAVIGATE if path is None else FOLLOW
        self.cur = dict(kind=kind, seq=int(goal["seq"]), send_id=self._ids, path=path, done=False)
        self.why = f"{kind}: {why}"
        return dict(kind=kind, seq=self.cur["seq"], send_id=self._ids, goal=goal, path=path)

    def report(self, send_id):
        """The result of send `send_id` that WE did not cancel arrived. Returns the ExternalDrive seq to report it for, or None when that send is
        no longer the current one (an old action's result is never mixed up with the new one's)."""
        cur = self.cur
        if cur is None or cur["send_id"] != send_id:
            return None
        cur["done"] = True
        return cur["seq"]

    def status(self):
        c = self.cur
        return dict(kind=None if c is None else c["kind"], seq=None if c is None else c["seq"], why=self.why)


class ActionSlot:
    """One Nav2 action in flight at most. `step(t)` says what to do with a wanted action: send it (nothing in flight), cancel the one in flight
    (once), or wait for that cancel to finish. The new action is sent only AFTER `finished()` of the old one (or after `cancel_wait_s` without
    an answer = a dead server): two actions never drive together."""

    def __init__(self, cancel_wait_s):
        self.cancel_wait_s = float(cancel_wait_s)
        self.cur = None                    # dict(send_id, kind, seq, cancel_t)

    def busy(self):
        return self.cur is not None

    def step(self, t):
        """Returns "send", "cancel" or "wait". "cancel": the caller cancels the action in flight now and asks again on the next tick."""
        c = self.cur
        if c is None:
            return "send"
        if c["cancel_t"] is None:
            c["cancel_t"] = float(t)
            return "cancel"
        if float(t) - c["cancel_t"] > self.cancel_wait_s:
            self.cur = None                # the old action never answered: forgotten (the caller logs it)
            return "send"
        return "wait"

    def started(self, want):
        self.cur = dict(send_id=want["send_id"], kind=want["kind"], seq=want["seq"], cancel_t=None)

    def cancel_now(self, t):
        """The navigator stopped delegating: True when there is an action in flight that was not cancelled yet (the caller cancels it now)."""
        c = self.cur
        if c is None or c["cancel_t"] is not None:
            return False
        c["cancel_t"] = float(t)
        return True

    def finished(self, send_id):
        """The action `send_id` ended (result or rejection). Returns (known, ours): known = it was the one in flight, ours = we had cancelled it."""
        c = self.cur
        if c is None or c["send_id"] != send_id:
            return False, False
        self.cur = None
        return True, c["cancel_t"] is not None


REALSENSE, LIDAR, BOTH, NO_SENSOR = "realsense", "lidar", "both", "none"


class SensorWatch:
    """Which range sensors carry the explorer now, and what that allows (docs/PLAN_NAV.md phase C). Pure Python, asked every tick by the core.

    The run is set up by the two existing switches depth.enabled and features.lidar. A 2D LiDAR sees one flat slice: craters, slopes and rocks lower
    than its beam are invisible to it, so whenever it is the only one left the speed is capped (explorer.sensors.lidar_only_v_mps)."""

    def __init__(self, cfg, depth, lidar):
        self.c = cfg["explorer"]["sensors"]
        self.depth, self.lidar = bool(depth), bool(lidar)
        self.required = bool(cfg["lidar"].get("required", True))
        self.depth_s, self.lidar_s = float(cfg["depth"].get("stale_s", 1.0)), float(cfg["lidar"]["max_scan_age_s"])
        self.setup = self._name(self.depth, self.lidar)
        self.mode, self.hold, self.v_cap = self.setup, "", None
        self._t0, self._lost_t = None, None      # first tick; since when depth is silent while the LiDAR works

    @staticmethod
    def _name(depth, lidar):
        return BOTH if depth and lidar else REALSENSE if depth else LIDAR if lidar else NO_SENSOR

    def update(self, t, depth_t, lidar_t):
        """depth_t / lidar_t: time of the newest frame / scan (None = none yet; it gets the stale time from the first tick on to arrive). Sets
        mode, hold ('' or why the rover must stand) and v_cap (m/s or None). Returns True when the mode changed."""
        self._t0 = t if self._t0 is None else self._t0
        d_age, l_age = (t - (self._t0 if x is None else x) for x in (depth_t, lidar_t))
        d_ok, l_ok = self.depth and d_age <= self.depth_s, self.lidar and l_age <= self.lidar_s
        old, self.hold = self.mode, ""
        self.mode = self._name(d_ok, l_ok)
        if self.mode == NO_SENSOR:
            self.hold = "no range sensor works: standing still"
        elif self.lidar and not l_ok and self.required:
            self.hold = "LiDAR silent (lidar.required): standing still"
        if self.depth and not d_ok and l_ok:       # a RealSense restart takes 2-3 s: wait for it before going on half blind
            self._lost_t = t if self._lost_t is None else self._lost_t
            if t - self._lost_t < float(self.c["loss_wait_s"]):
                self.hold = "depth camera silent: waiting for it"
        else:
            self._lost_t = None
        self.v_cap = float(self.c["lidar_only_v_mps"]) if self.mode == LIDAR else None
        return self.mode != old

    def cap(self, v, w):
        """(v, w) slowed down to v_cap, the curve stays the same. Never raises a speed."""
        if self.v_cap is None or abs(v) <= self.v_cap:
            return v, w
        k = self.v_cap / abs(v)
        return v * k, w * k

    def status(self):
        return dict(setup=self.setup, mode=self.mode, hold=self.hold, v_cap=self.v_cap)

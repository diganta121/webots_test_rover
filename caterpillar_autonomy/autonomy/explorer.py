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

from .mathutil import wrap


class ExternalDrive:
    """Hand-over between the navigator (control thread) and the outside planner (brain_node). Pure Python: tested without ROS."""

    def __init__(self, cfg):
        self.c = cfg["explorer"]
        self._cmd = None              # (v, w, expires_t) of the last outside velocity
        self.seq = 0                  # goal number; brain_node sends each new one
        self.goal = None              # dict(seq, x, y, yaw, key, world) of the goal to drive to (robot frame at time t)
        self.sent = None              # dict of the goal last handed to brain_node (pending() returns it once)
        self._pending = False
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

    def on_result(self, seq, ok, t, text=""):
        """Nav2's result for goal seq. ok = SUCCEEDED. A success is only a success when OUR navigator also sees the goal inside its
        tolerance; it then never asks again. Otherwise (abort, or 'succeeded' while ours still says too far) count a failure and
        retry after retry_s."""
        self.results = (self.results + [(round(t, 2), int(seq), ("succeeded " if ok else "failed ") + text)])[-10:]
        if self.goal is None or seq != self.goal["seq"]:
            return                                    # an old goal's result
        self._cmd = None
        self.fails += 1
        self.last_reason = (f"Nav2 reached its goal but ours is still out of tolerance" if ok else f"Nav2 failed: {text or 'aborted'}")
        self.retry_at = float(t) + float(self.c["retry_s"])

    # ---------------------------------------------------------------- navigator side (control thread)
    def drive(self, t, key, S, yaw, pose, blocked=False, dt=0.0):
        """One navigator tick that delegates. key: what the leg is (target, leg number); S: goal in the robot frame; yaw: final heading
        in the robot frame or None; pose: the core's Pose2D (only for the re-send distance); blocked: OUR safety is stopping the
        velocity this tick (dt = the tick length). Nav2 plans on its own costmap, which does not see our hazards: blocked for longer
        than explorer.blocked_s is a failure, and the goal is sent again at once so Nav2 replans with the new hazards.
        Returns ((v, w), failure text or None)."""
        self._active_t = float(t)
        self.cancel_wanted = False
        world = pose.to_world(S) if pose is not None else None
        new_leg = self.goal is None or self.goal["key"] != key
        if new_leg:
            self.fails, self.retry_at, self.last_reason = 0, None, ""
            self.blocked_t = self.held_t = 0.0
            self._anchor = None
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

    def idle(self, t):
        """The navigator did not delegate in this tick (tag in view, aligning, search, end state): cancel any running Nav2 goal."""
        if self.goal is not None and t - self._active_t > 0.0:
            self.cancel_wanted = True
            self._cmd = None

    def active(self, t, within_s=0.3):
        return t - self._active_t <= within_s

    def status(self, t):
        g = self.goal
        return dict(active=self.active(t), seq=self.seq, fails=self.fails, reason=self.last_reason,
                    goal=None if g is None else dict(x=round(g["x"], 2), y=round(g["y"], 2), world=g["world"]),
                    driving=self._cmd is not None and t < self._cmd[2], results=list(self.results))

"""Tag navigation: visual servo to a standoff point, search, recovery, blind final approach, map hint, avoidance.

Everything you are likely to want to tweak is in config/robot.yaml (sections `search` and `approach`) and can be
edited live from the dashboard Tuning panel.  Places in this file you may want to change are marked  # TUNE.

Frames: robot x forward, y left, yaw counter-clockwise positive.
"""
import math
from types import SimpleNamespace

import numpy as np

from .reverse_leg import ReverseLeg
from .lidar_proc import PathFollower, astar, line_free, rear_known_free, rear_on_trail, rear_seen_blocked
from .mathutil import Pose2D, clamp, wrap
from .native import NativeDrive
from .turnguard import EXTRA_DEG, SIGN_MESSAGE, WRONG_DEG, stop_lead

IDLE, DWELL, TURN, RMOVE, VISUAL, BLIND, MAP, ALIGN, AVOID, ARRIVED, NOT_FOUND, NO_PATH = (
    "IDLE", "SEARCH_DWELL", "SEARCH_TURN", "RECOVER_MOVE", "VISUAL", "BLIND", "MAP", "ALIGN", "AVOID",
    "ARRIVED", "NOT_FOUND", "NO_PATH")
TURN_FAULT = "TURN_FAULT"       # a closed-loop turn went the wrong way / far too far (turnguard.py): the mission faults
AIM, SWEEP, RETRACE = "SEARCH_AIM", "SEARCH_SWEEP", "RETRACE"
SCAN = "SEARCH_SCAN"            # the first look-around of a mission: ONE FULL TURN before anything else (search.scan_first)
GOTO_SPOT, MOVE_TURN, START = "GOTO_SPOT", "MOVE_TURN", "START"
# Node ids of the Behaviour tab (fsm_spec.py). The navigator is in exactly one of them at any time; `Navigator.node()` says which:
#   mode      IDLE VISUAL BLIND MAP ALIGN AVOID ESCAPE ARRIVED NO_PATH NOT_FOUND TURN_FAULT   (the approach and the end states)
#   search    RETRACE SEARCH_SCAN SEARCH_AIM SEARCH_DWELL SEARCH_SWEEP SEARCH_TURN MOVE_TURN RECOVER_MOVE GOTO_SPOT   (self.search["state"])
#   START     a target was just given (begin()) and nothing has been decided yet
AI_AIM = "AI_AIM"               # ai branch: a vision-language model says a marker board is in view at a bearing: turn there, drive a leg
ESCAPE = "ESCAPE"               # v11 phase 3: blocked by the safety corridor with no A* path from here: pivot toward free space / creep forward,
                                # replan after each rung, NO_PATH when the rungs are used up. Never reverses (owner directive 2026-12-16)
UNBLOCK = "UNBLOCK"             # explorer mode: the way Nav2 followed is blocked, the ladder of ladder.py works on it (reroute, back out, look, creep)
SEARCH_NODES = (RETRACE, SCAN, AIM, DWELL, SWEEP, TURN, MOVE_TURN, RMOVE, GOTO_SPOT, AI_AIM)
END_MODES = (ARRIVED, NOT_FOUND, NO_PATH, TURN_FAULT)
RECOVERY_OPTIONS = ("vantage", "open_space", "explore", "step_move")      # search.recovery_order: tried in this order
# lidar.escape (config/robot.yaml documents every key; the yaml wins key by key)
ESCAPE_DEFAULTS = dict(enabled=True, pivot_deg=45.0, pivot_rate_rad_s=0.5, forward_m=0.3, forward_speed_mps=0.08, rungs=4, blocked_s=0.6,
                       rung_timeout_s=8.0, look_m=1.0, tie_frac=0.05, cooldown_s=20.0, mark_r_m=0.15, mark_max_m=0.6, mark_blind=False)


class SpinGuard:
    """Counts rotation on the spot. A skid-steer pivot digs into sand, so at one spot the rover may turn at most
    search.spin_cap_deg (hard limit, 720 = two full turns). The count resets after the rover has really moved
    spot_reset_m. Over the cap, the navigator replaces pivots by slow arcs and the search moves to a new spot."""

    HARD_CAP_DEG = 720.0              # two full turns: no setting can raise the limit above this

    def __init__(self, cap_deg=720.0, reset_m=0.5):
        self.cap = math.radians(min(float(cap_deg), self.HARD_CAP_DEG))
        self.reset_m = reset_m
        self.turned = 0.0
        self.gain_unmeasured = 1.0    # rotation counted this many times too high when the heading is only the commanded model
        self.moved = 0.0              # straight-line distance from where this spot started (odometry), not the path length:
        self.warned = False           # wiggling or IMU velocity noise must not count as having left the spot
        self._p = [0.0, 0.0, 0.0]
        self._o = (0.0, 0.0)

    def update(self, ds, dth, driving=True, measured=True):
        """driving=False (the last command was a pivot): odometry 'distance' then is velocity noise, not travel.
        measured=False (no IMU / camera heading, stage 1): the rotation is the commanded model, which reads LOW on sand
        (fuzz case gen 3 / 2: 4 % low, so the real turning passed the cap); it counts search.spin_unmeasured_gain times."""
        if not driving:
            ds = 0.0
        p = self._p
        p[0] += ds * math.cos(p[2] + dth / 2)
        p[1] += ds * math.sin(p[2] + dth / 2)
        p[2] += dth
        self.turned += abs(dth) * (1.0 if measured else self.gain_unmeasured)
        self.moved = math.hypot(p[0] - self._o[0], p[1] - self._o[1])
        if self.moved >= self.reset_m:
            self.turned, self.moved, self.warned = 0.0, 0.0, False
            self._o = (p[0], p[1])

    def set_limits(self, cap_deg, reset_m, gain_unmeasured=1.0):
        """Live changes (dashboard slider / behaviour tab). The cap can never exceed HARD_CAP_DEG."""
        self.gain_unmeasured = max(float(gain_unmeasured), 1.0)
        self.cap = math.radians(max(min(float(cap_deg), self.HARD_CAP_DEG), 1.0))
        self.reset_m = float(reset_m)

    @property
    def exceeded(self):
        return self.turned >= self.cap

    def left(self):
        return max(self.cap - self.turned, 0.0)


def make_ctx(**kw):
    d = dict(t=0.0, dt=0.05, obs=None, ds=0.0, dth=0.0, pose=None, hint_pose=None, marker=None,
             blocked=False, held=False, grid=None, map_ok=False, avoid_ok=False, fov=1.0, imu=False, wz=0.0, cam_fps=10.0,
             retrace=None, planner=None, learned=None, learned_views=(), search_marker=None, measured=False, wheel_fault=False, ai=None,
             behind=None,                           # (m) -> True: the strip behind the tail of that length is good ground (reverse_leg.py)
             ext=None, trail=None,                  # ext: explorer.ExternalDrive (nav:=explorer) or None = the navigator drives itself
             clearance=None,                        # safety corridor clearance (m from the bumper) of the last command, None = not measured
             stop_source="",                        # which safety source held the rover last ("lidar", "depth", "depth_blind" = camera blind ...), "" = none
             route=None,                            # terrain.route.Route.result: the time-optimal way to this goal over the floor map, or None
             floor=None,                            # () -> native.Floor: what stands in the way now, by the route planner's rules (explorer mode), or None
             trav=None)                             # terrain.traversability.Traversability when terrain.steer is on (phase 4), else None
    d.update(kw)
    return SimpleNamespace(**d)


class TargetTracker:
    """Estimate of the standoff point S and tag in the robot frame, kept alive by dead reckoning."""

    def __init__(self):
        self.reset()

    def reset(self):
        self.valid = False
        self.src = ""                 # vision | map
        self.S = (0.0, 0.0)
        self.tag = (0.0, 0.0)
        self.nh = math.pi
        self.age = 1e9
        self.dist_at_sight = 1e9
        self.last_bearing = 0.0       # survives invalidation: tells the search which way to look first
        self.flip_n = 0

    @staticmethod
    def standoff(tag, nh, off):
        n = (math.cos(nh), math.sin(nh))
        left = (n[1], -n[0])          # viewer's left when standing at S and facing the tag
        D, lat = off["distance_m"], off.get("lateral_m", 0.0)
        return (tag[0] + n[0] * D + left[0] * lat, tag[1] + n[1] * D + left[1] * lat)

    def set_vision(self, obs, off, dth=0.0):
        """The tag position from one frame is good; its facing direction (normal) is noisy at range and can flip between
        two solutions (planar pose ambiguity). The normal therefore is smoothed (more at range) and a single flipped
        normal is ignored, so the standoff point S does not jump sideways and drag the rover off course."""
        nh_new = obs.normal_heading
        if self.valid and self.src == "vision" and self.age < 1.0:
            nh_prev = wrap(self.nh - dth)
            d = wrap(nh_new - nh_prev)
            if abs(d) > math.radians(45.0) and obs.range_m > 1.2:
                self.flip_n += 1
                nh = nh_new if self.flip_n >= 3 else nh_prev        # three in a row: it really turned
            else:
                self.flip_n = 0
                a = clamp(1.25 - 0.3 * obs.range_m, 0.15, 0.85)
                nh = wrap(nh_prev + a * d)
        else:
            self.flip_n = 0
            nh = nh_new
        self.tag, self.nh = obs.p_robot, nh
        self.S = self.standoff(self.tag, self.nh, off)
        self.valid, self.src, self.age = True, "vision", 0.0
        self.dist_at_sight = math.hypot(*self.S)
        self.last_bearing = obs.bearing

    def set_map(self, pose, marker, off):
        tag = pose.to_robot((marker["x"], marker["y"]))
        nh = wrap(marker["normal_yaw"] - pose.yaw)
        self.tag, self.nh = tag, nh
        self.S = self.standoff(tag, nh, off)
        self.valid, self.src, self.age = True, "map", 0.0
        self.last_bearing = math.atan2(tag[1], tag[0])

    def set_point(self, pose, x, y, yaw):
        """Map point target (no tag): S is the point itself, the final heading error is (yaw - pose.yaw)."""
        S = pose.to_robot((x, y))
        self.S, self.tag = S, S
        self.nh = wrap(wrap(yaw - pose.yaw) - math.pi)
        self.valid, self.src, self.age = True, "point", 0.0
        self.last_bearing = math.atan2(S[1], S[0])

    def propagate(self, ds, dth, dt):
        if not self.valid:
            return
        self.age += dt
        dx, dy = ds * math.cos(dth / 2), ds * math.sin(dth / 2)
        c, s = math.cos(-dth), math.sin(-dth)

        def mv(p):
            x, y = p[0] - dx, p[1] - dy
            return (c * x - s * y, s * x + c * y)
        self.S, self.tag = mv(self.S), mv(self.tag)
        self.nh = wrap(self.nh - dth)
        self.last_bearing = math.atan2(self.tag[1], self.tag[0])

    @property
    def dist(self):
        return math.hypot(*self.S)

    @property
    def beta(self):
        return math.atan2(self.S[1], self.S[0])


class Navigator:
    ladder_env = None             # callable(ctx) -> ladder.Env, set by the mission (recovery.py knows the ground behind and the tilt)

    def __init__(self, cfg):
        self.cfg = cfg
        self.a, self.s = cfg["approach"], cfg["search"]
        self.tr = TargetTracker()
        self.follower = PathFollower(cfg)
        self.reverse_leg = ReverseLeg(cfg)
        self.native = NativeDrive(cfg) if "explorer" in cfg else None      # explorer mode: our own driver on our route (native.py)
        self.hardware = cfg["profile"] == "hardware"
        self.mode = IDLE
        self.target = None
        self.kind = "tag"
        self.point = None
        self.offset = {"distance_m": 1.0}
        self.pwm_override = None
        self.info = {}
        self.guard = SpinGuard(self.s.get("spin_cap_deg", 720.0), self.s.get("spot_reset_m", 0.8))   # survives new targets
        self.tl = None                # transition timeline (timeline.Timeline), set by the core
        self._t_now = 0.0             # time of the last step (for the dwell gauge)
        self._node = IDLE             # the node id the timeline last saw
        self.reset()
        self.search = None
        self.leg = 0                  # counts begin() calls: the explorer hands Nav2 a new goal per leg
        self._route_off = -1          # the leg on which the older planners took over from the route
        self._native_leg = -1         # the leg the explorer gave up on (our own planner drives it)
        self.marks = []               # (x, y, r, t_expire): where the safety corridor stopped the rover (ESCAPE cooldown); survives new targets
        self._steer_off_leg = -1      # phase 4: the leg on which the terrain planner failed (A* plans the rest of that leg: no chatter)
        self.planner_used = ""        # "route" | "terrain" | "astar": who planned the last path
        self.goal_w, self.goal_t = None, -1e9      # world point this leg drives to and when it was last known (the core plans the route to it)

    @property
    def tol(self):
        m = self.cfg["mission"]
        if self.kind == "point" and self.point_tol:
            return float(self.point_tol)
        return m.get("point_arrival_tol_m", 0.2) if self.kind == "point" else m["arrival_tol_m"]

    @property
    def htol(self):
        return math.radians(self.cfg["mission"]["heading_tol_deg"])

    # ------------------------------------------------------------------ control API
    def reset(self):
        self.tr.reset()
        self.mode = IDLE              # no timeline entry: begin() follows at once (new target) and records the change from the OLD node
        self.aligning = False
        self.search = None
        self.recoveries = 0
        self.creep = 0.0
        self.seen_once = False        # target seen at least once on this leg (enables retracing)
        self._seen_t = -1e9           # time of the last frame that showed the tag (VISUAL lasts approach.hold_s after it: no flicker)
        self.retraced = False
        self.scan_override = False
        self.scan_pending = False     # begin(scan_first=True): the next search starts with one full turn (SCAN)
        self.ai_tries = 0             # AI_AIM legs on this target (ai.max_legs)
        self._ai_used_t = -1e9        # capture time of the last VLM advice acted on (each advice is used once)
        self.ai_why = None            # (capture time, reason key, plain text) of the last verdict on a marker answer: the AI panel shows it
        self.ki_state = 0.0
        self.blocked_t = 0.0
        self.nopath_t0 = None         # time of the first failed A* plan with no success since (NO_PATH after lidar.avoid_timeout_s)
        self.free_t = 0.0             # seconds the way ahead has been free (resets nopath_t0)
        self.nopath_best = 1e9        # distance to the goal when the no-path clock started (0.3 m closer resets it)
        self.block_spots = []         # (x, y, distance to the goal) at each hand-over from the approach to AVOID (_blocked_cycle)
        self.block_t = 0.0
        self.backoff = 0.0
        self.backoff_t0 = 0.0
        self.avoid_t = 0.0
        self.stuck_t = 0.0
        self.prog_ds = 0.0
        self.prog_dth = 0.0
        self.replan_t = 0.0
        self.arrived_by = ""
        self.pivoting = False         # turn-on-the-spot hysteresis in the approach
        self.spots = []               # world (x, y) of every look-around on this leg (explore avoids them)
        self.vantage_tried = False
        self.open_tried = False
        self.point_tol, self.pass_through = None, False
        self._route_blocked = 0.0     # seconds our safety has stopped our own driver on the route after the ladder had given up
        self._turn_goal = 0.0         # the turn our own driver is making into the route (rad): the turn guard's request, 0 = the turn to the goal
        if self.native is not None:
            self.native.reset()
        self.search_time = 0.0        # seconds spent searching since the target was last usable (search.max_time_s)
        self._pv_rate = 0.0           # turn rate from the measured heading, smoothed (rad/s)
        self.pivot_stall_t = 0.0      # seconds of pivot commands without rotation (search.pivot_stall_s)
        self.fault_reason = ""        # why the mode is TURN_FAULT
        self._pv_sign, self._pv_acc, self._pv_tot, self._pv_goal, self._pv_t = 0, 0.0, 0.0, 0.0, 0.0     # one pivot episode (approach / align)
        self.next_plan = None         # what the next look-around spot would be (narrative / behaviour tab)
        self.goal = None              # the look-around spot being driven to
        self._plan_t = -1e9           # last obstacle-avoid plan attempt (rate limit)
        self.esc = None               # ESCAPE ladder state: rung, phase (pivot | forward), side, goal, turned, moved, t0, blocked_t

    def begin(self, target, offset, keep_hint=True, point=None, point_tol=None, pass_through=False, retrying=False, scan_first=False):
        """target = tag id (int), or a name like 'p:dump' / 'w:wp1' together with point=(x, y, yaw) in the world frame (yaw None = any
        heading). point_tol: this point's own arrival tolerance (waypoints); pass_through: do not stop, switch to the next as soon as
        the rover is within the tolerance or has passed the point. scan_first: (tags only, and search.scan_first on) the rover first
        turns one full circle on the spot, seeing every marker, and only then goes for this target (the first step of a mission)."""
        bearing = self.tr.last_bearing if keep_hint else 0.0
        self.reset()
        self.tr.last_bearing = bearing
        self.target, self.offset, self.point = target, offset, point
        self.point_tol, self.pass_through = point_tol, bool(pass_through)
        self.kind = "point" if point is not None else "tag"
        self.leg = getattr(self, "leg", 0) + 1
        self.scan_pending = bool(scan_first) and self.kind == "tag" and bool(self.s.get("scan_first", False))
        self.mode = DWELL
        self._sync(f"new target {target}" + (" (retry)" if retrying else ""))
        self.log(f"new target {target}", "INFO", "nav")

    def retry(self):
        self.search = None
        self.begin(self.target, self.offset, keep_hint=True, point=self.point,
                   point_tol=getattr(self, "point_tol", None), pass_through=getattr(self, "pass_through", False), retrying=True)

    @staticmethod
    def log(*a, **k):                 # replaced by the core's event logger
        pass

    # ------------------------------------------------------------------ the state, and its timeline
    def node(self):
        """The one node of the Behaviour diagram the navigator is in (see the comment at the top of this file)."""
        if self.mode in END_MODES:
            return self.mode
        if self.search is not None:
            return self.search["state"]
        return START if self.mode == DWELL else self.mode

    def _sync(self, why=None):
        """Record a timeline entry when the node changed since the last call. why: text, or a function making the text (so the
        per-cycle calls do not format strings that nobody reads). Without why the change was not annotated at its place."""
        n = self.node()
        if n == self._node:
            return
        old, self._node = self._node, n
        if self.tl is not None:
            if callable(why):
                why = why()
            self.tl.add("nav", old, n, why or "(change not annotated in navigator.py)")

    def _pre(self):
        return "target found again: " if self._node in SEARCH_NODES else ""

    def _go(self, mode, why=None):
        """Set the navigator mode and record the change, with its reason, where it happens."""
        self.mode = mode
        self._sync(why)

    def _sub(self, state, why=None, **fields):
        """Change the search sub-state (and fields of it) and record the change."""
        self.search.update(state=state, **fields)
        self._sync(why)

    # ------------------------------------------------------------------ main step
    def step(self, c):
        """Returns (v, w). Sets self.mode / self.info / self.pwm_override."""
        out = self._run(c)
        self._sync()                  # a change nobody annotated is still recorded (a test fails on those)
        return out

    def _run(self, c):
        self.pwm_override = None
        self.scan_override = False        # set by _scan only: the safety supervisor then skips the pivot-clearance veto
        tr = self.tr
        self.guard.set_limits(self.s.get("spin_cap_deg", 720.0), self.s.get("spot_reset_m", 0.8), self.s.get("spin_unmeasured_gain", 1.0))
        self.guard.update(c.ds, c.dth, abs(getattr(self, "_v_out", 0.0)) > 0.02, measured=bool(c.measured))
        if self.mode in (ARRIVED,):
            return 0.0, 0.0
        if self.mode in (NOT_FOUND, NO_PATH, TURN_FAULT):
            return 0.0, 0.0
        v, w = self._step(c)
        if self.mode in (NOT_FOUND, NO_PATH, ARRIVED, TURN_FAULT):
            self._v_out = 0.0
            return 0.0, 0.0
        if self.guard.exceeded and abs(v) < 0.01 and abs(w) > 0.05 and self.mode != ALIGN:
            # two full turns already at this spot: no more pivoting into the sand, turn on a slow arc instead
            if not self.guard.warned:
                self.guard.warned = True
                self.log(f"spin limit: {math.degrees(self.guard.turned):.0f} deg on the spot here; arcs only until the rover moves "
                         f"{self.guard.reset_m:.1f} m", "INFO", "search")
            v, self.pwm_override = max(self.s.get("arc_speed_mps", 0.05) or 0.05, 0.05), None
        if self.guard.exceeded and abs(w) > 0.05 and self.mode != ALIGN:
            # an arc must really travel: limit the curvature (a tight circle digs in just like a pivot)
            r_min = self.s.get("arc_min_radius_m", 0.5)
            w = clamp(w, -abs(v) / r_min, abs(v) / r_min)
        # Watch the command that will actually reach safety / the wheels. Once the spin guard converts a pivot
        # to an arc, comparing measured arc yaw against the original pivot rate falsely reports a stall.
        v, w = self._pivot_watch(c, v, w)
        self._v_out = v
        return v, w

    def _pivot_watch(self, c, v, w):
        """A pivot command that produces no rotation (stuck in the sand, wheels spinning) must not go on forever and must not be
        answered with more power: after search.pivot_stall_s the spot's turn budget counts as used (arcs / a new spot follow);
        a stalled final alignment is accepted as 'arrived' with a warning. Needs the IMU (measured yaw rate)."""
        pivot = abs(v) < 0.01 and abs(w) > 0.05
        if pivot and abs(w) >= 0.2 and c.measured and not c.wheel_fault and self.mode in (VISUAL, MAP, BLIND, ALIGN):     # a real pivot, not a steering correction
            sgn = 1 if w > 0 else -1
            if sgn != self._pv_sign:                                 # a new pivot episode (direction changed or restarted)
                self._pv_sign, self._pv_acc, self._pv_tot, self._pv_t = sgn, 0.0, 0.0, 0.0
                self._pv_goal = abs(wrap(self.tr.nh + math.pi)) if self.mode == ALIGN else max(abs(self.tr.beta), self._turn_goal)
            self._pv_acc += c.dth * sgn
            self._pv_tot += abs(c.dth)
            self._pv_t += c.dt
            if self._pv_acc < -math.radians(WRONG_DEG) and self._pv_t > 0.6:
                return self._turn_fault("sign", c)
            if self._pv_tot > self._pv_goal + math.radians(EXTRA_DEG):
                return self._turn_fault("cap", c, requested=self._pv_goal, turned=self._pv_tot)
        else:
            self._pv_sign = 0
        stall_s = float(self.s.get("pivot_stall_s", 0.0) or 0.0)
        # c.held: the safety supervisor zeroed the command (tilt, link lost, ...): no turn power reached the wheels, so no rotation is no
        # stall. Before: a tilt hold in AVOID used up the spot's turn budget and the rover crept on arcs for 15 s (tests/test_avoid_hold.py)
        if not (pivot and c.imu and stall_s > 0.0) or c.blocked or c.held:
            self.pivot_stall_t = self._pv_rate = 0.0
            return v, w
        # two witnesses, the gyro and the measured heading: one of them seeing the turn is enough. Webots since the CAD rover: the gyro reads 0, so every
        # turn longer than 2.5 s was a "stall" and the rover crept on 0.05 m/s arcs (27 s of a 160 s run), and long turns at the goal ended half way
        self._pv_rate += min(1.0, c.dt / 0.3) * (c.dth / max(c.dt, 1e-3) - self._pv_rate)
        if max(abs(c.wz), abs(self._pv_rate) if c.measured else 0.0) < max(0.2 * abs(w), 0.03):
            self.pivot_stall_t += c.dt
        else:
            self.pivot_stall_t = max(0.0, self.pivot_stall_t - 2.0 * c.dt)
        if self.pivot_stall_t < stall_s:
            return v, w
        self.pivot_stall_t = 0.0
        if self.mode == ALIGN:
            self.arrived_by = "align-stalled"
            self._go(ARRIVED, f"final turn made no rotation for {stall_s:.1f} s (search.pivot_stall_s): heading accepted as it is")
            self.log(f"approach: the final turn made no rotation for {stall_s:.1f} s; accepting the heading as it is", "WARN", "nav")
            return 0.0, 0.0
        self.guard.turned = self.guard.cap
        self.guard.warned = False
        self.log(f"pivot stalled: no rotation for {stall_s:.1f} s with turn power applied; this spot's turn budget counts as used, "
                 f"moving on (not turning harder)", "WARN", "search")
        return v, w

    def _lead(self, c):
        """Rotation (rad) that still happens after the stop command: measured yaw rate x stop lag + search.turn_lead_deg."""
        return stop_lead(c.wz, float(self.s.get("turn_stop_lag_s", 0.15)), math.radians(float(self.s.get("turn_lead_deg", 0.0))))

    def _turn_bad(self, s, c, goal):
        """None while a closed-loop search turn (s['turned'] = measured rotation so far) is fine, else 'sign' or 'cap'."""
        if not c.measured or c.wheel_fault:               # a stalled / failing wheel fights the command: the stall logic reports that
            return None
        prog = s["turned"] * (1.0 if goal >= 0 else -1.0)
        if prog < -math.radians(WRONG_DEG):
            return "sign"
        if abs(s["turned"]) > abs(goal) + math.radians(EXTRA_DEG):
            return "cap"
        return None

    def _turn_fault(self, kind, c, requested=None, turned=None):
        """The rotation does not follow the command. Never 'turn harder': stop, say why, fault the mission."""
        if kind == "sign":
            self.fault_reason = SIGN_MESSAGE
        else:
            self.fault_reason = (f"turn went too far: {math.degrees(turned or 0):.0f} deg for a {math.degrees(requested or 0):.0f} deg request "
                                 f"(cap |goal| + {EXTRA_DEG:.0f} deg). Check imu.yaw_scale / gyro_scale and run the 'Turn direction and size' self-test")
        self._go(TURN_FAULT, self.fault_reason)
        self.log(self.fault_reason, "ERROR", "search")
        return 0.0, 0.0

    def describe(self):
        """Search state for the narrative / dashboard."""
        s = self.search or {}
        return dict(state=self.mode, sub=s.get("state"), dir=s.get("dir"), recoveries=self.recoveries,
                    max_recoveries=self.s.get("max_recoveries"), goal=self.goal if s.get("state") == GOTO_SPOT else self.next_plan,
                    search_time=round(self.search_time, 1), pivot_stall=round(self.pivot_stall_t, 1))

    def live(self):
        """Live values for the Behaviour tab (approach / align and search sub-diagrams). Every gauge is
        dict(id, group, label, value, max, marks=[(at, text)], unit, text, nodes=[node ids it belongs to], alert)."""
        tr, a, sc, g, s = self.tr, self.a, self.s, self.guard, self.search
        lc = self.cfg["lidar"]
        D = math.degrees
        out = []

        def gauge(id, group, label, value, mx, unit, nodes, marks=(), text="", alert=False):
            out.append(dict(id=id, group=group, label=label, value=None if value is None else round(float(value), 2),
                            max=None if mx is None else round(float(mx), 2), unit=unit, marks=[(round(float(at), 2), t) for at, t in marks],
                            text=text, nodes=list(nodes), alert=bool(alert)))
        valid = bool(tr.valid)
        d = tr.dist if valid else None
        e = abs(wrap(tr.nh + math.pi)) if valid else None
        turn_only = float(a["turn_only_deg"])
        exit_deg = turn_only * float(a.get("turn_exit_frac", 0.6))
        # ---- approach / align
        src = ("VISUAL" if valid and tr.src == "vision" and tr.age < 0.15 else "MAP" if valid and tr.src in ("map", "point")
               else "BLIND" if valid else "none")
        gauge("src", "approach", "Target source", tr.age if valid and tr.src == "vision" else None, max(float(a["max_blind_s"]), 1.0), "s",
              (VISUAL, MAP, BLIND), [(float(a["hold_s"]), "hold_s"), (float(a["max_blind_s"]), "max_blind_s")],
              text=(f"{src}: " + (f"{tr.src}, last update {tr.age:.1f} s ago, {tr.dist_at_sight:.1f} m away when last seen" if valid and tr.src == "vision"
                                  else f"{tr.src} target (no camera needed)" if valid else "no usable target")))
        gauge("dist", "approach", "Distance to the stand-off point", d, max(2.0, (d or 0.0)), "m", (VISUAL, MAP, BLIND, ALIGN),
              [(self.tol, "arrival tolerance")], text=f"arrives below {self.tol:.2f} m")
        gauge("heading", "approach", "Heading error (facing the tag)", None if e is None else D(e), 180.0, "deg", (ALIGN,),
              [(D(self.htol), "tolerance")], text=f"aligned when below {D(self.htol):.0f} deg")
        gauge("bearing", "approach", "Bearing to the stand-off |beta|", None if not valid else D(abs(tr.beta)), 90.0, "deg", (VISUAL, MAP, BLIND),
              [(exit_deg, "stop pivoting"), (turn_only, "start pivoting")],
              text=("PIVOT on the spot (power override on hardware)" if self.pivoting else "DRIVE (trapezoid speed, PID on the bearing)") if valid else "")
        gauge("blocked", "approach", "Path blocked for", self.blocked_t, max(float(lc["avoid_trigger_s"]) * 1.5, 0.5), "s", (VISUAL, MAP, BLIND, ALIGN),
              [(float(lc["avoid_trigger_s"]), "avoid_trigger_s")], text="above the mark: plan a way around (A*)")
        gauge("avoid", "approach", "Avoiding for", self.avoid_t if self.mode == AVOID else 0.0, float(lc["avoid_timeout_s"]) * 4, "s", (AVOID,),
              [(float(lc["avoid_timeout_s"]), "avoid_timeout_s")],
              text=(f"backing off, {self.backoff:.2f} m to go" if self.backoff > 0 else f"blocked at close range {self.block_t:.1f} s (back off after "
                    f"{lc.get('avoid_backoff_after_s', 1.5):g} s)"))
        es, ec = self.esc, self._ec()
        gauge("escape", "approach", "Escape rung", (es["rung"] + 1) if (es and self.mode == ESCAPE) else 0, float(ec["rungs"]), "", (ESCAPE,),
              [(float(ec["rungs"]), "lidar.escape.rungs")],
              text=(f"{es['phase']}: " + (f"turned {D(abs(es['turned'])):.0f} of {D(abs(es['goal'])):.0f} deg" if es["phase"] == "pivot"
                                         else f"crept {es['moved']:.2f} of {float(ec['forward_m']):.2f} m") if (es and self.mode == ESCAPE)
                    else f"{len(self.marks)} block mark(s) in the map (cooldown {float(ec['cooldown_s']):g} s)"))
        pv_goal = D(self._pv_goal)
        gauge("guard", "approach", "Turn guard (rotation of this pivot)", D(self._pv_tot) if self._pv_sign else 0.0,
              max(pv_goal + EXTRA_DEG, 60.0), "deg", (VISUAL, MAP, BLIND, ALIGN), [(pv_goal + EXTRA_DEG, "cap: goal + 45")],
              text=("no pivot in progress" if not self._pv_sign else
                    f"wanted {pv_goal:.0f} deg, turned {D(self._pv_tot):.0f} deg, net direction {D(self._pv_acc):+.0f} deg (fault below -{WRONG_DEG:g})"),
              alert=self.mode == TURN_FAULT)
        # ---- search
        swept = D(s["sweep_turned"]) if s else 0.0
        gauge("swept", "search", "Looked around (this look-around)", swept, float(sc["max_sweep_deg"]), "deg", (SCAN, AIM, DWELL, SWEEP, TURN),
              [(float(sc["max_sweep_deg"]), "max_sweep_deg")], text=f"direction {'CCW' if (s or {}).get('dir', 1.0) > 0 else 'CW'}" if s else "")
        gauge("spin", "search", "Turning used at this spot", D(g.turned), D(g.cap), "deg", (SCAN, AIM, DWELL, SWEEP, TURN, MOVE_TURN),
              [(D(g.cap), "spin_cap_deg (max 720)")], text=f"moved {g.moved:.2f} m of {g.reset_m:.1f} m needed to reset", alert=g.exceeded)
        mr = sc.get("max_recoveries") or 0
        gauge("recov", "search", "Recoveries", self.recoveries, mr if mr else max(self.recoveries, 1), "", SEARCH_NODES,
              [(mr, "max_recoveries")] if mr else [], text=f"{self.recoveries} of {mr}" if mr else f"{self.recoveries} (no limit)")
        mt = float(sc.get("max_time_s", 0.0) or 0.0)
        gauge("time", "search", "Search time", self.search_time, mt if mt > 0 else max(self.search_time, 1.0), "s", SEARCH_NODES,
              [(mt, "max_time_s")] if mt > 0 else [], text=(f"{max(mt - self.search_time, 0.0):.0f} s left" if mt > 0 else "no time limit"))
        if s:
            goal = s.get("goal", 0.0)
            gauge("aim", "search", "Aim turn", D(abs(s.get("turned", 0.0))), max(D(abs(goal)), 1.0), "deg", (AIM,), [(D(abs(goal)), "goal")],
                  text=f"{D(abs(goal) - abs(s.get('turned', 0.0))):.0f} deg to go")
            look = sc["look_s"] if sc["mode"] == "continuous" else sc["dwell_s"]
            gauge("dwell", "search", "Standing still to look", max(min(self._t_now - s.get("t0", 0.0), look), 0.0) if s.get("state") == DWELL else 0.0,
                  max(look, 0.1), "s", (DWELL,), [(look, "look_s / dwell_s")])
            gauge("move", "search", "Move of this recovery", s.get("moved", 0.0) if s.get("state") == RMOVE else 0.0, max(s.get("move_len", 0.0), 0.1), "m",
                  (MOVE_TURN, RMOVE), [(s.get("move_len", 0.0), "step length")], text=f"step {s.get('move_len', 0.0):.1f} m")
            if s.get("state") == GOTO_SPOT:
                gauge("goto", "search", "Time to reach the spot", s.get("move_t", 0.0), s.get("move_timeout", 1.0), "s", (GOTO_SPOT,),
                      [(s.get("move_timeout", 1.0), "time-out")], text=f"{(self.goal or {}).get('dist', 0)} m to drive")
        spot = self.goal if (s and s.get("state") == GOTO_SPOT) else self.next_plan
        return dict(node=self.node(), mode=self.mode, sub=(s or {}).get("state"), kind=self.kind, target=self.target, gauges=out,
                    spot=dict(spot, going=bool(s and s.get("state") == GOTO_SPOT)) if spot else None,
                    order=self.recovery_order(), tried=dict(vantage=self.vantage_tried, open_space=self.open_tried), spots_done=len(self.spots),
                    search_dir=(s or {}).get("dir"), src=tr.src if valid else "", fault=self.fault_reason if self.mode == TURN_FAULT else "",
                    pivoting=bool(self.pivoting), aligning=bool(self.aligning))

    def _step(self, c):
        tr = self.tr
        self._t_now = c.t
        self._apply_marks(c)

        if self.kind == "point":
            if c.map_ok and c.pose is not None:
                px, py, pyaw = self.point
                tr.set_point(c.pose, px, py, c.pose.yaw if pyaw is None else pyaw)
            else:
                tr.valid = False                      # no trusted pose: look around for ANY tag to relocalise
        elif c.obs is not None:
            tr.set_vision(c.obs, self.offset, c.dth)
            self.seen_once = True
            self._seen_t = c.t
        elif c.map_ok and c.pose is not None and c.marker is not None:
            tr.set_map(c.pose, c.marker, self.offset)
        else:
            tr.propagate(c.ds, c.dth, c.dt)

        if self.scan_pending and self.search is None:
            self._start_scan(c)
        scanning = self.search is not None and self.search["state"] == SCAN         # a sighting does not end the first full turn

        blind_ok = tr.valid and tr.src == "vision" and tr.age < self.a["max_blind_s"] and tr.dist_at_sight < self.a["max_blind_dist_m"]
        hold_ok = tr.valid and tr.age < self.a["hold_s"]
        usable = tr.valid and (tr.src in ("map", "point") or hold_ok or blind_ok)
        if tr.valid and not usable:
            tr.valid = False        # we lost it for good: search, keeping last_bearing as a hint

        if usable and not scanning:
            if self.search is not None:
                self.log(f"search: target {self.target} found again ({tr.src})", "INFO", "search")
            self.search = None
            self.recoveries = 0
            self.creep = 0.0
            self.search_time = 0.0
            self.goal = self.next_plan = None
            v, w = self._approach(c, fresh=(c.obs is not None))
        else:
            v, w = self._search(c)
        self.info = dict(mode=self.mode, d=round(tr.dist, 2) if tr.valid else None,
                         beta=round(math.degrees(tr.beta), 1) if tr.valid else None, src=tr.src, age=round(tr.age, 1) if tr.valid else None)
        return v, w

    # ------------------------------------------------------------------ approach
    def _approach(self, c, fresh):
        tr, a = self.tr, self.a
        d, beta = tr.dist, tr.beta
        if c.pose is not None:                                 # before the hand-over: Nav2 follows the route to this point too
            G = c.pose.to_world(tr.S)
            self.goal_w, self.goal_t = (float(G[0]), float(G[1])), c.t
        back = self.reverse_leg.step(self.leg, self.target, d, beta, c.behind) if c.pose is not None and tr.src in ("map", "point") else None
        if back is not None:
            self._go(MAP, lambda: self._pre() + "backing to the dump over mapped ground")
            return back
        if self._delegate(c, fresh, d):
            return self._external(c, d)
        if c.ext is not None and self._native_leg == self.leg and self._leg_open(c, fresh, d):
            c.ext.tally("native", c.dt)
            out = self._native_route(c)
            if out is not None:
                return out
        # --- obstacle avoidance trigger (stage 5)
        if c.avoid_ok and c.pose is not None:
            S_w = c.pose.to_world(tr.S)
            ahead_blocked = c.blocked or not line_free(c.grid, (c.pose.x, c.pose.y), S_w, skip_start=0.3, skip_end=0.3)
            self.blocked_t = self.blocked_t + c.dt if ahead_blocked else 0.0
            if not ahead_blocked:
                self._noreverse_t0 = None
            self.free_t = 0.0 if (ahead_blocked or self.mode == AVOID) else self.free_t + c.dt
            if self.free_t > 3.0:
                self.nopath_t0 = None                     # 3 s of free driving toward the goal: an old planning failure no longer counts
            if self.nopath_t0 is not None:
                dg = math.hypot(S_w[0] - c.pose.x, S_w[1] - c.pose.y)
                if dg < self.nopath_best - 0.3:
                    self.nopath_t0 = None                 # 0.3 m closer than when the clock started (the straight line may still cross clutter): not stuck
            lc = self.cfg["lidar"]
            if self._nopath_expired(c):
                return 0.0, 0.0
            if self.mode not in (AVOID, ESCAPE) and self.blocked_t > lc["avoid_trigger_s"] and c.t - self._plan_t >= 0.2:     # A* at most 5 Hz
                self._plan_t = c.t
                if self._plan_avoid(c):
                    if self._blocked_cycle(c, S_w):
                        return 0.0, 0.0
                    self.avoid_t = 0.0
                    self._go(AVOID, f"path to the stand-off blocked for {self.blocked_t:.1f} s (lidar.avoid_trigger_s {lc['avoid_trigger_s']:g}): planned a way around")
                elif c.blocked and self.mode != NO_PATH and self.blocked_t > lc.get("avoid_backoff_after_s", 1.5) and self._escape_on():
                    # nose inside an obstacle's safety margin, no path from here: work free FORWARDS (pivot / creep), never reverse
                    if self._blocked_cycle(c, S_w):
                        return 0.0, 0.0
                    self._start_escape(c, f"blocked {self.blocked_t:.1f} s by the safety corridor and no path from here")
                elif c.blocked and self.mode != NO_PATH and self.blocked_t > lc.get("avoid_backoff_after_s", 1.5) and self._may_reverse(c):
                    # nose inside an obstacle's safety margin: A* cannot start from here. Back off first, then plan again
                    # (before v4 the rover could stand here forever)
                    if self._blocked_cycle(c, S_w):
                        return 0.0, 0.0
                    self.avoid_t = 0.0
                    self._go(AVOID, f"blocked {self.blocked_t:.1f} s and no path from here: backing off first, then planning again")
                    self.backoff, self.backoff_t0, self.block_t = self.backoff_len(lc), 0.0, 0.0
                    self.follower.set_path([])
                    self.log("avoid: blocked and no path from here; backing off, then replanning", "INFO", "nav")
            self._take_route(c, d)
        if self.mode == NO_PATH:                                   # _may_reverse gave up in this cycle
            return 0.0, 0.0
        if self.mode == ESCAPE:
            return self._escape(c)
        if self.mode == AVOID:
            return self._avoid(c)
        if self.nopath_t0 is not None and self._hole_ahead(c):
            return 0.0, 0.0                                        # no way round it: wait (the no-path clock runs), never through it

        if self.pass_through and self.kind == "point" and (d < self.tol or (tr.S[0] < 0.0 and d < max(3.0 * self.tol, 0.6))):
            self.arrived_by = "pass-through"                              # no stop: the mission switches to the next waypoint at once
            self._go(ARRIVED, f"pass-through point reached ({d:.2f} m, tolerance {self.tol:.2f} m, or already passed it)")
            return 0.0, 0.0
        if self.aligning and d > 2.0 * self.tol:
            self.aligning = False
        if d < self.tol:
            self.aligning = True
        if self.aligning:
            e = wrap(tr.nh + math.pi)           # heading error to face the tag squarely
            self._go(ALIGN, lambda: self._pre() + f"{d:.2f} m from the stand-off, inside the arrival tolerance {self.tol:.2f} m: turning to face it")
            if abs(e) < self.htol:
                self.arrived_by = tr.src if fresh else "dead-reckoning" if tr.src == "vision" else tr.src
                self._go(ARRIVED, f"heading error {math.degrees(abs(e)):.1f} deg inside the tolerance {math.degrees(self.htol):.0f} deg")
                return 0.0, 0.0
            w = clamp(a["k_w"] * e, -a["w_turn_max_rad_s"], a["w_turn_max_rad_s"])
            if abs(w) < a["w_min_rad_s"]:
                w = math.copysign(a["w_min_rad_s"], e)
            return 0.0, w

        # VISUAL = the tag was seen in this frame or within hold_s (the camera is slower than the control loop and a detection flickers:
        # without this the mode flipped VISUAL / BLIND / MAP every other cycle)
        if fresh or c.t - self._seen_t < a["hold_s"]:
            self._go(VISUAL, lambda: self._pre() + f"tag {self.target} seen: steering to the stand-off point")
        elif tr.src in ("map", "point"):
            self._go(MAP, lambda: self._pre() + f"tag not in view; steering to the stand-off point known from the {'map' if tr.src == 'map' else 'task / waypoint point'}")
        else:
            self._go(BLIND, lambda: f"tag not detected in this frame: steering on the estimate (last seen {tr.age:.1f} s ago; hold_s {a['hold_s']:g}, blind up to {a['max_blind_s']:g} s)")
        half = c.fov / 2.0
        beta_c = beta
        if fresh:      # keep the tag in view while steering to the standoff point
            tb = math.atan2(tr.tag[1], tr.tag[0])
            lim = a["keep_in_view_frac"] * half
            beta_c = clamp(beta, tb - lim, tb + lim)
        turn_only = math.radians(a["turn_only_deg"])
        # hysteresis: start pivoting above turn_only_deg, keep pivoting until well inside it (no pivot/drive chatter)
        self.pivoting = abs(beta) > (turn_only * a.get("turn_exit_frac", 0.6) if self.pivoting else turn_only)
        if self.pivoting:
            self.pwm_override = self._turn_pwm()
            w = clamp(a["k_w"] * beta, -a["w_turn_max_rad_s"], a["w_turn_max_rad_s"])
            if abs(w) < a["w_min_rad_s"]:
                w = math.copysign(a["w_min_rad_s"], beta)
            return 0.0, w
        # trapezoid: cruise at v_max, brake along a constant-deceleration curve into the standoff point
        v_brake = math.sqrt(2.0 * a["decel_mps2"] * max(d - 0.5 * self.tol, 0.0)) if not self.pass_through else 9.9      # pass-through: no braking
        v = clamp(min(a["v_max_mps"], v_brake), a["v_min_mps"], a["v_max_mps"]) * max(0.0, math.cos(beta_c)) ** 2
        v = max(v, a["v_min_mps"] * 0.8) if abs(beta_c) < turn_only else v
        self.ki_state = clamp(self.ki_state + a.get("ki_w", 0.0) * beta_c * c.dt, -0.3, 0.3)
        w = a["k_w"] * beta_c - a.get("kd_w", 0.0) * c.wz + self.ki_state          # PID; D acts on the measured yaw rate
        w = clamp(w, -a["w_turn_max_rad_s"], a["w_turn_max_rad_s"])
        if abs(beta_c) > math.radians(2.0) and abs(w) < a["w_min_rad_s"] * 0.7:
            w = math.copysign(a["w_min_rad_s"] * 0.7, beta_c)
        return v, w

    def _turn_pwm(self):
        return self.s.get("turn_pwm") if self.hardware else None

    # ------------------------------------------------------------------ avoidance
    def _may_reverse(self, c):
        """The avoid back-off drives backwards, so the floor behind must have been SEEN free (lidar.avoid_backoff_needs_known). Otherwise
        it does not reverse: it holds and says why once in a while (the no-path time-out then gives up in plain words)."""
        lc = self.cfg["lidar"]
        if not lc.get("avoid_backoff_needs_known", True):
            return True
        rb = self.cfg["robot"]
        ok, unk = rear_known_free(c.grid, c.pose, rb["length_m"], rb["width_m"], float(lc.get("avoid_backoff_m", 0.25)) + float(lc.get("avoid_backoff_margin_m", 0.15)))
        if not ok and rear_on_trail(c.trail, c.pose, rb["length_m"], float(lc.get("avoid_backoff_m", 0.25)),
                                    float(self.cfg["autonomy"].get("trail_tol_m", 0.3))):
            ok = True                               # the rover drove over this floor itself: known free without a sensor
        if ok:
            self._noreverse_t0 = None
            self._backoff_len = float(lc.get("avoid_backoff_m", 0.25))
            return True
        if self._blind_backoff_allowed(c, lc, rb):
            return True
        if c.t - getattr(self, "_rear_warn_t", -1e9) > 10.0:
            self._rear_warn_t = c.t
            self.log(f"avoid: not reversing: {unk * 100:.0f} % of the floor behind is not known free (lidar.avoid_backoff_needs_known); holding", "WARN", "nav")
        t0 = getattr(self, "_noreverse_t0", None)
        if t0 is None:
            self._noreverse_t0 = t0 = c.t
        if c.t - t0 > float(lc["avoid_timeout_s"]):          # stuck for good: front blocked, rear unknown or blocked -> give up in plain words
            self.follower.set_path([])
            self.backoff = 0.0
            c.grid is not None and c.grid.set_extra(0.0)
            self._go(NO_PATH, f"blocked in front for {c.t - t0:.0f} s and the floor behind is not known free (lidar.avoid_backoff_needs_known): "
                              f"not reversing blind, so there is no way out")
            self.log("avoid: blocked, and reversing would be blind: giving up (NO_PATH)", "WARN", "nav")
        return False

    def _blind_backoff_allowed(self, c, lc, rb):
        """No LiDAR means the floor behind is never "known free", which used to end in NO_PATH. A short blind reverse
        (lidar.avoid_backoff_blind_m, at most lidar.avoid_backoff_blind_max in a row, renewed after avoid_backoff_blind_renew_s) is allowed
        while nothing behind was SEEN occupied. The safety supervisor's reverse limits still apply on top."""
        blind_m = float(lc.get("avoid_backoff_blind_m", 0.0))
        if blind_m <= 0.0 or c.grid is None or c.pose is None:
            return False
        if c.t - getattr(self, "_blind_t", -1e9) > float(lc.get("avoid_backoff_blind_renew_s", 30.0)):
            self._blind_n = 0
        if getattr(self, "_blind_n", 0) >= int(lc.get("avoid_backoff_blind_max", 3)):
            return False
        if rear_seen_blocked(c.grid, c.pose, rb["length_m"], rb["width_m"], blind_m + float(lc.get("avoid_backoff_margin_m", 0.15))):
            return False
        self._blind_n = getattr(self, "_blind_n", 0) + 1
        self._blind_t = c.t
        self._backoff_len = blind_m
        self._noreverse_t0 = None
        self.log(f"avoid: floor behind is unknown but not seen blocked: blind reverse {self._blind_n} of "
                 f"{int(lc.get('avoid_backoff_blind_max', 3))}, {blind_m:g} m (lidar.avoid_backoff_blind_m)", "INFO", "nav")
        return True

    def backoff_len(self, lc):
        """Distance of the next back-off: set by _may_reverse (blind = short), else lidar.avoid_backoff_m."""
        return getattr(self, "_backoff_len", float(lc.get("avoid_backoff_m", 0.25)))

    # ------------------------------------------------------------------ explorer mode (autonomy/explorer.py): Nav2 drives this leg
    def _delegate(self, c, fresh, d):
        """True when the outside planner drives: explorer on, the goal comes from the map / a point (not a tag in view: VISUAL stays
        ours), not aligning, outside the arrival tolerance, and not a pass-through point already reached."""
        if c.ext is None or self._native_leg == self.leg:       # the explorer gave up on this leg: our own planner drives it (explorer.native_fallback)
            return False
        return self._leg_open(c, fresh, d)

    def _leg_open(self, c, fresh, d):
        """The part of a leg that is driven to a known point, not at a tag in view and not inside the arrival tolerance."""
        if c.pose is None or self.tr.src not in ("map", "point"):
            return False
        if fresh or c.t - self._seen_t < self.a["hold_s"] or self.aligning or d < self.tol:
            return False
        return not (self.pass_through and self.kind == "point" and self.tr.S[0] < 0.0 and d < max(3.0 * self.tol, 0.6))

    def _external(self, c, d):
        tr = self.tr
        yaw = None if (self.kind == "point" and self.point[2] is None) else wrap(tr.nh + math.pi)
        env = self.ladder_env(c) if (self.ladder_env is not None and c.ext.lad is not None) else None
        if c.ext.lad is not None:
            c.ext.lad.log = self.log
        c.ext.log = self.log
        n = self.native
        n.look(c.t, c.pose, c.route, self.goal_w, tr.S, c.floor)
        (v, w), why = c.ext.drive(c.t, (self.target, self.leg), tr.S, yaw, c.pose, blocked=c.blocked, dt=c.dt, env=env, held=bool(c.held), native=n)
        self._turn_goal = abs(n.err) if c.ext.driver == "native" else 0.0
        if c.ext.lad is not None and c.ext.lad.active:
            self._go(UNBLOCK, lambda: f"{c.ext.lad.last}")
        else:
            self._go(MAP, lambda: self._pre() + ("explorer: our own driver follows the route" if c.ext.native else "explorer: Nav2 drives to the goal our navigator chose"))
        if why and c.ext.c.get("native_fallback", False) and self._native_leg != self.leg:
            self._native_leg = self.leg
            self.log(f"explorer gave up on this leg ({why}): our own planner drives it now (explorer.native_fallback)", "WARN", "nav")
            c.ext.fails = 0
            return 0.0, 0.0
        if why:
            self._go(NO_PATH, f"explorer: {why}")
            self.log(f"explorer gave up on this leg: {why}", "WARN", "nav")
            return 0.0, 0.0
        return v, w

    def _native_route(self, c):
        """A native leg follows our route, always (it is what Nav2 was following), not only when it is quicker than the straight line. None: no fresh route, or
        the body would touch something that has come up since it was made: the older planners decide."""
        n = self.native
        n.look(c.t, c.pose, c.route, self.goal_w, self.tr.S, c.floor)
        self._route_blocked = self._route_blocked + c.dt if c.blocked else 0.0
        if self._route_blocked > self.cfg["lidar"].get("avoid_backoff_after_s", 1.5) and self._route_off != self.leg:
            self._route_off = self.leg
            self.log("our own driver: the safety check stops the rover on the route, the older planners drive the rest of this leg", "WARN", "nav")
        if self.mode in (AVOID, ESCAPE):                 # the older planners have started a way round or a back-off: they finish it and keep the leg, no taking turns
            self._route_off = self.leg
        if self._route_off == self.leg or not n.fresh or n.check(0.2) or (n.at_end and n.partial):
            self._turn_goal = 0.0
            return None
        self._planner_note("route", c)
        v, w = n.cmd()
        self._turn_goal = abs(n.err)
        self._go(MAP, lambda: self._pre() + "explorer: our own driver follows the route")
        return v, w

    def _plan_route(self, c, start, goal):
        """Global route: the terrain planner when terrain.steer is on and its traversability exists (phase 4), else A*. The terrain
        planner's path is never trusted over the grid: an empty result, an exception or a path through a lethal cell falls back to A*,
        and A* keeps the rest of that leg (hysteresis: two planners must not take turns near a hill edge). Returns a path or None."""
        way = self._route_path(c, start, goal)
        if way:
            self._planner_note("route", c)
            return way
        tc = self.cfg.get("terrain") or {}
        if tc.get("steer", False) and c.trav is not None and self._steer_off_leg != self.leg:
            why = ""
            try:
                from .terrain.planner import plan as terrain_plan
                path, _cost, why = terrain_plan(c.grid, c.trav, None, start, goal, self.cfg)
            except Exception as e:                       # the planner is advisory: A* always takes over
                path, why = [], f"terrain planner error {e!r}"
            if path and not self._path_hits_lethal(c.grid, path):
                self._planner_note("terrain", c)
                return path
            self._steer_off_leg = self.leg
            self.log(f"terrain planner gave no usable path ({why or 'path crosses a lethal cell'}): A* plans the rest of this leg", "WARN", "nav")
        path = astar(c.grid, start, goal)
        if path is not None:
            self._planner_note("astar", c)
        return path

    def _route_path(self, c, start, goal):
        """The rest of the time-optimal way (terrain.route) from here, or None: too old, for another goal, too far away, or through a cell the
        grid calls occupied by now (then the older planners take over)."""
        r = c.route
        if not r or not r["ok"] or c.t - r["t"] > float(self.cfg["terrain"]["route"]["max_age_s"]) or math.dist(r["goal"], goal) > 0.15:
            return None
        P = r["path"]
        d = [math.dist(p, start) for p in P]
        k = min(range(len(P)), key=d.__getitem__)
        if d[k] > 0.5:
            return None
        rest = P[k:]
        return None if self._path_hits_lethal(c.grid, rest, over_terrain=True) else rest

    def _take_route(self, c, d):
        """Drive the planned way although nothing blocks the straight one: it is quicker / safer over this ground (terrain.route.min_gain)."""
        r, rc = c.route, (self.cfg.get("terrain") or {}).get("route") or {}
        if not r or not r["better"] or self.mode in (AVOID, ESCAPE, NO_PATH) or self.aligning or d < float(rc["min_dist_m"]):
            return False
        path = self._route_path(c, (c.pose.x, c.pose.y), self.goal_w)
        if not path or len(path) < 2:
            return False
        self._planner_note("route", c)
        self.follower.set_path(path)
        self.avoid_t = self.replan_t = 0.0
        s = "blocked" if math.isinf(r["straight_s"]) else f"{r['straight_s']:.0f} s"
        self._go(AVOID, f"{r['mode']} way over this ground: {r['time_s']:.0f} s for {r['length_m']:.1f} m (straight ahead: {s})")
        return True

    def _planner_note(self, who, c):
        if who != self.planner_used:
            self.planner_used = who
            self.log(f"route planned by {dict(route='travel time over the floor map (terrain.route)', terrain='the terrain planner (terrain.steer)').get(who, 'A* on the occupancy grid')}", "INFO", "nav")

    @staticmethod
    def _path_hits_lethal(grid, path, over_terrain=False):
        """True when a waypoint between the first and the last lies in an OCCUPIED cell (the planner must never route through what the grid
        calls an obstacle; the start and the goal disc may lie inside a margin, as in astar)."""
        occ = grid.occupied()
        if over_terrain:                              # a way made from the ground classes: they know better than the grid's terrain layer
            occ = (grid.L > grid.thresh) | grid.prior | grid.blind | grid.stvl | grid.marks
        for x, y in path[1:-1]:
            ix, iy = grid.world_to_cell(x, y)
            if 0 <= ix < grid.nx and 0 <= iy < grid.ny and occ[iy, ix]:
                return True
        return False

    # ------------------------------------------------------------------ escape (v11 phase 3, docs/NAVIGATION_V11_PLAN.md)
    def _ec(self):
        return dict(ESCAPE_DEFAULTS, **(self.cfg["lidar"].get("escape") or {}))

    def _escape_on(self):
        return bool(self._ec()["enabled"])

    def _start_escape(self, c, why):
        """Blocked by the corridor with no path from here (the old answer: reverse, or hold until NO_PATH). Rungs: pivot toward the freer
        side, creep forward if the front is clear, replan; the sides alternate and the pivot grows (+a, -a, +2a, -2a from the heading at
        the start). Never reverses. The blocking spot becomes a temporary mark in the grid so MAP / VISUAL do not drive straight back in."""
        e = self._ec()
        self.follower.set_path([])
        self.backoff = 0.0
        if c.grid is not None:
            c.grid.set_extra(0.0)
        self._mark_block(c)
        self._apply_marks(c)
        side = self._free_side(c)
        a = float(e["pivot_deg"])
        self.esc = dict(rung=0, side0=side, phase="pivot", t0=c.t, turned=0.0, net=0.0, moved=0.0, blocked_t=0.0, goal=side * math.radians(a))
        self._go(ESCAPE, f"{why}: escaping forwards, rung 1 of {int(e['rungs'])}: pivot {a:g} deg to the {'left' if side > 0 else 'right'} (the freer side)")
        self.log(f"escape: {why}; pivot {a:g} deg {'left' if side > 0 else 'right'} (freer side), then creep forward and replan; never reversing", "INFO", "nav")

    def _free_side(self, c):
        """+1 (left) or -1 (right): the side with fewer blocked cells (grid.inflated(), out of the map counts as blocked) within
        lidar.escape.look_m, in the sector 20-160 deg off the heading. A near tie turns toward the goal."""
        e = self._ec()
        g, p = c.grid, c.pose
        toward = 1.0 if (not self.tr.valid or self.tr.beta >= 0.0) else -1.0
        if g is None or p is None:
            return toward
        k = max(int(float(e["look_m"]) / g.res), 1)
        cx, cy = g.world_to_cell(p.x, p.y)
        yy, xx = np.mgrid[cy - k:cy + k + 1, cx - k:cx + k + 1]
        inside = (xx >= 0) & (xx < g.nx) & (yy >= 0) & (yy < g.ny)
        blocked = np.ones(xx.shape, bool)
        inf = g.inflated()
        blocked[inside] = inf[yy[inside], xx[inside]]
        dx, dy = (xx - cx) * g.res, (yy - cy) * g.res
        r = np.hypot(dx, dy)
        rel = np.arctan2(dy, dx) - p.yaw
        rel = (rel + math.pi) % (2.0 * math.pi) - math.pi
        ring = (r > 0.5 * g.res) & (r <= k * g.res)
        lo, hi = math.radians(20.0), math.radians(160.0)
        left, right = ring & (rel > lo) & (rel < hi), ring & (rel < -lo) & (rel > -hi)
        fl = float(blocked[left].mean()) if left.any() else 1.0
        fr = float(blocked[right].mean()) if right.any() else 1.0
        if abs(fl - fr) < float(e["tie_frac"]):
            return toward
        return 1.0 if fl < fr else -1.0

    def _mark_block(self, c):
        """Remember where the corridor stopped the rover: a disc (escape.mark_r_m) just past the measured clearance, for escape.cooldown_s."""
        e = self._ec()
        cool, r = float(e["cooldown_s"]), float(e["mark_r_m"])
        if c.pose is None or c.clearance is None or cool <= 0.0 or float(c.clearance) > float(e["mark_max_m"]):
            return
        if c.stop_source == "depth_blind" and not e["mark_blind"]:
            return                                     # a blind camera range is not an obstacle: marking it closed a 1.1 m garage passage (docs/KNOWN_TEST_FAILURES.md, Group F)
        d = 0.5 * float(self.cfg["robot"]["length_m"]) + max(float(c.clearance), 0.0) + r
        x, y = c.pose.x + d * math.cos(c.pose.yaw), c.pose.y + d * math.sin(c.pose.yaw)
        self.marks = [m for m in self.marks if math.hypot(m[0] - x, m[1] - y) > r] + [(x, y, r, c.t + cool)]

    def _apply_marks(self, c):
        if self.marks:
            self.marks = [m for m in self.marks if m[3] > c.t]
        g = c.grid
        if g is not None and hasattr(g, "set_marks") and (self.marks or getattr(g, "_marks_key", ())):
            g.set_marks([(x, y, r) for x, y, r, _ in self.marks])

    def _escape(self, c):
        e, s = self._ec(), self.esc
        if s is None or c.pose is None or c.grid is None:
            self.esc = None
            self._go(VISUAL, "escape needs the trusted pose and the map: handing the decision back to the approach")
            return 0.0, 0.0
        if c.t - s.get("t_last", c.t) > 1.0:            # a search ran in between (target lost, then found again): this rung is stale
            self.esc = None
            self._go(VISUAL, "escape interrupted by a search: back to the approach (blocked again = a fresh escape)")
            return 0.0, 0.0
        s["t_last"] = c.t
        self._go(ESCAPE, lambda: self._pre() + "escape goes on")     # records search -> ESCAPE when a short search ran in between; else no-op
        if self.nopath_t0 is not None:
            self.nopath_t0 += c.dt                      # the no-path clock waits while the ladder works (its rungs bound the time)
        el = c.t - s["t0"]
        s["blocked_t"] = s["blocked_t"] + c.dt if c.blocked else 0.0
        if s["phase"] == "pivot":
            s["turned"] += c.dth
            bad = self._turn_bad(s, c, s["goal"])
            if bad:
                self.esc = None
                return self._turn_fault(bad, c, requested=abs(s["goal"]), turned=abs(s["turned"]))
            done = abs(s["turned"]) >= abs(s["goal"]) - self._lead(c)
            stopped = s["blocked_t"] > float(e["blocked_s"])
            if done or stopped or el > float(e["rung_timeout_s"]):
                why = "pivot done" if done else ("pivot blocked by the safety corridor" if stopped else "pivot timed out")
                out = self._escape_replan(c, why)
                if out is not None:
                    return out
                if stopped:
                    return self._next_rung(c, why)
                s.update(phase="forward", t0=c.t, moved=0.0, blocked_t=0.0)
                return 0.0, 0.0
            self.pwm_override = self._turn_pwm()
            return 0.0, math.copysign(float(e["pivot_rate_rad_s"]), s["goal"])
        s["moved"] += abs(c.ds)                        # forward creep
        stopped = s["blocked_t"] > float(e["blocked_s"])
        if s["moved"] >= float(e["forward_m"]) or stopped or el > float(e["rung_timeout_s"]):
            why = (f"crept {s['moved']:.2f} m" if not stopped else "forward blocked by the safety corridor")
            if stopped:
                self._mark_block(c)
            out = self._escape_replan(c, why)
            if out is not None:
                return out
            return self._next_rung(c, why)
        return float(e["forward_speed_mps"]), 0.0

    def _escape_replan(self, c, why):
        """After a rung: a path now -> AVOID follows it; the straight way free -> back to the approach; else None (next rung)."""
        if self._plan_avoid(c):
            self.esc = None
            self.avoid_t, self.replan_t, self.block_t = 0.0, 0.0, 0.0
            self._go(AVOID, f"escape: {why}, and a way around opened up: following it")
            return 0.0, 0.0
        S_w = c.pose.to_world(self.tr.S)
        if not c.blocked and line_free(c.grid, (c.pose.x, c.pose.y), S_w, skip_start=0.3, skip_end=0.3):
            self.esc = None
            self.blocked_t = 0.0
            self._go(VISUAL, f"escape: {why}; the straight way to the goal is free: back to the approach")
            return 0.0, 0.0
        return None

    def _next_rung(self, c, why):
        e, s = self._ec(), self.esc
        n = int(e["rungs"])
        s["net"] += s["turned"]
        k = s["rung"] + 1
        if k >= n:
            self.esc = None
            self.follower.set_path([])
            self._go(NO_PATH, f"escape: all {n} rungs tried (pivots both ways, forward creeps), still blocked with no path: the mission's recovery takes over")
            self.log(f"escape: {n} rungs tried, still no way out ({why}); giving up on this leg (no path)", "WARN", "nav")
            return 0.0, 0.0
        side = s["side0"] if k % 2 == 0 else -s["side0"]
        a = float(e["pivot_deg"]) * (1 + k // 2)
        s.update(rung=k, phase="pivot", t0=c.t, turned=0.0, moved=0.0, blocked_t=0.0, goal=side * math.radians(a) - s["net"])
        self.log(f"escape rung {k + 1} of {n} ({why}): pivot to {a:g} deg {'left' if side > 0 else 'right'} of the starting heading", "INFO", "nav")
        return 0.0, 0.0

    def _plan_avoid(self, c):
        S_w = c.pose.to_world(self.tr.S)
        path = self._plan_route(c, (c.pose.x, c.pose.y), S_w)
        if path is None:
            if self.nopath_t0 is None:
                self.nopath_t0 = c.t
                self.nopath_best = math.hypot(S_w[0] - c.pose.x, S_w[1] - c.pose.y)
            return False
        self.nopath_t0 = None
        self.follower.set_path(path)
        return True

    def _hole_ahead(self, c, reach=0.5):
        """A crater or lethal ground the MAP knows lies in the rover's lane, up to `reach` ahead of the bumper. The safety corridor stops only for what a
        sensor sees; with no way round, the rover drove straight on through a crater of the layout, twice in one run (tests/test_arena.py, 2026-12-23)."""
        g, p, rb = c.grid, c.pose, self.cfg["robot"]
        if g is None or p is None:
            return False
        x, y = np.meshgrid(np.arange(0.5 * rb["length_m"], 0.5 * rb["length_m"] + reach, 0.5 * g.res),
                           np.linspace(-0.5 * rb["width_m"], 0.5 * rb["width_m"], max(3, int(2.0 * rb["width_m"] / g.res) + 1)))
        cy, sy = math.cos(p.yaw), math.sin(p.yaw)
        ix = np.floor((p.x + cy * x - sy * y - g.ox) / g.res).astype(int)
        iy = np.floor((p.y + sy * x + cy * y - g.oy) / g.res).astype(int)
        ok = (ix >= 0) & (ix < g.nx) & (iy >= 0) & (iy < g.ny)
        return bool((g.blind | g.terrain)[iy[ok], ix[ok]].any())

    def _blocked_cycle(self, c, S_w):
        """Owner report 2026-12-06 (obstacle in the way + tag visible -> forward / back in place for ever): the stand-off point lay in a
        rock's safety margin. VISUAL drove in, the corridor stopped it, AVOID planned (a successful plan restarted the no-path clock)
        or backed off, 'the straight way is free' handed back to VISUAL, and so on. Every hand-over to AVOID is recorded; the
        approach.blocked_cycles-th one at the same spot (all within 0.4 m) with no progress toward the goal (< 0.15 m) ends it:
        a tag approach this close to the stand-off (approach.blocked_arrive_m) stops here as ARRIVED (arrived_by 'blocked': the tag
        is in reach, which is what the stand-off is for); anything else is NO_PATH (the mission faults, Retry continues).
        True = handled (the caller returns zero)."""
        a = self.a
        n = int(a.get("blocked_cycles", 3) or 0)
        if n <= 0:
            return False
        dg = math.hypot(S_w[0] - c.pose.x, S_w[1] - c.pose.y)
        self.block_spots.append((c.pose.x, c.pose.y, dg))
        last = self.block_spots[-n:]
        if len(last) < n:
            return False
        x0, y0, d0 = last[0]
        same = all(math.hypot(x - x0, y - y0) < 0.4 for x, y, _ in last)
        if not same or d0 - min(d for _, _, d in last) > 0.15:
            return False
        self.follower.set_path([])
        self.backoff = 0.0
        if c.grid is not None:
            c.grid.set_extra(0.0)
        near = float(a.get("blocked_arrive_m", 0.6) or 0.0)
        if self.kind != "point" and dg <= near:
            self.arrived_by = "blocked"
            self._go(ARRIVED, f"stand-off point blocked by an obstacle ({n} tries from the same spot, no progress): stopping here, "
                              f"{dg:.2f} m short (inside approach.blocked_arrive_m {near:g} m)")
            self.log(f"stand-off of {self.target} is blocked by an obstacle: stopped {dg:.2f} m short of it", "WARN", "nav")
            return True
        self._go(NO_PATH, f"blocked {n} times at the same spot with no progress toward the goal ({dg:.2f} m away, approach.blocked_cycles "
                          f"{n}): the goal is blocked (inside an obstacle's safety margin)")
        self.log(f"blocked {n} times at the same spot, {dg:.2f} m from the goal: giving up (NO_PATH)", "WARN", "nav")
        return True

    def _nopath_expired(self, c):
        """No A* path for lidar.avoid_timeout_s (across back-offs, replans and MAP / AVOID switches) -> NO_PATH: the mission faults
        'no path around obstacle' (Retry continues). Found by tools/fuzz_core.py --gen 2 (case 28): a goal point inside a rock made the
        rover cycle MAP -> AVOID (back off) -> 'went around' (an EMPTY path) -> MAP for the whole run; NO_PATH used to be overwritten
        in the same cycle and never reached the mission."""
        T = float(self.cfg["lidar"]["avoid_timeout_s"])
        if self.nopath_t0 is None or c.t - self.nopath_t0 <= T:
            return False
        self.follower.set_path([])
        self.backoff = 0.0
        c.grid is not None and c.grid.set_extra(0.0)
        self._go(NO_PATH, f"no path to the goal for {c.t - self.nopath_t0:.0f} s (lidar.avoid_timeout_s {T:g}): the goal is blocked "
                          f"(inside an obstacle or walled in)")
        self.log(f"no path to the goal for {c.t - self.nopath_t0:.0f} s: giving up (NO_PATH)", "WARN", "nav")
        return True

    def _avoid(self, c):
        if c.pose is None or c.grid is None:              # lost the trusted pose: give the decision back to the approach logic
            self._go(VISUAL, "avoidance needs the trusted pose and the map: handing the decision back to the approach")
            c.grid is not None and c.grid.set_extra(0.0)
            return 0.0, 0.0
        self.avoid_t += c.dt
        self.replan_t += c.dt
        lc = self.cfg["lidar"]
        # deadlock breaker: not moving for a while -> treat obstacles as bigger (path bends away) and replan now.
        # c.held: the safety supervisor zeroed the last command (link lost, tilt, E-STOP, ...): standing still is not a deadlock, so the
        # window starts again. Before: a 3-4 s hold between a rock and a crater grew the inflation, closed the gap, no path, FAULT
        # (SELFFIX_WEBOTS.md finding 1, tests/test_avoid_hold.py)
        if c.held:
            self.stuck_t, self.prog_ds, self.prog_dth = 0.0, 0.0, 0.0
        else:
            self.prog_ds += abs(c.ds)
            self.prog_dth += c.dth                               # signed: IMU jitter cancels, a real turn does not
            self.stuck_t += c.dt
        if self.stuck_t > lc["avoid_stuck_s"]:
            if self.prog_ds < 0.03 and abs(self.prog_dth) < 0.15:
                self.replan_t = 9.9
                c.grid.set_extra(min(c.grid.extra + lc["avoid_extra_step_m"], lc["avoid_extra_max_m"]))
            self.stuck_t, self.prog_ds, self.prog_dth = 0.0, 0.0, 0.0
        # blocked by the safety corridor for a while (e.g. a rock at the front corner): back off a little, then replan
        if self._nopath_expired(c):
            return 0.0, 0.0
        if self.backoff > 0.0:
            self.backoff -= abs(c.ds)
            if c.blocked and self.avoid_t - self.backoff_t0 > 0.1:
                # the REAR is blocked (a wall / rock behind): reversing further cannot help. Before: the rover stood against
                # "obstacle behind" until the 6 s back-off time-out, every cycle (fuzz case 28)
                self.backoff, self.replan_t, self.block_t = 0.0, 9.9, 0.0
                self.log("avoid: back-off stopped, something is behind; replanning from here", "INFO", "nav")
                return 0.0, 0.0
            if self.backoff <= 0.0 or self.avoid_t - self.backoff_t0 > 6.0:
                self.backoff, self.replan_t = 0.0, 9.9
            return -0.08, 0.0
        self.block_t = self.block_t + c.dt if c.blocked else 0.0
        if self.block_t > lc.get("avoid_backoff_after_s", 1.5) and self._escape_on():
            self.block_t = 0.0
            # counted like a hand-over from the approach: a goal inside a margin always 'has' a path (the goal disc is free), so
            # AVOID -> ESCAPE -> AVOID would cycle at the same spot for ever (tests/test_livelock.py BlockedStandoffTests)
            if self._blocked_cycle(c, c.pose.to_world(self.tr.S)):
                return 0.0, 0.0
            self._start_escape(c, f"blocked {lc.get('avoid_backoff_after_s', 1.5):g} s at close range while going around")
            return self._escape(c)
        if self.block_t > lc.get("avoid_backoff_after_s", 1.5) and self._may_reverse(c):
            self.block_t, self.backoff, self.backoff_t0 = 0.0, self.backoff_len(lc), self.avoid_t
            c.grid.set_extra(min(c.grid.extra + lc["avoid_extra_step_m"], lc["avoid_extra_max_m"]))
            self.log("avoid: blocked at close range, backing off and replanning", "INFO", "nav")
            return -0.08, 0.0
        if self.mode == NO_PATH:                                   # _may_reverse gave up in this cycle
            return 0.0, 0.0
        if self.replan_t > 1.0:
            self.replan_t = 0.0
            if not self._plan_avoid(c):
                self.follower.set_path([])  # an old path led here and is no use; wait for the map to change or the no-path time-out
        if not self.follower.path:
            # no path: an EMPTY path is not "went around the obstacle" (that was the livelock). If the straight way to the goal is free
            # (A* plans on the inflated map and can fail where the line is clear), drive it; the no-path clock keeps running.
            if self.blocked_t == 0.0 and not c.blocked and self.backoff <= 0.0:
                self._go(VISUAL, "no path planned, but the straight way to the goal is free: driving it (the no-path clock keeps running)")
                c.grid.set_extra(0.0)
            return 0.0, 0.0
        v, w, done = self.follower.step(c.pose, self.a["v_max_mps"], c.grid)
        if done or self.avoid_t > lc["avoid_timeout_s"] * 4:
            self._go(VISUAL, "went around the obstacle (path finished)" if done else f"avoidance took longer than 4 x lidar.avoid_timeout_s ({self.avoid_t:.0f} s): back to the approach")
            self.blocked_t = 0.0
            c.grid.set_extra(0.0)
        return v, w

    # ------------------------------------------------------------------ search / recovery (v2)
    # Strategy, in order (TUNE: change it in _new_search):
    #   1. RETRACE: the tag was seen on this leg and is now lost -> drive back along our own breadcrumbs to where it was seen
    #   2. AIM + SWEEP: the map / memory says where the tag should be -> turn so the likely sector is swept FIRST, then sweep
    #      continuously in ONE direction (no +x/-x oscillation, which is slow and can skip the tag between looks)
    #   3. full one-direction sweep (no hint)
    #   4. after a full 360 with nothing: RECOVER = move (toward the expected standoff if known, else outward) and repeat
    def _hint(self, c):
        """(bearing, distance) toward the target tag if a remembered pose + the map (learned position first) say where it is."""
        m = c.search_marker or c.marker
        if c.hint_pose is not None and m is not None:
            p = c.hint_pose.to_robot((m["x"], m["y"]))
            return math.atan2(p[1], p[0]), math.hypot(*p)
        return None

    def _hint_standoff(self, c):
        """(bearing, distance) to the standoff point (or task point) from the remembered pose, with creep."""
        if c.hint_pose is None:
            return None
        if self.kind == "point":
            p = c.hint_pose.to_robot(self.point[:2])
            return math.atan2(p[1], p[0]), math.hypot(*p)
        if (c.search_marker or c.marker) is None:
            return None
        m, D = (c.search_marker or c.marker), self.offset["distance_m"] + self.creep
        n = (math.cos(m["normal_yaw"]), math.sin(m["normal_yaw"]))
        lat = self.offset.get("lateral_m", 0.0)
        Sw = (m["x"] + n[0] * D + n[1] * lat, m["y"] + n[1] * D - n[0] * lat)
        p = c.hint_pose.to_robot(Sw)
        return math.atan2(p[1], p[0]), math.hypot(*p)

    def _turn_cmd(self, remaining, rate):
        """Turn toward `remaining` radians at `rate`, slowing for the last part."""
        return math.copysign(min(rate, max(abs(remaining) * 2.0, self.a["w_min_rad_s"])), remaining)

    def _sweep_rate(self, c):
        """Never sweep so fast that a tag crossing the view is seen in fewer than min_frames_in_view camera frames."""
        sc = self.s
        lim = 0.7 * c.fov * max(c.cam_fps, 3.0) / max(sc["min_frames_in_view"], 1)
        return min(sc["sweep_rate_rad_s"], lim)

    def _new_search(self, c, why=""):
        sc = self.s
        h = self._hint(c) if self.kind == "tag" else None
        st = dict(state=DWELL, t0=c.t, turned=0.0, goal=0.0, dir=1.0, sweep_turned=0.0, sweep_signed=0.0, moved=0.0, move_len=0.0, turn_t=0.0, aim_t=0.0)
        why = (why + ": ") if why else ("no tag in view yet: " if self.mode == DWELL else "target lost: ")
        path = c.retrace if (self.seen_once and not self.retraced and sc.get("retrace", True) and c.retrace) else None
        if path and len(path) >= 2:
            self.retraced = True
            self.follower.set_path(path)
            st["state"] = RETRACE
            self.log(f"search: target {self.target} lost; retracing {len(path)} breadcrumbs to where it was last seen", "INFO", "search")
            why += f"seen on this leg: retracing {len(path)} breadcrumbs to where it was last seen"
        elif sc["mode"] == "continuous" and h is not None:
            W = clamp(0.25 + 0.05 * min(h[1], 6.0), 0.5 * c.fov, 1.6)        # start this far before the expected bearing
            d = 1.0 if h[0] >= 0 else -1.0
            st.update(state=AIM, goal=wrap(h[0] - d * W), dir=d)
            self.log(f"search: map says tag {self.target} is at {math.degrees(h[0]):+.0f} deg, {h[1]:.1f} m; aiming, then sweeping "
                     f"{'CCW' if d > 0 else 'CW'}", "INFO", "search")
            why += (f"map / memory says the tag is {h[1]:.1f} m away at {math.degrees(h[0]):+.0f} deg: aiming there first, "
                    f"then sweeping {'CCW' if d > 0 else 'CW'}")
        else:
            d = 1.0 if self.tr.last_bearing >= 0 else -1.0
            st.update(state=SWEEP if sc["mode"] == "continuous" else TURN, dir=d)
            self.log(f"search: no hint for {self.target}; {sc['mode']} sweep {'CCW' if d > 0 else 'CW'} (last seen side)", "INFO", "search")
            why += f"no hint where it is: {sc['mode']} look-around {'CCW' if d > 0 else 'CW'} (side where it was last seen)"
        self.search = st
        self._sync(why)
        self.next_plan = None
        try:
            pose = c.pose or c.hint_pose
            sp = self._plan_spot(c, pose, peek=True)
        except Exception:
            sp = None
        if sp is not None:
            self.next_plan = dict(why=sp[2], x=round(sp[0], 2), y=round(sp[1], 2), dist=round(math.hypot(sp[0] - pose.x, sp[1] - pose.y), 1),
                                  kind=(c.planner.last or {}).get("kind") if c.planner is not None else None)

    def _start_scan(self, c):
        """The first search of a mission: one full turn before anything else, no aiming at a remembered / layout bearing (those are
        placeholders until the markers have been seen). Direction: the side the target was last seen on, else CCW."""
        self.scan_pending = False
        d = 1.0 if self.tr.last_bearing >= 0 else -1.0
        self.search = dict(state=SCAN, t0=c.t, turned=0.0, goal=0.0, dir=d, sweep_turned=0.0, sweep_signed=0.0, moved=0.0, move_len=0.0,
                           turn_t=0.0, aim_t=0.0, seen=0)
        deg = float(self.s["scan_first_deg"])
        self.log(f"search: first look-around of the mission: one full {deg:.0f} deg turn {'CCW' if d > 0 else 'CW'} to see every marker, "
                 f"then going for target {self.target}", "INFO", "search")
        self._sync(f"first look-around of the mission (search.scan_first): a full {deg:.0f} deg turn {'CCW' if d > 0 else 'CW'} before going for "
                   f"target {self.target}; every marker seen on the way is remembered")

    def _scan(self, c, s):
        """SCAN: pivot one full circle (search.scan_first_deg), whatever is seen; then the normal search takes over (aim at the now
        remembered bearing of the target, else sweep). Counts against the turning budget of the spot and uses the sweep speed limit."""
        sc = self.s
        self.mode = SCAN
        if c.obs is not None:
            s["seen"] += 1
        s["sweep_turned"] += abs(c.dth)
        s["sweep_signed"] += c.dth * s["dir"]
        if c.measured and not c.wheel_fault and s["sweep_signed"] < -math.radians(WRONG_DEG):
            return self._turn_fault("sign", c)
        goal = math.radians(float(sc["scan_first_deg"]))
        if s["sweep_turned"] >= goal - self._lead(c) or self.guard.exceeded:
            why = (f"turned {math.degrees(s['sweep_turned']):.0f} deg" if s["sweep_turned"] >= goal - self._lead(c)
                   else "the turning budget of this spot is used up")
            self.log(f"search: first look-around finished ({why}); target {self.target} was in view in {s['seen']} frames", "INFO", "search")
            self.retraced = True                          # nothing to retrace after a turn on the spot
            self.search = None
            self._new_search(c, f"first look-around finished ({why}), target in view in {s['seen']} frames")
            return 0.0, 0.0
        self.pwm_override = self._turn_pwm()
        self.scan_override = bool(self.cfg["safety"].get("scan_pivot_override", False))
        return (sc["arc_speed_mps"] if sc["turn_style"] == "arc" else 0.0), s["dir"] * self._sweep_rate(c)

    def _search(self, c):
        sc = self.s
        self.search_time += c.dt
        mt = float(sc.get("max_time_s", 0.0) or 0.0)
        if mt > 0.0 and self.search_time > mt:
            self._go(NOT_FOUND, f"searched {self.search_time:.0f} s, longer than search.max_time_s {mt:g}")
            self.log(f"search: target {self.target} not found within the {mt:.0f} s search budget (search.max_time_s)", "ERROR", "search")
            return 0.0, 0.0
        if self.search is None:
            self._new_search(c)
        s = self.search
        st = s["state"]
        if st == SCAN:
            return self._scan(c, s)
        if st != AI_AIM and self._ai_wanted(c, st):
            return self._ai_enter(c, s)
        if st == AI_AIM:
            return self._ai_aim(c, s)
        if st == RETRACE:
            self.mode = RETRACE
            pose = c.hint_pose or c.pose
            if pose is None:
                self._sub(DWELL, "retrace needs a pose and there is none: looking around here", t0=c.t)
                return 0.0, 0.0
            v, w, done = self.follower.step(pose, 0.2)
            if done or c.blocked:
                self._sub(DWELL, "retrace finished: looking around here" if done else "retrace blocked (safety stop ahead): looking around here", t0=c.t)
                self.log("search: retrace finished, looking around", "INFO", "search")
                return 0.0, 0.0
            return v, w
        if st == AIM:
            self.mode = AIM
            s["turned"] += c.dth
            s["aim_t"] += c.dt
            rem = s["goal"] - s["turned"]
            bad = self._turn_bad(s, c, s["goal"])
            if bad == "sign":
                return self._turn_fault("sign", c)
            if bad == "cap":
                self.log(f"search: aim turn stopped at the cap ({math.degrees(s['turned']):.0f} deg for a {math.degrees(s['goal']):.0f} deg request)", "WARN", "search")
                self._sub(DWELL, f"aim turn stopped at the cap ({math.degrees(s['turned']):.0f} deg for a {math.degrees(s['goal']):.0f} deg request)", t0=c.t)
                return 0.0, 0.0
            if self.guard.exceeded:
                return self._recover(c, "turning budget of this spot used up "
                                        f"({math.degrees(self.guard.turned):.0f} of {math.degrees(self.guard.cap):.0f} deg)")
            if abs(rem) < math.radians(sc["heading_tol_deg"]) + self._lead(c) or s["aim_t"] > 12.0:
                self._sub(DWELL, f"facing the expected bearing (within {sc['heading_tol_deg']:g} deg)" if s["aim_t"] <= 12.0 else "aim turn took 12 s: looking from here", t0=c.t)
                return 0.0, 0.0
            self.pwm_override = self._turn_pwm()
            return 0.0, self._turn_cmd(rem, sc["aim_rate_rad_s"])
        if st == DWELL:
            self.mode = DWELL
            look = sc["look_s"] if sc["mode"] == "continuous" else sc["dwell_s"]
            if c.t - s["t0"] < look:
                return 0.0, 0.0
            self._sub(SWEEP if sc["mode"] == "continuous" else TURN,
                      f"looked for {look:g} s without seeing the tag: " + ("sweeping on" if sc["mode"] == "continuous" else "next turning step"),
                      goal=0.0, turned=0.0, turn_t=0.0)
            st = s["state"]
        if st == GOTO_SPOT:
            return self._goto_spot(c, s)
        if st == SWEEP:
            self.mode = SWEEP
            s["sweep_turned"] += abs(c.dth)
            s["sweep_signed"] = s.get("sweep_signed", 0.0) + c.dth * s["dir"]
            if c.measured and not c.wheel_fault and s["sweep_signed"] < -math.radians(WRONG_DEG):
                return self._turn_fault("sign", c)
            if s["sweep_turned"] >= math.radians(sc["max_sweep_deg"]) or self.guard.exceeded:
                return self._recover(c, self._why_done(s))
            self.pwm_override = self._turn_pwm()
            return (sc["arc_speed_mps"] if sc["turn_style"] == "arc" else 0.0), s["dir"] * self._sweep_rate(c)
        if st == TURN:                                   # stepped mode: one direction, short dwells, no oscillation
            self.mode = TURN
            if s["goal"] == 0.0:
                s.update(goal=s["dir"] * sc["step_fov_fraction"] * c.fov, turned=0.0, turn_t=0.0)
            s["turned"] += c.dth
            s["turn_t"] += c.dt
            s["sweep_turned"] += abs(c.dth)
            rem = s["goal"] - s["turned"]
            bad = self._turn_bad(s, c, s["goal"])
            if bad == "sign":
                return self._turn_fault("sign", c)
            if s["sweep_turned"] >= math.radians(sc["max_sweep_deg"]) or self.guard.exceeded:
                return self._recover(c, self._why_done(s))
            timeout = abs(s["goal"]) / max(sc["turn_rate_rad_s"], 0.05) * sc["turn_timeout_factor"] + 2.0
            if bad == "cap" or abs(rem) < math.radians(sc["heading_tol_deg"]) + self._lead(c) or s["turn_t"] > timeout:
                self._sub(DWELL, "step turn stopped at the cap" if bad == "cap" else "step turn timed out" if s["turn_t"] > timeout
                          else "step turn done: looking", t0=c.t, goal=0.0)
                return 0.0, 0.0
            self.pwm_override = self._turn_pwm()
            return (sc["arc_speed_mps"] if sc["turn_style"] == "arc" else 0.0), self._turn_cmd(rem, sc["turn_rate_rad_s"])
        if st == MOVE_TURN:
            self.mode = TURN
            s["turned"] += c.dth
            s["turn_t"] += c.dt
            rem = s["goal"] - s["turned"]
            bad = self._turn_bad(s, c, s["goal"])
            if bad == "sign":
                return self._turn_fault("sign", c)
            if bad == "cap" or abs(rem) < math.radians(sc["heading_tol_deg"]) + self._lead(c) or s["turn_t"] > 14.0:
                if s["move_len"] > 0.05:
                    self._sub(RMOVE, f"turned toward the new direction: moving {s['move_len']:.1f} m", moved=0.0)
                else:
                    self._sub(DWELL, "turned to the new direction (no move needed): looking again", t0=c.t, sweep_turned=0.0)
                return 0.0, 0.0
            self.pwm_override = self._turn_pwm()
            return 0.0, self._turn_cmd(rem, sc["aim_rate_rad_s"])
        if st == RMOVE:
            self.mode = RMOVE
            s["moved"] += c.ds
            if s["moved"] >= s["move_len"] or c.blocked:
                self._sub(DWELL, f"moved {s['moved']:.2f} m of {s['move_len']:.1f} m" + (" (blocked)" if c.blocked else "") + ": looking around again",
                          t0=c.t, sweep_turned=0.0)
                return 0.0, 0.0
            return 0.10, 0.0
        return 0.0, 0.0

    def recovery_order(self):
        """search.recovery_order filtered to known options (the default order if the list is empty or bad)."""
        order = [o for o in (self.s.get("recovery_order") or []) if o in RECOVERY_OPTIONS]
        return order or list(RECOVERY_OPTIONS)

    def _plan_spot(self, c, pose, peek=False):
        """Next look-around spot (x, y, why, face_yaw or None), trying search.recovery_order (default):
        vantage      the tag is REMEMBERED (confirmed sightings in data/markers.json, or the layout if search.vantage_from_layout):
                     a vantage point in front of it, from which the camera will see it
        open_space   open space nearby (away from walls / rocks: do not spin in a corner or in the sand the last spin dug up)
        explore      the spot that shows the most floor the camera has not seen yet
        step_move    (not a spot: the fixed turn-and-move step the caller uses when nothing above gives a spot)
        peek=True only asks what the next spot would be (no bookkeeping)."""
        pl = c.planner
        if pl is None or pose is None or self.kind != "tag":
            return None
        p3 = (pose.x, pose.y, pose.yaw)
        m = c.learned if c.learned is not None else (c.marker if self.s.get("vantage_from_layout", False) else None)
        for opt in self.recovery_order():
            if opt == "vantage" and m is not None and not self.vantage_tried:
                if not peek:
                    self.vantage_tried = True
                v = pl.vantage(m, p3, views=c.learned_views, spots=self.spots)
                if v is not None:
                    src = "remembered" if c.learned is not None else "layout"
                    return v[0], v[1], f"vantage point of the {src} tag {self.target}", v[2]
            elif opt == "open_space" and not self.open_tried:
                if not peek:
                    self.open_tried = True
                q = pl.open_space(p3, self.spots)
                if q is not None:
                    return q[0], q[1], "open space", None
            elif opt == "explore":
                f = m if m is not None else (c.search_marker or c.marker)
                q = pl.explore(p3, self.spots, focus=(f["x"], f["y"]) if f is not None else None)
                if q is not None:
                    return q[0], q[1], f"explore ({pl.last.get('gain_m2', 0)} m^2 unseen there)", None
        return None

    # ------------------------------------------------------------------ ai branch: VLM search guide
    # c.ai = dict(t=capture time, seen, bearing=rad in the robot frame NOW (moved with the odometry history), conf, n=agreeing answers)
    def _ai_cfg(self):
        return self.cfg.get("ai") or {}

    def _ai_gate(self, ai, key, text):
        """A verdict against this marker answer: not used. Stored with the answer's capture time so the core can show it in the AI panel."""
        self.ai_why = (ai["t"], key, text)
        return False

    def _ai_wanted(self, c, st):
        a, ai = self._ai_cfg(), c.ai
        if not (a.get("enabled") and a.get("search_guide", True)) or ai is None or self.kind != "tag":
            return False
        if not ai.get("seen") or ai.get("bearing") is None or ai["t"] <= self._ai_used_t:
            return False
        if st not in (DWELL, SWEEP, TURN, AIM):
            return False                                 # busy elsewhere: no verdict yet (a newer answer makes it 'replaced' in the core)
        if self.ai_tries >= int(a.get("max_legs", 4)):
            return self._ai_gate(ai, "max_legs", f"all {int(a.get('max_legs', 4))} AI legs for this target are used up")
        if self.guard.exceeded:
            return self._ai_gate(ai, "turn_cap", "the spin cap is reached: no more turns toward the board")
        if any(abs(wrap(ai["bearing"] - b)) < math.radians(float(a.get("known_tag_gate_deg", 12.0))) for b in ai.get("others") or ()):
            self._ai_used_t = ai["t"]                    # the model points at a board the decoder reads as ANOTHER tag: not the target
            return self._ai_gate(ai, "known_tag_gate", f"the board is within {float(a.get('known_tag_gate_deg', 12.0)):g} deg of a tag the decoder "
                                                       "reads as another one: not the target")
        h = self._hint(c)
        if h is not None and abs(wrap(ai["bearing"] - h[0])) > math.radians(float(a.get("hint_gate_deg", 40.0))):
            # the map knows roughly where the target is and the model points elsewhere: with 3 boards in the arena that is most often
            # ANOTHER board (Webots, decoder reach 3.5 m: the guide drove 4 legs toward tag 2 while the map said tag 1 was behind)
            self._ai_used_t = ai["t"]
            off = math.degrees(abs(wrap(ai["bearing"] - h[0])))
            return self._ai_gate(ai, "hint_gate", f"the board is {off:.0f} deg from where the map puts the target (gate {float(a.get('hint_gate_deg', 40.0)):g} deg)")
        if ai.get("conf", 0.0) < float(a.get("min_conf", 0.5)):
            return self._ai_gate(ai, "low_confidence", f"confidence {ai.get('conf', 0.0):.2f} is below ai.min_conf {float(a.get('min_conf', 0.5)):g}")
        if ai.get("n", 1) < int(a.get("min_agree", 1)):
            return self._ai_gate(ai, "too_few_agree", f"{ai.get('n', 1)} agreeing answer(s), ai.min_agree needs {int(a.get('min_agree', 1))}")
        if abs(ai["bearing"]) >= 0.5 * c.fov + math.radians(20.0):
            return self._ai_gate(ai, "outside_view", "the bearing is outside the camera view (plus 20 deg)")
        return True

    def _ai_enter(self, c, s):
        ai = c.ai
        self._ai_used_t = ai["t"]
        self.ai_tries += 1
        self._sub(AI_AIM, f"the vision-language model sees a marker board at {math.degrees(ai['bearing']):+.0f} deg (confidence {ai.get('conf', 0):.2f}, "
                          f"{(c.t - ai['t']):.1f} s old): turn there and drive a leg of {float(self._ai_cfg().get('leg_m', 1.0)):g} m (try {self.ai_tries})",
                  goal=ai["bearing"], turned=0.0, aim_t=0.0, phase="turn", moved=0.0, drive_t=0.0, err=0.0, misses=0, reaims=0)
        self.log(f"ai: marker board reported at {math.degrees(ai['bearing']):+.0f} deg; turning toward it", "INFO", "search")
        self.ai_why = (ai["t"], "used", f"navigator: turned toward the board at {math.degrees(ai['bearing']):+.0f} deg (AI_AIM leg {self.ai_tries})")
        return 0.0, 0.0

    def _ai_aim(self, c, s):
        a, sc = self._ai_cfg(), self.s
        self.mode = AI_AIM
        ai = c.ai
        fresh = ai is not None and ai["t"] > self._ai_used_t
        if fresh:
            self._ai_used_t = ai["t"]
        if s["phase"] == "turn":
            s["turned"] += c.dth
            s["aim_t"] += c.dt
            if fresh:
                rem0 = s["goal"] - s["turned"]
                if ai.get("seen") and ai.get("bearing") is not None and abs(wrap(ai["bearing"] - rem0)) < math.radians(30.0) and s["reaims"] < 2:
                    # a newer answer that agrees (within 30 deg): re-aim as a NEW guarded turn from here (turned = 0). Keeping the old
                    # 'turned' made a goal of the other sign look like a turn sign fault (Webots run S0+ai B2).
                    s.update(goal=ai["bearing"], turned=0.0, reaims=s["reaims"] + 1)
                elif not (ai.get("seen") and ai.get("bearing") is not None) or abs(wrap(ai["bearing"] - rem0)) >= math.radians(30.0):
                    s["misses"] += 1                                         # gone, or the model contradicts itself
                    if s["misses"] >= 2:
                        self._sub(DWELL, "AI aim abandoned: the model's answers disagree or no longer see the board (2 answers)", t0=c.t)
                        return 0.0, 0.0
            rem = s["goal"] - s["turned"]
            bad = self._turn_bad(s, c, s["goal"])
            if bad == "sign":
                return self._turn_fault("sign", c)
            if bad == "cap" or self.guard.exceeded:
                self._sub(DWELL, "AI aim turn stopped at the turn cap: looking from here", t0=c.t)
                return 0.0, 0.0
            if abs(rem) < math.radians(sc["heading_tol_deg"]) + self._lead(c) or s["aim_t"] > 10.0:
                s.update(phase="drive", err=rem)
                return 0.0, 0.0
            self.pwm_override = self._turn_pwm()
            return 0.0, self._turn_cmd(rem, sc["aim_rate_rad_s"])
        # drive phase: a straight leg toward the board, steering on newer answers; the tag decoder takes over as soon as it reads it
        s["drive_t"] += c.dt
        s["moved"] += abs(c.ds)
        s["err"] -= c.dth
        if fresh:
            if ai.get("seen") and ai.get("bearing") is not None:
                s["err"], s["misses"] = ai["bearing"], 0
            else:
                s["misses"] += 1
        leg, v = float(a.get("leg_m", 1.0)), float(a.get("leg_speed_mps", 0.15))
        if c.blocked or s["moved"] >= leg or s["drive_t"] > leg / max(v, 0.05) * 2.0 + 3.0 or s["misses"] >= 2:
            why = ("blocked" if c.blocked else "the model no longer sees it (2 answers)" if s["misses"] >= 2
                   else f"drove the {leg:g} m leg" if s["moved"] >= leg else "leg time-out")
            self._sub(DWELL, f"AI leg ended ({why}): looking around here", t0=c.t)
            return 0.0, 0.0
        return v, clamp(1.5 * s["err"], -0.4, 0.4)

    def _goto_spot(self, c, s):
        sc = self.s
        self.mode = RMOVE
        s["move_t"] += c.dt
        pose = c.pose or c.hint_pose
        done = pose is None or c.blocked or s["move_t"] > s["move_timeout"]
        v = w = 0.0
        if not done:
            v, w, done = self.follower.step(pose, sc.get("spot_speed_mps", 0.15), c.grid if c.pose is not None else None)
        if done:
            why = "blocked" if c.blocked else ("time-out" if s["move_t"] > s["move_timeout"] else "arrived")
            self.log(f"search: at the new spot ({why}); looking around", "INFO", "search")
            self._new_search(c, f"at the new spot ({why})")        # a fresh look-around: aims at the expected bearing first if known
            return 0.0, 0.0
        return v, w

    def _why_done(self, s):
        sc = self.s
        if s["sweep_turned"] >= math.radians(sc["max_sweep_deg"]):
            return f"{math.degrees(s['sweep_turned']):.0f} deg looked at (search.max_sweep_deg {sc['max_sweep_deg']:g})"
        return f"turning budget of this spot used up ({math.degrees(self.guard.turned):.0f} of {math.degrees(self.guard.cap):.0f} deg)"

    def _recover(self, c, why_done=""):
        """A full look-around found nothing: reposition and look again instead of giving up. TUNE: strategy."""
        sc = self.s
        self.recoveries += 1
        why_done = (why_done + ", no tag: ") if why_done else "no tag: "
        if sc["max_recoveries"] and self.recoveries > sc["max_recoveries"]:
            self._go(NOT_FOUND, why_done + f"recovery {self.recoveries} is more than search.max_recoveries ({sc['max_recoveries']})")
            self.log(f"search: target {self.target} not found after {sc['max_recoveries']} recoveries", "ERROR", "search")
            return 0.0, 0.0
        pose = c.pose or c.hint_pose
        if pose is not None:
            self.spots.append((pose.x, pose.y))
        spot = self._plan_spot(c, pose)
        if spot is not None:
            x, y, why, face = spot
            path = None
            if c.grid is not None and c.pose is not None:
                path = self._plan_route(c, (c.pose.x, c.pose.y), (x, y))
            if path is None:
                path = [(pose.x, pose.y), (x, y)]
            self.follower.set_path(path)
            L = sum(math.hypot(b[0] - a[0], b[1] - a[1]) for a, b in zip(path[:-1], path[1:]))
            kind = (c.planner.last or {}).get("kind") if c.planner is not None else None
            self.goal = dict(why=why, x=round(x, 2), y=round(y, 2), dist=round(L, 1), kind=kind)
            self._sub(GOTO_SPOT, why_done + f"recovery {self.recoveries}: driving to {why} ({L:.1f} m)", move_t=0.0, move_timeout=L / 0.05 + 15.0, face=face)
            self.log(f"search: recovery {self.recoveries}: going to {why} at ({x:.2f}, {y:.2f}), {L:.1f} m away", "INFO", "search")
            self.mode = RMOVE
            return 0.0, 0.0
        if "step_move" not in self.recovery_order():
            self._go(NOT_FOUND, why_done + "no look-around spot is left and the step_move recovery is switched off")
            self.log(f"search: target {self.target} not found: no look-around spot is left and the 'step_move' recovery is switched off", "ERROR", "search")
            return 0.0, 0.0
        length = sc["recover_step_m"] * min(1.0 + 0.3 * self.recoveries, 2.5)
        h = self._hint_standoff(c)
        if h is not None and h[1] < 0.3 and self.kind == "tag":
            self.creep += sc["recover_step_m"]               # at the expected standoff and still nothing: back off along the normal
            h = self._hint_standoff(c)
        if h is not None:
            bearing, length = h[0], min(sc["hint_leg_m"], h[1])
        else:
            bearing = math.radians(90.0 if self.recoveries % 2 else -90.0)     # no idea: zig-zag outward
        self.log(f"search: recovery {self.recoveries}: turn {math.degrees(bearing):+.0f} deg, move {length:.1f} m, look again", "INFO", "search")
        self._sub(MOVE_TURN, why_done + f"recovery {self.recoveries}: no spot to drive to, so a step: turn {math.degrees(bearing):+.0f} deg, move {length:.1f} m",
                  goal=bearing if abs(bearing) > math.radians(5) else 0.0, turned=0.0, turn_t=0.0, move_len=length)
        self.mode = TURN
        return 0.0, 0.0

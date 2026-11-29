"""Tag navigation: visual servo to a standoff point, search, recovery, blind final approach, map hint, avoidance.

Everything you are likely to want to tweak is in config/robot.yaml (sections `search` and `approach`) and can be
edited live from the dashboard Tuning panel.  Places in this file you may want to change are marked  # TUNE.

Frames: robot x forward, y left, yaw counter-clockwise positive.
"""
import math
from types import SimpleNamespace

from .lidar_proc import PathFollower, astar, line_free
from .mathutil import Pose2D, clamp, wrap
from .turnguard import EXTRA_DEG, SIGN_MESSAGE, WRONG_DEG, stop_lead

IDLE, DWELL, TURN, RMOVE, VISUAL, BLIND, MAP, ALIGN, AVOID, ARRIVED, NOT_FOUND, NO_PATH = (
    "IDLE", "SEARCH_DWELL", "SEARCH_TURN", "RECOVER_MOVE", "VISUAL", "BLIND", "MAP", "ALIGN", "AVOID",
    "ARRIVED", "NOT_FOUND", "NO_PATH")
TURN_FAULT = "TURN_FAULT"       # a closed-loop turn went the wrong way / far too far (turnguard.py): the mission faults
AIM, SWEEP, RETRACE = "SEARCH_AIM", "SEARCH_SWEEP", "RETRACE"
GOTO_SPOT = "GOTO_SPOT"
RECOVERY_OPTIONS = ("vantage", "open_space", "explore", "step_move")      # search.recovery_order: tried in this order


class SpinGuard:
    """Counts rotation on the spot. A skid-steer pivot digs into sand, so at one spot the rover may turn at most
    search.spin_cap_deg (hard limit, 720 = two full turns). The count resets after the rover has really moved
    spot_reset_m. Over the cap, the navigator replaces pivots by slow arcs and the search moves to a new spot."""

    HARD_CAP_DEG = 720.0              # two full turns: no setting can raise the limit above this

    def __init__(self, cap_deg=720.0, reset_m=0.5):
        self.cap = math.radians(min(float(cap_deg), self.HARD_CAP_DEG))
        self.reset_m = reset_m
        self.turned = 0.0
        self.moved = 0.0              # straight-line distance from where this spot started (odometry), not the path length:
        self.warned = False           # wiggling or IMU velocity noise must not count as having left the spot
        self._p = [0.0, 0.0, 0.0]
        self._o = (0.0, 0.0)

    def update(self, ds, dth, driving=True):
        """driving=False (the last command was a pivot): odometry 'distance' then is velocity noise, not travel."""
        if not driving:
            ds = 0.0
        p = self._p
        p[0] += ds * math.cos(p[2] + dth / 2)
        p[1] += ds * math.sin(p[2] + dth / 2)
        p[2] += dth
        self.turned += abs(dth)
        self.moved = math.hypot(p[0] - self._o[0], p[1] - self._o[1])
        if self.moved >= self.reset_m:
            self.turned, self.moved, self.warned = 0.0, 0.0, False
            self._o = (p[0], p[1])

    def set_limits(self, cap_deg, reset_m):
        """Live changes (dashboard slider / behaviour tab). The cap can never exceed HARD_CAP_DEG."""
        self.cap = math.radians(max(min(float(cap_deg), self.HARD_CAP_DEG), 1.0))
        self.reset_m = float(reset_m)

    @property
    def exceeded(self):
        return self.turned >= self.cap

    def left(self):
        return max(self.cap - self.turned, 0.0)


def make_ctx(**kw):
    d = dict(t=0.0, dt=0.05, obs=None, ds=0.0, dth=0.0, pose=None, hint_pose=None, marker=None,
             blocked=False, grid=None, map_ok=False, avoid_ok=False, fov=1.0, imu=False, wz=0.0, cam_fps=10.0,
             retrace=None, planner=None, learned=None, learned_views=(), search_marker=None, measured=False, wheel_fault=False)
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
    def __init__(self, cfg):
        self.cfg = cfg
        self.a, self.s = cfg["approach"], cfg["search"]
        self.tr = TargetTracker()
        self.follower = PathFollower(cfg)
        self.hardware = cfg["profile"] == "hardware"
        self.mode = IDLE
        self.target = None
        self.kind = "tag"
        self.point = None
        self.offset = {"distance_m": 1.0}
        self.pwm_override = None
        self.info = {}
        self.guard = SpinGuard(self.s.get("spin_cap_deg", 720.0), self.s.get("spot_reset_m", 0.8))   # survives new targets
        self.reset()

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
        self.mode = IDLE
        self.aligning = False
        self.search = None
        self.recoveries = 0
        self.creep = 0.0
        self.seen_once = False        # target seen at least once on this leg (enables retracing)
        self.retraced = False
        self.ki_state = 0.0
        self.blocked_t = 0.0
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
        self.search_time = 0.0        # seconds spent searching since the target was last usable (search.max_time_s)
        self.pivot_stall_t = 0.0      # seconds of pivot commands without rotation (search.pivot_stall_s)
        self.fault_reason = ""        # why the mode is TURN_FAULT
        self._pv_sign, self._pv_acc, self._pv_tot, self._pv_goal, self._pv_t = 0, 0.0, 0.0, 0.0, 0.0     # one pivot episode (approach / align)
        self.next_plan = None         # what the next look-around spot would be (narrative / behaviour tab)
        self.goal = None              # the look-around spot being driven to
        self._plan_t = -1e9           # last obstacle-avoid plan attempt (rate limit)

    def begin(self, target, offset, keep_hint=True, point=None, point_tol=None, pass_through=False):
        """target = tag id (int), or a name like 'p:dump' / 'w:wp1' together with point=(x, y, yaw) in the world frame (yaw None = any
        heading). point_tol: this point's own arrival tolerance (waypoints); pass_through: do not stop, switch to the next as soon as
        the rover is within the tolerance or has passed the point."""
        bearing = self.tr.last_bearing if keep_hint else 0.0
        self.reset()
        self.tr.last_bearing = bearing
        self.target, self.offset, self.point = target, offset, point
        self.point_tol, self.pass_through = point_tol, bool(pass_through)
        self.kind = "point" if point is not None else "tag"
        self.mode = DWELL
        self.log(f"new target {target}", "INFO", "nav")

    def retry(self):
        self.search = None
        self.begin(self.target, self.offset, keep_hint=True, point=self.point,
                   point_tol=getattr(self, "point_tol", None), pass_through=getattr(self, "pass_through", False))

    @staticmethod
    def log(*a, **k):                 # replaced by the core's event logger
        pass

    # ------------------------------------------------------------------ main step
    def step(self, c):
        """Returns (v, w). Sets self.mode / self.info / self.pwm_override."""
        self.pwm_override = None
        tr = self.tr
        self.guard.set_limits(self.s.get("spin_cap_deg", 720.0), self.s.get("spot_reset_m", 0.8))
        self.guard.update(c.ds, c.dth, abs(getattr(self, "_v_out", 0.0)) > 0.02)
        if self.mode in (ARRIVED,):
            return 0.0, 0.0
        if self.mode in (NOT_FOUND, NO_PATH, TURN_FAULT):
            return 0.0, 0.0
        v, w = self._step(c)
        if self.mode in (NOT_FOUND, NO_PATH, ARRIVED, TURN_FAULT):
            self._v_out = 0.0
            return 0.0, 0.0
        v, w = self._pivot_watch(c, v, w)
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
                self._pv_goal = abs(wrap(self.tr.nh + math.pi)) if self.mode == ALIGN else abs(self.tr.beta)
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
        if not (pivot and c.imu and stall_s > 0.0) or c.blocked:
            self.pivot_stall_t = 0.0
            return v, w
        if abs(c.wz) < max(0.2 * abs(w), 0.03):
            self.pivot_stall_t += c.dt
        else:
            self.pivot_stall_t = max(0.0, self.pivot_stall_t - 2.0 * c.dt)
        if self.pivot_stall_t < stall_s:
            return v, w
        self.pivot_stall_t = 0.0
        if self.mode == ALIGN:
            self.mode, self.arrived_by = ARRIVED, "align-stalled"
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
        self.mode = TURN_FAULT
        self.log(self.fault_reason, "ERROR", "search")
        return 0.0, 0.0

    def describe(self):
        """Search state for the narrative / dashboard."""
        s = self.search or {}
        return dict(state=self.mode, sub=s.get("state"), dir=s.get("dir"), recoveries=self.recoveries,
                    max_recoveries=self.s.get("max_recoveries"), goal=self.goal if s.get("state") == GOTO_SPOT else self.next_plan,
                    search_time=round(self.search_time, 1), pivot_stall=round(self.pivot_stall_t, 1))

    def _step(self, c):
        tr = self.tr

        if self.kind == "point":
            if c.map_ok and c.pose is not None:
                px, py, pyaw = self.point
                tr.set_point(c.pose, px, py, c.pose.yaw if pyaw is None else pyaw)
            else:
                tr.valid = False                      # no trusted pose: look around for ANY tag to relocalise
        elif c.obs is not None:
            tr.set_vision(c.obs, self.offset, c.dth)
            self.seen_once = True
        elif c.map_ok and c.pose is not None and c.marker is not None:
            tr.set_map(c.pose, c.marker, self.offset)
        else:
            tr.propagate(c.ds, c.dth, c.dt)

        blind_ok = tr.valid and tr.src == "vision" and tr.age < self.a["max_blind_s"] and tr.dist_at_sight < self.a["max_blind_dist_m"]
        hold_ok = tr.valid and tr.age < self.a["hold_s"]
        usable = tr.valid and (tr.src in ("map", "point") or hold_ok or blind_ok)
        if tr.valid and not usable:
            tr.valid = False        # we lost it for good: search, keeping last_bearing as a hint

        if usable:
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
        # --- obstacle avoidance trigger (stage 5)
        if c.avoid_ok and c.pose is not None:
            S_w = c.pose.to_world(tr.S)
            ahead_blocked = c.blocked or not line_free(c.grid, (c.pose.x, c.pose.y), S_w, skip_start=0.3, skip_end=0.3)
            self.blocked_t = self.blocked_t + c.dt if ahead_blocked else 0.0
            lc = self.cfg["lidar"]
            if self.mode != AVOID and self.blocked_t > lc["avoid_trigger_s"] and c.t - self._plan_t >= 0.2:     # A* at most 5 Hz
                self._plan_t = c.t
                if self._plan_avoid(c):
                    self.mode, self.avoid_t = AVOID, 0.0
                elif c.blocked and self.mode != NO_PATH and self.blocked_t > lc.get("avoid_backoff_after_s", 1.5):
                    # nose inside an obstacle's safety margin: A* cannot start from here. Back off first, then plan again
                    # (before v4 the rover could stand here forever)
                    self.mode, self.avoid_t = AVOID, 0.0
                    self.backoff, self.backoff_t0, self.block_t = lc.get("avoid_backoff_m", 0.25), 0.0, 0.0
                    self.follower.set_path([])
                    self.log("avoid: blocked and no path from here; backing off, then replanning", "INFO", "nav")
        if self.mode == AVOID:
            return self._avoid(c)

        if self.pass_through and self.kind == "point" and (d < self.tol or (tr.S[0] < 0.0 and d < max(3.0 * self.tol, 0.6))):
            self.mode, self.arrived_by = ARRIVED, "pass-through"          # no stop: the mission switches to the next waypoint at once
            return 0.0, 0.0
        if self.aligning and d > 2.0 * self.tol:
            self.aligning = False
        if d < self.tol:
            self.aligning = True
        if self.aligning:
            self.mode = ALIGN
            e = wrap(tr.nh + math.pi)           # heading error to face the tag squarely
            if abs(e) < self.htol:
                self.mode, self.arrived_by = ARRIVED, tr.src if fresh else "dead-reckoning" if tr.src == "vision" else tr.src
                return 0.0, 0.0
            w = clamp(a["k_w"] * e, -a["w_turn_max_rad_s"], a["w_turn_max_rad_s"])
            if abs(w) < a["w_min_rad_s"]:
                w = math.copysign(a["w_min_rad_s"], e)
            return 0.0, w

        self.mode = VISUAL if fresh else (MAP if tr.src in ("map", "point") else BLIND)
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
    def _plan_avoid(self, c):
        S_w = c.pose.to_world(self.tr.S)
        path = astar(c.grid, (c.pose.x, c.pose.y), S_w)
        if path is None:
            self.mode = NO_PATH if self.blocked_t > self.cfg["lidar"]["avoid_timeout_s"] else self.mode
            return False
        self.follower.set_path(path)
        return True

    def _avoid(self, c):
        if c.pose is None or c.grid is None:              # lost the trusted pose: give the decision back to the approach logic
            self.mode = VISUAL
            c.grid is not None and c.grid.set_extra(0.0)
            return 0.0, 0.0
        self.avoid_t += c.dt
        self.replan_t += c.dt
        lc = self.cfg["lidar"]
        # deadlock breaker: not moving for a while -> treat obstacles as bigger (path bends away) and replan now
        self.prog_ds += abs(c.ds)
        self.prog_dth += c.dth                                   # signed: IMU jitter cancels, a real turn does not
        self.stuck_t += c.dt
        if self.stuck_t > lc["avoid_stuck_s"]:
            if self.prog_ds < 0.03 and abs(self.prog_dth) < 0.15:
                self.replan_t = 9.9
                c.grid.set_extra(min(c.grid.extra + lc["avoid_extra_step_m"], lc["avoid_extra_max_m"]))
            self.stuck_t, self.prog_ds, self.prog_dth = 0.0, 0.0, 0.0
        # blocked by the safety corridor for a while (e.g. a rock at the front corner): back off a little, then replan
        if self.backoff > 0.0:
            self.backoff -= abs(c.ds)
            if self.backoff <= 0.0 or self.avoid_t - self.backoff_t0 > 6.0:
                self.backoff, self.replan_t = 0.0, 9.9
            return -0.08, 0.0
        self.block_t = self.block_t + c.dt if c.blocked else 0.0
        if self.block_t > lc.get("avoid_backoff_after_s", 1.5):
            self.block_t, self.backoff, self.backoff_t0 = 0.0, lc.get("avoid_backoff_m", 0.25), self.avoid_t
            c.grid.set_extra(min(c.grid.extra + lc["avoid_extra_step_m"], lc["avoid_extra_max_m"]))
            self.log("avoid: blocked at close range, backing off and replanning", "INFO", "nav")
            return -0.08, 0.0
        if self.replan_t > 1.0:
            self.replan_t = 0.0
            if not self._plan_avoid(c):
                self.mode = AVOID
        v, w, done = self.follower.step(c.pose, self.a["v_max_mps"], c.grid)
        if done or self.avoid_t > lc["avoid_timeout_s"] * 4:
            self.mode = VISUAL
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

    def _new_search(self, c):
        sc = self.s
        h = self._hint(c) if self.kind == "tag" else None
        st = dict(state=DWELL, t0=c.t, turned=0.0, goal=0.0, dir=1.0, sweep_turned=0.0, sweep_signed=0.0, moved=0.0, move_len=0.0, turn_t=0.0, aim_t=0.0)
        path = c.retrace if (self.seen_once and not self.retraced and sc.get("retrace", True) and c.retrace) else None
        if path and len(path) >= 2:
            self.retraced = True
            self.follower.set_path(path)
            st["state"] = RETRACE
            self.log(f"search: target {self.target} lost; retracing {len(path)} breadcrumbs to where it was last seen", "INFO", "search")
        elif sc["mode"] == "continuous" and h is not None:
            W = clamp(0.25 + 0.05 * min(h[1], 6.0), 0.5 * c.fov, 1.6)        # start this far before the expected bearing
            d = 1.0 if h[0] >= 0 else -1.0
            st.update(state=AIM, goal=wrap(h[0] - d * W), dir=d)
            self.log(f"search: map says tag {self.target} is at {math.degrees(h[0]):+.0f} deg, {h[1]:.1f} m; aiming, then sweeping "
                     f"{'CCW' if d > 0 else 'CW'}", "INFO", "search")
        else:
            d = 1.0 if self.tr.last_bearing >= 0 else -1.0
            st.update(state=SWEEP if sc["mode"] == "continuous" else TURN, dir=d)
            self.log(f"search: no hint for {self.target}; {sc['mode']} sweep {'CCW' if d > 0 else 'CW'} (last seen side)", "INFO", "search")
        self.search = st
        self.next_plan = None
        try:
            pose = c.pose or c.hint_pose
            sp = self._plan_spot(c, pose, peek=True)
        except Exception:
            sp = None
        if sp is not None:
            self.next_plan = dict(why=sp[2], x=round(sp[0], 2), y=round(sp[1], 2), dist=round(math.hypot(sp[0] - pose.x, sp[1] - pose.y), 1))

    def _search(self, c):
        sc = self.s
        self.search_time += c.dt
        mt = float(sc.get("max_time_s", 0.0) or 0.0)
        if mt > 0.0 and self.search_time > mt:
            self.mode = NOT_FOUND
            self.log(f"search: target {self.target} not found within the {mt:.0f} s search budget (search.max_time_s)", "ERROR", "search")
            return 0.0, 0.0
        if self.search is None:
            self._new_search(c)
        s = self.search
        st = s["state"]
        if st == RETRACE:
            self.mode = RETRACE
            pose = c.hint_pose or c.pose
            if pose is None:
                s.update(state=DWELL, t0=c.t)
                return 0.0, 0.0
            v, w, done = self.follower.step(pose, 0.2)
            if done or c.blocked:
                s.update(state=DWELL, t0=c.t)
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
                s.update(state=DWELL, t0=c.t)
                return 0.0, 0.0
            if self.guard.exceeded:
                return self._recover(c)
            if abs(rem) < math.radians(sc["heading_tol_deg"]) + self._lead(c) or s["aim_t"] > 12.0:
                s.update(state=DWELL, t0=c.t)
                return 0.0, 0.0
            self.pwm_override = self._turn_pwm()
            return 0.0, self._turn_cmd(rem, sc["aim_rate_rad_s"])
        if st == DWELL:
            self.mode = DWELL
            look = sc["look_s"] if sc["mode"] == "continuous" else sc["dwell_s"]
            if c.t - s["t0"] < look:
                return 0.0, 0.0
            s.update(state=SWEEP if sc["mode"] == "continuous" else TURN, goal=0.0, turned=0.0, turn_t=0.0)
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
                return self._recover(c)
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
                return self._recover(c)
            timeout = abs(s["goal"]) / max(sc["turn_rate_rad_s"], 0.05) * sc["turn_timeout_factor"] + 2.0
            if bad == "cap" or abs(rem) < math.radians(sc["heading_tol_deg"]) + self._lead(c) or s["turn_t"] > timeout:
                s.update(state=DWELL, t0=c.t, goal=0.0)
                return 0.0, 0.0
            self.pwm_override = self._turn_pwm()
            return (sc["arc_speed_mps"] if sc["turn_style"] == "arc" else 0.0), self._turn_cmd(rem, sc["turn_rate_rad_s"])
        if st == "MOVE_TURN":
            self.mode = TURN
            s["turned"] += c.dth
            s["turn_t"] += c.dt
            rem = s["goal"] - s["turned"]
            bad = self._turn_bad(s, c, s["goal"])
            if bad == "sign":
                return self._turn_fault("sign", c)
            if bad == "cap" or abs(rem) < math.radians(sc["heading_tol_deg"]) + self._lead(c) or s["turn_t"] > 14.0:
                if s["move_len"] > 0.05:
                    s.update(state=RMOVE, moved=0.0)
                else:
                    s.update(state=DWELL, t0=c.t, sweep_turned=0.0)
                return 0.0, 0.0
            self.pwm_override = self._turn_pwm()
            return 0.0, self._turn_cmd(rem, sc["aim_rate_rad_s"])
        if st == RMOVE:
            self.mode = RMOVE
            s["moved"] += c.ds
            if s["moved"] >= s["move_len"] or c.blocked:
                s.update(state=DWELL, t0=c.t, sweep_turned=0.0)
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
            self.search = None                    # a fresh look-around: aims at the expected bearing first if known
            return 0.0, 0.0
        return v, w

    def _recover(self, c):
        """A full look-around found nothing: reposition and look again instead of giving up. TUNE: strategy."""
        sc = self.s
        self.recoveries += 1
        if sc["max_recoveries"] and self.recoveries > sc["max_recoveries"]:
            self.mode = NOT_FOUND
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
                path = astar(c.grid, (c.pose.x, c.pose.y), (x, y))
            if path is None:
                path = [(pose.x, pose.y), (x, y)]
            self.follower.set_path(path)
            L = sum(math.hypot(b[0] - a[0], b[1] - a[1]) for a, b in zip(path[:-1], path[1:]))
            self.search.update(state=GOTO_SPOT, move_t=0.0, move_timeout=L / 0.05 + 15.0, face=face)
            self.goal = dict(why=why, x=round(x, 2), y=round(y, 2), dist=round(L, 1))
            self.log(f"search: recovery {self.recoveries}: going to {why} at ({x:.2f}, {y:.2f}), {L:.1f} m away", "INFO", "search")
            self.mode = RMOVE
            return 0.0, 0.0
        if "step_move" not in self.recovery_order():
            self.mode = NOT_FOUND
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
        self.search.update(state="MOVE_TURN", goal=bearing if abs(bearing) > math.radians(5) else 0.0, turned=0.0, turn_t=0.0, move_len=length)
        self.mode = TURN
        return 0.0, 0.0

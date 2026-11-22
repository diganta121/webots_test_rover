"""Tag navigation: visual servo to a standoff point, search, recovery, blind final approach, map hint, avoidance.

Everything you are likely to want to tweak is in config/robot.yaml (sections `search` and `approach`) and can be
edited live from the dashboard Tuning panel.  Places in this file you may want to change are marked  # TUNE.

Frames: robot x forward, y left, yaw counter-clockwise positive.
"""
import math
from types import SimpleNamespace

from .lidar_proc import PathFollower, astar, line_free
from .mathutil import Pose2D, clamp, wrap

IDLE, DWELL, TURN, RMOVE, VISUAL, BLIND, MAP, ALIGN, AVOID, ARRIVED, NOT_FOUND, NO_PATH = (
    "IDLE", "SEARCH_DWELL", "SEARCH_TURN", "RECOVER_MOVE", "VISUAL", "BLIND", "MAP", "ALIGN", "AVOID",
    "ARRIVED", "NOT_FOUND", "NO_PATH")


def make_ctx(**kw):
    d = dict(t=0.0, dt=0.05, obs=None, ds=0.0, dth=0.0, pose=None, hint_pose=None, marker=None,
             blocked=False, grid=None, map_ok=False, avoid_ok=False, fov=1.0, imu=False)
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

    @staticmethod
    def standoff(tag, nh, off):
        n = (math.cos(nh), math.sin(nh))
        left = (n[1], -n[0])          # viewer's left when standing at S and facing the tag
        D, lat = off["distance_m"], off.get("lateral_m", 0.0)
        return (tag[0] + n[0] * D + left[0] * lat, tag[1] + n[1] * D + left[1] * lat)

    def set_vision(self, obs, off):
        self.tag, self.nh = obs.p_robot, obs.normal_heading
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
        self.pwm_override = None
        self.info = {}
        self.reset()

    @property
    def tol(self):
        return self.cfg["mission"]["arrival_tol_m"]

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
        self.blocked_t = 0.0
        self.avoid_t = 0.0
        self.stuck_t = 0.0
        self.prog_ds = 0.0
        self.prog_dth = 0.0
        self.replan_t = 0.0
        self.arrived_by = ""

    def begin(self, target_id, offset, keep_hint=True):
        bearing = self.tr.last_bearing if keep_hint else 0.0
        self.reset()
        self.tr.last_bearing = bearing
        self.target, self.offset = target_id, offset
        self.mode = DWELL

    def retry(self):
        self.search = None
        self.begin(self.target, self.offset, keep_hint=True)

    # ------------------------------------------------------------------ main step
    def step(self, c):
        """Returns (v, w). Sets self.mode / self.info / self.pwm_override."""
        self.pwm_override = None
        tr = self.tr
        if self.mode in (ARRIVED,):
            return 0.0, 0.0
        if self.mode in (NOT_FOUND, NO_PATH):
            return 0.0, 0.0

        if c.obs is not None:
            tr.set_vision(c.obs, self.offset)
        elif c.map_ok and c.pose is not None and c.marker is not None:
            tr.set_map(c.pose, c.marker, self.offset)
        else:
            tr.propagate(c.ds, c.dth, c.dt)

        blind_ok = tr.valid and tr.src == "vision" and tr.age < self.a["max_blind_s"] and tr.dist_at_sight < self.a["max_blind_dist_m"]
        hold_ok = tr.valid and tr.age < self.a["hold_s"]
        usable = tr.valid and (tr.src == "map" or hold_ok or blind_ok)
        if tr.valid and not usable:
            tr.valid = False        # we lost it for good: search, keeping last_bearing as a hint

        if usable:
            self.search = None
            self.recoveries = 0
            self.creep = 0.0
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
            if self.mode != AVOID and self.blocked_t > self.cfg["lidar"]["avoid_trigger_s"]:
                if self._plan_avoid(c):
                    self.mode, self.avoid_t = AVOID, 0.0
        if self.mode == AVOID:
            return self._avoid(c)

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

        self.mode = VISUAL if fresh else (MAP if tr.src == "map" else BLIND)
        half = c.fov / 2.0
        beta_c = beta
        if fresh:      # keep the tag in view while steering to the standoff point
            tb = math.atan2(tr.tag[1], tr.tag[0])
            lim = a["keep_in_view_frac"] * half
            beta_c = clamp(beta, tb - lim, tb + lim)
        turn_only = math.radians(a["turn_only_deg"])
        if abs(beta) > turn_only:
            self.pwm_override = self._turn_pwm()
            w = clamp(a["k_w"] * beta, -a["w_turn_max_rad_s"], a["w_turn_max_rad_s"])
            if abs(w) < a["w_min_rad_s"]:
                w = math.copysign(a["w_min_rad_s"], beta)
            return 0.0, w
        # trapezoid: cruise at v_max, brake along a constant-deceleration curve into the standoff point
        v_brake = math.sqrt(2.0 * a["decel_mps2"] * max(d - 0.5 * self.tol, 0.0))
        v = clamp(min(a["v_max_mps"], v_brake), a["v_min_mps"], a["v_max_mps"]) * max(0.0, math.cos(beta_c)) ** 2
        v = max(v, a["v_min_mps"] * 0.8) if abs(beta_c) < turn_only else v
        w = clamp(a["k_w"] * beta_c, -a["w_turn_max_rad_s"], a["w_turn_max_rad_s"])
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
        if self.replan_t > 1.0:
            self.replan_t = 0.0
            if not self._plan_avoid(c):
                self.mode = AVOID
        v, w, done = self.follower.step(c.pose, self.a["v_max_mps"])
        if done or self.avoid_t > lc["avoid_timeout_s"] * 4:
            self.mode = VISUAL
            self.blocked_t = 0.0
            c.grid.set_extra(0.0)
        return v, w

    # ------------------------------------------------------------------ search / recovery
    def _hint(self, c):
        """(bearing, distance) toward the target tag if a recent sighting of ANY known tag tells us where it is."""
        if c.hint_pose is not None and c.marker is not None:
            p = c.hint_pose.to_robot((c.marker["x"], c.marker["y"]))
            return math.atan2(p[1], p[0]), math.hypot(*p)
        return None

    def _hint_standoff(self, c):
        """(bearing, distance) to the standoff point S computed from the map and the remembered pose, with creep."""
        if c.hint_pose is None or c.marker is None:
            return None
        m, D = c.marker, self.offset["distance_m"] + self.creep
        n = (math.cos(m["normal_yaw"]), math.sin(m["normal_yaw"]))
        lat = self.offset.get("lateral_m", 0.0)
        Sw = (m["x"] + n[0] * D + n[1] * lat, m["y"] + n[1] * D - n[0] * lat)
        p = c.hint_pose.to_robot(Sw)
        return math.atan2(p[1], p[0]), math.hypot(*p)

    def _new_sweep(self, c):
        """Build the list of turns for one look-around. TUNE: change the search pattern here."""
        step = self.s["step_fov_fraction"] * c.fov
        n = int(math.ceil(math.radians(self.s["max_sweep_deg"]) / step))
        h = self._hint(c)
        if h is not None:
            # aim at where the tag should be, zig-zag +-1 and +-2 steps around it, then finish the circle one way
            plan, prev = [], 0.0
            if abs(h[0]) > 0.5 * step:
                plan.append(h[0])
            for k, sgn in ((1, 1), (1, -1), (2, 1), (2, -1)):
                plan.append(sgn * k * step - prev)
                prev = sgn * k * step
            if self.recoveries % 3 == 2:                       # every third attempt do the full circle, otherwise a short look
                plan += [step] * max(n - 5, 0)
            else:
                plan = plan[: 3 if abs(h[0]) > 0.5 * step else 2]
        else:
            sgn = 1.0 if self.tr.last_bearing >= 0 else -1.0     # look first toward where it was last seen
            plan = [sgn * step] * n
        self.search = dict(state="DWELL", t0=c.t, plan=plan, i=0, goal=0.0, turned=0.0, turn_t=0.0,
                           after="", moved=0.0, move_len=0.0)

    def _search(self, c):
        sc = self.s
        if self.search is None:
            self._new_sweep(c)
        s = self.search
        if s["state"] == "DWELL":
            self.mode = DWELL
            if c.t - s["t0"] < sc["dwell_s"]:
                return 0.0, 0.0
            if s["i"] >= len(s["plan"]):
                return self._recover(c)
            s.update(goal=s["plan"][s["i"]], turned=0.0, turn_t=0.0, state="TURN", after="")
            s["i"] += 1
        if s["state"] == "TURN":
            self.mode = TURN
            s["turned"] += c.dth
            s["turn_t"] += c.dt
            remaining = s["goal"] - s["turned"]
            limit = abs(s["goal"]) / max(sc["turn_rate_rad_s"], 0.05) * sc["turn_timeout_factor"] + 2.0
            if abs(remaining) < math.radians(sc["heading_tol_deg"]) or s["turn_t"] > limit:
                if s["after"] == "MOVE" and s["move_len"] > 0.05:
                    s.update(state="MOVE", moved=0.0)
                elif s["after"] == "MOVE":
                    self._new_sweep(c)
                else:
                    s.update(state="DWELL", t0=c.t)
                return 0.0, 0.0
            self.pwm_override = self._turn_pwm()
            w = math.copysign(min(sc["turn_rate_rad_s"], max(abs(remaining) * 2.0, self.a["w_min_rad_s"])), remaining)
            return (sc["arc_speed_mps"] if sc["turn_style"] == "arc" else 0.0), w
        if s["state"] == "MOVE":
            self.mode = RMOVE
            s["moved"] += c.ds
            if s["moved"] >= s["move_len"] or c.blocked:
                self._new_sweep(c)
                return 0.0, 0.0
            return 0.10, 0.0
        return 0.0, 0.0

    def _recover(self, c):
        """A full look-around found nothing: reposition and look again instead of giving up. TUNE: strategy."""
        sc = self.s
        self.recoveries += 1
        if sc["max_recoveries"] and self.recoveries > sc["max_recoveries"]:
            self.mode = NOT_FOUND
            return 0.0, 0.0
        length = sc["recover_step_m"] * min(1.0 + 0.3 * self.recoveries, 2.5)
        h = self._hint_standoff(c)
        if h is not None:
            length = sc["hint_leg_m"]
        if h is not None and h[1] < 0.3:
            # we are already at the expected standoff and still see nothing: the tag is probably too close or
            # too high/low for the camera, so back off along the tag normal a little more each time
            self.creep += sc["recover_step_m"]
            h = self._hint_standoff(c)
        if h is not None:
            bearing, length = h[0], min(length, h[1])
        else:
            bearing = math.radians(90.0)                       # no idea where it is: square spiral outward
        self.search.update(state="TURN", goal=bearing if abs(bearing) > math.radians(5) else 0.0, turned=0.0,
                           turn_t=0.0, after="MOVE", move_len=length)
        return 0.0, 0.0

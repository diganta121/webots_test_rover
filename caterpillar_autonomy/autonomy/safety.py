"""Safety supervisor.  It sits between the planner/mission and the motors and outranks both.

Rules (in order): e-stop / manual takeover / dead link -> zero.  Speed and slew limits.  If LiDAR is required
and stale -> zero.  Required clear distance = v * (scan_age + processing + command delay) + stopping distance
+ margin; v is reduced to the largest value that fits the measured clearance, else zero.
"""
import math

import numpy as np

from .lidar_proc import circle_clearance, corridor_clearance
from .mathutil import clamp, slew
from .types import DriveCommand


# what a stop point came from, in the operator's words (info["source"]; found 2026-12-22 on the rover: 'pivot blocked' for minutes, nobody could
# see that it was the wall of an example arena file)
SOURCES = {"lidar": "LiDAR", "depth": "the depth camera sees it now", "depth_mem": "seen by the depth camera a moment ago",
           "depth_blind": "the depth camera is blind there (closer than its minimum range)", "map": "the map",
           "stvl": "the 3D map", "crater": "a crater", "edge": "a drop-off", "terrain": "steep terrain", "monodepth": "the AI depth estimate",
           "fence": "the wall in the arena file, placed from the position estimate",
           "map3d": "the remembered 3D map of an earlier run", "depth_rock": "a rock remembered from the depth camera"}

SWEEP_SCALES = (0.75, 0.5, 0.25)   # safety.sweep: the command is scaled (v and w together: the curve stays the same) until the swept body clears
SWEEP_CLOSER_M = 0.003             # a point counts as "closer than now" from this much (3 mm: the spacing of the points along a wall)
SWEEP_STRAIGHT_RAD = 0.1           # a drive that turns less than this over the horizon is straight: the corridor judges it, the sweep adds nothing


class SafetySupervisor:
    def __init__(self, cfg):
        self.cfg = cfg
        self.sc = cfg["safety"]
        self.rb = cfg["robot"]
        self.lc = cfg["lidar"]
        self.v_prev = 0.0
        self.w_prev = 0.0
        self.scale = 1.0              # IMU slip/tilt slowdown (min_speed_scale .. 1.0)
        self.hold = ""                # non-empty = stop and say why (e.g. tilt)
        self.no_forward = ""          # non-empty = the depth camera sees nothing in front (sensor_guard.py): no driving forward
        self.extra = {}               # name -> (t, points (N,2) robot frame): depth / yolo / crater footprints
        self.ground = None            # terrain classes: (t, v_forward or None, v_backward or None) speed caps for rough / harsh ground
        self.rear_seen = False        # the core says so every tick: the floor map measured the ground behind in this run and it is drivable
        self.lane_back = 0.0          # the core says so every tick: metres behind the tail that lie on the rover's own fresh track (lanes.py; odometry, no position)
        self._lane_back = 0.0         # ... as used in this cycle
        self.lane_max = float((cfg.get("lanes") or {}).get("reverse_max_m", 0.0) or 0.0)
        self.rear_sure = False        # the core says so every tick: the position that map is read at was just confirmed by a tag (core._position_sure)
        self._rear_ok = False         # ... as used in this cycle (one answer counts for one cycle, so it can never be old)
        self.slow = None              # map3d: (t, points (N,2) robot frame, v_mps) remembered obstacles: a speed cap only, never a stop
        self.scan = None
        self.back_m = 0.0             # length of the current straight reverse run (m); reset by real forward driving
        self.fwd_m = 0.0              # forward distance driven since the run began
        # held = this cycle's command was zeroed whatever it asked for (E-STOP, manual, link lost, a hold such as tilt, a stale LiDAR):
        # the navigator must not read the standstill that follows as "no progress" (core.py passes it on as ctx.held)
        self.speed_ratio = 1.0          # measured / commanded speed (>= 1), set by the core: 2026-12-22 the rover drove 2.3 x the commanded speed
        self.info = {"limit": "", "clearance": None, "blocked": False, "held": False, "source": ""}

    @property
    def use_lidar(self):
        return bool(self.cfg["features"]["lidar"])

    def stop_distance(self, v):
        tab = self.sc.get("stop_distance_table")
        if tab:
            xs = sorted(float(k) for k in tab)
            ys = [float(tab[k]) if k in tab else float(tab[str(k)]) for k in xs]
            return float(np.interp(v, xs, ys))
        return v * v / (2.0 * self.sc["decel_mps2"])

    def required_clear(self, v, scan_age):
        return v * (scan_age + self.sc["processing_delay_s"] + self.sc["cmd_delay_s"]) + self.stop_distance(v) + self.sc["margin_m"]

    def reverse_limit(self, work):
        lim = float(self.sc["reverse_max_work_m"] if work else self.sc["reverse_max_m"])
        if self._rear_ok:
            lim = max(lim, float(self.sc["reverse_max_seen_m"]))        # not blind: this run measured the ground behind (floor map)
            if self.rear_sure:                                          # owner 2027-01-01: farther only when we are sure where that ground is
                lim = max(lim, float(self.sc.get("reverse_max_sure_m", 0.0)))
        if self._lane_back > 0.0:                                       # owner 2026-12-25: up to 2 m on ground the body itself covered, never beyond that track
            lim = max(lim, min(self.lane_max, self.back_m + self._lane_back))
        return lim

    def _limit_reverse(self, v, work):
        """Cap one continuous reverse run (the rover has no rear camera, the LiDAR sees little behind it). Returns the allowed v. The speed is
        also limited so the decel ramp stops it inside the remaining distance."""
        if v >= 0.0:
            return v
        remaining = self.reverse_limit(work) - self.back_m
        if remaining <= 1e-3:
            self.info.update(limit="reverse limit", blocked=True)
            return 0.0
        allowed = math.sqrt(2.0 * self.sc["decel_ramp_mps2"] * remaining)
        if -v > allowed:
            self.info["limit"] = "reverse limit"
            return -allowed
        return v

    def _track_reverse(self, v, dt):
        """Integrate the commanded (post-ramp) motion: reverse adds to the run, forward travel past reverse_reset_fwd_m ends it. Pivots do nothing."""
        if v < 0.0:
            self.back_m += -v * dt
            self.fwd_m = 0.0
        elif v > 0.0:
            self.fwd_m += v * dt
            if self.fwd_m >= self.sc["reverse_reset_fwd_m"]:
                self.back_m = self.fwd_m = 0.0

    def set_scan(self, scan):
        self.scan = scan

    def scene_problem(self, t, need_front_m=0.0):
        """'' when a test that drives forward need_front_m and pivots may start here, else why not, in plain words. The same tests the filter applies
        (pivot-clearance circle, forward corridor), looked at BEFORE the first command: a pattern test that starts inside a veto only limps (found
        on the rover 2026-12-09: every turn 'pivot blocked', every leg 'obstacle ahead': it went straight and jerky)."""
        if not (self.use_lidar and self.lc["required"]):
            return ""
        pts = self._points(t)
        rad = 0.5 * math.hypot(self.rb["length_m"], self.rb["width_m"]) + 0.5 * self.sc["margin_m"]
        if circle_clearance(pts, rad):
            near = float(np.min(np.hypot(pts[:, 0], pts[:, 1])))
            return (f"something is {near:.2f} m from the rover centre, inside its {rad:.2f} m turning circle: a pivot would be vetoed. "
                    f"Clear the area (or calibrate the LiDAR self-mask if that is the rover's own body)")
        hw = self.rb["width_m"] / 2.0 + self.sc["margin_m"]
        clear = corridor_clearance(pts, 1, hw, 6.0, self.lc["stop_min_points"], start=self.rb["length_m"] / 2.0)
        if clear < need_front_m:
            return f"only {clear:.2f} m is free ahead; the test needs {need_front_m:.2f} m"
        return ""

    keep_out = None            # core, competition.keep_in: (x, y) robot frame, the way out of the course while the rover is believed beyond it
    in_fence = False           # core: arena_edge.inside
    lidar_lost = False         # core: the LiDAR was dropped for this run, only the depth camera guards (owner 2027-01-01)

    def set_extra(self, name, t, pts):
        self.extra[name] = (t, pts)

    def set_slow(self, t, pts, v_mps):
        """Remembered obstacles (earlier runs, persistent 3D map): while a fresh point (age <= safety.extra_max_age_s) lies in the corridor of the
        driving direction, |v| is capped at v_mps. It only lowers a speed, never raises one and never produces zero (v_mps <= 0 or no points = off).
        It is not an extra source: it cannot block, stop or hold anything."""
        if pts is None or len(pts) == 0 or v_mps is None or not float(v_mps) > 0.0:
            self.slow = None
        else:
            self.slow = (t, np.asarray(pts, float).reshape(-1, 2), float(v_mps))

    def set_ground_speed(self, t, v_fwd, v_back):
        """Rough / harsh ground under or just ahead of (behind) the rover (terrain.use.speed): |v| is capped at v_fwd when driving forward, v_back
        in reverse. Same rules as set_slow: it only lowers a speed, never raises one and never produces zero (None or <= 0 = no cap), and it
        expires with safety.extra_max_age_s. Not an extra source: it cannot block, stop or hold anything."""
        f = float(v_fwd) if v_fwd is not None and float(v_fwd) > 0.0 else None
        b = float(v_back) if v_back is not None and float(v_back) > 0.0 else None
        self.ground = None if f is None and b is None else (t, f, b)

    def _ground_cap(self, t, v):
        """The speed cap of set_ground_speed for a drive command v (m/s), or None."""
        if self.ground is None or abs(v) <= 1e-3 or t - self.ground[0] > self.sc.get("extra_max_age_s", 1.0):
            return None
        return self.ground[1] if v > 0 else self.ground[2]

    def _slow_cap(self, t, v):
        """The speed cap of set_slow for a drive command v (m/s), or None."""
        if self.slow is None or abs(v) <= 1e-3 or t - self.slow[0] > self.sc.get("extra_max_age_s", 1.0):
            return None
        direction = 1 if v > 0 else -1
        hw = self.rb["width_m"] / 2.0 + self.sc["margin_m"]
        half_len = self.rb["length_m"] / 2.0
        if corridor_clearance(self.slow[1], direction, hw, 6.0, 1, start=half_len) >= 6.0 - half_len:
            return None
        return self.slow[2]

    def _points(self, t, skip=None):
        """LiDAR scan + fresh extra sources (depth, yolo, craters) in the robot frame."""
        parts = []
        if self.scan is not None and self.use_lidar:
            parts.append(self.scan.xy)
        for name, (ts, pts) in list(self.extra.items()):
            if name != skip and t - ts <= self.sc.get("extra_max_age_s", 1.0) and pts is not None and len(pts):
                parts.append(pts)
        return np.vstack(parts) if parts else np.zeros((0, 2))

    def _source(self, t, near):
        """Which source has the point that `near` (points -> distance, inf = none) finds closest."""
        best, name = math.inf, ""
        parts = [("lidar", t, self.scan.xy)] if (self.scan is not None and self.use_lidar) else []
        parts += [(k, ts, p) for k, (ts, p) in list(self.extra.items())]
        for k, ts, p in parts:
            if t - ts <= self.sc.get("extra_max_age_s", 1.0) and p is not None and len(p):
                d = near(p)
                if d < best - 0.005:
                    best, name = d, k
        return name

    def _gap(self, p, a):
        """Distance from the body to the nearest of the points p after a turn on the spot by a (rad); negative = inside the body."""
        return float(np.min(self._gaps(p, a)))

    def _gaps(self, p, a):
        hl, hw = self.rb["length_m"] / 2.0, self.rb["width_m"] / 2.0
        c, s = math.cos(a), math.sin(a)
        x, y = c * p[:, 0] + s * p[:, 1], -s * p[:, 0] + c * p[:, 1]
        dx, dy = np.abs(x) - hl, np.abs(y) - hw
        return np.hypot(np.maximum(dx, 0), np.maximum(dy, 0)) + np.minimum(np.maximum(dx, dy), 0)

    def _sweep_scale(self, pts, v, w):
        """safety.sweep (docs/PLAN_ROCKS.md Task 3): move the real body outline along the COMMANDED arc (v, w) for horizon_s (at least the stopping time)
        and look at every point. A pose fails when a point is closer than sweep.margin_m AND closer than it is now (3 mm tolerance), so driving away
        from something touching stays possible. Returns the largest of 1 / 0.75 / 0.5 / 0.25 of the command that clears, 0.0 = none.
        The corridor of filter() looks straight ahead only; most rock contacts began in a curve (22 of 40). This only ever lowers a command.
        In a drive that is straight (turn over the horizon < SWEEP_STRAIGHT_RAD) the points inside the corridor are left to the corridor itself."""
        sw = self.sc.get("sweep") or {}
        if not sw.get("enabled", False) or pts is None or not len(pts) or abs(v) <= 1e-3:
            return 1.0
        margin, step = float(sw["margin_m"]), max(float(sw["step_s"]), 0.01)
        hl, hw = self.rb["length_m"] / 2.0, self.rb["width_m"] / 2.0
        stop_s = abs(v) * self.speed_ratio / self.sc["decel_ramp_mps2"] + self.sc["processing_delay_s"] + self.sc["cmd_delay_s"]
        horizon = max(float(sw["horizon_s"]), stop_s)
        reach = math.hypot(hl, hw) + margin + abs(v) * max(self.speed_ratio, 1.0) * horizon       # nothing farther can be touched
        p = pts[np.hypot(pts[:, 0], pts[:, 1]) < reach]
        if abs(w) * horizon < SWEEP_STRAIGHT_RAD:
            x = p[:, 0] * (1 if v > 0 else -1)
            p = p[~((x > hl) & (np.abs(p[:, 1]) < hw + self.sc["margin_m"]))]
        if not len(p):
            return 1.0
        g0 = self._gaps(p, 0.0)
        times = np.append(np.arange(step, horizon, step), horizon)
        for scale in (1.0,) + SWEEP_SCALES:
            sv, sw_ = v * scale, w * scale
            th = sw_ * times
            if abs(sw_) < 1e-6:
                px, py = sv * times, np.zeros_like(times)
            else:
                px, py = sv / sw_ * np.sin(th), sv / sw_ * (1.0 - np.cos(th))
            c, s = np.cos(th)[:, None], np.sin(th)[:, None]
            dx, dy = p[None, :, 0] - px[:, None], p[None, :, 1] - py[:, None]
            bx, by = c * dx + s * dy, -s * dx + c * dy                        # the points in the body frame of every pose (K, N)
            ex, ey = np.abs(bx) - hl, np.abs(by) - hw
            g = np.hypot(np.maximum(ex, 0.0), np.maximum(ey, 0.0)) + np.minimum(np.maximum(ex, ey), 0.0)
            if not np.any((g < margin) & (g < g0[None, :] - SWEEP_CLOSER_M)):
                return scale
        return 0.0

    def _turn_clear(self, pts, w):
        """Something is inside the turning circle: may the rover still turn this way? Yes while the body (its real outline, not the circle)
        keeps margin_m / 2 through the angle it needs to stop plus 10 deg, checked again every cycle; and when it is closer than that already,
        only if the turn brings the body no closer. Before 2026-12-23 one point anywhere in the circle stopped BOTH directions."""
        m = 0.5 * self.sc["margin_m"]
        p = pts[np.hypot(pts[:, 0], pts[:, 1]) < 0.5 * math.hypot(self.rb["length_m"], self.rb["width_m"]) + m]
        if not len(p):
            return True
        stop = abs(w) * (self.sc["processing_delay_s"] + self.sc["cmd_delay_s"]) + w * w / (2.0 * self.sc["alpha_decel_rad_s2"])
        g0 = self._gaps(p, 0.0)
        out = g0 >= 0.0                                    # points "inside" the body are false or old: they must not lower the limit for real ones
        need = np.where(out, min(m, float(g0[out].min()) - 0.003) if out.any() else m, g0 - 0.003)       # 3 mm: the spacing of the points along a wall
        for a in np.arange(math.radians(2.0), stop + math.radians(10.0), math.radians(2.0)):
            if np.any(self._gaps(p, math.copysign(a, w)) < need):
                return False
        return True

    def _swings_into(self, pts, w, near=0.04):
        """True when turning on the spot in the direction of w brings the body closer to something already (nearly) touching it.
        2026-12-22 (Webots): blocked ahead, the left-over turn of an arc swung a corner 1.4 cm into a rock. Turning away stays allowed."""
        if not len(pts):
            return False
        hl, hw = self.rb["length_m"] / 2.0, self.rb["width_m"] / 2.0
        p = pts[np.hypot(pts[:, 0], pts[:, 1]) < math.hypot(hl, hw) + near + 0.02]
        if len(p) < self.lc["stop_min_points"]:
            return False

        g = self._gap(p, math.copysign(math.radians(4), w))
        return g < near and g < self._gap(p, 0.0) - 1e-3

    def _zero(self, why):
        self.v_prev = self.w_prev = 0.0
        self.info.update(limit=why, blocked=False, held=True, source="")
        return DriveCommand(v=0.0, w=0.0, reason=why)

    def filter(self, t, dt, cmd, frame):
        self._rear_ok, self.rear_seen = self.rear_seen, False
        self._lane_back, self.lane_back = self.lane_back, 0.0
        info = self.info
        info.update(limit="", clearance=None, blocked=False, held=False, pre_v=0.0, pre_w=0.0, source="")
        if frame.estop:
            return self._zero("estop")
        if frame.manual:
            return self._zero("manual")
        if not frame.link_ok:
            return self._zero("link lost")
        if self.hold:
            return self._zero(self.hold)
        v = clamp(cmd.v * self.scale, -self.rb["v_max_mps"], self.rb["v_max_mps"])
        w = clamp(cmd.w * max(self.scale, 0.85), -self.rb["w_max_rad_s"], self.rb["w_max_rad_s"])
        if self.lidar_lost:      # nothing sees behind or beside any more: slower (same curve), and back only along the own track
            k = min(1.0, float(self.sc["lidar_lost_v_mps"]) / max(abs(v), 1e-9), float(self.sc["lidar_lost_w_rad_s"]) / max(abs(w), 1e-9))
            v, w = v * k, w * k
            if v < 0.0 and not cmd.retrace:
                v, info["limit"], info["blocked"] = 0.0, "no rear coverage", True
        extra_on = any(t - e[0] <= self.sc.get("extra_max_age_s", 1.0) and len(e[1]) for e in self.extra.values())
        lidar_mode = self.use_lidar and self.lc["required"]
        if lidar_mode or extra_on or self.no_forward:
            if lidar_mode and (self.scan is None or t - self.scan.t > self.lc["max_scan_age_s"]):
                out = self._zero("lidar stale")
                out.mech_action, out.mech_seq = cmd.mech_action, cmd.mech_seq
                out.arm_servo, out.arm_speed_dps = cmd.arm_servo, cmd.arm_speed_dps
                return out
            pts = self._points(t)
            age = (t - self.scan.t) if (lidar_mode and self.scan is not None) else 0.1
            if v > 1e-3 and self.no_forward:                 # sensor_guard: blind in front (nothing at all in the depth picture)
                v, info["limit"], info["blocked"], info["source"] = 0.0, "blind ahead", True, "depth"
                if abs(w) > 1e-3 and not self._turn_clear(pts, w):
                    w = 0.0
            elif abs(v) > 1e-3:
                direction = 1 if v > 0 else -1
                rear_ok = direction > 0 or (self.lc["rear_coverage"] if lidar_mode else True) or cmd.retrace
                half_len = self.rb["length_m"] / 2.0
                hw = self.rb["width_m"] / 2.0 + self.sc["margin_m"]
                clear = corridor_clearance(pts, direction, hw, 6.0, self.lc["stop_min_points"], start=half_len)   # from the leading edge
                info["clearance"] = clear
                if direction < 0 and not rear_ok:
                    v, info["limit"], info["blocked"] = 0.0, "no rear coverage", True
                elif direction < 0 and cmd.retrace and not (lidar_mode and self.lc["rear_coverage"]):
                    # retrace-only reverse (review item 8): no margin asked for, but it stops for something known to stand right behind the body
                    tight = corridor_clearance(pts, direction, self.rb["width_m"] / 2.0 + 0.01, 6.0, self.lc["stop_min_points"], start=half_len)
                    if tight < self.required_clear(abs(v) * self.speed_ratio, age) - self.sc["margin_m"] + 0.03:
                        v, info["limit"], info["blocked"] = 0.0, "obstacle behind", True
                else:
                    a = abs(v)
                    while a > 0.0 and self.required_clear(a * self.speed_ratio, age) > clear:
                        a -= 0.01
                    if a < 0.02:
                        v, info["limit"], info["blocked"] = 0.0, "obstacle ahead" if direction > 0 else "obstacle behind", True
                    elif a < abs(v) - 1e-6:
                        v, info["limit"] = math.copysign(a, v), "speed reduced for clearance"
                        info["blocked"] = a < 0.5 * abs(cmd.v)
            elif abs(w) > 1e-3:
                rad = 0.5 * math.hypot(self.rb["length_m"], self.rb["width_m"]) + 0.5 * self.sc["margin_m"]
                if self.in_fence:         # the estimate has the body IN a wall of the arena file: impossible, so that wall says nothing about this turn
                    pts = self._points(t, skip="fence")      # (the rover is as wide as long: it could not turn away either way). Sensors still count
                if circle_clearance(pts, rad):
                    if cmd.pivot_clear:
                        info["limit"] = "pivot clearance ignored (first full turn)"     # e-stop / manual / link / stale LiDAR / tilt still stop it
                    elif not self._turn_clear(pts, w):
                        w, info["limit"], info["blocked"] = 0.0, "pivot blocked", True
                        info["source"] = self._source(t, lambda p: float(np.min(np.hypot(p[:, 0], p[:, 1]))))
            if info["limit"] in ("obstacle ahead", "obstacle behind", "speed reduced for clearance"):
                info["source"] = self._source(t, lambda p: corridor_clearance(p, direction, hw, 6.0, 1, start=half_len))
            if abs(v) > 1e-3:
                spts = self._points(t, skip="fence") if self.in_fence else pts
                k = self._sweep_scale(spts, v, w)
                if k < 1.0:
                    v, w = (v * k, w * k) if k > 0.0 else (0.0, w)       # stopped: what is left of the turn meets the checks below
                    info["limit"] = "speed reduced in the curve" if k > 0.0 else "obstacle in the curve"
                    info["blocked"] = info["blocked"] or k == 0.0 or abs(v) < 0.5 * abs(cmd.v)
                    info["source"] = self._source(t, lambda p: float(np.min(np.hypot(p[:, 0], p[:, 1]))))
            if v == 0.0 and info["blocked"] and abs(cmd.v) > 1e-3 and abs(w) > 1e-3 and (self._swings_into(pts, w) or not self._turn_clear(pts, w)):
                w = 0.0                                    # driving is stopped; what is left of the command is a turn on the spot: the same check as for any
                # other one. Before 2026-12-23 only a corner already within 4 cm of something counted (Webots, stuck case with Nav2: a rear corner touched a block)
        cap = self._slow_cap(t, v)
        if cap is not None and abs(v) > cap:
            v = math.copysign(cap, v)
            if not info["limit"]:
                info["limit"], info["source"] = "slow: remembered obstacle", "map3d"
        gcap = self._ground_cap(t, v)
        if gcap is not None and abs(v) > gcap:
            v = math.copysign(gcap, v)
            if not info["limit"]:
                info["limit"], info["source"] = "slow: rough ground", "terrain"
        if self.keep_out is not None and v * self.keep_out[0] > 0.1 * abs(v):      # only ever stops: no translation that leads farther out
            v, info["limit"], info["blocked"] = 0.0, "outside the course", True
        v = self._limit_reverse(v, cmd.reverse_long)
        info["pre_v"], info["pre_w"] = v, w                           # after the limits, before the ramps (command chain on the dashboard)
        # slew limits (a stop request from the planner is also honoured promptly)
        # trapezoid: separate (steep) rates for speeding up and slowing down
        v = slew(self.v_prev, v, self.sc["accel_mps2"] if abs(v) > abs(self.v_prev) else self.sc["decel_ramp_mps2"], dt)
        w = slew(self.w_prev, w, self.sc["alpha_rad_s2"] if abs(w) > abs(self.w_prev) else self.sc["alpha_decel_rad_s2"], dt)
        self.v_prev, self.w_prev = v, w
        self._track_reverse(v, dt)
        pwm = cmd.pwm_override if (abs(v) < 1e-3 and abs(w) > 1e-3) else None      # raw pivot PWM only for pure turns
        return DriveCommand(v=v, w=w, mech_action=cmd.mech_action, mech_seq=cmd.mech_seq, reason=info["limit"] or cmd.reason,
                            pwm_override=pwm, retrace=cmd.retrace, arm_servo=cmd.arm_servo, arm_speed_dps=cmd.arm_speed_dps,
                            pivot_clear=cmd.pivot_clear, reverse_long=cmd.reverse_long)

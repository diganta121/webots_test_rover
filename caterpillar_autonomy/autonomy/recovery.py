"""Competition-mode recovery: do not give up when something falls apart, correct it and carry on (interventions cost points).

`autonomy.mode`:  competition (default)  every fault class has a BOUNDED recovery ladder, each rung logged (WARN, category "recovery");
                  debug                  exactly the old behaviour: the mission faults and waits for a human (Retry).
The ladders (full table in RECOVERY.md):
  turn      turn guard fired (wrong way / too far)   1: stop, re-measure, turn toward the goal in guarded <= 45 deg steps, retry
                                                      2: the same with slow ARCS (no pivots), 3: skip the target (come back later)
  no_path   NO_PATH (blocked stand-off)               back off, LOOK AROUND once (spin, a tag fix corrects the pose), then try another
                                                      stand-off around the tag (+-30, +-60 deg, +0.3 m), then skip
  stuck     AVOID back-offs repeating at one spot     back off, LOOK AROUND (one lap on the spot, stops at the first known tag), re-plan;
                                                      at most autonomy.look_around_max per step, then the ladders below take over
  stall     wheel stalled / camera stall              1: reverse, retry   2: reverse, turn away 45 deg, replan   3: skip
  not_found target / pose lost                        1: stop, rotate in place (spin cap respected) until a tag shows, retry   2: skip
  watchdog  a critical worker went silent             hold, resume 2 s after every worker answers again; a LiDAR / IMU silent longer
                                                      than autonomy.sensor_dead_s is DROPPED for the run (LiDAR only when depth can guard);
                                                      restored when it has been back for autonomy.sensor_restore_s
  link      motor link lost                           (safety holds) resume 2 s after the link is stable, at most max_link_resumes times
  tilt      tilt stop                                 resume after level for 3 s, backing out first
  manual    RC manual switch                          mission resumes 1 s after CH5 is back to auto (an operator handing control back)
NEVER auto-cleared: E-STOP.  A budget (autonomy.max_recoveries per run) ends it all: over it the mission faults as in debug mode.
The safety supervisor stays the last step: recovery only changes what the mission asks for.
"""
import math

from . import navigator as nv
from .mathutil import clamp, wrap
from .turnguard import TurnGuard

DEGRADABLE = ("lidar", "imu", "sensor")
KINDS = ("turn", "no_path", "stall", "not_found", "watchdog", "tilt", "stuck")
STOP = (0.0, 0.0, None, False, "recovery: stopped")


class Recovery:
    def __init__(self, cfg, mission):
        self.cfg, self.mission = cfg, mission
        self.core = None                 # set by the core (features, watchdog, stall timer)
        self.log = lambda *a, **k: None
        self.reset_run()

    # ------------------------------------------------------------------ state
    @property
    def enabled(self):
        return self.cfg.get("autonomy", {}).get("mode", "competition") == "competition"

    def _a(self, key):
        return self.cfg["autonomy"][key]

    def reset_run(self):
        self.total = 0
        self.by_kind = {}
        self.counts = {}                  # failures of each class at the current step
        self.history = []                 # last rungs (text)
        self.link_resumes = 0
        self.degraded = {}                # sensor -> time dropped
        self._ok_since = {}
        self.cancel()
        self._link_down = False
        self._link_up_t = None
        self._tilt_seen = False
        self._tilt_t = None
        self._gate_t = None
        self._auto_t = None
        self._avoid_prev = False
        self.avoid_spots = []             # (t, x, y) of every entry into AVOID (the "same moves near an obstacle" detector)

    def cancel(self):
        self.gen = None
        self.kind = ""
        self.why = ""
        self.resume_state = None
        self.nav_begun = False

    def new_step(self):
        self.counts = {}
        self.avoid_spots = []

    @property
    def active(self):
        return self.gen is not None

    def snapshot(self):
        return dict(mode="competition" if self.enabled else "debug", total=self.total, budget=self._a("max_recoveries"), by_kind=dict(self.by_kind),
                    active=self.kind if self.active else "", history=self.history[-6:], link_resumes=self.link_resumes,
                    degraded=sorted(self.degraded), deferred=len(getattr(self.mission, "deferred", [])))

    def _note(self, msg, level="WARN", **kw):
        self.history.append(msg)
        self.log("recovery: " + msg, level, "recovery", **kw)

    # ------------------------------------------------------------------ entry
    def engage(self, kind, why, t):
        """A fault of class `kind` happened. True = a recovery took over (the mission goes on), False = fault as in debug mode."""
        if not self.enabled or kind not in KINDS or not self.mission.running:
            return False
        ms = self.mission
        if self.active and (kind == self.kind or kind not in ("watchdog", "tilt")):
            return True                                         # already recovering: the maneuver is bounded, do not stack
        if self.total >= int(self._a("max_recoveries")):
            self._note(f"budget of {self._a('max_recoveries')} recoveries used up: {why}", "ERROR")
            return False
        if ms.state not in (ms.GOTO,) and kind not in ("watchdog", "tilt") and ms.state != ms.RECOVER:
            return False                                        # excavate / dump steps keep the old fault (a half-done mechanism action)
        n = self.counts[kind] = self.counts.get(kind, 0) + 1
        self.total += 1
        self.by_kind[kind] = self.by_kind.get(kind, 0) + 1
        gen = self._plan(kind, n, why)
        if gen is None:
            ms.skip_target(t, f"{kind} failed {n} times ({why})")
            return True
        if ms.state != ms.RECOVER:
            self.resume_state = ms.state
        self.gen, self.kind, self.why, self.nav_begun = gen, kind, why, False
        ms.enter_recover(t, f"{kind}: {why}"[:160])
        return True

    def _plan(self, kind, n, why):
        a = self._a
        self._note(f"{kind} #{n} ({why[:120]}); recovery {self.total}/{a('max_recoveries')}", kind=kind, rung=n)
        if kind == "turn":
            return None if n >= int(a("turn_skip_after")) else self._m_turn(arcs=n >= 2)
        if kind == "stuck":
            return self._m_look_around(back=True) if self._looks_left() else None
        if kind == "no_path":
            return self._m_no_path(n) if n <= len(a("alt_standoff_deg")) + 1 else None
        if kind == "stall":
            return None if n >= int(a("stall_skip_after")) else self._m_stall(n)
        if kind == "not_found":
            return None if n >= int(a("pose_skip_after")) else self._m_rescan()
        if kind == "watchdog":
            return self._m_watchdog()
        if kind == "tilt":
            return self._m_back(a("tilt_backout_m"), "tilt")
        return None

    # ------------------------------------------------------------------ running a maneuver (called by the mission in RECOVER)
    def step(self, c, t):
        """(command tuple, None) while it runs, (None, result) when done. result: resume | skip | escalate | fault:<why>."""
        self.c, self.t = c, t
        self.nav.guard.update(c.ds, c.dth, abs(self._v) > 0.02)       # rotation done here counts against the spot's spin cap
        try:
            cmd = next(self.gen)
        except StopIteration as e:
            self.gen = None
            self._v = 0.0
            return None, (e.value or "resume")
        self._v = cmd[0]
        return cmd, None

    _v = 0.0

    @property
    def nav(self):
        return self.mission.nav

    # ------------------------------------------------------------------ primitives (generators; read self.c / self.t)
    def _hold(self, sec):
        t0 = self.t
        while self.t - t0 < sec:
            yield STOP

    def _back(self, dist, tag="back off"):
        """Reverse `dist` m (the safety supervisor decides whether it may: no rear evidence -> it holds and the time-out ends this)."""
        v = float(self._a("reverse_speed_mps"))
        retrace = bool(self.cfg["mission"]["excavate"].get("allow_retrace_reverse", False))
        done, t0 = 0.0, self.t
        while done < dist and self.t - t0 < dist / v * 3.0 + 2.0:
            yield (-v, 0.0, None, retrace, f"recovery: {tag}")
            done += -self.c.ds
        return done >= 0.5 * dist

    def _m_back(self, dist, tag):
        yield from self._hold(0.5)
        yield from self._back(dist, tag)
        yield from self._hold(0.5)
        return "resume"

    def _turn_by(self, goal, arcs=False):
        """One guarded turn of `goal` rad (<= chunk). 'ok' or the guard's verdict (wrong_sign / overshoot / timeout)."""
        s = self.cfg["search"]
        rate = float(s["aim_rate_rad_s"]) * 0.6
        guard = TurnGuard(goal, tol=math.radians(2.0), lead=math.radians(float(s.get("turn_lead_deg", 0.0) or 0.0)))
        sg = math.copysign(1.0, goal)
        limit = abs(goal) / max(rate, 0.05) * float(s["turn_timeout_factor"]) + 2.0
        t0 = self.t
        pwm = self.nav._turn_pwm()
        while True:
            c = self.c
            use_arc = arcs or self.nav.guard.exceeded
            rem = guard.remaining
            w = math.copysign(min(rate, max(abs(rem) * 2.0, self.cfg["approach"]["w_min_rad_s"])), rem)
            if use_arc:
                v = max(float(s.get("arc_speed_mps", 0.05) or 0.05), 0.05)
                yield (v, clamp(w, -v / s["arc_min_radius_m"], v / s["arc_min_radius_m"]), None, False, "recovery: arc turn")
            else:
                yield (0.0, w, pwm, False, "recovery: guarded turn")
            guard.update(c.dth if c.measured else w * c.dt)
            if guard.stopped:
                return "ok" if guard.state == "done" else guard.state
            if self.t - t0 > limit:
                return "timeout"

    def _turn_chunks(self, total, arcs=False):
        """Turn `total` rad as steps of at most autonomy.turn_chunk_deg, guarded. Returns True, or the verdict that stopped it."""
        chunk = math.radians(float(self._a("turn_chunk_deg")))
        left = total
        while abs(left) > math.radians(3.0):
            step = math.copysign(min(abs(left), chunk), left)
            res = yield from self._turn_by(step, arcs)
            yield from self._hold(0.3)
            if res != "ok":
                return res
            left -= step
        return True

    def _goal_bearing(self):
        """Direction (rad, robot frame) to where the navigator wants to go, else the way it last looked."""
        tr = self.nav.tr
        if tr.valid:
            return math.atan2(tr.S[1], tr.S[0])
        return tr.last_bearing

    # ------------------------------------------------------------------ the ladders
    def _m_turn(self, arcs):
        yield from self._hold(float(self._a("turn_settle_s")))             # stop, let the IMU settle: the heading is re-measured from here
        if arcs:
            self.nav.guard.turned = max(self.nav.guard.turned, self.nav.guard.cap)    # the navigator turns on arcs from now on (until it has moved)
        res = yield from self._turn_chunks(wrap(self._goal_bearing()), arcs)
        if res is not True:
            self._note(f"guarded recovery turn stopped ({res})")
            return "escalate"
        return "resume"

    def _m_no_path(self, n):
        yield from self._hold(0.5)
        yield from self._back(float(self._a("backoff_m")))
        yield from self._hold(0.5)
        if n == 1 and self._looks_left():
            yield from self._look_around()                     # the pose may be the problem: look for a marker before blaming the map
        if n >= 2 and self.nav.kind == "tag" and isinstance(self.nav.target, int):
            offs = self.nav.offset
            ang = math.radians(float(self._a("alt_standoff_deg")[n - 2]))
            d, lat = float(offs.get("distance_m", 1.0)), float(offs.get("lateral_m", 0.0))
            r = math.hypot(d, lat) + float(self._a("alt_standoff_extra_m"))
            a0 = math.atan2(lat, d) + ang                     # rotate the stand-off around the tag (tag frame: x outward, y viewer's left)
            new = dict(offs, distance_m=round(r * math.cos(a0), 3), lateral_m=round(r * math.sin(a0), 3))
            self._note(f"no path: trying the stand-off at {math.degrees(ang):+.0f} deg around tag {self.nav.target}: {new['distance_m']:.2f} m out, "
                       f"{new['lateral_m']:+.2f} m lateral")
            self.nav.begin(self.nav.target, new)
            self.nav_begun = True
        return "resume"

    # ------------------------------------------------------------------ look around (find a marker, correct the pose)
    def _looks_left(self):
        """True while this step has used fewer than autonomy.look_around_max look-arounds."""
        return self.counts.get("look_around", 0) < int(self._a("look_around_max"))

    def _look_around(self):
        """Spin on the spot up to autonomy.look_around_deg in guarded chunks (spin cap respected). Stops at the first known tag:
        the core's tag fix (IMU re-zero + pose) happens in the same cycles, so the route is planned from a corrected pose afterwards.
        Returns True when a tag was seen."""
        self.counts["look_around"] = self.counts.get("look_around", 0) + 1
        yield from self._hold(float(self._a("turn_settle_s")))
        total = math.radians(float(self._a("look_around_deg")))
        chunk = math.radians(float(self._a("turn_chunk_deg")))
        done = 0.0
        self._note(f"look around: spinning up to {math.degrees(total):.0f} deg to find a marker and correct the pose")
        while done < total:
            if self.c.obs:
                self._note(f"look around: tag {self.c.obs[0].id} seen after {math.degrees(done):.0f} deg: pose corrected")
                return True
            res = yield from self._turn_by(min(chunk, total - done))
            yield from self._hold(0.3)
            if res != "ok":
                self._note(f"look around stopped ({res})")
                return False
            done += chunk
        if self.c.obs:
            return True
        self._note("look around: no marker seen in a full lap")
        return False

    def _m_look_around(self, back=False):
        yield from self._hold(0.5)
        if back:
            yield from self._back(float(self._a("backoff_m")))
            yield from self._hold(0.5)
        yield from self._look_around()
        if self.nav.kind == "tag" and isinstance(self.nav.target, int):
            self.nav.begin(self.nav.target, self.nav.offset)   # plan again from the (possibly corrected) pose
            self.nav_begun = True
        return "resume"

    def _watch_repeats(self, t):
        """Entries into AVOID at (nearly) the same spot, autonomy.stuck_backoffs times within autonomy.stuck_window_s -> kind 'stuck'."""
        ms, nav = self.mission, self.nav
        now = nav.mode == nv.AVOID and ms.state == ms.GOTO
        entered, self._avoid_prev = now and not self._avoid_prev, now
        if not entered or self.core is None:
            return
        x, y = float(self.core.ekf.x[0]), float(self.core.ekf.x[1])
        win, rad = float(self._a("stuck_window_s")), float(self._a("stuck_radius_m"))
        self.avoid_spots = [q for q in self.avoid_spots if t - q[0] <= win]
        self.avoid_spots.append((t, x, y))
        near = [q for q in self.avoid_spots if math.hypot(q[1] - x, q[2] - y) <= rad]
        if len(near) >= int(self._a("stuck_backoffs")) and self._looks_left():
            self.avoid_spots = []
            self.engage("stuck", f"{len(near)} back-offs within {rad:g} m in {win:g} s", t)

    def _m_stall(self, n):
        yield from self._hold(0.5)
        yield from self._back(float(self._a("stall_reverse_m")), "reverse off the obstruction")
        if n >= 2:
            side = -1.0 if self._goal_bearing() >= 0 else 1.0       # turn away from where we were heading
            res = yield from self._turn_chunks(side * math.radians(float(self._a("stall_turn_deg"))))
            if res is not True:
                self._note(f"turn away stopped ({res})")
        yield from self._hold(0.3)
        if self.core is not None:
            self.core.stall_t = 0.0
        return "resume"

    def _m_rescan(self):
        """Pose / target lost: stop, rotate in place (<= one lap, in guarded chunks, spin cap respected) until a tag is seen."""
        yield from self._hold(1.0)
        laps = math.radians(float(self._a("rescan_deg")))
        done, chunk = 0.0, math.radians(float(self._a("turn_chunk_deg")))
        while done < laps:
            if self.c.obs:
                self._note(f"tag {self.c.obs[0].id} in view again: resuming")
                return "resume"
            res = yield from self._turn_by(chunk)
            yield from self._hold(0.4)
            if res != "ok":
                return "escalate"
            done += chunk
        return "resume"

    def _m_watchdog(self):
        wd = self.core.wd
        t0, ok_since = self.t, None
        while True:
            yield STOP
            crit = list(wd.critical)
            if not crit:
                ok_since = ok_since if ok_since is not None else self.t
                if self.t - ok_since >= float(self._a("watchdog_stable_s")):
                    self._note("every critical worker answers again: resuming")
                    return "resume"
                continue
            ok_since = None
            dead = [n for n in crit if n in DEGRADABLE and (wd.ages.get(n) or 0.0) >= float(self._a("sensor_dead_s"))]
            if dead and len(dead) == len(crit) and self._degrade(dead):
                continue
            if self.t - t0 > float(self._a("wait_max_s")):
                return "fault:" + wd.text()

    # ------------------------------------------------------------------ sensors: drop a dead one for the run, restore it later
    def _degrade(self, names):
        core, f = self.core, self.core.f
        want = {"lidar", "imu"} if "sensor" in names else set(names)
        for n in sorted(want):
            if not f.get(n) or n in self.degraded:
                continue
            if n == "lidar" and not (f.get("depth") and core.depth is not None):
                self._note("LiDAR is silent and there is no depth camera to guard the rover: cannot drop it, waiting", "ERROR")
                return False
            f[n] = False
            self.degraded[n] = core.t_prev
            self._note(f"{n} silent for more than {self._a('sensor_dead_s')} s: DROPPED for this run" +
                       ("; depth now guards and maps" if n == "lidar" else "; the pose comes from LiDAR / camera / command model"), "ERROR", sensor=n)
        return True

    def _restore(self, t):
        wd = self.core.wd
        for n in list(self.degraded):
            ages = [wd.ages.get(k) for k in ((n, "sensor") if n in ("lidar", "imu") else (n,))]
            ok = all(a is not None and a < wd.critical_s for a in ages if a is not None) and any(a is not None for a in ages)
            if ok:
                self._ok_since.setdefault(n, t)
                if t - self._ok_since[n] >= float(self._a("sensor_restore_s")):
                    self.core.f[n] = True
                    del self.degraded[n]
                    self._ok_since.pop(n, None)
                    self._note(f"{n} is back and stable for {self._a('sensor_restore_s')} s: restored", "WARN", sensor=n)
            else:
                self._ok_since.pop(n, None)

    # ------------------------------------------------------------------ per-cycle monitors (the core calls these)
    def monitor(self, t):
        if self.enabled and self.degraded and self.core is not None:
            self._restore(t)
        if self.enabled and self.mission.running and not self.active:
            self._watch_repeats(t)

    def gate(self, frame, tilt_now, t):
        """Extra safety.hold text (competition mode): the link / the tilt must be fine for a while before the rover moves again.
        '' = nothing to add (debug mode keeps the old, immediate behaviour)."""
        ms = self.mission
        dt = 0.0 if self._gate_t is None else max(t - self._gate_t, 0.0)
        self._gate_t = t
        if not self.enabled:
            return ""
        if not frame.link_ok:
            self._link_down, self._link_up_t = True, None
            if ms.running:
                ms.step_t0 += dt                                   # the step's time budget does not run while the link is down
            return ""                                              # safety says "link lost"
        if self._link_down:
            if self._link_up_t is None:
                self._link_up_t = t
            if t - self._link_up_t < float(self._a("link_stable_s")):
                return "link back: waiting until it is stable"
            self._link_down = False
            if ms.running:
                self.link_resumes += 1
                if self.link_resumes > int(self._a("max_link_resumes")):
                    ms.fault(f"motor link lost {self.link_resumes} times (autonomy.max_link_resumes {self._a('max_link_resumes')})", t)
                else:
                    self._note(f"motor link stable again: resumed ({self.link_resumes}/{self._a('max_link_resumes')})", "INFO")
        if tilt_now:
            self._tilt_seen, self._tilt_t = True, None
            return "tilt too large"
        if self._tilt_seen:
            if self._tilt_t is None:
                self._tilt_t = t
            if t - self._tilt_t < float(self._a("tilt_level_s")):
                return "tilt: waiting for level"
            self._tilt_seen = False
            if ms.running and ms.state == ms.GOTO:
                self.engage("tilt", "level again: backing out the way it came", t)
        return ""

    def manual_stable(self, t):
        """The RC switch is back on auto: the mission resumes only after it stayed there autonomy.manual_resume_s (competition mode)."""
        if not self.enabled:
            return True
        if self._auto_t is None:
            self._auto_t = t
        return t - self._auto_t >= float(self._a("manual_resume_s"))

    def manual_seen(self):
        self._auto_t = None
        self.cancel()

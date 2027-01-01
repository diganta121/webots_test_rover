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
  doubt     held while a tag puts us elsewhere  turn on the spot (no arcs, no driving) until a second tag corrects the position; debug mode too
  exception the core raised while driving             stop, resume after 2 s without one; raising for longer than 2 s, or a 4th time on one step, faults
  watchdog  a critical worker went silent             hold (for as long as it takes), resume 2 s after every worker answers again; a LiDAR / IMU silent longer
                                                      than autonomy.sensor_dead_s is DROPPED for the run (LiDAR only when depth can guard);
                                                      restored when it has been back for autonomy.sensor_restore_s
  link      motor link lost                           (safety holds) resume 2 s after the link is stable, at most max_link_resumes times
  tilt      tilt stop                                 resume after level for 3 s, backing out first
  manual    RC manual switch                          mission resumes 1 s after CH5 is back to auto (an operator handing control back)
  jam       depth pictures say "stood still" while wheels turn (jam.py)   interrupts any running recovery. 1: stop, back jam.retreat_m along the driven
                                                      track (only over ground the body covered and with no known rock there), 2: turn jam.turn_deg away
                                                      from the rock, then the other way, 3: short back + turn. Never forward instead, never skip the target:
                                                      the rungs repeat (logged), then escalate
  dither    commanded v flips forward/back on one spot  1: stop, turn +turn_deg, drive a short clear distance   2: the same turn -turn_deg
                                                      3: look around   4: skip the target (only while the mission is in GOTO)
NEVER auto-cleared: E-STOP.  A budget (autonomy.max_recoveries per run) ends it all: over it the mission faults as in debug mode.
The safety supervisor stays the last step: recovery only changes what the mission asks for.
"""
import math

import numpy as np

from . import navigator as nv
from .lidar_proc import rear_known_free, rear_on_trail
from .mathutil import clamp, wrap
from .safety import SOURCES
from .turnguard import TurnGuard

DEGRADABLE = ("lidar", "imu", "sensor")
KINDS = ("turn", "no_path", "stall", "not_found", "watchdog", "tilt", "stuck", "dither", "lost", "jam", "exception", "doubt")
JAM_NO_INTERRUPT = ("watchdog", "tilt", "look", "exception")     # the rover is held or looking around on purpose: a jam alarm does not cut these short
STOP = (0.0, 0.0, None, False, "recovery: stopped")
DITHER_NO_TASK = ("excavate", "dump", "pause")      # mission steps where moving back and forth is part of the job (not a fault)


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
        self.renewals = 0                 # times the spent budget was renewed instead of faulting
        self.degraded = {}                # sensor -> time dropped
        self._ok_since = {}
        self.cancel()
        self._link_down = False
        self._link_down_t = None
        self._link_up_t = None
        self._tilt_seen = False
        self._tilt_t = None
        self._tilt_on_t = None            # when the current tilt stop began (None = level)
        self.tilt_escape = False          # True while a stuck-tilt back-out may move the rover (reverse only, see core)
        self._gate_t = None
        self._auto_t = None
        self._avoid_prev = False
        self.avoid_spots = []             # (t, x, y) of every entry into AVOID (the "same moves near an obstacle" detector)
        self._dither_reset()
        self._dither_quiet_t = -math.inf
        self._lost_since = None
        self._lost_quiet_t = -math.inf
        self._doubt_since = None
        self._exc_t0 = self._exc_t = -math.inf      # first and latest core exception of the running "exception" recovery

    def cancel(self):
        self.gen = None
        self.kind = ""
        self.why = ""
        self._paused = ""                 # kind of the manoeuvre that waits while an "exception" hold runs
        self.resume_state = None
        self.nav_begun = False

    def new_step(self):
        self.counts = {}
        self.avoid_spots = []
        # a step that was reached has made progress: give some of the run-wide budget back (a long multi-cycle run must not die of old trouble)
        self.total = max(0, self.total - int(self._a("recovery_refund_per_step")))

    @property
    def active(self):
        return self.gen is not None

    def snapshot(self):
        return dict(mode="competition" if self.enabled else "debug", total=self.total, budget=self._a("max_recoveries"), by_kind=dict(self.by_kind),
                    active=self.kind if self.active else "", history=self.history[-6:], link_resumes=self.link_resumes, renewals=self.renewals,
                    degraded=sorted(self.degraded), deferred=len(getattr(self.mission, "deferred", [])))

    def _note(self, msg, level="WARN", **kw):
        self.history.append(msg)
        self.log("recovery: " + msg, level, "recovery", **kw)

    # ------------------------------------------------------------------ entry
    def engage(self, kind, why, t):
        """A fault of class `kind` happened. True = a recovery took over (the mission goes on), False = fault as in debug mode."""
        if not (self.enabled or kind == "doubt") or kind not in KINDS or not self.mission.running:      # doubt: no fault to keep, so in debug mode too
            return False
        ms = self.mission
        if kind == "exception":
            limit = float(self.cfg["autonomy"].get("exception_max_s", 2.0))
            if self.active and self.kind == "exception":
                self._exc_t = t
                return t - self._exc_t0 <= limit                # it does not go away: fault
            if self.counts.get(kind, 0) >= int(self.cfg["autonomy"].get("exception_retries", 3)):
                return False
            self._exc_t0 = self._exc_t = t
        if self.active and kind == "jam" and self.kind not in JAM_NO_INTERRUPT + ("jam",):
            self._note(f"jam interrupts the running {self.kind} recovery: {why[:100]}")        # 6 of 21 jams were in a recovery or ran into one
            self.gen = None
        elif self.active and (kind in (self.kind, self._paused) or kind not in ("watchdog", "tilt", "exception")):
            return True                                         # already recovering: the maneuver is bounded, do not stack
        if self.total >= int(self._a("max_recoveries")):
            if not self._renew_budget(why):
                self._note(f"budget of {self._a('max_recoveries')} recoveries used up ({self.renewals} renewals): {why}", "ERROR")
                return False
        if kind == "jam" and ms.state not in (ms.GOTO, ms.RECOVER):
            self._note(f"jam in {ms.state}: not handled here (the step moves on purpose); {why[:100]}", "INFO")
            return True
        if ms.state not in (ms.GOTO,) and kind not in ("watchdog", "tilt") and ms.state != ms.RECOVER:
            return False                                        # excavate / dump steps keep the old fault (a half-done mechanism action)
        zone = getattr(ms, "zone", None)
        if zone is not None and hasattr(zone, "ladder_owns") and zone.ladder_owns(kind):
            ms.skip_target(t, why)
            return True
        n = self.counts[kind] = self.counts.get(kind, 0) + 1
        self.t = t                                              # _plan may stamp things (tilt keep-out age) before the first step()
        self.total += 1
        self.by_kind[kind] = self.by_kind.get(kind, 0) + 1
        zone = getattr(ms, "zone", None)
        if kind == "exception" and self.active:                 # hold only, then the running manoeuvre goes on where it was (not dropped halfway)
            self._note(f"{kind} #{n} ({why[:120]}); holding the {self.kind} recovery; {self.total}/{self._a('max_recoveries')}", kind=kind, rung=n)
            self._paused = self.kind
            self.gen, self.kind = self._m_exception_then(self.kind, self.why, self.gen), kind
            self.why = why
            ms.enter_recover(t, f"{kind}: {why}"[:160])
            return True
        gen = None if zone is not None and zone.no_more_tries(kind, n) else self._plan(kind, n, why)
        if gen is None:
            ms.skip_target(t, f"{kind} failed {n} times ({why})")
            return True
        if ms.state != ms.RECOVER:
            self.resume_state = ms.state
        self.gen, self.kind, self.why, self.nav_begun, self._paused = gen, kind, why, False, ""
        ms.enter_recover(t, f"{kind}: {why}"[:160])
        return True

    def _renew_budget(self, why):
        """Terminal reset instead of a fault: forget the per-step counters and the tilt keep-outs (stale phantoms), start the budget again.
        Bounded by autonomy.max_renewals; False = none left."""
        if self.renewals >= int(self._a("max_renewals")):
            return False
        self.renewals += 1
        self.total = 0
        self.counts = {}
        self.avoid_spots = []
        obs = getattr(self.core, "obstacles", None)
        if obs is not None:
            obs.items[:] = [it for it in obs.items if it.get("src") != "tilt"]
            if getattr(self.core, "grid", None) is not None:
                self.core._refresh_blind()
        self._note(f"budget spent: renewed ({self.renewals}/{self._a('max_renewals')}), per-step counters and tilt keep-outs cleared: {why[:100]}", "WARN")
        return True

    def _plan(self, kind, n, why):
        a = self._a
        self._note(f"{kind} #{n} ({why[:120]}); recovery {self.total}/{a('max_recoveries')}", kind=kind, rung=n)
        if kind == "exception":
            return self._m_exception()
        if kind == "doubt":
            return self._m_doubt()
        if kind == "turn":
            return None if n >= int(a("turn_skip_after")) else self._m_turn(arcs=n >= 2)
        if kind == "stuck":
            return self._m_look_around(back=True) if self._looks_left() else None
        if kind == "dither":
            if n >= int(a("dither_give_up_after")):
                return None
            if n == 3 and not self._looks_left():
                return None
            return self._m_dither(n)
        if kind == "no_path":
            return self._m_no_path(n) if n <= len(a("alt_standoff_deg")) + 1 else None
        if kind == "stall":
            return None if n >= int(a("stall_skip_after")) else self._m_stall(n)
        if kind == "not_found":
            return None if n >= int(a("pose_skip_after")) else self._m_rescan()
        zone = getattr(self.mission, "zone", None)
        if kind == "lost" and n == 1 and zone is not None and zone.active and zone.look.on:      # we know roughly where the tags are: straight to them
            return self._m_tag_look("position unsure")
        if kind == "lost":                                      # pose uncertain for a while: spin in place until a marker is seen (tag fix relocalises)
            return None if n >= int(a("lost_skip_after")) else self._m_rescan()
        if kind == "watchdog":
            return self._m_watchdog()
        if kind == "jam":
            return self._m_jam(n)
        if kind == "tilt":
            if n >= int(a("tilt_skip_after")):
                return None
            self._tilt_keepout(getattr(self, "t", 0.0))
            return self._m_back(a("tilt_backout_m"), "tilt")
        return None

    def _tilt_keepout(self, t):
        """Remember where the tilt happened (terrain too steep for the rover): a keep-out disc ahead of the rover that the
        native planner avoids, and drive this leg with it (Nav2's costmap is built from depth and cannot see slope)."""
        core = self.core
        if core is None or getattr(core, "obstacles", None) is None:
            return
        a = self._a
        x, y, yaw = (float(v) for v in core.ekf.x[:3])
        d = float(a("tilt_keepout_ahead_m"))
        it_x, it_y = x + d * math.cos(yaw), y + d * math.sin(yaw)
        core.obstacles.observe("crater", it_x, it_y, float(a("tilt_keepout_r_m")), 1.0, t, "tilt")
        for it in core.obstacles.items:
            if it["src"] == "tilt":
                it["hits"] = max(it["hits"], 1000)                # never expire through missed sightings (depth cannot see slope) ...
                if math.hypot(it["x"] - it_x, it["y"] - it_y) <= it["r"] + float(a("tilt_keepout_r_m")):
                    it["tilt_t"] = t                              # ... but by age: expire_keepouts (autonomy.tilt_keepout_ttl_s)
                else:
                    it.setdefault("tilt_t", t)
        if getattr(core, "grid", None) is not None:          # no grid below the LiDAR / depth stages: the disc is kept, the planner has nothing to apply it to
            core._refresh_blind()
        nav = self.nav
        if nav is not None and hasattr(nav, "_native_leg"):
            nav._native_leg = nav.leg
        self._note(f"tilt keep-out at ({it_x:.2f}, {it_y:.2f}), r {a('tilt_keepout_r_m')} m; native planner for this leg")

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
        if self.tilt_escape and not self.reverse_left():
            return (yield from self._wait_on_slope())
        if not self._rear_known_free(dist):
            # owner directive 2026-12-16: never move backwards when lost / uncertain (walls, rocks behind): only forwards, where it can see
            if self._front_free():
                self._note(f"{tag}: the floor behind is not known free, so not reversing; driving forward {dist:.2f} m instead")
                yield from self._drive_forward(dist)
                return True
            self._note(f"{tag}: the floor behind is not known free and forward is blocked: not reversing (turning instead)")
            return False
        v = float(self._a("reverse_speed_mps"))
        retrace = bool(self.cfg["mission"]["excavate"].get("allow_retrace_reverse", False))
        done, t0, vetoed_since, capped_since = 0.0, self.t, None, None
        while done < dist and self.t - t0 < dist / v * 3.0 + 2.0:
            yield (-v, 0.0, None, retrace, f"recovery: {tag}")
            done += -self.c.ds
            # the rear is blocked (a wall behind, by the pose or for real): reversing cannot free the rover, so stop trying early
            if self._rear_blocked():
                vetoed_since = self.t if vetoed_since is None else vetoed_since
                if self.t - vetoed_since >= float(self._a("rear_blocked_s")):
                    break
            else:
                vetoed_since = None
            # the reverse run is used up (safety.reverse_max_m): the supervisor holds every reverse, so waiting for the time-out only
            # stands still (profiling 2026-12-16: 22-34 s stalls). Give up and go forward instead.
            if self._reverse_capped():
                capped_since = self.t if capped_since is None else capped_since
                if self.t - capped_since >= float(self._a("reverse_veto_s")):
                    break
            else:
                capped_since = None
        if self.tilt_escape and not self.reverse_left():                # forward is no way out here: the tilt escape only lets a reverse through
            return (yield from self._wait_on_slope())
        if done < 0.25 * dist and (self._rear_blocked() or self._reverse_capped()) and self._front_free():
            why = "the reverse limit is used up" if self._reverse_capped() else "the rear is blocked"
            self._note(f"{tag}: {why} (safety: {self.core.safety.info.get('limit')}), driving forward {dist:.2f} m instead")
            yield from self._drive_forward(dist)
            return True
        return done >= 0.5 * dist

    def reverse_left(self):
        """The safety supervisor still lets the rover reverse (the straight run is not used up)."""
        sf = getattr(self.core, "safety", None)
        return sf is None or sf.reverse_limit(False) - sf.back_m > 0.02

    def stuck_text(self):
        """'' or, in plain words, why NOTHING the rover may do frees it: it stands steeper than the tilt stop allows (only reversing is let through) and the
        reverse run is used up (only driving forward gives a new one)."""
        if not self.tilt_escape or self.reverse_left():
            return ""
        m = getattr(self.core, "motion", None)
        deg = math.degrees(max(abs(float(m.roll)), abs(float(m.pitch)))) if m is not None and m.valid else 0.0
        return (f"stuck on a slope of {deg:.0f} deg: forward and turning are not allowed above {float(self.cfg['imu']['tilt_stop_deg']):g} deg, and the reverse run of "
                f"{self.core.safety.reverse_limit(False):g} m is used up. No allowed move is left: drive it back by hand (RC)")

    def _wait_on_slope(self):
        """Stand still instead of asking for moves that are refused, until something has changed (it slid level, somebody helped); then the leg goes on."""
        self._note(self.stuck_text() or "stuck on a slope", "ERROR")
        t0 = self.t
        while self.tilt_escape and not self.reverse_left() and self.t - t0 < float(self._a("tilt_wait_s")):
            yield STOP
        return False

    def _rear_known_free(self, dist):
        """True when a reverse of `dist` m sweeps floor that was OBSERVED free (autonomy.reverse_needs_known, default on)."""
        if not self.cfg["autonomy"].get("reverse_needs_known", True):
            return True
        c = self.c
        rb = self.cfg["robot"]
        ok, _ = rear_known_free(getattr(c, "grid", None), getattr(c, "pose", None), rb["length_m"], rb["width_m"],
                                dist + float(self.cfg["lidar"].get("avoid_backoff_margin_m", 0.15)))
        ln = getattr(self.core, "lanes", None)
        return (ok or self._rear_on_trail(dist) or self._rear_on_floor_map(dist)
                or (ln is not None and ln.back_m(self.core.hist.pose_at(float("inf"))) >= dist))

    def _rear_on_floor_map(self, dist):
        """The floor map (when it may steer) measured the ground behind in this run and it is drivable."""
        tr, p = getattr(self.core, "terrain", None), getattr(self.c, "pose", None)
        if tr is None or p is None or not tr.use("safety"):
            return False
        rb = self.cfg["robot"]
        return bool(tr.free_behind((p.x, p.y, p.yaw), float(rb["length_m"]), float(rb["width_m"]), dist))

    def ladder_env(self, c):
        """What the ladder of explorer mode (ladder.py) may ask, answered from what this module already knows."""
        from .ladder import Env
        self.c = c
        m = getattr(self.core, "motion", None)
        tilt = math.degrees(max(abs(float(m.roll)), abs(float(m.pitch)))) if m is not None and m.valid else 0.0
        info = self.core.safety.info if self.core is not None else {}
        down = -math.degrees(float(m.pitch)) if m is not None and m.valid else 0.0
        sf = getattr(self.core, "safety", None)
        left = max(0.0, sf.reverse_limit(False) - sf.back_m) if sf is not None and hasattr(sf, "reverse_limit") else math.inf
        ln, lane = getattr(self.core, "lanes", None), None
        if ln is not None:
            lane = dict(m=ln.back_m(self.core.hist.pose_at(float("inf"))), back_m=ln.c["back_m"], back_far_m=ln.c["back_far_m"], mps=ln.c["back_mps"])
        fz, seen = getattr(self.core, "fuse", None), None
        f = fz.src.get("front") if fz is not None else None
        if f is not None and c.t - f.t_ok < 1.0:                     # c.t, not self.t: that one stands still while no recovery runs
            seen = float(f.speed)
        return Env(lane=lane, v=getattr(self.core, "v_prev", 0.0), seen_mps=seen, rear_free=self._rear_known_free, tilt_deg=tilt, route=getattr(c, "route", None), limit=info.get("limit", ""), nose_down_deg=down, back_left_m=left)

    def _rear_on_trail(self, dist):
        return rear_on_trail(getattr(self.core, "trail", None), getattr(self.c, "pose", None), self.cfg["robot"]["length_m"], dist,
                             float(self.cfg["autonomy"].get("trail_tol_m", 0.3)))

    def _rear_blocked(self):
        core = self.core
        return core is not None and core.safety.info.get("limit") == "obstacle behind"

    def _reverse_capped(self):
        """True when the safety supervisor holds reverse motion because the straight reverse run is used up (invariant 19)."""
        core = self.core
        return core is not None and core.safety.info.get("limit") == "reverse limit"

    def _front_free(self):
        """True when the safety supervisor is not vetoing forward motion (the last command's limit is not 'obstacle ahead')."""
        core = self.core
        return core is not None and core.safety.info.get("limit") not in ("obstacle ahead", "blind ahead") and not getattr(core.safety, "no_forward", "")

    def _drive_forward(self, dist, label="forward out of the rear block", stop_on_tag=False):
        """Drive forward `dist` m at dither_clear_speed_mps (safety still decides; time-out as in _back).
        stop_on_tag: end as soon as a tag is in view (the rescan explore step)."""
        v = float(self._a("dither_clear_speed_mps"))
        done, t0 = 0.0, self.t
        mem = getattr(self.core, "near_mem", None)
        while done < dist and self.t - t0 < dist / v * 3.0 + 2.0:
            if mem is not None and mem.old_ahead(self.core.hist.pose_at(self.t), min(0.1, dist - done)):
                self._note(f"{label}: a rock was seen here before and not looked at since: not driving on")
                break
            yield (v, 0.0, None, False, f"recovery: {label}")
            done += self.c.ds
            if self.core is not None and self.core.safety.info.get("limit") in ("obstacle ahead", "blind ahead"):
                break
            if stop_on_tag and self.c.obs:
                break
        return done >= 0.5 * dist

    def _m_back(self, dist, tag):
        yield from self._hold(0.5)
        yield from self._back(dist, tag)
        yield from self._hold(0.5)
        return "resume"

    def _turn_by(self, goal, arcs=False):
        """One guarded turn of `goal` rad (<= chunk). 'ok', 'blocked' (the safety supervisor refused it for autonomy.turn_blocked_s) or the
        guard's verdict (wrong_sign / overshoot / timeout). Without an IMU the turn is counted from what was really sent to the motors:
        2026-12-22 the refused command was counted, so the rover 'looked around' for whole laps while it stood still."""
        s = self.cfg["search"]
        rate = float(s["aim_rate_rad_s"]) * 0.6
        guard = TurnGuard(goal, tol=math.radians(2.0), lead=math.radians(float(s.get("turn_lead_deg", 0.0) or 0.0)))
        sg = math.copysign(1.0, goal)
        limit = abs(goal) / max(rate, 0.05) * float(s["turn_timeout_factor"]) + 2.0
        t0, blocked = self.t, 0.0
        pwm = self.nav._turn_pwm()
        stall = float(s.get("turn_stall_timeout_s", 0.0) or 0.0)      # > 0: a slow turn is no failure, only one that stopped rotating
        mark, t_mark = 0.0, t0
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
            c = self.c
            guard.update(c.dth)
            blocked = blocked + c.dt if (c.blocked and not use_arc) else 0.0
            if blocked >= float(self.cfg["autonomy"].get("turn_blocked_s", 1.0)):
                return "blocked"
            if guard.stopped:
                return "ok" if guard.state == "done" else guard.state
            if abs(guard.turned - mark) >= math.radians(3.0):
                mark, t_mark = guard.turned, self.t
            if (self.t - t_mark > stall or self.t - t0 > 8.0 * limit) if stall > 0.0 else self.t - t0 > limit:
                return "timeout"

    def _stop_source(self):
        i = self.core.safety.info if self.core is not None else {}
        return SOURCES.get(i.get("source"), "") or "the safety check"

    def _off_the_spot(self):
        """Neither turn direction is allowed here: move a little (forward, else back over floor known free) so that the next turn has room."""
        d = float(self.cfg["autonomy"].get("turn_blocked_move_m", 0.2))
        self._note(f"cannot turn either way here ({self._stop_source()}): moving {d:.1f} m first")
        ok = yield from self._drive_forward(d, "off the spot")
        if not ok and self._rear_known_free(d):
            ok = yield from self._back(d, "off the spot")
        yield from self._hold(0.3)
        return bool(ok)

    def _turn_or_other_way(self, goal, arcs=False):
        """_turn_by; refused -> the other way; refused too -> off the spot and once more. (verdict, direction that worked)."""
        res = yield from self._turn_by(goal, arcs)
        if res != "blocked":
            return res, goal
        self._note(f"turn to the {'left' if goal > 0 else 'right'} refused ({self._stop_source()}): trying the other way")
        res = yield from self._turn_by(-goal, arcs)
        if res != "blocked":
            return res, -goal
        moved = yield from self._off_the_spot()
        if moved:
            res = yield from self._turn_by(goal, arcs)
        return res, goal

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
    def first_look(self, t, bearing):
        """Not a recovery: before the first leg of a zone mission, turn to a start tag and let it correct the heading. Costs no try."""
        self.t = t
        self.resume_state = self.mission.state
        self.gen, self.kind, self.why, self.nav_begun = self._m_first_look(bearing), "look", "start heading", False
        self.mission.enter_recover(t, "first look at a start tag")

    def tag_look(self, t, why):
        """Not a recovery: turn to the start tags, stand until they corrected the position, go on (tag_look.py). Costs no try."""
        self.t = t
        self.resume_state = self.mission.state
        self.gen, self.kind, self.why, self.nav_begun = self._m_tag_look(why), "look", "tag look", False
        self.mission.enter_recover(t, "looking at the start tags: " + why)

    def find_start(self, t, again=False):
        """Not a recovery: before the first leg of a zone mission, find out from the tags where the rover stands. It does not drive before that.
        again: in the middle of a run (moved by hand, map_keep.py): not found from here = another spot, no FAULT while there is any way left to look."""
        self.t = t
        self.resume_state = self.mission.state
        self.core.forget_pose()
        self.gen, self.kind, self.why, self.nav_begun = self._m_find_again() if again else self._m_find_start(), "look", "start position", False
        self.mission.enter_recover(t, "finding the start position from the tags")

    def _free_ahead(self):
        """Metres free straight ahead as the depth camera sees it now; 0 = unknown, nothing seen or held."""
        core = self.core
        t, pts = core.safety.extra.get("depth", (-1e9, ()))
        if self.t - t > 0.5 or core.guard.state[0] or float((core.depth_stats or {}).get("valid") or 0.0) < 0.2:
            return 0.0
        return min([4.0] + [float(p[0]) for p in pts if p[0] > 0.0 and abs(p[1]) < 0.3])

    def _to_open_floor(self, free):
        """No usable tag in a full turn: too close (Webots: a tag nearer than 1.3 m is cut off at the top of the picture, and the start spot is 1.1 m from
        all three) or too far. Go where the most floor is free, never just straight on: that ended in the corner behind the tags."""
        if not free:
            return
        yaw, d = max(free, key=lambda f: f[1])
        if d < 1.0:
            return
        turned = yield from self._turn_chunks(wrap(yaw - self.core.hist.pose_at(self.t)[2]))
        d = min(d, self._free_ahead())
        if turned is True and d >= 1.0:
            self._note(f"no start tag from here: going {min(0.8, d - 0.6):.1f} m into the open to look again ({d:.1f} m free)", "INFO")
            yield from self._drive_forward(min(0.8, d - 0.6), "look for a start tag from another spot")

    def _measure_tags(self, before):
        """A tag came into view since `before` (id -> sightings): stand still until it was measured often enough."""
        sf = self.core.start_fix
        t0 = t_new = self.t
        n1 = sum(map(len, sf.seen.values()))
        while (any(len(v) > before.get(k, 0) for k, v in sf.seen.items()) and len(sf.good()) < len(sf.seen)
               and self.t - t0 < 2.0 and self.t - t_new < 0.8):               # nothing new for 0.8 s: it is out of the picture again, turn on
            yield STOP
            n2 = sum(map(len, sf.seen.values()))
            n1, t_new = n2, (self.t if n2 > n1 else t_new)

    def _shorter_side(self):
        """+1 left / -1 right: the side with the smaller turn to a second start tag, judged from the one measured so far (position and heading to about
        0.2 m / 10 deg: good enough to choose a side, never to drive). None: no tag yet, or it does not say."""
        sf = self.core.start_fix
        p = sf.solve(self.core.hist.pose_at(self.t), strict=False) if len(sf.good()) == 1 else None
        if p is None or p["bad"]:
            return None
        a = sf.markers[p["tags"][0]]
        b = [wrap(math.atan2(m["y"] - p["y"], m["x"] - p["x"]) - p["yaw"]) for k, m in sf.markers.items()
             if k not in p["tags"] and math.hypot(m["x"] - a["x"], m["y"] - a["y"]) >= 0.6 and math.hypot(m["x"] - p["x"], m["y"] - p["y"]) > 0.7]
        return math.copysign(1.0, min(b, key=abs)) if b else None

    # ------------------------------------------------------------------ start survey (mission.zones.limits.start_survey; owner 2026-12-28, test bot)
    def _scan_xy(self):
        """Points of the newest LiDAR scan (robot frame), or None."""
        sc = getattr(self.core, "last_scan", None)
        return sc.xy if sc is not None and len(sc.xy) and self.t - sc.t < 1.0 else None

    def _run_for(self, xy, d):
        """Free way of a straight move of d m (negative = back): distance to the first point in the body's corridor, from the leading edge."""
        rb, hw = self.cfg["robot"], self.cfg["robot"]["width_m"] / 2.0 + self.cfg["safety"]["margin_m"] / 2.0
        x = xy[:, 0] if d > 0 else -xy[:, 0]
        ahead = [float(v) for v, y in zip(x, xy[:, 1]) if v > 0.0 and abs(y) < hw]
        return min(ahead, default=4.0) - rb["length_m"] / 2.0

    def _straight(self, d, label):
        """Drive d m (negative = back). The safety supervisor decides as always; backwards only with a LiDAR that sees behind."""
        if d > 0:
            yield from self._drive_forward(d, label)
            return
        if not self.cfg["lidar"].get("rear_coverage", False) or self.core.safety.lidar_lost:
            return
        v, done, t0 = float(self._a("reverse_speed_mps")), 0.0, self.t
        while done < -d and self.t - t0 < -d / v * 3.0 + 2.0 and not self._rear_blocked() and not self._reverse_capped():
            yield (-v, 0.0, None, False, f"recovery: {label}")
            done += -self.c.ds

    def _make_room(self, S):
        """Too close to something to turn: straight forward or back, by the LiDAR alone, until there is room_m around the middle of the rover."""
        room, gap = float(S.get("room_m", 0.35)), 0.12
        for _ in range(3):
            xy = self._scan_xy()
            if xy is None:
                return
            near = min(math.hypot(x, y) for x, y in xy)
            if near >= room:
                return
            moves = []
            for k in range(1, 10):
                for d in (0.05 * k, -0.05 * k):
                    if self._run_for(xy, d) >= abs(d) + gap:
                        moves.append((min(math.hypot(x - d, y) for x, y in xy), d))
            enough = [m for m in moves if m[0] >= room]
            best = min(enough, key=lambda m: abs(m[1])) if enough else max(moves, default=None)
            if best is None or best[0] < near + 0.03:
                self._note(f"start: {near:.2f} m from something and no straight move helps: turning from here")
                return
            self._note(f"start: {near:.2f} m from something: moving {best[1]:+.2f} m first", "INFO")
            yield from self._straight(best[1], "off the wall")
            yield from self._hold(0.5)

    def _move_to_open(self, S):
        """No position from here (too close to a tag, or too few in sight): turn to the longest free way and drive some of it."""
        xy = self._scan_xy()
        if xy is None:
            return

        def run(b):
            c, s = math.cos(b), math.sin(b)
            return min(4.0, self._run_for(xy @ [[c, -s], [s, c]], 1.0))      # points turned by -b: the corridor towards bearing b

        best = max((math.radians(a) for a in range(-180, 180, 15)), key=lambda b: (run(b), -abs(b)))
        d = min(float(S.get("move_m", 0.6)), run(best) - 0.2)
        if d < 0.1:
            self._note("start: no open way to another spot")
            return
        self._note(f"start: going {d:.1f} m into the open to look again", "INFO")
        if (yield from self._turn_chunks(best)) is not True:
            return
        yield from self._hold(0.3)
        xy = self._scan_xy()
        d = min(d, self._run_for(xy, 1.0) - 0.15) if xy is not None else 0.0
        if d >= 0.1:
            yield from self._drive_forward(d, "to another spot")

    def _leave_start(self, S):
        """The first target lies behind: back towards it a little first (still within the supervisor's reverse limit), then the navigator turns."""
        name = str(getattr(self.nav, "target", "") or "")
        w = (self.cfg.get("waypoints") or {}).get(name[2:]) if name.startswith("w:") else None
        xy = self._scan_xy()
        if w is None or xy is None or not self.core.ekf.initialised:
            return
        x, y, yaw = (float(v) for v in self.core.ekf.x[:3])
        b = wrap(math.atan2(w["y"] - y, w["x"] - x) - yaw)
        d = min(float(S.get("reverse_start_m", 0.45)), self._run_for(xy, -1.0) - 0.15, math.hypot(w["x"] - x, w["y"] - y) * -math.cos(b))
        if abs(b) < math.radians(120.0) or d < 0.15:
            return
        self._note(f"start: the target is behind ({math.degrees(b):.0f} deg): reversing {d:.2f} m towards it first", "INFO")
        yield from self._straight(-d, "leave the start")

    def _turn_until_pair(self, goal, stop_for_pair):
        """_turn_or_other_way, broken off as soon as one picture shows enough tags for a position. (verdict, direction, broken off)."""
        turn, sent = self._turn_or_other_way(goal), None
        while True:
            try:
                cmd = turn.send(sent)
            except StopIteration as e:
                return e.value[0], e.value[1], False
            sf = self.core.start_fix
            if stop_for_pair and sf.pair_in_view(self.t):
                turn.close()
                return "ok", goal, True
            sent = yield cmd

    def _m_survey_start(self, S):
        """Off the wall, a full survey turn (tags and scans), the position, the start map. No position: another spot, up to `spots`."""
        core, chunk = self.core, math.radians(float(self._a("turn_chunk_deg")))
        goal, spots = math.radians(float(S.get("turn_deg", 380.0))), max(1, int(S.get("spots", 3)))
        why = "no start tag seen"
        yield from self._hold(0.8)
        for spot in range(spots):
            t0 = self.t
            while core.safety.hold and self.t - t0 < 30.0:
                yield STOP
            if core.safety.hold:
                return "fault:start position not found, the rover is held: " + str(core.safety.hold)
            yield from self._make_room(S)
            core.start_fix = type(core.start_fix)(self.cfg["markers"], self.cfg)     # a move in between is not measured well enough to keep sightings
            yield from self._measure_tags({})
            scans, sign = [], self._shorter_side() or 1.0
            last = core.hist.pose_at(self.t)[2]
            head = lo = hi = total = 0.0
            locked, tried = False, False          # locked: two tags measured standing still; tried: this view was stopped for already
            while not locked and hi - lo < goal - math.radians(3.0) and total < 2.0 * goal:     # total: not to and fro for ever between two blocked sides
                res, went, seen2 = yield from self._turn_until_pair(sign * chunk, not tried)
                sign = math.copysign(1.0, went)
                yield from self._hold(0.4)
                if seen2:                          # two tags in one picture: stand still and take the position from here (no sliding in it)
                    tried = True
                    core.start_fix.frames.clear()
                    t1 = self.t
                    while core.start_fix.together() is None and self.t - t1 < 2.0:
                        yield STOP
                    locked = core.start_fix.together() is not None
                elif not core.start_fix.pair_in_view(self.t):
                    tried = False
                now = core.hist.pose_at(self.t)[2]
                total += abs(wrap(now - last))
                head, last = head + wrap(now - last), now
                lo, hi = min(lo, head), max(hi, head)
                sc = getattr(core, "last_scan", None)
                if sc is not None and len(sc.xy):
                    scans.append((core.hist.pose_at(sc.t), sc.xy.copy()))
                n0 = {k: len(v) for k, v in core.start_fix.seen.items()}
                yield from self._measure_tags(n0)
                if res != "ok":
                    self._note(f"finding the start: turn stopped ({res}) after {math.degrees(hi - lo):.0f} of {math.degrees(goal):.0f} deg")
                    break
            odo = core.hist.pose_at(self.t)
            ok, why = core.take_start_fix(self.t)
            self._note(why, "INFO" if ok else "WARN")
            if ok:
                self._note(f"start area mapped from {core.replay_scans(scans, odo)} scans", "INFO")
                yield from self._hold(0.3)
                yield from self._leave_start(S)
                return "resume"
            if len(core.start_fix.good()) >= max(2, core.start_fix.c["min_tags"]):     # enough tags, and they contradict the arena file: no other spot
                return "fault:start position not found: " + why                        # helps, and driving on would be a guess
            if spot + 1 < spots:
                yield from self._move_to_open(S)
                yield from self._hold(0.5)
        return "fault:start position not found after " + f"{spots} spots: {why}"

    def _m_find_again(self):
        """find_start, from one spot after another until the run time is over. It ends in a fault only when the rover can neither turn nor go anywhere."""
        core, zone, stuck, self._free = self.core, self.mission.zone, 0, []
        while True:
            a0, turned = core.hist.pose_at(self.t), 0.0
            gen, sent, last = self._m_find_start(), None, a0[2]
            while True:
                try:
                    cmd = gen.send(sent)
                except StopIteration as e:
                    res = e.value
                    break
                sent = yield cmd
                yaw = core.hist.pose_at(self.t)[2]
                turned, last = turned + abs(wrap(yaw - last)), yaw
            if not res.startswith("fault") or zone.time_left(self.t) <= 0.0:
                return res
            self._note(f"{res[6:]}: looking on from another spot", "WARN")
            if not core.safety.hold:
                if self._scan_xy() is not None:
                    yield from self._move_to_open(zone.c.get("start_survey") or {})
                else:                                                             # no LiDAR: where the depth camera saw the most free floor
                    yield from self._to_open_floor(self._free)
                yield from self._hold(0.5)
            b = core.hist.pose_at(self.t)
            stuck = 0 if math.dist(a0[:2], b[:2]) > 0.1 or turned > math.radians(90.0) else stuck + 1
            if stuck >= 3:
                return res
            core.start_fix = type(core.start_fix)(self.cfg["markers"], self.cfg)

    def _m_find_start(self):
        S = self.mission.zone.c.get("start_survey") if getattr(self.mission, "zone", None) is not None else None
        if S:
            return (yield from self._m_survey_start(S))
        core, chunk = self.core, math.radians(float(self._a("turn_chunk_deg")))
        yield from self._hold(0.8)
        yield from self._measure_tags({})
        for r in range(max(1, int(self._a("rescan_rounds")))):
            done, sign, flipped, t0, free = 0.0, self._shorter_side() or 1.0, False, self.t, []
            self._free = free
            aimed = len(core.start_fix.good()) > 0
            while core.safety.hold and self.t - t0 < 30.0:     # held (depth camera covered, link lost ...): it cannot turn, so nothing can be concluded
                yield STOP
            if core.safety.hold:
                return "fault:start position not found, the rover is held: " + str(core.safety.hold)
            while done < 2.0 * math.pi + chunk and not core.start_fix.ready():
                res, went = yield from self._turn_or_other_way(sign * chunk)
                if went * sign < 0:
                    sign = -sign
                    done, flipped = (0.0, True) if not flipped else (done, True)
                if core.safety.hold:
                    break
                if res != "ok":
                    self._note(f"finding the start: turn stopped ({res})")
                    break
                done += chunk
                n0 = {k: len(v) for k, v in core.start_fix.seen.items()}
                yield from self._hold(0.4)
                free.append((core.hist.pose_at(self.t)[2], self._free_ahead()))
                yield from self._measure_tags(n0)
                if not aimed and core.start_fix.good() and not core.start_fix.ready():
                    aimed, side = True, self._shorter_side()   # the first tag tells where the others are: once, a full turn that way is still allowed
                    if side is not None and side != sign:
                        sign, done = side, 0.0
            if core.safety.hold and not core.start_fix.ready():
                continue
            ok, msg = core.take_start_fix(self.t)
            self._note(msg, "INFO" if ok else "WARN")
            if ok:
                yield from self._hold(0.3)
                return "resume"
            if core.start_fix.good():                          # tags seen, but they contradict the arena file: driving on would be a guess
                return "fault:start position not found: " + msg
            if self.mission.zone.c["search_drive"]:                   # else: no driving before the position is known, look around once more from here
                yield from self._to_open_floor(free)
        return "fault:start position not found: no start tag seen. Put the rover where it sees a tag, or check the tag numbers in the arena file"

    def _m_first_look(self, bearing):
        yield STOP
        chunk = math.radians(float(self._a("turn_chunk_deg")))
        left = bearing
        while abs(left) > math.radians(12.0) and not self.c.obs:
            step = math.copysign(min(abs(left), chunk), left)
            res = yield from self._turn_by(step)
            if res != "ok":
                self._note(f"first look at a tag stopped ({res}): going on with the heading as set")
                return "resume"
            left -= step
        t0, n = self.t, 0
        while self.t - t0 < 2.5 and n < 10:                    # ten frames of a tag, or none in 2.5 s
            n += bool(self.c.obs)
            yield STOP
        self._note("first look: " + (f"heading corrected by tag {self.c.obs[0].id}" if self.c.obs else "no tag seen where one should be"), "INFO")
        return "resume"

    def _m_tag_look(self, why):
        """Stand, turn to the heading with the most tags in the picture, wait for good pictures; the corrected position gives a better heading, so again.
        Not enough tags there: a bit to either side. Bounded by tag_look.time_max_s and the turning budget of the spot."""
        core, L = self.core, self.mission.zone.look
        c, t0 = L.c, self.t
        p0, std0, got = core.tag_shift.copy(), self.mission.zone.pose_std(), []
        yield from self._hold(float(self._a("turn_settle_s")))
        for n, off in enumerate((0.0, 0.0, 25.0, -25.0)):
            q = L.aim(float(core.ekf.x[0]), float(core.ekf.x[1]), core.cam)
            if q is None:
                break
            left, res = wrap(q[0] + math.radians(off) - float(core.ekf.x[2])), "ok"
            if n == 1 and abs(left) <= math.radians(5.0):
                continue                                       # the position did not change: the same view again
            chunk = math.radians(float(self._a("turn_chunk_deg")))
            while abs(left) > math.radians(5.0) and res == "ok" and self.t - t0 < float(c["time_max_s"]):
                step = math.copysign(min(abs(left), chunk), left)
                if self.nav.guard.left() < abs(step) + math.radians(10.0):
                    res = "the turning budget of this spot is used up"
                    break
                res = yield from self._turn_by(step)
                left -= step
            yield STOP
            t1 = self.t
            while self.t - t1 < float(c["look_s"]) and self.t - t0 < float(c["time_max_s"]) + float(c["look_s"]):
                got = L.good_pictures(core, t1)
                if len(got) >= int(c["pictures"]) and got[-1] - got[0] > 0.3:
                    break
                yield STOP
            if len(got) >= int(c["pictures"]) or res != "ok" or self.t - t0 >= float(c["time_max_s"]):
                break
        ok = len(got) >= int(c["pictures"])
        moved = math.dist(core.tag_shift, p0)                      # by the tags alone: turning on the spot slides the rover, that is real motion
        L.fails = 0 if ok else L.fails + 1
        L.wait = float(c["retry_m"]) * L.fails
        if ok:
            L.way = L.turn = 0.0
        L.log.append(dict(t=round(self.t, 1), why=why, ok=ok, s=round(self.t - t0, 1), pictures=len(got), moved_m=round(moved, 3)))
        self._note("tag look: " + (f"{len(got)} pictures with {L.need} or more tags, position corrected by {moved:.2f} m (+-{std0:.2f} -> +-{self.mission.zone.pose_std():.2f} m)"
                                     if ok else f"not enough tags seen, going on with the position as it is (corrected by {moved:.2f} m meanwhile)") + f", {self.t - t0:.0f} s", "INFO" if ok else "WARN")
        return "resume"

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
        # each repeat backs out farther: a rover wedged inside the pivot-veto radius of an obstacle needs more than the first 0.4 m
        yield from self._back(min(float(self._a("backoff_m")) * n, float(self._a("backoff_max_m"))))
        yield from self._hold(0.5)
        if n >= int(self._a("clear_map_after_n")):
            # repeated no-path: the learned map near the rover may hold phantoms written while the pose was wrong; forget it
            if self.core is not None:
                r = float(self._a("clear_map_radius_m"))
                removed, cells = self.core.clear_local_memory(r)
                self._note(f"no path: forgot the learned map within {r:.1f} m ({removed} obstacles, {cells} cells)")
            if self._looks_left():
                yield from self._look_around()
        elif n == 1 and self._looks_left():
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
        if self.mission.zone.active and self.mission.zone.pose_std() < 0.3:
            self._note(f"look around: not needed, the position is known to +-{self.mission.zone.pose_std():.2f} m")      # a lap costs 40 s
            return False
        m = getattr(self.core, "motion", None)
        tilt = math.degrees(max(abs(float(m.roll)), abs(float(m.pitch)))) if m is not None and m.valid else 0.0
        if tilt > float(self.cfg["autonomy"].get("look_around_max_tilt_deg", 6.0)):        # a spin on a side slope slid the rover 0.6 m to a wall (easy, 2026-12-24)
            self._note(f"look around: not here, the rover stands {tilt:.0f} deg inclined and would slide")
            return False
        yield from self._hold(float(self._a("turn_settle_s")))
        total = math.radians(float(self._a("look_around_deg")))
        chunk = math.radians(float(self._a("turn_chunk_deg")))
        done, side, flipped = 0.0, 1.0, False
        self._note(f"look around: spinning up to {math.degrees(total):.0f} deg to find a marker and correct the pose")
        while done < total:
            if self.c.obs:
                self._note(f"look around: tag {self.c.obs[0].id} seen after {math.degrees(done):.0f} deg: pose corrected")
                return True
            res, went = yield from self._turn_or_other_way(side * min(chunk, total - done))
            yield from self._hold(0.3)
            if res != "ok" or (went * side < 0 and flipped):     # refused on both sides: the free arc in between was looked at
                self._note(f"look around stopped after {math.degrees(done):.0f} deg ({'no room to turn' if res in ('ok', 'blocked') else res})")
                return False
            if went * side < 0:
                side, flipped, done = -side, True, 0.0           # it first turns back over what it has seen: a full lap from here
            done += chunk
        if self.c.obs:
            return True
        self._note("look around: no marker seen in a full lap")
        return False

    def _m_doubt(self):
        """Turn on the spot, stopping after each step to look, until the tags have corrected the position (core._with_carried) or a full turn is done.
        Turns only: no arc, no drive (the position is doubted), and the safety supervisor and the spot's spin cap decide."""
        chunk = math.radians(float(self._a("turn_chunk_deg")))
        total = math.radians(float(self._a("look_around_deg")))
        fixes, done, side, flipped = self.core.ekf.reinits, 0.0, 1.0, False
        yield from self._hold(float(self._a("turn_settle_s")))
        while done < total and self.nav.guard.left() >= chunk and not self.nav.guard.exceeded:
            res = yield from self._turn_by(side * chunk)
            yield from self._hold(float(self._a("turn_settle_s")))
            if self.core.ekf.reinits != fixes:
                self._note("doubt: a second tag corrected the position")
                break
            if res == "blocked" and not flipped:
                side, flipped, done = -side, True, 0.0
                continue
            if res != "ok":
                self._note(f"doubt: turn stopped ({res}, {self._stop_source()})")
                break
            done += chunk
        if self.nav.kind == "tag" and isinstance(self.nav.target, int):
            self.nav.begin(self.nav.target, self.nav.offset)
            self.nav_begun = True
        return "resume"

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
        """Entries into AVOID / ESCAPE (one family: ESCAPE -> AVOID is not a new entry) at (nearly) the same spot, autonomy.stuck_backoffs
        times within autonomy.stuck_window_s -> kind 'stuck'."""
        ms, nav = self.mission, self.nav
        now = nav.mode in (nv.AVOID, nv.ESCAPE) and ms.state == ms.GOTO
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

    # ------------------------------------------------------------------ dither: forward / back on one spot, no task
    def _dither_reset(self):
        self._dz = []                     # (t, x, y) samples inside the window
        self._dflips = []                 # times of commanded-v sign flips inside the window
        self._dsign = 0                   # sign of the last significant commanded v
        self._wsign = 0                   # sign of the last significant commanded w while nearly stopped

    def lost_sample(self, t, pos_std, tag_age_s):
        """Called by the core every control cycle. Lost = pose std above autonomy.lost_std_m for autonomy.lost_hold_s while the mission
        drives (GOTO) and no tag was seen within that time. Engages the 'lost' recovery = the rescan (spin on the spot until a tag is
        seen; the tag fix then relocalises the pose)."""
        ms = self.mission
        busy = self.enabled and self.core is not None and ms.running and ms.state == ms.GOTO
        zone = getattr(ms, "zone", None)
        if busy and zone is not None and zone.owns_lost_pose():     # no tag can be seen here: spinning only wastes time (zone_run.py)
            busy = False
        if not busy or pos_std <= float(self._a("lost_std_m")):
            self._lost_since = None
            return
        if self._lost_since is None:
            self._lost_since = t
        hold = float(self._a("lost_hold_s"))
        if t - self._lost_since < hold or t < self._lost_quiet_t or tag_age_s < hold:
            return
        self._lost_quiet_t = t + float(self._a("lost_cooldown_s"))
        self._lost_since = None
        self.engage("lost", f"pose std {pos_std:.2f} m for {hold:g} s with no tag in view", t)

    def doubt_sample(self, t, held_age_s, limit):
        """Called by the core every control cycle. Held with a doubted position: the tags in view put the rover elsewhere (not believed: one far tag)
        and the safety check stops it for autonomy.doubt_hold_s (walls placed from that very position). Turns on the spot for a second tag."""
        ms = self.mission
        if not (ms.running and ms.state == ms.GOTO) or held_age_s > 1.0 or limit not in ("obstacle ahead", "pivot blocked"):
            self._doubt_since = None
            return
        if self._doubt_since is None:
            self._doubt_since = t
        hold = float(self._a("doubt_hold_s"))
        if t - self._doubt_since >= hold and self.counts.get("doubt", 0) < int(self._a("doubt_retries")):
            self._doubt_since = None
            self.engage("doubt", f"held for {hold:g} s ({limit}) while a tag puts the rover elsewhere", t)

    def expire_keepouts(self, t):
        """Forget tilt keep-out discs older than autonomy.tilt_keepout_ttl_s (0 = never). Called every control cycle."""
        ttl = float(self.cfg["autonomy"].get("tilt_keepout_ttl_s", 0.0) or 0.0)
        obs = getattr(self.core, "obstacles", None)
        if ttl <= 0 or obs is None:
            return
        old = [it for it in obs.items if it.get("src") == "tilt" and t - it.get("tilt_t", t) > ttl]
        if not old:
            return
        obs.items[:] = [it for it in obs.items if not any(it is o for o in old)]
        if getattr(self.core, "grid", None) is not None:
            self.core._refresh_blind()
        self._note(f"forgot {len(old)} tilt keep-out(s) older than {ttl:g} s", "INFO")

    def dither_sample(self, t, v, w=0.0):
        """Called by the core every control cycle with the navigator's commanded v, w (before safety). Dithering = at least
        autonomy.dither_flips sign flips within dither_window_s, while the net displacement over that window stays below dither_radius_m.
        A flip is a sign change of v (|v| >= dither_min_v) or, while nearly stopped, of w (|w| >= dither_min_w: a pivot see-saw).
        Only while the mission is in GOTO and the step is not excavate / dump / pause."""
        self.expire_keepouts(t)
        ms = self.mission
        busy = (self.enabled and self.core is not None and ms.running and ms.state == ms.GOTO
                and ms.plan[ms.idx]["kind"] not in DITHER_NO_TASK)
        lad = getattr(getattr(self.core, "ext", None), "lad", None)
        if not busy or (lad is not None and lad.active):         # backing out and driving on again is the ladder's work, not dithering
            self._dither_reset()
            return
        v_min = float(self._a("dither_min_v"))
        if abs(v) >= v_min:
            s = 1 if v > 0 else -1
            if self._dsign and s != self._dsign:
                self._dflips.append(t)
            self._dsign = s
        elif abs(w) >= float(self.cfg["autonomy"].get("dither_min_w", math.inf)):
            s = 1 if w > 0 else -1
            if self._wsign and s != self._wsign:
                self._dflips.append(t)
            self._wsign = s
        x, y = float(self.core.ekf.x[0]), float(self.core.ekf.x[1])
        self._dz.append((t, x, y))
        cut = t - float(self._a("dither_window_s"))
        self._dz = [q for q in self._dz if q[0] >= cut]
        self._dflips = [q for q in self._dflips if q >= cut]
        if len(self._dflips) < int(self._a("dither_flips")) or t < self._dither_quiet_t:
            return
        net = math.hypot(self._dz[-1][1] - self._dz[0][1], self._dz[-1][2] - self._dz[0][2])
        if net >= float(self._a("dither_radius_m")):
            return
        why = f"{len(self._dflips)} forward/back or left/right flips of the command, net {net:.2f} m in {float(self._a('dither_window_s')):g} s"
        self._dither_quiet_t = t + float(self._a("dither_cooldown_s"))
        self._dither_reset()
        self.engage("dither", why, t)

    def _drive_clear(self):
        """Drive forward dither_clear_m at dither_clear_speed_mps (the safety supervisor still decides; time-out as in _back)."""
        v = float(self._a("dither_clear_speed_mps"))
        dist = float(self._a("dither_clear_m"))
        done, t0 = 0.0, self.t
        while done < dist and self.t - t0 < dist / v * 3.0 + 2.0:
            yield (v, 0.0, None, False, "recovery: clear the spot")
            done += self.c.ds
        return done >= 0.5 * dist

    def _m_dither(self, n):
        """Rung 1 / 2: stop, turn +dither_turn_deg / -dither_turn_deg to a new heading, drive a short clear distance on it.
        Rung 3: look around (the same generator as the stuck ladder)."""
        yield from self._hold(float(self._a("dither_hold_s")))
        if n >= 3:
            yield from self._m_look_around()
            return "resume"
        sign = 1.0 if n == 1 else -1.0
        res = yield from self._turn_chunks(sign * math.radians(float(self._a("dither_turn_deg"))))
        if res == "blocked":
            res = yield from self._turn_chunks(-sign * math.radians(float(self._a("dither_turn_deg"))))
        if res is not True:
            self._note(f"dither: new-heading turn stopped ({res})")
            return "escalate"
        yield from self._drive_clear()
        yield from self._hold(0.3)
        return "resume"

    # ------------------------------------------------------------------ jam: wheels turn, the depth pictures say the rover stands still (jam.py)
    def _jam_cfg(self, key, default):
        return (self.cfg.get("jam") or {}).get(key, default)

    def _known_points(self):
        """Everything the rover knows to stand around it, robot frame (N, 2): remembered rocks plus what the safety supervisor looks at now."""
        core, parts = self.core, []
        pose = core.ekf.x[:3]
        rm = getattr(core, "rockmap", None)
        if rm is not None:
            try:
                parts.append(np.asarray(rm.points(pose), float).reshape(-1, 2))
            except Exception as e:                                # a faulty rock map must not stop the retreat check, only make it blind: refuse
                self._note(f"jam: rock map unreadable ({e}): not retreating")
                return None
        try:
            parts.append(np.asarray(core.safety._points(self.t), float).reshape(-1, 2))
        except Exception:
            pass
        return np.vstack(parts) if parts else np.zeros((0, 2))

    def _jam_retreat_radius(self, dist):
        """Turn radius for a reverse of `dist` m back along the driven track, or None (not covered / a rock there / no memory of the track)."""
        driven = getattr(self.core, "driven", None)
        if driven is None:
            return None
        rocks = self._known_points()
        if rocks is None:
            return None
        return driven.retreat(self.core.ekf.x[:3], dist, rocks)

    def _jam_retreat(self, dist):
        """Reverse `dist` m along the driven track at jam.retreat_mps. Returns the distance really commanded and not vetoed (m)."""
        radius = self._jam_retreat_radius(dist)
        if radius is None:
            self._note(f"jam: not backing {dist:.2f} m: the ground behind is not (all) ground the body has driven over, or a known rock is there")
            return 0.0
        v = float(self._jam_cfg("retreat_mps", 0.1))
        w = 0.0 if math.isinf(radius) else -v / radius
        done, t0 = 0.0, self.t
        while done < dist and self.t - t0 < dist / v * 3.0 + 2.0:
            yield (-v, w, None, False, "recovery: jam retreat")
            if self.core.safety.info.get("limit") in ("obstacle behind", "reverse limit", "no rear coverage"):
                break
            done += -self.c.ds
        return done

    def _rock_side(self):
        """+1 when the nearest known thing in front is on the left (so turn right = -1), -1 on the right, 0 unknown."""
        pts = self._known_points()
        if pts is None or not len(pts):
            return 0
        ahead = pts[(pts[:, 0] > 0.0) & (np.hypot(pts[:, 0], pts[:, 1]) < 1.0)]
        if not len(ahead):
            return 0
        near = ahead[int(np.argmin(np.hypot(ahead[:, 0], ahead[:, 1])))]
        return 1 if near[1] > 0.02 else -1 if near[1] < -0.02 else 0

    def _jam_turn(self):
        """Turn jam.turn_deg away from the rock; refused -> the other way. True when one of them was done (guarded, the supervisor decides)."""
        goal = math.radians(float(self._jam_cfg("turn_deg", 40.0)))
        side = self._rock_side()
        away = -side if side else (-1.0 if self._goal_bearing() >= 0 else 1.0)
        for sign in (away, -away):
            res = yield from self._turn_by(sign * goal)
            yield from self._hold(0.3)
            if res == "ok":
                return True
            self._note(f"jam: turn to the {'left' if sign > 0 else 'right'} ended with {res}")
        return False

    def _jam_rung(self, rung):
        """One rung of the ladder; True when the rover is off the rock (checked with the depth pictures, not with the wheels)."""
        core = self.core
        retreat_m = float(self._jam_cfg("retreat_m", 0.35))
        if rung in (1, 3):
            dist = retreat_m if rung == 1 else 0.5 * retreat_m
            jam = getattr(core, "jam", None)
            if jam is not None:
                jam.mark()
            done = yield from self._jam_retreat(dist)
            yield from self._hold(float(self.cfg["jam"].get("settle_s", 0.6)))
            if rung == 1:
                moved = jam.displacement() if jam is not None else None
                need = float(self._jam_cfg("moved_m", 0.12))
                if moved is None:
                    self._note(f"jam: rung 1: the depth pictures cannot tell if it moved; commanded back {done:.2f} m")
                    return done >= 0.7 * dist
                self._note(f"jam: rung 1: backed {done:.2f} m, depth pictures say {moved:+.2f} m")
                return moved <= -need
        ok = yield from self._jam_turn()
        self._note(f"jam: rung {rung}: turn away " + ("done" if ok else "refused both ways"))
        return ok

    def _m_jam(self, n):
        """The ladder (module text). Starts at rung min(n, 3) (a second jam at the same step does not repeat what did not work), then repeats
        from rung 1 at most jam.max_laps times: it never drives forward instead and never skips the target. After it, 'escalate' (a new
        engage: the run-wide budget decides in the end)."""
        yield from self._hold(0.5)
        core = self.core
        if getattr(core, "jam", None) is not None:
            core.jam.reset()
        laps = int(self._jam_cfg("max_laps", 2))
        for lap in range(laps):
            for rung in range(min(n, 3) if lap == 0 else 1, 4):
                self._note(f"jam: rung {rung}" + (f" (lap {lap + 1}/{laps})" if lap else ""), "INFO")
                freed = yield from self._jam_rung(rung)
                if freed:
                    self._note(f"jam: free after rung {rung}", "INFO")
                    if getattr(core, "jam", None) is not None:
                        core.jam.reset()
                    return "resume"
            self._note("jam: no rung freed it: starting the ladder again", "WARN")
        return "escalate"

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

    def _rescan_lap(self):
        """One lap in place (<= rescan_deg, guarded chunks, spin cap respected). 'tag' when a tag came into view, 'none', or 'escalate'."""
        laps = math.radians(float(self._a("rescan_deg")))
        done, chunk, flipped = 0.0, math.radians(float(self._a("turn_chunk_deg"))), False
        while done < laps:
            if self.c.obs:
                return "tag"
            res, went = yield from self._turn_or_other_way(chunk)
            if went * chunk < 0 and not flipped:
                flipped, done = True, 0.0                        # back over what it has seen: a full lap from here
            chunk = went
            yield from self._hold(0.4)
            if res != "ok":
                return "escalate"
            done += abs(chunk)
        return "tag" if self.c.obs else "none"

    def _marker_bearing(self):
        """Robot-frame bearing (rad) to the nearest marker stand-off by the current pose estimate (where a tag can be seen from), or None."""
        from .mission import target_xy                         # local import: mission imports this module
        markers = self.cfg.get("markers") or {}
        if self.core is None or not markers:
            return None
        x, y, yaw = (float(v) for v in self.core.ekf.x[:3])
        best = None
        for tid in markers:
            p = target_xy(self.cfg, tid)
            if p is not None:
                d = math.hypot(p[0] - x, p[1] - y)
                if best is None or d < best[0]:
                    best = (d, p)
        if best is None:
            return None
        return wrap(math.atan2(best[1][1] - y, best[1][0] - x) - yaw)

    def _m_rescan(self):
        """Pose / target lost (owner directive: spin around and explore until a marker is found, then localise from it):
        up to autonomy.rescan_rounds laps; between laps with no tag, turn toward the nearest marker stand-off and drive FORWARD
        autonomy.rescan_explore_m (never reverse; the safety supervisor still decides). A tag in view ends it: the core's tag fix relocalises."""
        yield from self._hold(1.0)
        rounds = max(1, int(self._a("rescan_rounds")))
        for r in range(rounds):
            res = yield from self._rescan_lap()
            if res == "tag":
                self._note(f"tag {self.c.obs[0].id} in view again: resuming")
                return "resume"
            if res == "escalate":
                return "escalate"
            if r == rounds - 1:
                break
            b = self._marker_bearing()
            if b is not None and abs(b) > math.radians(3.0):
                turned = yield from self._turn_chunks(b)
                if turned is not True:
                    self._note(f"rescan: turn toward the markers stopped ({turned})")
                    return "escalate"
            if self.c.obs:
                self._note(f"tag {self.c.obs[0].id} in view: resuming")
                return "resume"
            dist = float(self._a("rescan_explore_m"))
            self._note(f"rescan: no marker in lap {r + 1}/{rounds}; exploring {dist:.1f} m forward toward the markers")
            yield from self._drive_forward(dist, "explore toward the markers", stop_on_tag=True)
            yield from self._hold(0.4)
        self._note(f"rescan: no marker after {rounds} laps; resuming on the current pose")
        return "resume"

    def _m_exception(self):
        """Stand still until the core has run for a while without raising, then go on."""
        while self.t - self._exc_t < float(self.cfg["autonomy"].get("exception_clear_s", 2.0)):
            yield STOP
        self._note("the core runs again: resuming")
        return "resume"

    def _m_exception_then(self, kind, why, gen):
        """The exception hold on top of a running manoeuvre: stand still, then that manoeuvre goes on."""
        yield from self._m_exception()
        self.kind, self.why, self._paused = kind, why, ""
        return (yield from gen)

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
            if self.t - t0 > float(self._a("wait_max_s")):    # a FAULT would end the one attempt for a part that may still come back: stand and wait
                self._note(f"{wd.text()}: still waiting, standing still", "ERROR")
                t0 = self.t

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
            mz = self.cfg["mission"].get("zones") or {}
            if n == "imu" and mz.get("enabled", False) and mz.get("need_heading", True):
                # no tags at the far side: without a heading the rover ended 3-4 m off (tools/sensor_tamper.py). The same rule as at Start.
                self._note("IMU gone: a zone mission cannot steer without it, standing still until it answers (mission.zones.need_heading)", "ERROR", sensor=n)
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
            if not self._link_down:
                self._link_down_t = t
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
            down_s = (self._link_up_t - self._link_down_t) if self._link_down_t is not None else math.inf
            if ms.running and down_s < float(self._a("link_blip_s")):
                self._note(f"motor link blip of {down_s:.1f} s (a stalled stream, not a serial drop): not counted", "INFO")
            elif ms.running:
                self.link_resumes += 1
                if self.link_resumes > int(self._a("max_link_resumes")) and self._renew_budget("motor link lost again and again"):
                    self.link_resumes = 0
                elif self.link_resumes > int(self._a("max_link_resumes")):
                    ms.fault(f"motor link lost {self.link_resumes} times (autonomy.max_link_resumes {self._a('max_link_resumes')})", t)
                else:
                    self._note(f"motor link stable again: resumed ({self.link_resumes}/{self._a('max_link_resumes')})", "INFO")
        if tilt_now:
            self._tilt_seen, self._tilt_t = True, None
            if self._tilt_on_t is None:
                self._tilt_on_t = t
            stuck_s = float(self._a("tilt_stuck_s"))
            zone = getattr(ms, "zone", None)
            digging = zone is not None and zone.spot_dig and ms.mech_on and ms.state in ("EXC_ARM_DOWN", "EXC_ARM_UP")   # arm in the sand: stay held
            if stuck_s > 0 and t - self._tilt_on_t >= stuck_s and ms.running and not digging:
                if not (self.active and self.kind == "tilt"):
                    self.engage("tilt", f"tilt held {t - self._tilt_on_t:.0f} s: backing down the slope", t)
                if self.active and self.kind == "tilt":
                    self.tilt_escape = True                        # the core lets a REVERSE command through (never forward)
                    return ""
            self.tilt_escape = False
            return "tilt too large"
        self._tilt_on_t = None
        self.tilt_escape = False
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

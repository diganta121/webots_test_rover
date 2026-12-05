"""Excavation state machine: stow -> approach -> penetrate -> drag -> curl -> lift -> stow, and dump. Steps; never blocks.

    ex = Excavator(cfg)               # cfg = whole robot config; mode = cfg["autonomy"]["mode"], competition (default) | debug
    ex.start("dig")                   # or "dump" | "stow"
    out = ex.step(t, feedback)        # every control tick; out.servo_deg = what to command (None = nothing), out.done, out.ok

The plan is a list of segments (joint-space moves and Cartesian straight lines, solved by autonomy/arm/kinematics.py at the start of
the task). The commanded point advances along the segment at the segment's speed, but only while the arm follows it (feedback angles
within dig.tracking_tol_deg); a joint that does not follow for dig.stall_timeout_s is a stall.

Overload / stall / brown-out / lost current sensor (autonomy/arm/current.py) while a segment runs:
  competition  hold, wait for the current to settle, back off along the path, then replan the scoop SHALLOWER (arm.overload.depth_factor)
               and SLOWER (speed_factor) from where the arm is, up to max_retries; after that the scoop is skipped (stowed, ok=False,
               done=True: the mission goes on). A lost current sensor is not an overload: the arm slows down and continues, the firmware's
               own current limit still protects it. An unreachable dig point is pulled in by reach_step_m until it is reachable.
  debug        hold and report: done=True, ok=False, fault = the reason.
Every decision is appended to ex.log (drain_log()) with why.
"""
import math
from dataclasses import dataclass, field
from typing import List, Optional

import numpy as np

from .current import CurrentMonitor, OverloadEvent
from .kinematics import ArmChain

IDLE, PLAN, MOVE, WAIT, BACK, DONE, FAULT = "IDLE", "PLAN", "MOVE", "WAIT", "BACK", "DONE", "FAULT"


@dataclass
class Segment:
    name: str
    qs: list                         # chain servo-angle vectors along the path
    cum: list                        # cumulative path length at each q (units: deg for joint moves, m for lines)
    speed: float                     # units per second
    unit: str = "deg"
    hold_s: float = 0.0              # after the end: hold this long (dump)
    scoop: bool = False              # the bucket is in the sand (info only)

    @property
    def length(self):
        return self.cum[-1]

    def at(self, s):
        s = min(max(s, 0.0), self.length)
        if self.length <= 1e-12:
            return list(self.qs[-1])
        i = int(np.searchsorted(self.cum, s, side="right")) - 1
        i = min(max(i, 0), len(self.qs) - 2)
        a, b = self.cum[i], self.cum[i + 1]
        f = 0.0 if b <= a else (s - a) / (b - a)
        return [x + (y - x) * f for x, y in zip(self.qs[i], self.qs[i + 1])]


@dataclass
class ArmOut:
    servo_deg: Optional[list] = None    # all servos (chain + aux), None = no command this tick
    speed_dps: float = 0.0
    state: str = IDLE
    task: str = ""
    segment: str = ""
    done: bool = False
    ok: bool = True
    fault: str = ""
    info: dict = field(default_factory=dict)


class Excavator:
    def __init__(self, cfg, chain=None):
        self.cfg = cfg
        a = cfg["arm"]
        self.a = a
        self.chain = chain or ArmChain.from_cfg(cfg)
        self.mon = CurrentMonitor(a["current"])
        self.n_servos = 1 + max([j.channel for j in self.chain.joints] + [int(v.get("channel", 0)) for v in a.get("aux_servos", {}).values()])
        self.state = IDLE
        self.task = ""
        self.segs: List[Segment] = []
        self.si = 0
        self.s = 0.0
        self.cmd = self.chain.home_servo()
        self.t_prev = None
        self.t_state = 0.0
        self.t_start = 0.0
        self.quiet_until = 0.0
        self.lag_since = None
        self.depth_scale = 1.0
        self.speed_scale = 1.0
        self.reach_dx = 0.0
        self.retries = 0
        self.blind = False
        self.events = []
        self.result = None
        self._log = []
        self.n_overloads = 0
        self.detect = True
        self.skipped = False
        self.fail_why = ""
        self._hold_t0 = None

    # ----------------------------------------------------------------- helpers
    @property
    def mode(self):
        return str((self.cfg.get("autonomy") or {}).get("mode", "competition"))

    @property
    def competition(self):
        return self.mode != "debug"

    def _say(self, t, kind, msg):
        self._log.append(dict(t=t, kind=kind, msg=msg, task=self.task, state=self.state))

    def drain_log(self):
        out, self._log = self._log, []
        return out

    def busy(self):
        return self.state not in (IDLE, DONE, FAULT)

    def full(self, q):
        """Chain servo angles -> one angle per board servo (aux servos at their home)."""
        out = [90.0] * self.n_servos
        for k, v in self.a.get("aux_servos", {}).items():
            out[int(v.get("channel", 0))] = float(v.get("home_deg", 90.0))
        for j, ang in zip(self.chain.joints, q):
            out[j.channel] = float(ang)
        return out

    def _speed_dps(self):
        return float(self.a["speed"]["joint_dps"])

    # ----------------------------------------------------------------- planning
    def _joint_seg(self, name, a, b, speed, **kw):
        qs = self.chain.joint_path(a, b)
        cum = [0.0]
        for p, q in zip(qs, qs[1:]):
            cum.append(cum[-1] + max(abs(x - y) for x, y in zip(p, q)))
        return Segment(name, qs, cum, max(speed, 1e-3), "deg", **kw)

    def _line_seg(self, name, start, end, pitch, speed, **kw):
        r = self.chain.line(start, end, pitch, float(self.a["speed"]["line_step_m"]))
        if not r.ok:
            return None, r.reason
        qs = r.servo_path
        cum = [0.0]
        for p, q in zip(qs, qs[1:]):
            cum.append(cum[-1] + float(np.linalg.norm(self.chain.tip(q) - self.chain.tip(p))))
        return Segment(name, qs, cum, max(speed, 1e-4), "m", **kw), ""

    def _ik(self, p, pitch, seed):
        r = self.chain.ik(p, pitch, seed)
        return r.servo_deg if r.ok else None, r.reason

    def plan_dig(self, start):
        """-> (segments, reason). Reason non-empty = could not plan (unreachable / limits)."""
        d = self.a["dig"]
        sc, ss = self.depth_scale, self.speed_scale
        x, y = float(d["reach_x_m"]) - self.reach_dx, float(d["reach_y_m"])
        depth = float(d["depth_m"]) * sc
        pit = float(d["penetrate_pitch_deg"])
        top, why = self._ik([x, y, float(d["approach_height_m"])], pit, start)
        if top is None:
            return [], f"approach point unreachable: {why}"
        segs = [self._joint_seg("approach", start, top, float(d["joint_speed_dps"]) * ss)]
        s1, why = self._line_seg("penetrate", top, [x, y, -depth], pit, float(d["penetrate_speed_mps"]) * ss, scoop=True)
        if s1 is None:
            return [], "penetrate: " + why
        segs.append(s1)
        x2 = x - float(d["drag_m"])
        s2, why = self._line_seg("drag", s1.qs[-1], [x2, y, -depth], pit, float(d["drag_speed_mps"]) * ss, scoop=True)
        if s2 is None:
            return [], "drag: " + why
        segs.append(s2)
        w = self.chain.joints[-1]
        curled = list(s2.qs[-1])
        curled[-1] = min(max(curled[-1] + float(d["curl_deg"]) * w.sign, w.limit_lo_deg), w.limit_hi_deg)
        segs.append(self._joint_seg("curl", s2.qs[-1], curled, float(d["joint_speed_dps"]) * ss, scoop=True))
        s3, why = self._line_seg("lift", curled, [x2, y, float(d["lift_height_m"])], self.chain.tool_pitch_deg(curled), float(d["lift_speed_mps"]) * ss)
        if s3 is None:
            return [], "lift: " + why
        segs.append(s3)
        segs.append(self._joint_seg("stow", s3.qs[-1], self.chain.home_servo(), float(d["joint_speed_dps"]) * ss))
        return segs, ""

    def plan_dump(self, start):
        u = self.a["dump"]
        carry, why = self._ik([float(u["x_m"]), float(u["y_m"]), float(u["z_m"])], float(u["carry_pitch_deg"]), start)
        if carry is None:
            return [], f"dump point unreachable: {why}"
        sp = float(self.a["dig"]["joint_speed_dps"]) * self.speed_scale
        w = self.chain.joints[-1]
        tipped = list(carry)
        tipped[-1] = min(max(w.to_servo(w.to_angle(carry[-1]) + (float(u["dump_pitch_deg"]) - float(u["carry_pitch_deg"]))), w.limit_lo_deg), w.limit_hi_deg)
        return [self._joint_seg("to_bin", start, carry, sp),
                self._joint_seg("tip", carry, tipped, sp, hold_s=float(u["hold_s"])),
                self._joint_seg("untip", tipped, carry, sp),
                self._joint_seg("stow", carry, self.chain.home_servo(), sp)], ""

    def plan_stow(self, start):
        return [self._joint_seg("stow", start, self.chain.home_servo(), float(self.a["dig"]["joint_speed_dps"]) * self.speed_scale)], ""

    # ----------------------------------------------------------------- control
    def start(self, task, t=0.0, start_servo=None):
        """task: dig | dump | stow. The first step() plans it (so the actual arm angles are known)."""
        self.task = task
        self.state = PLAN
        self.t_state = self.t_start = t
        self.depth_scale = self.speed_scale = 1.0
        self.reach_dx = 0.0
        self.retries = self.n_overloads = 0
        self.result = None
        self.segs, self.si, self.s = [], 0, 0.0
        self._start_servo = list(start_servo) if start_servo is not None else None
        self.t_prev = None
        self.detect, self.skipped, self.blind, self.fail_why, self._hold_t0 = True, False, False, "", None
        self.lag_since = None
        self.mon.reset()
        self._say(t, "start", f"{task}: starting ({self.mode} mode)")

    def _finish(self, t, ok, why=""):
        self.result = dict(ok=ok, why=why, retries=self.retries, overloads=self.n_overloads, depth_scale=self.depth_scale)
        self.state = DONE if (ok or self.competition) else FAULT
        self._say(t, "done" if ok else "failed", why or "finished")

    def _replan(self, t, start):
        """Plan the task from `start`. Returns "" and goes to MOVE, or the reason it could not be planned."""
        self.segs, why = {"dig": self.plan_dig, "dump": self.plan_dump, "stow": self.plan_stow}[self.task](start)
        self.si, self.s = 0, 0.0
        if why:
            return why
        self.state, self.t_state = MOVE, t
        self.quiet_until = t + float(self.a["current"].get("inrush_s", 0.3))
        self.lag_since = None
        self.mon.reset()
        return ""

    def _actual(self, fb):
        if fb is not None and fb.servo_deg:
            return [fb.servo_deg[j.channel] for j in self.chain.joints]
        return list(self.cmd)

    def _tracking_err(self, fb):
        if fb is None or not fb.servo_deg:
            return 0.0
        return max(abs(fb.servo_deg[j.channel] - c) for j, c in zip(self.chain.joints, self.cmd))

    def _out(self):
        done = self.state in (DONE, FAULT)
        ok = True if self.result is None else bool(self.result["ok"])
        fault = "" if (ok or self.competition or self.result is None) else self.result["why"]
        seg = self.segs[self.si].name if self.segs and self.si < len(self.segs) else ""
        speed = self._speed_dps() * (self.speed_scale if self.state in (MOVE, BACK) else 1.0)
        info = dict(arm_mA=round(self.mon.arm_mA, 1), retries=self.retries, depth_scale=round(self.depth_scale, 3), s=round(self.s, 4),
                    overloads=self.n_overloads, blind=self.blind, drive_hint=self.mon.drive_hint, why=(self.result or {}).get("why", ""))
        return ArmOut(self.full(self.cmd), speed, self.state, self.task, seg, done, ok, fault, info)

    def _plan_failed(self, t, why, start):
        """Could not plan (unreachable / limit). Competition pulls the dig point in and tries again, else gives up with the arm stowed."""
        if self.task == "dig" and self.competition and self.reach_dx < 0.25:
            self.reach_dx += float(self.a["overload"]["reach_step_m"])
            self._say(t, "replan", f"{why}: pulling the dig point in to {self.reach_dx:.2f} m closer")
            w2 = self._replan(t, start)
            if w2:
                self._plan_failed(t, w2, start)
            return
        self._say(t, "unreachable", why)
        self.events.append(dict(t=t, kind="unreachable", msg=why, task=self.task, seg=""))
        self._finish(t, False, why)

    def _overload(self, t, ev, fb):
        """One detector / stall event. Competition: hold, then back off and retry shallower and slower (bounded), then skip the scoop.
        Debug: stop and report."""
        self.n_overloads += 1
        seg = self.segs[self.si].name if self.segs and self.si < len(self.segs) else ""
        self.events.append(dict(t=t, kind=ev.kind, msg=ev.msg, task=self.task, seg=seg))
        self._say(t, "overload", f"{ev.kind} during {seg}: {ev.msg}")
        if ev.kind != "stale":
            self.cmd = self._actual(fb)                                                # hold where the arm is
        if not self.competition:
            self.fail_why = f"{self.task} stopped during {seg}: {ev.msg}"
            self._finish(t, False, self.fail_why)
            return
        if ev.kind == "stale":                                                         # sensor lost: not an overload; go on, slowly
            self.blind = True
            self.speed_scale *= float(self.a["overload"]["speed_factor"])
            self._say(t, "blind", "current sensing lost: continuing slowly without overload detection (the board's own limit still applies)")
            return
        self.retries += 1
        self.state, self.t_state = WAIT, t
        if self.retries > int(self.a["overload"]["max_retries"]):
            self.skipped = True
            self.fail_why = f"{self.task} skipped after {self.retries - 1} retries: {ev.msg}"
            self._say(t, "skip", self.fail_why + "; stowing")

    def step(self, t, fb=None):
        if self.state in (IDLE, DONE, FAULT):
            return self._out()
        dt = 0.0 if self.t_prev is None else min(max(t - self.t_prev, 0.0), 0.2)
        self.t_prev = t
        if fb is not None:
            for smp in fb.cur:
                self.mon.feed(smp, smp.t or t)
        o = self.a["overload"]
        if self.state == PLAN:
            start = self._start_servo or self._actual(fb)
            self.cmd = list(start)
            why = self._replan(t, start)
            if why:
                self._plan_failed(t, why, start)
        elif self.state == WAIT:                                                       # holding while the current settles
            if t - self.t_state >= float(o["settle_s"]):
                if self.skipped:                                                       # out of retries: stow, no more detection
                    self.segs, _ = self.plan_stow(self._actual(fb))
                    self.si, self.s, self.detect = 0, 0.0, False
                    self.state, self.t_state, self.lag_since = MOVE, t, None
                else:
                    seg = self.segs[self.si]
                    back = float(o["backoff_m"]) * (1.0 if seg.unit == "m" else 100.0)   # path units: metres, or degrees for joint moves
                    self.s = max(0.0, self.s - back)
                    self.cmd = seg.at(self.s)
                    self.state, self.t_state, self.lag_since = BACK, t, None
                    self.mon.reset()
        elif self.state == BACK:                                                       # backing off: wait until the arm is there, replan shallower
            if self._tracking_err(fb) <= float(self.a["dig"]["tracking_tol_deg"]) or t - self.t_state > 2.0:
                self.depth_scale *= float(o["depth_factor"])
                self.speed_scale *= float(o["speed_factor"])
                self._say(t, "retry", f"retry {self.retries}/{o['max_retries']}: depth x{self.depth_scale:.2f}, speed x{self.speed_scale:.2f}")
                start = self._actual(fb)
                why = self._replan(t, start)
                if why:
                    self._plan_failed(t, why, start)
        elif self.state == MOVE:
            self._move(t, dt, fb)
        return self._out()

    def _events(self, t, moving, err, tol, fb):
        evs = []
        if self.detect and not self.blind and t >= self.quiet_until:
            if self.mon.n == 0:
                if t - self.t_start > float(self.a["current"]["stale_s"]) + float(self.a["current"].get("inrush_s", 0.3)):
                    evs.append(OverloadEvent("stale", 0.0, "the board sends no CUR lines"))
            else:
                evs += self.mon.update(t, moving)
        if moving and err > tol and self.lag_since is not None and t - self.lag_since > float(self.a["dig"]["stall_timeout_s"]):
            evs.append(OverloadEvent("stall", err, f"a joint lags {err:.1f} deg behind the command for {t - self.lag_since:.1f} s"))
        return evs

    def _move(self, t, dt, fb):
        seg = self.segs[self.si]
        err = self._tracking_err(fb)
        tol = float(self.a["dig"]["tracking_tol_deg"])
        moving = self.s < seg.length
        if moving and err > tol:
            if self.lag_since is None:
                self.lag_since = t
        elif err <= tol:
            self.lag_since = None
        evs = self._events(t, moving, err, tol, fb)
        if evs and not self.detect:                                                    # stowing after a skipped scoop and still stuck: stop trying
            self.cmd = self._actual(fb)
            self._finish(t, False, (self.fail_why + "; " if self.fail_why else "") + f"the arm cannot reach its stow pose: {evs[0].msg}")
            return
        if evs:
            self._overload(t, evs[0], fb)
            if self.state != MOVE:
                return
        if err <= tol:
            self.s = min(seg.length, self.s + seg.speed * dt)
        self.cmd = seg.at(self.s)
        if self.s < seg.length - 1e-9 or err > tol:
            return
        if seg.hold_s > 0.0:                                                           # e.g. the open bucket while dumping
            if self._hold_t0 is None:
                self._hold_t0 = t
            if t - self._hold_t0 < seg.hold_s:
                return
            self._hold_t0 = None
        self.si += 1
        self.s = 0.0
        self.lag_since = None
        if self.si >= len(self.segs):
            if self.skipped:
                self._finish(t, False, self.fail_why)
            else:
                self._finish(t, True, f"{self.task} complete" + (f" after {self.retries} retries" if self.retries else ""))

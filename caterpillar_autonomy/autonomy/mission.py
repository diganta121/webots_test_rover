"""Mission state machine.  Deliberately small (review item: do not build 120 states).

tour  : visit each tag in `mission.tour`, stop at its standoff, pause, next.   (default below stage 6)
cycle : per cycle  goto excavation tag -> excavate -> goto dump tag -> dump.   (default at stage 6)
Excavate = ARM_DOWN, advance, ARM_UP, retreat (retrace).  Dump = DUMP.  Mechanism steps are skipped when the
mechanism stage is off.
"""
import math

from . import navigator as nv
from .types import DriveCommand

STOPPED, GOTO, PAUSE, ARM_DOWN, ADVANCE, ARM_UP, RETREAT, SETTLE, DUMP, DONE, FAULT, MANUAL, RECOVER_ARM = (
    "STOPPED", "GOTO", "PAUSE", "EXC_ARM_DOWN", "EXC_ADVANCE", "EXC_ARM_UP", "EXC_RETREAT", "SETTLE", "DUMP",
    "DONE", "FAULT", "MANUAL", "RECOVER_ARM")


class Mission:
    def __init__(self, cfg, nav):
        self.cfg, self.nav = cfg, nav
        mc = cfg["mission"]
        self.mech_on = bool(cfg["features"]["mechanism"])
        mode = mc.get("mode", "auto")
        self.mode = ("cycle" if self.mech_on else "tour") if mode == "auto" else mode
        self.plan = self._build_plan()
        self.idx = 0
        self.state = STOPPED
        self.reason = ""
        self.running = False
        self.t_state = 0.0
        self.seq = 0
        self._mech_pending = None
        self._dist = 0.0
        self._was_manual = False
        self.cycle = 0
        self.log = lambda *a, **k: None

    # -------------------------------------------------------------- plan
    def _build_plan(self):
        mc = self.cfg["mission"]
        if self.mode == "tour":
            return [("goto", i) for i in mc["tour"]]
        r = mc["roles"]       # each role: a tag id, or "p:<task point>" (see config/arena.yaml tasks / Setup tab)
        n = mc["cycles_total"] if self.mech_on else 1
        out = []
        for _ in range(n):
            out += [("goto", r["excavation"]), ("excavate", r["excavation"]), ("goto", r["dump"]), ("dump", r["dump"])]
        return out

    # -------------------------------------------------------------- user control
    def start(self, t):
        if self.state in (STOPPED, DONE, FAULT):
            self.idx, self.cycle, self.reason = 0, 0, ""
            self.plan = self._build_plan()
            self.running = True
            self._enter_step(t)

    def stop(self):
        self.running = False
        self.state, self.reason = STOPPED, "stopped by operator"

    def retry(self, t):
        if self.state in (FAULT,) or self.nav.mode in (nv.NOT_FOUND, nv.NO_PATH):
            self.reason = ""
            self.running = True
            self.nav.retry()
            self._set(GOTO, t)

    def fault(self, why, t):
        self.state, self.reason, self.running = FAULT, why, False

    # -------------------------------------------------------------- internals
    def _set(self, state, t):
        self.state, self.t_state, self._dist = state, t, 0.0

    def _enter_step(self, t):
        if self.idx >= len(self.plan):
            if self.mode == "tour" and self.cfg["mission"]["tour_loop"]:
                self.idx = 0
            else:
                self.state, self.running = DONE, False
                return
        kind, tid = self.plan[self.idx]
        if kind == "goto":
            if isinstance(tid, str) and tid.startswith("p:"):
                task = self.cfg["tasks"].get(tid[2:])
                if task is None:
                    return self.fault(f"unknown task point {tid} (define it in the Setup tab)", t)
                if not self.cfg["features"]["ekf"]:
                    return self.fault("map-point targets need stage >= 4 (pose filter)", t)
                self.nav.begin(tid, {"distance_m": 0.0}, point=(task["x"], task["y"], task["yaw"]))
            else:
                off = self.cfg["mission"]["offsets"].get(int(tid), {"distance_m": 1.0, "lateral_m": 0.0})
                self.nav.begin(int(tid), off)
            self.log(f"mission step {self.idx + 1}/{len(self.plan)}: go to {tid}", "INFO", "mission")
            self._set(GOTO, t)
        elif kind == "excavate":
            self._set(ARM_DOWN, t)
        elif kind == "dump":
            self._set(DUMP, t)

    def _next(self, t):
        self.idx += 1
        self._enter_step(t)

    def _mech(self, action, mech, t, timeout):
        """Issue `action` once and wait for DONE. Returns (cmd_fields, finished)."""
        if self._mech_pending is None:
            if not self.mech_on:
                return {}, True
            self.seq += 1
            self._mech_pending = (self.seq, t)
            return {"mech_action": action, "mech_seq": self.seq}, False
        seq, t0 = self._mech_pending
        if mech.seq == seq and mech.result == "DONE":
            self._mech_pending = None
            return {}, True
        if mech.seq == seq and mech.result and mech.result != "DONE":
            self.fault(f"mechanism {action}: {mech.result}", t)
            self._mech_pending = None
            return {}, False
        if t - t0 > timeout:
            self.fault(f"mechanism {action}: timeout", t)
            self._mech_pending = None
        return {}, False

    # -------------------------------------------------------------- step
    def step(self, c, mech, manual, t):
        """c = navigator context. Returns a DriveCommand (before safety filtering)."""
        out = DriveCommand()
        mc = self.cfg["mission"]
        if manual:
            if self.running:
                self.state = MANUAL
                self._was_manual = True
            return out
        if self._was_manual and self.running:
            self._was_manual = False
            self._mech_pending = None
            if self.mech_on:
                self._set(RECOVER_ARM, t)
            else:
                self._enter_step(t)
        if not self.running:
            return out
        st = self.state

        if st == GOTO:
            v, w = self.nav.step(c)
            out.v, out.w, out.pwm_override, out.reason = v, w, self.nav.pwm_override, self.nav.mode
            if self.nav.mode == nv.ARRIVED:
                self._set(PAUSE if self.mode == "tour" else SETTLE, t)
            elif self.nav.mode in (nv.NOT_FOUND, nv.NO_PATH):
                self.reason = "target not found" if self.nav.mode == nv.NOT_FOUND else "no path around obstacle"
                self.running = False
                self.state = FAULT
        elif st == PAUSE:
            if t - self.t_state >= mc["tour_pause_s"]:
                self._next(t)
        elif st == SETTLE:
            if t - self.t_state >= mc["excavate"]["settle_s"]:
                self._next(t)
        elif st == RECOVER_ARM:
            f, done = self._mech("ARM_UP", mech, t, mc["excavate"]["action_timeout_s"])
            out.mech_action, out.mech_seq = f.get("mech_action"), f.get("mech_seq", 0)
            if done:
                self._enter_step(t)
        elif st == ARM_DOWN:
            f, done = self._mech("ARM_DOWN", mech, t, mc["excavate"]["action_timeout_s"])
            out.mech_action, out.mech_seq = f.get("mech_action"), f.get("mech_seq", 0)
            if done:
                self._set(ADVANCE, t)
        elif st == ADVANCE:
            self._dist += c.ds
            ex = mc["excavate"]
            if self._dist >= ex["advance_m"] or t - self.t_state > 3.0 * ex["advance_m"] / max(ex["speed_mps"], 0.02) + 2.0:
                self._set(ARM_UP, t)
            else:
                out.v, out.reason = ex["speed_mps"], "excavate advance"
        elif st == ARM_UP:
            f, done = self._mech("ARM_UP", mech, t, mc["excavate"]["action_timeout_s"])
            out.mech_action, out.mech_seq = f.get("mech_action"), f.get("mech_seq", 0)
            if done:
                self._set(RETREAT if mc["excavate"]["retreat"] else SETTLE, t)
        elif st == RETREAT:
            self._dist += -c.ds
            ex = mc["excavate"]
            if self._dist >= ex["advance_m"] or t - self.t_state > 3.0 * ex["advance_m"] / max(ex["speed_mps"], 0.02) + 2.0:
                self._set(SETTLE, t)
            else:
                out.v, out.retrace, out.reason = -ex["speed_mps"], ex["allow_retrace_reverse"], "excavate retreat"
        elif st == DUMP:
            f, done = self._mech("DUMP", mech, t, mc["dump"]["action_timeout_s"])
            out.mech_action, out.mech_seq = f.get("mech_action"), f.get("mech_seq", 0)
            if done:
                self._set(SETTLE, t)
        return out

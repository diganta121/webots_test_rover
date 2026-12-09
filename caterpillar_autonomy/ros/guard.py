"""Command rules for the ROS wrapper. Pure Python (no ROS import), time is passed in, so every rule is unit-tested.

The rules (docs/ROS_GUI_PLAN.md section 4):

* The software E-STOP **latches**. While latched every command except E-STOP is refused. Releasing it needs `clear_estop` with
  `confirm: true` AND a live link: a deliberate action. It is in addition to the physical battery-disconnect button.
* **Hands-free lock.** `attempt_start` declares an autonomy attempt. While it is active the wrapper refuses drive / start / retry
  (touching the controls zeroes the attempt, rules). `stop`, `estop` and `attempt_end` still work and END the attempt
  (the declaration is written with the reason). The attempt also ends when the mission finishes, faults or is taken over by RC.
* **Link loss.** No heartbeat for `link_timeout_s` = link lost: any GUI drive pulse is cancelled and drive commands are refused. An
  autonomy run keeps going (`stop_mission_on_link_loss: false`), because losing the GUI must not stop a legal attempt; it can
  never START motion either: start / drive need a live link.
* No pose / orientation command exists (see messages.COMMANDS).
* **Declarations** (attempt start / end, E-STOP, link lost / restored) are recorded with timestamps for the judges.

The guard decides; `wrapper_node.py` performs the returned `actions` against the App.
"""
from . import messages as M

ACT_START = "core:start"
ACT_STOP = "core:stop"
ACT_ESTOP = "core:estop"
ACT_CLEAR_ESTOP = "core:clear_estop"
ACT_RETRY = "core:retry"
ACT_DRIVE = "drive"
ACT_CANCEL_DRIVE = "cancel_drive"
ACT_RECORD = "record"

MISSION_ENDED = ("DONE", "FAULT", "STOPPED", "MANUAL")      # mission states that end a declared attempt (mission.py)


class Decision:
    """Result of `CommandGuard.evaluate`."""

    def __init__(self, accepted, reason="", actions=None):
        self.accepted = bool(accepted)
        self.reason = reason
        self.actions = list(actions or [])

    def __repr__(self):
        return f"Decision({self.accepted}, {self.reason!r}, {self.actions})"


class CommandGuard:
    def __init__(self, link_timeout_s=1.5, stop_mission_on_link_loss=False):
        self.link_timeout_s = float(link_timeout_s)
        self.stop_mission_on_link_loss = bool(stop_mission_on_link_loss)
        self.estop_latched = False
        self.attempt_active = False
        self.attempt_t0 = None
        self._attempt_seen_running = False
        self.last_hb_t = None
        self.hb_hands_free = False
        self._link_was_ok = False
        self._link_lost_before = False
        self._declarations = []
        self.history = []                     # every record (kept for the GUI's declaration view)

    # ------------------------------------------------------------------ link
    def heartbeat(self, t, hands_free=False):
        self.last_hb_t = float(t)
        self.hb_hands_free = bool(hands_free)

    def link_ok(self, t):
        return self.last_hb_t is not None and (float(t) - self.last_hb_t) <= self.link_timeout_s

    def poll(self, t, mission_state=None):
        """Call once per loop. Returns the actions to run now: link transitions and a mission that ended an attempt."""
        actions = []
        ok = self.link_ok(t)
        if self._link_was_ok and not ok:
            self._record(t, "link_lost", f"no heartbeat for {self.link_timeout_s} s")
            actions.append(ACT_CANCEL_DRIVE)
            if self.stop_mission_on_link_loss:
                actions.append(ACT_STOP)
                if self.attempt_active:
                    self._end_attempt(t, "link_lost_stop")
        elif ok and not self._link_was_ok and self.last_hb_t is not None:
            if self._link_lost_before:                    # the very first connection is not a "restore"
                self._record(t, "link_restored", "")
        if self._link_was_ok and not ok:
            self._link_lost_before = True
        self._link_was_ok = ok
        if self.attempt_active and mission_state is not None:
            if mission_state not in MISSION_ENDED:
                self._attempt_seen_running = True
            elif self._attempt_seen_running:
                self._end_attempt(t, f"mission_{str(mission_state).lower()}")
        return actions

    # ------------------------------------------------------------------ commands
    def evaluate(self, cmd, t):
        """Decide on one parsed command (messages.parse_command output). Mutates the guard state when accepted."""
        name = cmd["cmd"]
        if name == M.CMD_ESTOP:                                   # always accepted, even with the link down and during an attempt
            self.estop_latched = True
            self._record(t, "estop", "software E-STOP latched")
            if self.attempt_active:
                self._end_attempt(t, "estop")
            return Decision(True, "E-STOP latched", [ACT_ESTOP, ACT_CANCEL_DRIVE])
        if name == M.CMD_CLEAR_ESTOP:
            if not self.estop_latched:
                return Decision(False, "E-STOP is not latched")
            if not cmd.get("confirm"):
                return Decision(False, "releasing the E-STOP needs confirm: true")
            if not self.link_ok(t):
                return Decision(False, "link is down: cannot release the E-STOP")
            self.estop_latched = False
            self._record(t, "estop_released", "operator released the software E-STOP")
            return Decision(True, "E-STOP released", [ACT_CLEAR_ESTOP])
        if self.estop_latched:
            return Decision(False, "E-STOP is latched")
        if name == M.CMD_RECORD:                                  # not a control input
            return Decision(True, "", [ACT_RECORD])
        if name == M.CMD_STOP:
            if self.attempt_active:
                self._end_attempt(t, "operator_stop")
            return Decision(True, "", [ACT_STOP, ACT_CANCEL_DRIVE])
        if name == M.CMD_ATTEMPT_END:
            if not self.attempt_active:
                return Decision(False, "no attempt is declared")
            self._end_attempt(t, "operator_declared_end")
            return Decision(True, "")
        if not self.link_ok(t):
            return Decision(False, "link is down: motion commands need a live GUI link")
        if name == M.CMD_ATTEMPT_START:
            if self.attempt_active:
                return Decision(False, "an attempt is already declared")
            self.attempt_active, self.attempt_t0, self._attempt_seen_running = True, float(t), False
            self._record(t, "attempt_start", "autonomy attempt declared; controls locked")
            return Decision(True, "", [ACT_START])
        if self.attempt_active:
            return Decision(False, "hands-free lock: an autonomy attempt is declared (stop / E-STOP ends it)")
        if name == M.CMD_START:
            return Decision(True, "", [ACT_START])
        if name == M.CMD_RETRY:
            return Decision(True, "", [ACT_RETRY])
        if name == M.CMD_DRIVE:
            return Decision(True, "", [ACT_DRIVE])
        return Decision(False, f"unhandled command {name!r}")

    def abort_attempt(self, t, reason):
        """The wrapper could not carry out an accepted action (an exception): end any declared attempt and say why."""
        if self.attempt_active:
            self._end_attempt(t, reason)

    # ------------------------------------------------------------------ records
    def _end_attempt(self, t, reason):
        duration = None if self.attempt_t0 is None else round(float(t) - self.attempt_t0, 2)
        self.attempt_active, self.attempt_t0, self._attempt_seen_running = False, None, False
        self._record(t, "attempt_end", reason, duration_s=duration)

    def _record(self, t, kind, detail, **extra):
        rec = dict(t=round(float(t), 3), kind=kind, detail=detail, **extra)
        self._declarations.append(rec)
        self.history.append(rec)
        self.history = self.history[-200:]

    def drain_declarations(self):
        """Records not yet written (the wrapper appends them to the declaration log, one JSON line each)."""
        out, self._declarations = self._declarations, []
        return out

    def state(self, t):
        return dict(estop_latched=self.estop_latched, attempt_active=self.attempt_active,
                    attempt_s=None if self.attempt_t0 is None else round(float(t) - self.attempt_t0, 1),
                    link_ok=self.link_ok(t), link_age_s=None if self.last_hb_t is None else round(float(t) - self.last_hb_t, 2),
                    last=self.history[-1] if self.history else None)

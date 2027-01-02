"""Host-side protection of the REAL 4-DOF arm (ARM_FIRMWARE_NOTES.md). The hardware adapter asks it before every arm command; the
simulated arm does not use it. It never relaxes the servos (the arm would fall): a stop means HOLD once and then no more commands.

    not confirmed --confirm_home()--> free --overload / OVL / lost current data / bad angle / board restart--> stopped --clear_stop()--> free

An overload seen by the host first makes a few small steps back along the path just travelled (arm.guard.backoff_*), then stops as well:
after any stop the operator decides.

rejoin() is the one way to "free" without the operator (owner 2027-01-01: the board was reconnected during a run): fold-only. Only the home
(folded) pose is accepted, and no back-off step is made (back along the path would unfold the arm). Pure logic, no serial port: poll() returns the angles of a back-off step, the adapter sends them.
"""
import math
from collections import deque

from .current import CurrentMonitor

NOT_CONFIRMED = 'the operator has not confirmed that the arm is at home: check it, then press "Arm is at home" (Arm tab)'
ASK = '; look at the arm, then press "Clear arm stop" (Arm tab)'
NOT_ATTACHED = ("LOCKED", "RELAXED")          # board states in which the next command makes the servos jump to the board's own angle


class ArmGuard:
    def __init__(self, cfg):
        self.cfg = cfg
        self.mon = CurrentMonitor(cfg["arm"]["current"])
        self.confirmed = False                # per connection: a new program or a reconnect asks again
        self.stop_why = ""
        self.fold_only = False                # set by rejoin(): nothing but the folded pose
        self.rejoin_why = ""                  # why the last rejoin() was refused
        self.hold_due = False                # the adapter sends one HOLD
        self.awake = False                    # the servos were driven since the confirmation
        self.estop = False                    # emergency stop: no back-off motion until the next accepted command
        self.ovl = False
        self.back = None                      # back-off in progress: dict(n, t)
        self.trail = deque(maxlen=600)        # servo angles the board reported on the way here
        self.rest = deque()                   # (t, left, right, total) of the last seconds
        self.active_until = self.quiet_until = self.t_change = -math.inf
        self.last_target = None

    @property
    def g(self):
        return self.cfg["arm"]["guard"]

    @property
    def sensed(self):
        """False = no current sensors (owner 2027-01-02): home and angle limits are still checked, NOTHING sees a jam or an overload."""
        return bool(self.cfg["arm"]["current"].get("fitted", True))

    def auto_confirm(self, servo):
        """arm.guard.auto_home (owner 2027-01-02, only without current sensors): free as soon as the board reports angles, no operator click and
        no home check. The FIRST command after a board start makes the servos jump to the board's home angles: nobody may stand at the arm."""
        if self.g.get("auto_home", False) and not self.sensed and servo and not self.confirmed and not self.stop_why:
            self.confirmed, self.awake, self.fold_only, self.rejoin_why = True, False, False, ""

    # ------------------------------------------------------------ operator
    def confirm_home(self, servo, now):
        """The operator says that the arm is at home. -> "" (accepted) or why not."""
        why = self.stop_why or self._home_why(servo) or self._rest_why(now)
        if not why:
            self.confirmed, self.awake, self.fold_only = True, False, False
            self.trail.clear()
        return why

    def rejoin(self, now):
        """After a reconnect during a run, no operator: free for the folded pose only. -> "" (accepted) or why not.
        The board restarted with the link and reports its home angles wherever the arm is, so only the configuration is compared."""
        why = self.stop_why or self._home_why(list(self.g["home_deg"])) or self._rest_why(now)
        if not why:
            self.confirmed, self.awake, self.fold_only = True, False, True
            self.trail.clear()
        self.rejoin_why = why
        return why

    def clear_stop(self, now):
        """The operator has looked at the arm. -> "" (free again) or why not."""
        if self.back is not None:
            return "the arm is still backing off"
        if self.sensed and not self._fresh(now):
            return "still no current data from the board"
        lim = float(self.cfg["arm"]["current"]["overload_mA"])
        if self.mon.arm_mA > lim:
            return f"the arm still draws {self.mon.arm_mA:.0f} mA (limit {lim:.0f})"
        self.stop_why, self.ovl = "", False
        self.mon.reset()
        return ""

    def _home_why(self, servo):
        g, tol = self.g, float(self.g["home_tol_deg"])
        if not servo:
            return "the board has not reported the arm angles yet"
        for n, j in self.cfg["arm"]["joints"].items():
            ch = int(j["channel"])
            home = j["home_deg"] if j.get("home_deg") is not None else j.get("zero_deg", 0.0)
            if not abs(float(home) - g["home_deg"][ch]) <= tol:
                return (f"robot.yaml arm.joints.{n}.home_deg is {float(home):g}, the 4-DOF board starts at {g['home_deg'][ch]:g}: the "
                        "configuration describes another arm")
            if not abs(servo[ch] - g["home_deg"][ch]) <= tol:
                return (f"the board has {n} at {servo[ch]:.1f} deg, home is {g['home_deg'][ch]:g}: support the arm, switch the board off, "
                        "place the arm at home, switch it on again")
        return ""

    def _rest_why(self, now):
        s, lim = list(self.rest), float(self.g["rest_mA"])
        if not self.sensed:
            return ""
        if not self._fresh(now) or len(s) < 20 or s[-1][0] - s[0][0] < 0.8 * float(self.g["rest_s"]):
            return "not enough current readings from the board yet"
        left, right, total = (sum(x[k] for x in s) / len(s) for k in (1, 2, 3))
        for name, v in (("left", left), ("right", right), ("total", total), ("arm (total - left - right)", total - left - right)):
            if not abs(v) <= lim:
                return (f"implausible resting current: {name} {v:.0f} mA with everything standing still (allowed +-{lim:.0f}): check the "
                        "current sensors and arm.current.sensors")
        return ""

    # ------------------------------------------------------------ commands
    def block(self):
        """Why no arm command is accepted now ("" = free)."""
        return self.stop_why or ("" if self.confirmed else self.rejoin_why or NOT_CONFIRMED)

    def bad_target(self, servo, speed):
        """Why these servo angles are refused ("" = fine): never clamped, the board would do that without a word."""
        g = self.g
        if len(servo) != len(g["home_deg"]):
            return f"{len(servo)} arm angles, the board has {len(g['home_deg'])} servos"
        lo, hi = [float(x) for x in g["limit_lo_deg"]], [float(x) for x in g["limit_hi_deg"]]
        for j in self.cfg["arm"]["joints"].values():
            ch = int(j["channel"])
            lo[ch], hi[ch] = max(lo[ch], float(j["limit_lo_deg"])), min(hi[ch], float(j["limit_hi_deg"]))
        for i, a in enumerate(servo):
            if not lo[i] <= a <= hi[i]:                                      # NaN is refused too
                return f"servo {i} angle {a:g} deg is outside {lo[i]:g}..{hi[i]:g}"
        return "" if math.isfinite(speed) else f"arm speed {speed}"

    def admit(self, servo, speed, now):
        """Before every JOINTS. -> "" = send it, else why not. A bad target or missing current data stops the arm."""
        why = self.block()
        if why:
            return why
        if self.fold_only and any(abs(a - h) > 0.11 for a, h in zip(servo, self.g["home_deg"])):     # (angles are sent with 0.1 deg)
            return "the arm board was reconnected in this run: only the folded pose is sent"
        bad = self.bad_target(servo, speed)
        if bad or (self.sensed and not self._fresh(now)):
            self._stop(f"arm command refused: {bad}" if bad else "no fresh current data from the arm board")
            return self.stop_why
        self.estop = False
        if servo != self.last_target:
            if now - self.t_change > 0.5:                                    # a move starts: servo inrush is not an overload
                self.quiet_until = now + float(self.cfg["arm"]["current"].get("inrush_s", 0.3))
            self.last_target, self.t_change = list(servo), now
        self.active_until = now + 2.0
        return ""

    def halt(self):
        """Emergency stop: nothing moves any more, a back-off neither."""
        self.estop, self.back, self.active_until = True, None, -math.inf

    def board_reset(self, why):
        """The arm board restarted: its servos jump to its own home angles with the next command. Stop: the operator looks at the arm."""
        if self.confirmed:
            self.confirmed = self.awake = False
            self._stop(f"the arm board restarted ({why})")

    def _stop(self, why):
        self.stop_why, self.back, self.hold_due = why + ASK, None, True

    # ------------------------------------------------------------ every frame
    def poll(self, now, cur, servo, state, ovl):
        """Feed what the board sent since the last call. -> servo angles of a back-off step to send now, or None."""
        self.mon.c = self.cfg["arm"]["current"]                              # live thresholds
        for s in cur if self.sensed else ():
            if all(math.isfinite(v) for v in (s.left_mA, s.right_mA, s.total_mA, s.mV)):
                self.mon.feed(s, s.t)
                self.rest.append((s.t, self.mon.left, self.mon.right, self.mon.total))
        while self.rest and now - self.rest[0][0] > float(self.g["rest_s"]):
            self.rest.popleft()
        if servo and self.back is None and (not self.trail or max(abs(a - b) for a, b in zip(servo, self.trail[-1])) > 0.2):
            self.trail.append(list(servo))
        self.auto_confirm(servo)
        if self.confirmed and state in NOT_ATTACHED and self.awake:
            self.confirmed = self.awake = False
            self._stop(f"the arm board restarted or let go of the servos ({state})")
        elif self.confirmed and state and state not in NOT_ATTACHED:
            self.awake = True
        if ovl and not self.ovl:
            self.ovl = True
            self._stop(f"the arm board reports an overload ({ovl}); the servos still push")
        active = self.confirmed and not self.estop and (now < self.active_until or state == "MOVING")
        if self.sensed and (active or self.back is not None) and (self.back is not None or not self.stop_why) and not self._fresh(now):
            self._stop("current data from the arm board lost while the arm moves")
        if self.sensed and active and not self.stop_why and now >= self.quiet_until:
            for ev in self.mon.update(now, False)[:1]:
                self._stop(f"arm {ev.kind}: {ev.msg}")
                if ev.kind in ("level", "rise") and not self.fold_only:
                    self.back = dict(n=0, t=now)
        return self._back_step(now, servo) if self.back is not None and now >= self.back["t"] else None

    def _back_step(self, now, servo):
        b, g = self.back, self.g
        eased = b["n"] > 0 and self.mon.arm_mA < float(self.cfg["arm"]["current"]["warn_mA"])
        q = None if eased or b["n"] >= int(g["backoff_max"]) else self._retreat(servo, float(g["backoff_deg"]))
        if q is None:
            self.back, self.hold_due = None, True
            return None
        b["n"], b["t"] = b["n"] + 1, now + float(g["backoff_settle_s"])
        self.hold_due = False
        return q

    def _retreat(self, servo, step):
        """The point `step` degrees (largest joint change) back along the reported path; None = no path behind."""
        d = 0.0
        while servo and self.trail and d < step:
            p = self.trail.pop()
            d = max(abs(a - b) for a, b in zip(p, servo))
        if d <= 0.2:
            return None
        k = min(1.0, step / d)
        return [a + (b - a) * k for a, b in zip(servo, p)]

    def _fresh(self, now):
        return self.mon.t_last is not None and now - self.mon.t_last <= float(self.cfg["arm"]["current"]["stale_s"])

"""Current sensing of the mechanism board: calibration, arm current, overload detection.

The board reports three currents and the supply voltage (CUR,ts_ms,left_mA,right_mA,total_mA,mV): the left drive drivers, the
right drive drivers and the overall supply. The arm (its servos) draws what is left: arm = total - left - right, clipped at 0, then
low-passed (arm.current.filter_tau_s). Each sensor has an offset and a scale in config (value = (raw - offset) * scale) so the
dashboard can calibrate without reflashing.

CurrentMonitor.update() returns events (it never raises, never stops anything itself): the excavation state machine decides what to do
(competition: back off and retry; debug: stop and report). Events latch until reset() so one hit is one event.
  level     filtered arm current above overload_mA for overload_s
  rise      current rising faster than rise_mA_s while above rise_min_mA (a rock hit: caught before the level threshold)
  brownout  supply voltage under brownout_mV for brownout_s
  stale     no CUR line for stale_s while the arm should be moving (sensor or link lost: the arm holds)
The drive-driver stall hint (left or right above drive_stall_mA) is only reported (`drive_hint`), it never stops the arm.
"""
import math
from collections import deque
from dataclasses import dataclass


@dataclass
class OverloadEvent:
    kind: str                 # level | rise | brownout | stale | stall
    value: float
    msg: str


class CurrentMonitor:
    def __init__(self, ccfg):
        self.c = ccfg
        self.left = self.right = self.total = self.mV = 0.0
        self.arm_raw = 0.0
        self.arm_mA = 0.0                 # filtered
        self.t_last = None
        self.drive_hint = ""
        self._hist = deque()              # (t, filtered arm mA) for the rise rate
        self._over_since = None
        self._low_since = None
        self.latched = False
        self.n = 0

    @staticmethod
    def _cal(raw, sc):
        return (raw - float(sc.get("offset_mA", 0.0))) * float(sc.get("scale", 1.0))

    def feed(self, s, t):
        """One CurSample (raw board units), host time t."""
        sn = self.c["sensors"]
        self.left = self._cal(s.left_mA, sn["left"])
        self.right = self._cal(s.right_mA, sn["right"])
        self.total = self._cal(s.total_mA, sn["total"])
        v = self.c.get("volts", {})
        self.mV = (s.mV - float(v.get("offset_mV", 0.0))) * float(v.get("scale", 1.0))
        self.arm_raw = max(0.0, self.total - self.left - self.right)
        tau = max(float(self.c["filter_tau_s"]), 1e-3)
        if self.t_last is None:
            self.arm_mA = self.arm_raw
        else:
            a = 1.0 - math.exp(-max(t - self.t_last, 0.0) / tau)
            self.arm_mA += a * (self.arm_raw - self.arm_mA)
        self.t_last = t
        self.n += 1
        self._hist.append((t, self.arm_mA))
        while self._hist and t - self._hist[0][0] > 0.12:
            self._hist.popleft()
        h = float(self.c.get("drive_stall_mA", 0.0))
        self.drive_hint = ("left drive current %.0f mA" % self.left if h and self.left > h else
                           "right drive current %.0f mA" % self.right if h and self.right > h else "")

    def rise_rate(self):
        if len(self._hist) < 2:
            return 0.0
        (t0, a0), (t1, a1) = self._hist[0], self._hist[-1]
        return (a1 - a0) / (t1 - t0) if t1 - t0 > 1e-3 else 0.0

    def reset(self):
        """Call after the arm has backed off: arms the detector again."""
        self.latched = False
        self._over_since = None
        self._low_since = None

    def update(self, t, moving=True):
        """-> list of OverloadEvent (empty most of the time)."""
        if self.latched:
            return []
        c = self.c
        ev = []
        if moving and self.t_last is not None and t - self.t_last > float(c["stale_s"]):
            ev.append(OverloadEvent("stale", t - self.t_last, f"no current reading for {t - self.t_last:.2f} s while the arm moves"))
        if self.t_last is not None and t - self.t_last <= float(c["stale_s"]):
            if self.arm_mA > float(c["overload_mA"]):
                if self._over_since is None:
                    self._over_since = t
                if t - self._over_since >= float(c["overload_s"]):
                    ev.append(OverloadEvent("level", self.arm_mA, f"arm current {self.arm_mA:.0f} mA above {float(c['overload_mA']):.0f} mA for {t - self._over_since:.2f} s"))
            else:
                self._over_since = None
            rr = self.rise_rate()
            if rr > float(c["rise_mA_s"]) and self.arm_mA > float(c["rise_min_mA"]):
                ev.append(OverloadEvent("rise", rr, f"arm current rising {rr:.0f} mA/s at {self.arm_mA:.0f} mA (hit)"))
            bo = float(c.get("brownout_mV", 0.0))
            if bo > 0 and self.n and 0.0 < self.mV < bo:
                if self._low_since is None:
                    self._low_since = t
                if t - self._low_since >= float(c["brownout_s"]):
                    ev.append(OverloadEvent("brownout", self.mV, f"supply {self.mV:.0f} mV below {bo:.0f} mV"))
            else:
                self._low_since = None
        if ev:
            self.latched = True
        return ev

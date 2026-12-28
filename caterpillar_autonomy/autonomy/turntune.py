"""Pivot drive strength from the measured turn rate (hardware.turn_tune; test bot 2026-12-28: pulsed motors turned 3 deg/s where 27 were asked, and a
continuous drive is too fast). Too slow: longer pulses first, then more PWM. Too fast: the other way. It only changes HOW HARD a pivot that the safety
supervisor has already allowed is driven, never whether or which way. Pure Python. UNVERIFIED on the rover."""
import math


class TurnTune:
    def __init__(self, cfg):
        h = cfg.get("hardware") or {}
        self.c = h.get("turn_tune") or {}             # the same dict the dashboard sliders change
        self._pulse = None
        self._start(h)
        self._reset()

    def _start(self, h):
        """Begin from the configured pulses; again when the sliders change them."""
        on, off = float(h.get("pulse_on_s") or 0.0), float(h.get("pulse_off_s") or 0.0)
        if (on, off) != self._pulse:
            self._pulse = (on, off)
            self.duty = on / (on + off) if on > 0 and off > 0 else 1.0
            self.extra = 0              # PWM added to (or taken from) the commanded pivot PWM

    def _reset(self):
        self._t = self._turned = 0.0
        self._sign = 0

    def update(self, dt, w, dyaw, pwm, h):
        """w: the pivot rate sent to the motors (0 = no pure pivot now), dyaw: measured turn since the last step (None = no IMU), pwm: the commanded pivot
        PWM. -> (pwm, duty) to use, or None (leave the command as it is)."""
        self._start(h)
        if not self.c.get("enabled") or dyaw is None or abs(w) < float(self.c.get("min_w", 0.3)):
            self._reset()
            return None
        base, lo, hi = int(pwm or h["pwm_min"]), int(h["pwm_min"]), int(h["pwm_max"])
        sign = 1 if w > 0 else -1
        if sign != self._sign:
            self._reset()
            self._sign = sign
        self._t += dt
        self._turned += dyaw * sign
        if self._t >= float(self.c.get("window_s", 1.0)):
            rate, target = self._turned / self._t, min(float(self.c.get("target_rad_s", 0.35)), abs(w))
            step, dstep = int(self.c.get("pwm_step", 10)), float(self.c.get("duty_step", 0.1))
            if rate < 0.6 * target:
                if self.duty < float(self.c.get("duty_max", 1.0)) - 1e-6:
                    self.duty = min(float(self.c.get("duty_max", 1.0)), self.duty + dstep)
                elif base + self.extra < hi:
                    self.extra += step
            elif rate > 1.6 * target:
                if self.duty > float(self.c.get("duty_min", 0.25)) + 1e-6:
                    self.duty = max(float(self.c.get("duty_min", 0.25)), self.duty - dstep)
                elif base + self.extra > lo:
                    self.extra -= step
            self._t = self._turned = 0.0
        out = int(min(max(base + self.extra, lo), hi))
        return out, round(self.duty, 3)

    def status(self):
        return f"duty {self.duty:.2f}, pwm {self.extra:+d}"

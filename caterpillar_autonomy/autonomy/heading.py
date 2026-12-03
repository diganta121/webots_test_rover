"""Heading hold / turn-to-heading using the IMU (stage 2 exit test: straight line and turns within a few degrees)."""
from .mathutil import clamp, wrap


class HeadingController:
    def __init__(self, cfg):
        a = cfg["approach"]
        self.k_w = a["k_w"]
        self.w_min = a["w_min_rad_s"]
        self.w_max = a["w_turn_max_rad_s"]
        self.tol = 0.035

    def hold(self, target_yaw, yaw, v):
        """Drive at speed v while holding `target_yaw` (world yaw)."""
        return v, clamp(self.k_w * wrap(target_yaw - yaw), -self.w_max, self.w_max)

    def turn_to(self, target_yaw, yaw):
        """Pivot to `target_yaw`. Returns (v, w, done)."""
        e = wrap(target_yaw - yaw)
        if abs(e) < self.tol:
            return 0.0, 0.0, True
        w = clamp(self.k_w * e, -self.w_max, self.w_max)
        if abs(w) < self.w_min:
            w = self.w_min if e > 0 else -self.w_min
        return 0.0, w, False

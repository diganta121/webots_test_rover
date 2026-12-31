"""Back the last stretch to the dump instead of turning round (owner 2027-01-01: reversing is fine over ground the RealSense mapped, so no crater).

Only when the floor map says the whole strip behind, up to the target, is good ground. The SafetySupervisor keeps checking it every cycle and stops
the rover when it no longer is. Off by default (mission.reverse_dump.enabled). UNVERIFIED: no simulator run yet."""
import math

from .mathutil import clamp, wrap

DEFAULTS = dict(enabled=False, targets=("w:z_dump",), max_m=4.0, stop_m=0.8, turn_max_deg=60.0, align_deg=12.0, speed_mps=0.15, k_w=1.2, w_max=0.4)


class ReverseLeg:
    def __init__(self, cfg):
        self.c = {**DEFAULTS, **((cfg.get("mission") or {}).get("reverse_dump") or {})}
        self.leg, self.gave_up = None, False

    def step(self, leg, target, d, beta, behind):
        """-> (v, w), or None: drive this leg the usual way. d, beta: distance and bearing of the target; behind(m) -> the m metres behind the tail are good."""
        c = self.c
        if leg != self.leg:
            self.leg, self.gave_up = leg, False
        if not c["enabled"] or self.gave_up or behind is None or target not in c["targets"] or not float(c["stop_m"]) < d <= float(c["max_m"]):
            return None
        err = wrap(beta - math.pi)                 # 0 = the target is straight behind
        if abs(err) > math.radians(float(c["turn_max_deg"])):
            return None
        w = clamp(float(c["k_w"]) * err, -float(c["w_max"]), float(c["w_max"]))
        if abs(err) > math.radians(float(c["align_deg"])):
            return 0.0, w
        if not behind(d - float(c["stop_m"])):
            self.gave_up = True                    # once per leg: never turn to and fro between the two ways
            return None
        return -float(c["speed_mps"]), w

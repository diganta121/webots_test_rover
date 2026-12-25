"""Webots runs faster (or slower) than real time: one factor, `webots.speed_factor` (tools/zone_eval.py --speed-factor). 1.0 = real time, as always.

Simulated time comes from Webots (/clock); what is left on the wall clock is scaled here, so that "0.5 s without a state" stays 0.5 SIMULATED seconds.
Real computing time is NOT scaled: at 2x a tick of 30 ms costs the rover 60 ms of its time. That makes the run harder, never easier. No ROS import."""
import time


def speed_factor(cfg):
    """Simulated seconds per real second that were asked for. Always 1.0 on the real rover, whatever the settings say."""
    if cfg.get("profile") == "hardware":
        return 1.0
    f = float((cfg.get("webots") or {}).get("speed_factor", 1.0))
    if not 0.1 <= f <= 10.0:
        raise ValueError(f"webots.speed_factor must be 0.1 to 10, got {f:g}")
    return f


def clock(factor, wall=time.monotonic):
    """A clock that runs `factor` times as fast as `wall`; at 1.0 it IS `wall`."""
    return wall if factor == 1.0 else lambda: wall() * factor


class Pacer:
    """Keeps the simulator from running ahead of factor x wall clock; time lost to a slow computer is not caught up."""

    def __init__(self, factor=1.0):
        self.factor, self.t_wall, self.t_sim = float(factor), None, 0.0

    def pause(self, now, wall):
        """Seconds to sleep after the step that ended at simulated time `now`."""
        due = 0.0 if self.t_wall is None else (wall - self.t_wall) * self.factor      # simulated seconds that should have passed
        if self.t_wall is None or now - self.t_sim < due - 0.5:
            self.t_wall, self.t_sim = wall, now                                        # first step, or slower than asked: no catching up
            return 0.0
        return min(max(now - self.t_sim - due, 0.0) / self.factor, 0.1)

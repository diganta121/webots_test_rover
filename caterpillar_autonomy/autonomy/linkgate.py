"""The motor gate of the hardware host: the LAST check before the motors, next to them, independent of everything on the ROS side.

The core's SafetySupervisor already ran in the brain (with every sensor source). This one covers what the link adds: a dead or silent brain,
a dead network, an e-stop on this machine, RC manual, and the LiDAR hard-stop with the newest scan. It never adds motion: its output is the
command it was given, reduced, or zero.
"""
import copy
import math

from .lidar_proc import filter_scan
from .safety import SafetySupervisor
from .types import DriveCommand


def gate_config(cfg, lc):
    """The config of the gate's supervisor: same geometry, a smaller margin (it must not fight the brain's supervisor), no ramps of its
    own (the brain already ramps; this one must only ever stop)."""
    g = {k: cfg[k] for k in ("robot", "lidar", "safety", "features")}
    g = {k: copy.deepcopy(dict(v)) for k, v in g.items()}
    g["safety"]["margin_m"] = float(lc["gate_margin_m"])
    for k in ("accel_mps2", "decel_ramp_mps2", "alpha_rad_s2", "alpha_decel_rad_s2"):
        g["safety"][k] = 1e6
    g["lidar"]["max_scan_age_s"] = float(lc["gate_scan_age_s"])
    return g


class MotorGate:
    def __init__(self, cfg, lc, clock="wall", mask=None):
        """clock: 'wall' = command age in real seconds (hardware); 'source' = in source seconds (simulators run slower or faster)."""
        self.cfg, self.lc, self.clock, self.mask = cfg, lc, clock, mask
        self.sup = SafetySupervisor(gate_config(cfg, lc))
        self.estop_local = False
        self.lost = set()                      # sensor nodes whose connection dropped: no motion until they are back
        self.cmd = None
        self.cmd_estop = False
        self._cmd_wall = self._cmd_t = None
        self.status = dict(v=0.0, w=0.0, limit="no command", blocked=False, estop=False, manual=False, cmd_age_s=None, held=True)

    def on_drive(self, cmd, estop, wall, t):
        self.cmd, self.cmd_estop = cmd, bool(estop)
        self._cmd_wall, self._cmd_t = wall, t

    def drop(self):
        """The link to the brain is gone: forget the command at once, do not wait for the timeout."""
        self.cmd = None
        self._cmd_wall = self._cmd_t = None

    def set_scan(self, scan):
        try:
            self.sup.set_scan(filter_scan(scan, self.cfg, self.mask))
        except Exception:                                    # a bad scan must not blind the gate silently: keep the raw points
            self.sup.set_scan(scan)

    def age(self, wall, t):
        if self._cmd_wall is None:
            return None
        return (wall - self._cmd_wall) if self.clock == "wall" else (t - self._cmd_t)

    def filter(self, frame, wall, dt):
        """-> the DriveCommand to apply now. `frame` is the host's own SensorFrame (manual / link_ok / estop)."""
        t = frame.t
        age = self.age(wall, t)
        estop = bool(self.estop_local or self.cmd_estop or frame.estop)
        why = ""
        if estop:
            why = "estop"
        elif self.lost:
            why = "sensor node lost: " + ", ".join(sorted(self.lost))
        elif self.cmd is None:
            why = "no command"
        elif age is not None and age > float(self.lc["cmd_timeout_s"]):
            why = "command timeout"
        if why:
            self.sup.v_prev = self.sup.w_prev = 0.0
            out = DriveCommand(reason=why)
            limit, blocked, held = why, False, True
        else:
            f = frame
            if f.manual or not f.link_ok:
                pass                                         # the supervisor zeroes these
            out = self.sup.filter(t, dt, self.cmd, f)
            limit, blocked, held = self.sup.info.get("limit", ""), bool(self.sup.info.get("blocked")), bool(self.sup.info.get("held"))
        self.status = dict(v=round(out.v, 4), w=round(out.w, 4), limit=limit, blocked=blocked, estop=estop, manual=bool(frame.manual),
                           cmd_age_s=None if age is None or not math.isfinite(age) else round(age, 3), held=held)
        return out

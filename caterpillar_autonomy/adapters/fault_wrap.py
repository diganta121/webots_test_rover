"""Fault injection around any I/O adapter (kinematic simulator, Webots, replay): PLAN_v9 part 4, SELFFIX_WEBOTS.md.

    io = maybe_wrap(io, cfg)          # cfg["faults"] == []  ->  the very same io object comes back: nothing is touched
    ...
    io.attach(app.command, app.core.log)     # only needed for the "estop" fault (it presses the same E-STOP as the dashboard)

The wrapper has the interface of the adapter it wraps (every other attribute is forwarded, also assignments such as `io.estop = ...`), so
App / the Webots controller / main_sim use it unchanged. Faults are scheduled in SIMULATED time (the frame time `t`), from `faults:` in
config/robot.yaml (default `[]`):

    faults:
      - {kind: lidar_silence,   t: 25, dur: 6}      # no scan; the LiDAR heartbeat age grows (watchdog -> recovery drops it after sensor_dead_s)
      - {kind: imu_silence,     t: 25, dur: 6}      # no IMU sample / yaw; same for the IMU
      - {kind: link_loss,       t: 25, dur: 3}      # motor-board link down: frame.link_ok False and the wheels get zero commands
      - {kind: tilt,            t: 25, dur: 4, deg: 35}   # the IMU attitude and gravity vector are rolled by `deg` (above imu.tilt_stop_deg = tilt stop)
      - {kind: camera_blackout, t: 25, dur: 5}      # no RGB image and no depth (`depth: false` keeps the depth); the camera heartbeat age grows
      - {kind: turn_overshoot,  t: 25, dur: 20, factor: 3.0}    # the wheels turn `factor` x the commanded w (negative = the wrong way); dur optional
      - {kind: estop,           t: 25}              # E-STOP pressed; it must NEVER clear by itself (`clear_after: s` = an operator pressing Clear)
      - {kind: blocked_standoff, tag: 1, r_m: 0.25} # a rock on tag 1's stand-off point; a kinematic sim gets it at time t (default 0),
                                                    # Webots needs it in the world file: tools/webots_selffix.py edits a temp copy with blocker_rock()
      - {kind: depth_silence,   t: 25, dur: 10}     # no depth frame (dur missing = to the end of the run)        } tools/webots_faults.py
      - {kind: camera_freeze,   t: 25}              # the same image again and again, fresh stamps (a hung sensor that keeps talking)  } uses these
      - {kind: enc_wheel_dead,  t: 25}              # the counter of the front-left wheel stops (the other three count on)
      - {kind: wrong_tag,       t: 25, dur: 20, tag: 0, px: 120, u: 0.5, v: 0.35}   # a stray tag of id `tag` appears in the image (px wide,
                                                    # centre at u * width, v * height): a wrong id / a tag at a wrong place for the detector

Every entry may carry `rel: drive`: `t` then counts from the first NON-ZERO command the rover was given (the mission start), not from the
start of the simulation (the Webots run waits for the brain before Start). Default: simulated time as before. depth_silence, camera_freeze
and enc_wheel_dead delegate to tools/sensor_tamper.py (Tamper), the one place that mutates frames that way.

Heartbeats: when the adapter gives none (the simulator and Webots have no worker threads) the wrapper supplies `frame.aux["beats"]` = age of
the last delivered IMU / LiDAR / camera frame, so autonomy/watchdog.py sees a silent sensor exactly as it sees a silent serial reader on the
rover. Nothing here is hardware: the IMU mount is assumed to be the identity (the roll is applied about the sensor x axis).
Pure Python, no Webots import.
"""
import dataclasses
import math
import os
import sys

import numpy as np

from autonomy.types import DriveCommand

WINDOW = ("lidar_silence", "imu_silence", "link_loss", "tilt", "camera_blackout")
TAMPERED = {"depth_silence": "depth_silent", "camera_freeze": "cam_frozen", "enc_wheel_dead": "enc_fl_dead"}   # kind -> sensor_tamper.Tamper kind
KINDS = WINDOW + ("turn_overshoot", "estop", "blocked_standoff") + tuple(TAMPERED) + ("wrong_tag",)
_NEED = {"lidar_silence": ("t", "dur"), "imu_silence": ("t", "dur"), "link_loss": ("t", "dur"), "tilt": ("t", "dur", "deg"),
         "camera_blackout": ("t", "dur"), "turn_overshoot": ("t", "factor"), "estop": ("t",), "blocked_standoff": ("tag", "r_m"),
         "depth_silence": ("t",), "camera_freeze": ("t",), "enc_wheel_dead": ("t",), "wrong_tag": ("t", "tag")}
_OPT = {"camera_blackout": ("depth",), "turn_overshoot": ("dur",), "estop": ("clear_after",), "blocked_standoff": ("t",),
        "depth_silence": ("dur",), "camera_freeze": ("dur",), "enc_wheel_dead": ("dur",), "wrong_tag": ("dur", "px", "u", "v")}
_COMMON = ("rel",)             # allowed on every kind
REL = (None, "drive")          # time base of `t`: None = simulated time, "drive" = seconds since the first non-zero command
_TIMED = WINDOW + ("turn_overshoot", "wrong_tag") + tuple(TAMPERED)      # kinds with a start / end note (one-shot: estop, blocked_standoff)


@dataclasses.dataclass
class Fault:
    kind: str
    t: float = 0.0                 # simulated seconds when it starts
    dur: float = None              # seconds it lasts (None = until the end of the run, turn_overshoot only)
    deg: float = 0.0               # tilt: roll angle
    factor: float = 1.0            # turn_overshoot: wheel w = factor * commanded w
    depth: bool = True             # camera_blackout: the depth image goes too
    clear_after: float = None      # estop: seconds until an OPERATOR presses Clear (None = never; the stop must still hold)
    tag: int = None                # blocked_standoff
    r_m: float = 0.0
    rel: str = None                # None = `t` is simulated time; "drive" = seconds since the first non-zero command (the mission start)
    px: int = 120                  # wrong_tag: width of the stray tag in pixels
    u: float = 0.5                 # wrong_tag: centre as a fraction of the image width ...
    v: float = 0.35                # ... and of its height

    def active(self, t):
        return t >= self.t and (self.dur is None or t < self.t + self.dur)


def parse_schedule(items):
    """`faults:` list from the config -> [Fault]. Raises ValueError that names the entry when a kind, a key or a number is wrong."""
    out = []
    for i, it in enumerate(items or []):
        if not isinstance(it, dict) or it.get("kind") not in KINDS:
            raise ValueError(f"faults[{i}]: 'kind' must be one of {', '.join(KINDS)} (got {it!r})")
        kind = it["kind"]
        allowed = {"kind"} | set(_NEED[kind]) | set(_OPT.get(kind, ())) | set(_COMMON)
        extra = sorted(set(it) - allowed)
        if extra:
            raise ValueError(f"faults[{i}] ({kind}): unknown key(s) {extra}; allowed {sorted(allowed - {'kind'})}")
        missing = [k for k in _NEED[kind] if it.get(k) is None]
        if missing:
            raise ValueError(f"faults[{i}] ({kind}): missing {missing}")
        f = Fault(kind=kind, **{k: v for k, v in it.items() if k != "kind"})
        if kind in WINDOW and not f.dur > 0:
            raise ValueError(f"faults[{i}] ({kind}): dur must be > 0")
        if kind == "turn_overshoot" and f.factor == 0:
            raise ValueError(f"faults[{i}] (turn_overshoot): factor 0 is a dead motor, not an overshoot")
        if f.rel not in REL:
            raise ValueError(f"faults[{i}] ({kind}): rel must be one of {REL} (got {f.rel!r})")
        if kind == "wrong_tag" and not (f.px >= 8 and 0.0 <= f.u <= 1.0 and 0.0 <= f.v <= 1.0):
            raise ValueError(f"faults[{i}] (wrong_tag): px must be >= 8 and u, v within 0..1")
        out.append(f)
    return out


def standoff_xy(cfg, tag_id):
    """World position (x, y) of tag `tag_id`'s stand-off point (where mission.offsets says the rover should stop), internal frame."""
    m, off = cfg["markers"][tag_id], cfg["mission"]["offsets"][tag_id]
    n = (math.cos(m["normal_yaw"]), math.sin(m["normal_yaw"]))
    d, lat = off["distance_m"], off.get("lateral_m", 0.0)
    return m["x"] + n[0] * d + n[1] * lat, m["y"] + n[1] * d - n[0] * lat


def blocker_rock(cfg, fault):
    """The rock for a `blocked_standoff` fault as a sim obstacle dict {kind, x, y, r} (the arena.yaml format)."""
    x, y = standoff_xy(cfg, fault.tag)
    return dict(kind="rock", x=round(x, 3), y=round(y, 3), r=float(fault.r_m))


def paste_tag(img, tag_id, px, u, v):
    """-> a COPY of `img` (HxWx3 or 4, uint8) with the tag36h11 tag `tag_id` pasted `px` pixels wide, centred at (u * width, v * height); the
    patch is cut at the image border. The tag is drawn with its white quiet zone, as a printed sheet would be."""
    import cv2
    from autonomy.vision import render_tag_image
    out = np.array(img, copy=True)
    tag, _ = render_tag_image(int(tag_id), size_px=int(px))
    patch = cv2.resize(tag, (int(px), int(px)), interpolation=cv2.INTER_NEAREST)
    h, w = out.shape[:2]
    x0, y0 = int(round(u * w - px / 2.0)), int(round(v * h - px / 2.0))
    xa, ya, xb, yb = max(x0, 0), max(y0, 0), min(x0 + px, w), min(y0 + px, h)
    if xb <= xa or yb <= ya:
        return out
    sub = patch[ya - y0:yb - y0, xa - x0:xb - x0]
    out[ya:yb, xa:xb, :3] = sub[..., None]
    if out.ndim == 3 and out.shape[2] == 4:
        out[ya:yb, xa:xb, 3] = 255
    return out


def _tamper_class():
    """tools/sensor_tamper.Tamper (loaded on first use: the adapter itself needs nothing from tools/)."""
    tools = os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), "tools")
    if tools not in sys.path:
        sys.path.append(tools)
    from sensor_tamper import Tamper
    return Tamper


def tilt_sample(s, deg):
    """The IMU sample of a rover rolled by `deg` about its x axis: the attitude q = q * Rx(deg), gravity / gyro / acceleration in the
    sensor frame are rotated back by the same angle (the world-frame acceleration is unchanged)."""
    h = 0.5 * math.radians(deg)
    qr = (math.cos(h), math.sin(h), 0.0, 0.0)
    w1, x1, y1, z1 = s.q
    w2, x2, y2, z2 = qr
    q = (w1 * w2 - x1 * x2 - y1 * y2 - z1 * z2, w1 * x2 + x1 * w2 + y1 * z2 - z1 * y2,
         w1 * y2 - x1 * z2 + y1 * w2 + z1 * x2, w1 * z2 + x1 * y2 - y1 * x2 + z1 * w2)
    c, sn = math.cos(math.radians(deg)), math.sin(math.radians(deg))
    rt = np.array([[1.0, 0.0, 0.0], [0.0, c, sn], [0.0, -sn, c]])           # Rx(deg).T

    def rot(v):
        return None if v is None else tuple(float(x) for x in rt @ np.asarray(v, float))
    return dataclasses.replace(s, q=q, gyro=rot(s.gyro), acc=rot(s.acc), lin=rot(s.lin))


class FaultWrap:
    """Adapter wrapper. `schedule` = `faults:` entries (dicts) or parsed Fault objects. `.events` = [(t, kind, "start" | "end" | text)]."""

    def __init__(self, io, schedule, log=None):
        set_ = object.__setattr__
        set_(self, "_fw_io", io)
        set_(self, "_fw_faults", [f if isinstance(f, Fault) else parse_schedule([f])[0] for f in schedule])
        set_(self, "_fw_log", log or (lambda msg, level="WARN", cat="fault", **k: print(f"[fault] {msg}", flush=True)))
        set_(self, "_fw_cmd", None)
        set_(self, "_fw_t", 0.0)
        set_(self, "_fw_on", set())            # indices of the faults that have started
        set_(self, "_fw_off", set())           # ... and ended
        set_(self, "_fw_fired", set())         # one-shot faults (estop, blocker) already done
        set_(self, "_fw_last", {})             # sensor -> time of the last frame that really carried it
        set_(self, "_fw_drive", None)          # frame time of the first non-zero command (the base of `rel: drive`)
        set_(self, "_fw_tamper", {})           # fault index -> sensor_tamper.Tamper (depth_silence, camera_freeze, enc_wheel_dead)
        set_(self, "events", [])

    # -- the wrapped adapter's interface: everything not defined here is the adapter's
    def __getattr__(self, name):
        return getattr(object.__getattribute__(self, "_fw_io"), name)

    def __setattr__(self, name, value):
        if name.startswith("_fw_") or name == "events":
            object.__setattr__(self, name, value)
        else:
            setattr(self._fw_io, name, value)

    def attach(self, command, log=None):
        """`command(name)` presses a dashboard button (app.command); `log(msg, level, cat)` writes into the run log (core.log). Needed for estop only."""
        object.__setattr__(self, "_fw_cmd", command)
        if log is not None:
            object.__setattr__(self, "_fw_log", log)

    def _note(self, t, kind, what, level="WARN"):
        self.events.append((round(t, 3), kind, what))
        self._fw_log(f"fault injected: {kind} {what} at t={t:.1f} s", level, "fault")

    def _local(self, fl, t):
        """Time on the fault's own clock, None while that clock has not started (rel: drive and the rover has not been given a command yet)."""
        if fl.rel != "drive":
            return t
        return None if self._fw_drive is None else t - self._fw_drive

    def _is_active(self, fl, t):
        loc = self._local(fl, t)
        return loc is not None and fl.active(loc)

    def _active(self, kind, t):
        return [f for f in self._fw_faults if f.kind == kind and self._is_active(f, t)]

    # -- frames
    def read_frame(self):
        f = self._fw_io.read_frame()
        t = f.t
        object.__setattr__(self, "_fw_t", t)
        self._transitions(t)
        self._corrupt(f, t)
        self._heartbeats(f, t)
        return f

    def _transitions(self, t):
        for i, fl in enumerate(self._fw_faults):
            loc = self._local(fl, t)
            if loc is None:
                continue                                           # rel: drive and the mission has not started
            if fl.kind in _TIMED:
                if i not in self._fw_on and fl.active(loc):
                    self._fw_on.add(i)
                    self._note(t, fl.kind, "start" + (f" ({fl.deg:g} deg)" if fl.kind == "tilt" else f" (x{fl.factor:g})" if fl.kind == "turn_overshoot" else ""))
                if i in self._fw_on and i not in self._fw_off and fl.dur is not None and loc >= fl.t + fl.dur:
                    self._fw_off.add(i)
                    self._note(t, fl.kind, "end", "INFO")
            elif fl.kind == "estop" and i not in self._fw_fired and loc >= fl.t:
                self._fw_fired.add(i)
                self._note(t, "estop", "pressed (must stay latched)")
                if self._fw_cmd is not None:
                    self._fw_cmd("estop")
                else:                                              # no App (Webots io server): latch the adapter's own E-STOP flag, it rides in every frame
                    self._fw_io.estop = True
                    self._fw_io.emergency_stop()
            elif fl.kind == "estop" and fl.clear_after is not None and i in self._fw_fired and i not in self._fw_off and loc >= fl.t + fl.clear_after:
                self._fw_off.add(i)
                self._note(t, "estop", "operator presses Clear (the mission must still wait for Start)", "INFO")
                if self._fw_cmd is not None:
                    self._fw_cmd("clear_estop")
                else:
                    self._fw_io.estop = False
            elif fl.kind == "blocked_standoff" and i not in self._fw_fired and loc >= (fl.t or 0.0):
                self._fw_fired.add(i)
                sim = getattr(self._fw_io, "sim", None)
                if sim is not None and hasattr(sim, "obstacles"):                  # the kinematic simulator: put the rock in now; Webots: it is in the world file
                    rock = blocker_rock(self._fw_io.cfg, fl)
                    sim.obstacles.append(rock)
                    self._note(t, "blocked_standoff", f"rock r={rock['r']:g} m at ({rock['x']:.2f}, {rock['y']:.2f}) = tag {fl.tag}'s stand-off")

    def _corrupt(self, f, t):
        if self._active("lidar_silence", t):
            f.lidar, f.lidar_new = None, False
        if self._active("imu_silence", t):
            f.imu, f.imu_yaw, f.imu_ok, f.imu_batch = None, None, False, None
        for fl in self._active("tilt", t):
            if f.imu is not None:
                f.imu = tilt_sample(f.imu, fl.deg)
            if f.imu_batch:
                f.imu_batch = [tilt_sample(s, fl.deg) for s in f.imu_batch]
        for fl in self._active("camera_blackout", t):
            f.image, f.image_new = None, False
            if fl.depth:
                f.depth, f.depth_new = None, False
        if self._active("link_loss", t):
            f.link_ok = False
        for i, fl in enumerate(self._fw_faults):
            if fl.kind in TAMPERED:                                # the window is set every frame: rel: drive learns its base only when the rover starts
                tam = self._fw_tamper.get(i)
                if tam is None:
                    tam = self._fw_tamper[i] = _tamper_class()(TAMPERED[fl.kind], math.inf, 0.0)
                loc = self._local(fl, t)
                base = None if loc is None else t - loc
                tam.t0 = math.inf if base is None else base + fl.t
                tam.t1 = math.inf if fl.dur is None else tam.t0 + fl.dur
                tam.change(f)
            elif fl.kind == "wrong_tag" and f.image is not None and self._is_active(fl, t):
                f.image = paste_tag(f.image, fl.tag, fl.px, fl.u, fl.v)

    def _heartbeats(self, f, t):
        """Age of the last frame that carried each sensor, as the worker watchdog wants it (only when the adapter gives no beats itself)."""
        if f.aux.get("beats"):
            return
        last = self._fw_last
        for name, got in (("imu", f.imu is not None or f.imu_yaw is not None), ("lidar", f.lidar is not None), ("camera", f.image is not None)):
            if got or name not in last:
                last[name] = t
        beats = {n: max(t - last[n], 0.0) for n in ("imu", "lidar", "camera")}
        beats["motor"] = 0.01
        f.aux["beats"] = beats

    # -- commands
    def apply(self, cmd):
        t = self._fw_t
        if self._fw_drive is None and (abs(cmd.v) > 1e-6 or abs(cmd.w) > 1e-6):
            object.__setattr__(self, "_fw_drive", t)                           # the base of `rel: drive`
        if self._active("link_loss", t):
            cmd = dataclasses.replace(cmd, v=0.0, w=0.0)                       # the motor board is gone: the wheels do not get the command
        for fl in self._active("turn_overshoot", t):
            cmd = dataclasses.replace(cmd, w=cmd.w * fl.factor)
        return self._fw_io.apply(cmd)


class RealWrap:
    """Healthy but imperfect sensors and wheels around the Webots adapter (config `sim_real:`, autonomy/sim/sensor_errors.RealWorld). Everything else of the
    adapter is forwarded, also assignments."""

    def __init__(self, io, cfg):
        from autonomy.sim.sensor_errors import RealWorld
        object.__setattr__(self, "_rw_io", io)
        object.__setattr__(self, "real", RealWorld(cfg))

    def __getattr__(self, name):
        return getattr(object.__getattribute__(self, "_rw_io"), name)

    def __setattr__(self, name, value):
        setattr(self._rw_io, name, value)

    def read_frame(self):
        return self.real.frame(self._rw_io.read_frame())

    def apply(self, cmd):
        return self._rw_io.apply(self.real.command(cmd))


def maybe_wrap(io, cfg, log=None):
    """The adapter itself when `cfg["faults"]` is empty / missing (no behaviour change at all), else a FaultWrap around it. The realistic mode (`sim_real:`,
    off by default) sits inside: an injected fault hits the already imperfect sensor."""
    r = cfg.get("sim_real") or {}
    if r.get("enabled", False) and r.get("switches"):
        io = RealWrap(io, cfg)
    items = cfg.get("faults") or []
    return FaultWrap(io, parse_schedule(items), log) if items else io

"""The hardware host: owns one adapter (SimIO | HardwareIO | WebotsIO), streams its SensorFrames to the ROS nodes and applies the
drive commands they send back, through the MotorGate. Used by io_server.py (simulator, real rover) and by the Webots controller.
No ROS import. See docs/ROS2_DESIGN.md.
"""
import collections
import dataclasses
import threading
import time

from . import auth
from .config import bot_name
from .linkgate import MotorGate
from .roslink import (ROLES, Peer, dict_to_drive, link_config, mech_to_dict, nan_to_none, pack_depth, pack_detections, pack_image,
                      pack_imu, pack_scan)
from .telemetry import pack_json


class IoServer:
    def __init__(self, io, cfg, source, profile, stage, clock="wall", host=None, max_pwm=None, mask=None, log=print):
        self.io, self.cfg, self.source, self.log = io, cfg, source, log
        self.lc = link_config(cfg)
        self.gate = MotorGate(cfg, self.lc, clock=clock, mask=mask)
        self.lock = threading.RLock()                      # gate state: written by the link threads, read by the loop
        self.seq = 0
        self._next_image = self._next_depth = self._next_health = -1e18
        self._imu_sent_t = -1e18
        self._t_prev = None
        self._health, self._health_busy = None, False
        self.timing = dict(read=0.0, gate_apply=0.0, publish=0.0)    # seconds of the last cycle, for the slow-cycle log
        self._applied_nonzero = False
        self._arm_in = collections.deque()                 # {cmd: arm} messages, done by the control loop (it also moves the arm)
        self._arm_ops = collections.deque(maxlen=8)        # [id, why] of the last confirm_home / clear_stop, sent back in every state
        self._halted_seq = 0                               # an action of this number that arrives after its Stop is not started
        self._brain_silent = False
        self.counts = dict(state=0, image=0, depth=0, scan=0, imu=0, drive=0)
        token = auth.get_token(cfg.get("security"))
        # one offset for every node: source stamps + epoch_offset = ROS time. Simulators publish /clock instead (offset 0).
        offset = 0.0 if clock == "source" else time.time() - time.monotonic()
        hello = dict(source=source, profile=profile, stage=stage, clock=clock, epoch_offset=offset, token=token, version=1)
        host = host or self.lc["host"]
        self.peers = {}
        if source == "hw":
            log(f"[io_server] settings of bot {bot_name(profile) or '(none: the rover)'}")        # --bot, must be the one the ROS nodes have
        for role in ROLES:
            self.peers[role] = Peer(host, self.lc["ports"][role], dict(hello, role=role), reconnect_s=self.lc["reconnect_s"],
                                    on_cmd=self._on_cmd if role == "base" else None,
                                    on_link=self._on_base_link if role == "base" else (lambda up, r=role: self._on_sensor_link(r, up)))
        self.max_pwm = max_pwm
        if max_pwm is not None:
            self._cap_pwm(int(max_pwm))

    def _cap_pwm(self, cap):
        """Bench mode: no PWM above `cap` leaves this machine, whatever asks for it."""
        motor = getattr(self.io, "motor", None)
        if motor is None:
            return
        orig = motor.set_pwm
        motor.set_pwm = lambda l, r: orig(max(-cap, min(cap, l)), max(-cap, min(cap, r)))
        self.log(f"[io_server] PWM capped at {cap} of 255 (bench mode)")

    def start(self):
        for p in self.peers.values():
            p.start()
        return self

    # ------------------------------------------------------------------ from the base node
    def _on_cmd(self, h):
        c = h.get("cmd")
        if c == "drive":
            with self.lock:
                self.counts["drive"] += 1
                d, pressed = dict_to_drive(h), bool(h.get("estop")) and not self.gate.cmd_estop
                if d.mech_action and d.mech_seq == self._halted_seq and d.mech_action not in ("ARM_REJOIN", "ARM_FOLD_END"):
                    d.mech_action = None
                self.gate.on_drive(d, h.get("estop"), time.monotonic(), self._t_prev or 0.0)
                if pressed:                                # the gate only zeroes the wheels: this also stops the arm
                    self._safe_stop()
        elif c == "arm":
            if h.get("do") == "halt":
                with self.lock:
                    self._halted_seq = int(h.get("seq") or 0)
            self._arm_in.append(h)
        elif c == "estop":
            with self.lock:
                self.gate.estop_local = bool(h.get("on", True))
            self.log(f"[io_server] e-stop {'ON' if self.gate.estop_local else 'released'} (from ROS)")
            if self.gate.estop_local:
                self._safe_stop()

    def _on_base_link(self, up):
        if not up:
            with self.lock:
                self.gate.drop()
            self._safe_stop()
            self.log("[io_server] link to the base node lost: motors stopped")

    def _on_sensor_link(self, role, up):
        """A sensor node's socket closes the moment its process dies: stop NOW, do not wait for the data to be missed."""
        with self.lock:
            if up:
                back = role in self.gate.lost
                self.gate.lost.discard(role)
                if back:
                    self.log(f"[io_server] {role} node is back")
                return
            self.gate.lost.add(role)
            self._safe_stop()
        self.log(f"[io_server] link to the {role} node lost: motors stopped until it is back")

    def _log_zero(self, why):
        """One line per moving -> stopped edge, with the wall time: the evidence of how fast a stop happens."""
        self.log(f"[io_server] motors to zero ({why}) wall={time.time():.3f}")

    def _safe_stop(self):
        if self._applied_nonzero:
            self._applied_nonzero = False
            self._log_zero("emergency stop / link lost")
        try:
            self.io.emergency_stop()
        except Exception as e:
            self.log(f"[io_server] emergency_stop failed: {e!r}")

    # ------------------------------------------------------------------ one cycle
    def step(self):
        """read -> publish -> gate -> apply. Any failure stops the motors."""
        try:
            return self._step()
        except Exception as e:
            self._safe_stop()
            self.log(f"[io_server] cycle failed, motors stopped: {e!r}")
            return None

    def _arm_words(self):
        """The operator's word for the arm (Arm tab, Stop), done in the loop that also moves the arm."""
        while self._arm_in:
            h = self._arm_in.popleft()
            do, mech = h.get("do"), getattr(self.io, "mech", None)
            if do == "halt":
                self._halt_arm(h.get("why") or "stopped by the operator")
                continue
            try:
                why = mech.operator(do) if hasattr(mech, "operator") else "no 4-DOF arm board is connected to the hardware host"
            except Exception as e:                          # noqa: BLE001  the wheels' loop goes on, the operator sees why
                why = f"failed: {e!r}"
            self._arm_ops.append([h.get("id") or "", why or ""])
            self.log(f"[io_server] arm {do}: {why or 'accepted'}")

    def _halt_arm(self, why):
        mech = getattr(self.io, "mech", None)
        if not hasattr(mech, "halt_motion"):
            return
        was = mech.st.state
        mech.halt_motion(why)
        if was == "busy" and mech.st.state != "busy":
            self.log(f"[io_server] arm motion stopped: {why}")

    def _check_brain(self, t):
        """Recorded motions are played by this process: without a brain (no command for state_timeout_s) they must not run on."""
        age = self.gate.age(time.monotonic(), t)
        silent = age is not None and age > float(self.lc["state_timeout_s"])
        if silent and not self._brain_silent:
            self._halt_arm("no command from the brain")
        self._brain_silent = silent

    def _step(self):
        t0 = time.monotonic()
        self._arm_words()
        f = self.io.read_frame()
        t1 = time.monotonic()
        dt = min(max(f.t - self._t_prev, 1e-3), 0.5) if self._t_prev is not None else 0.02
        self._t_prev = f.t
        with self.lock:
            if f.lidar is not None and f.lidar_new:
                self.gate.set_scan(f.lidar)
            cmd = self.gate.filter(f, time.monotonic(), dt)
            self.io.apply(cmd)                          # inside the lock: a stop from a link thread cannot be overwritten by an older command
            moving = abs(cmd.v) > 1e-6 or abs(cmd.w) > 1e-6
            if self._applied_nonzero and not moving:
                self._log_zero(self.gate.status["limit"] or cmd.reason or "commanded zero")
            self._applied_nonzero = moving
            self._check_brain(f.t)
        t2 = time.monotonic()
        self._publish(f)
        t3 = time.monotonic()
        self.timing = dict(read=t1 - t0, gate_apply=t2 - t1, publish=t3 - t2)
        return f

    def _publish(self, f):
        lc = self.lc
        self.seq += 1
        p = self.peers
        if f.lidar is not None and f.lidar_new:
            p["lidar"].push("scan", (lambda s=f.lidar: pack_scan(s)))
            self.counts["scan"] += 1
        samples = [s for s in (f.imu_batch or ([f.imu] if f.imu is not None else [])) if s.t > self._imu_sent_t]
        if samples:
            self._imu_sent_t = samples[-1].t
            msg = dict(ch="imu", s=[nan_to_none(pack_imu(s)) for s in samples])
            p["imu"].push("imu", pack_json(msg))
            self.counts["imu"] += len(samples)
        if f.image is not None and f.image_new and f.t >= self._next_image:
            self._next_image = _next_due(self._next_image, f.t, lc["camera_hz"])
            detect = None
            fn = f.aux.get("detect")
            if fn is not None:
                detect = pack_detections(fn())
            img = f.image.copy()                           # the adapter may reuse its buffer
            t, intr = f.image_t or f.t, f.aux.get("cam_intr")
            p["camera"].push("image", lambda: pack_image(t, img, lc["jpeg_quality"], intr, detect))
            self.counts["image"] += 1
        if f.depth is not None and f.depth_new and f.t >= self._next_depth:
            self._next_depth = _next_due(self._next_depth, f.t, lc["depth_hz"])
            d = dataclasses.replace(f.depth, depth=f.depth.depth.copy())
            gray = f.aux.get("rs_gray")
            p["camera"].push("depth", lambda: pack_depth(d, lc["depth_stride"], gray))
            self.counts["depth"] += 1
        p["base"].push("state", pack_json(self._state(f)))
        self.counts["state"] += 1

    def _state(self, f):
        aux = {k: f.aux[k] for k in ("beats", "enc", "ch5", "imu_src", "cam_gravity", "cam_acc", "rear_tags", "rear_vo", "rear_jpg") if k in f.aux}
        aux["clock"] = float(f.t)                          # the clock of the times inside aux: ros_io.shift_aux moves them to ROS time
        st = dict(ch="state", t=float(f.t), seq=self.seq, manual=bool(f.manual), link_ok=bool(f.link_ok),
                  estop=bool(f.estop or self.gate.estop_local), imu_ok=bool(f.imu_ok), imu_yaw=f.imu_yaw,
                  imu=None if f.imu is None else pack_imu(f.imu),
                  wheels=None if f.wheels is None else [float(x) for x in f.wheels],
                  wheel_pos=None if f.wheel_pos is None else [float(x) for x in f.wheel_pos],
                  mech=mech_to_dict(f.mech, self._arm_ops), aux=aux,
                  truth=None if f.truth is None else [float(x) for x in f.truth], gate=self.gate.status)
        if f.t >= self._next_health:
            self._next_health = f.t + 0.5
            if self._health is None:
                self._health = self._read_health()          # the first one is synchronous: the brain never sees a state without it
            elif not self._health_busy:
                self._health_busy = True
                threading.Thread(target=self._refresh_health, daemon=True, name="io-health").start()
            st["health"] = self._health
        return nan_to_none(_jsonable(st))

    def _read_health(self):
        try:
            return _jsonable(self.io.health())
        except Exception as e:
            return dict(problems=[repr(e)])

    def _refresh_health(self):
        """health() may be slow (it asks every device): it runs here so a slow answer can never hold up the control loop and the state stream."""
        try:
            self._health = self._read_health()
        finally:
            self._health_busy = False

    def connected(self):
        return {r: p.connected for r, p in self.peers.items()}

    def close(self):
        self._safe_stop()
        for p in self.peers.values():
            p.stop()


def _next_due(due, t, hz):
    """The next send time that keeps the AVERAGE rate at `hz` even though the loop only looks every few ms; after a gap it restarts."""
    period = 1.0 / float(hz)
    return due + period if t - due < period else t + period


def _jsonable(o, depth=0):
    """Plain data only (health dicts carry numpy numbers, tuples, objects)."""
    if isinstance(o, dict):
        return {str(k): _jsonable(v, depth + 1) for k, v in o.items()} if depth < 8 else None
    if isinstance(o, (list, tuple)):
        return [_jsonable(v, depth + 1) for v in o] if depth < 8 else None
    if o is None or isinstance(o, (bool, int, float, str)):
        return o
    item = getattr(o, "item", None)
    if item is not None and getattr(o, "ndim", 1) == 0:
        return item()
    tolist = getattr(o, "tolist", None)
    if tolist is not None:
        return tolist()
    return str(o)

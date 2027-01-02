"""The link between the hardware host (io_server.py or the Webots controller) and the ROS 2 nodes. No ROS import here.

The ROS node LISTENS (Endpoint), the hardware host CONNECTS (Peer): WSL2 forwards Windows 127.0.0.1:<port> to a listener inside WSL, so
nothing is opened on the network and no firewall rule is needed. One TCP port per device node (ros.link.ports).

Frames are those of autonomy/telemetry.py: 4-byte length, then 'J' + JSON or 'B' + header + payload.
  host -> node: {ch: hello} (first), {ch: state}, {ch: imu}, B scan, B image, B depth
  node -> host: {cmd: drive}, {cmd: estop}, {cmd: arm, do: confirm_home | clear_stop | halt, id, why, seq} (answered in state.mech.ops)
All times are the SOURCE clock (simulator time, or time.monotonic() of the hardware host).
"""
import collections
import json
import math
import socket
import threading
import time
import zlib

import numpy as np

from . import auth
from .telemetry import pack_bin, pack_json, read_frame
from .types import ArmFeedback, DepthFrame, DriveCommand, ImuSample, LidarScan, MechStatus

ROLES = ("base", "lidar", "imu", "camera")
DEFAULT_PORTS = dict(base=8780, lidar=8781, imu=8782, camera=8783)
IMU_N = 16          # t, qw qx qy qz, gx gy gz, ax ay az, lx ly lz, cal (sys*1000+gyro*100+acc*10+mag), ts_us
NAN = float("nan")


def link_config(cfg):
    """The `ros.link` section with defaults (so a config without it still works)."""
    d = dict(host="127.0.0.1", bind="0.0.0.0", ports=dict(DEFAULT_PORTS), camera_hz=30.0, jpeg_quality=90, depth_hz=15.0, depth_stride=2,
             cmd_timeout_s=0.3, state_timeout_s=2.0, stream_timeout_s=dict(imu=1.0, lidar=1.0, camera=1.5), gate_margin_m=0.03, gate_scan_age_s=0.6, io_hz=50.0, reconnect_s=0.5)
    c = ((cfg.get("ros") or {}).get("link") or {})
    d.update({k: v for k, v in c.items() if k != "ports"})
    d["ports"].update(c.get("ports") or {})
    return d


# ---------------------------------------------------------------- IMU
def pack_imu(s):
    def three(v):
        return [float(x) for x in v] if v is not None else [NAN] * 3
    cal = s.cal or (3, 3, 3, 3)
    return [float(s.t)] + [float(x) for x in s.q] + three(s.gyro) + three(s.acc) + three(s.lin) \
        + [float(cal[0] * 1000 + cal[1] * 100 + cal[2] * 10 + cal[3]), float(s.ts_us or 0)]


def unpack_imu(a):
    a = [NAN if x is None else float(x) for x in a]
    if len(a) != IMU_N:
        raise ValueError(f"IMU sample needs {IMU_N} numbers, got {len(a)}")

    def three(i):
        v = tuple(a[i:i + 3])
        return None if any(math.isnan(x) for x in v) else v
    c = int(a[14]) if not math.isnan(a[14]) else 3333
    return ImuSample(t=a[0], q=tuple(a[1:5]), gyro=three(5), acc=three(8), lin=three(11),
                     cal=(c // 1000 % 10, c // 100 % 10, c // 10 % 10, c % 10), ts_us=int(a[15]) if not math.isnan(a[15]) else 0)


def nan_to_none(v):
    """JSON has no NaN: lists of floats go out with null."""
    if isinstance(v, float):
        return None if math.isnan(v) or math.isinf(v) else v
    if isinstance(v, (list, tuple)):
        return [nan_to_none(x) for x in v]
    if isinstance(v, dict):
        return {k: nan_to_none(x) for k, x in v.items()}
    return v


# ---------------------------------------------------------------- scan / image / depth
def pack_scan(scan):
    xy = np.asarray(scan.xy, np.float32).reshape(-1, 2)
    frac = None if scan.frac is None or len(scan.frac) != len(xy) else np.asarray(scan.frac, np.float32)
    h = dict(ch="scan", t=float(scan.t), t0=None if scan.t0 is None else float(scan.t0), n_raw=int(scan.n_raw), n=len(xy), frac=frac is not None)
    return pack_bin(h, xy.tobytes() + (b"" if frac is None else frac.tobytes()))


def unpack_scan(h, payload):
    n = int(h["n"])
    xy = np.frombuffer(payload, np.float32, count=2 * n).reshape(n, 2).astype(float)
    frac = np.frombuffer(payload, np.float32, count=n, offset=8 * n).astype(float) if h.get("frac") else None
    return LidarScan(t=float(h["t"]), xy=xy, n_raw=int(h.get("n_raw", n)), frac=frac, t0=h.get("t0"))


def encode_jpeg(img, quality):
    import cv2
    if img.ndim == 3 and img.shape[2] == 4:
        img = cv2.cvtColor(img, cv2.COLOR_BGRA2BGR)
    ok, buf = cv2.imencode(".jpg", img, [cv2.IMWRITE_JPEG_QUALITY, int(quality)])
    if not ok:
        raise ValueError("jpeg encode failed")
    return buf.tobytes()


def pack_image(t, img, quality, intr=None, detect=None):
    h = dict(ch="image", t=float(t), w=int(img.shape[1]), h=int(img.shape[0]),
             intr=None if intr is None else [float(x) for x in intr], detect=detect)
    return pack_bin(h, encode_jpeg(img, quality))


def pack_detections(dets):
    return [[d.kind, float(d.conf), [float(x) for x in d.box], d.name] for d in dets]


def unpack_detections(rows):
    from .yolo import Detection
    return [Detection(k, c, b, n) for k, c, b, n in rows]


def pack_depth(d, stride=1, gray=None):
    """DepthFrame -> uint16 millimetres, zlib level 1, every `stride`-th pixel (intrinsics scaled with it). `gray` = the registered VIO
    image (t, gray, (w, h, fx, fy, cx, cy), name), sent whole when present."""
    s = max(1, int(stride))
    z = np.asarray(d.depth, np.float32)[::s, ::s]
    mm = np.where(np.isfinite(z) & (z > 0), np.minimum(z * 1000.0 + 0.5, 65535.0), 0.0).astype(np.uint16)
    body = zlib.compress(mm.tobytes(), 1)
    h = dict(ch="depth", t=float(d.t), w=int(mm.shape[1]), h=int(mm.shape[0]), fx=d.fx / s, fy=d.fy / s, cx=d.cx / s, cy=d.cy / s, zn=len(body))
    if gray is not None:
        t, g, intr, name = gray
        gb = zlib.compress(np.ascontiguousarray(g, np.uint8).tobytes(), 1)
        h["gray"] = dict(t=float(t), w=int(g.shape[1]), h=int(g.shape[0]), intr=[float(x) for x in intr], name=str(name))
        body += gb
    return pack_bin(h, body)


def unpack_depth(h, payload):
    """-> (DepthFrame, gray tuple or None)."""
    zn = int(h["zn"])
    mm = np.frombuffer(zlib.decompress(payload[:zn]), np.uint16).reshape(int(h["h"]), int(h["w"]))
    d = DepthFrame(t=float(h["t"]), depth=mm.astype(np.float32) / 1000.0, fx=h["fx"], fy=h["fy"], cx=h["cx"], cy=h["cy"])
    gray = None
    g = h.get("gray")
    if g:
        img = np.frombuffer(zlib.decompress(payload[zn:]), np.uint8).reshape(int(g["h"]), int(g["w"]))
        gray = (g["t"], img, tuple(g["intr"]), g["name"])
    return d, gray


# ---------------------------------------------------------------- drive command
DRIVE_FIELDS = ("v", "w", "mech_action", "mech_seq", "arm_servo", "arm_speed_dps", "reason", "pwm_override", "retrace", "pivot_clear", "pulse_duty")


def drive_to_dict(cmd, estop=False, t=0.0):
    d = {k: getattr(cmd, k) for k in DRIVE_FIELDS}
    d.update(cmd="drive", estop=bool(estop), t=float(t))
    return nan_to_none(d)


def dict_to_drive(d):
    """Garbage from the wire never becomes motion: a non-finite or missing speed is zero."""
    def num(v):
        try:
            v = float(v)
        except (TypeError, ValueError):
            return 0.0
        return v if math.isfinite(v) else 0.0
    pwm = d.get("pwm_override")
    return DriveCommand(v=num(d.get("v")), w=num(d.get("w")), mech_action=d.get("mech_action") or None, mech_seq=int(num(d.get("mech_seq"))),
                        arm_servo=d.get("arm_servo") or None, arm_speed_dps=num(d.get("arm_speed_dps")), reason=str(d.get("reason") or ""),
                        pwm_override=None if not pwm else int(num(pwm)), retrace=bool(d.get("retrace")), pivot_clear=bool(d.get("pivot_clear")),
                        pulse_duty=min(max(num(d.get("pulse_duty")), 0.0), 1.0))


# ---------------------------------------------------------------- mechanism board: status, arm feedback, the operator's word
ARM_WORDS = ("confirm_home", "clear_stop", "halt")
_ARM_FIELDS = ("state", "limits_ok", "nack", "ovl", "block", "lost", "link_gen", "fold_only")


def mech_to_dict(m, ops=()):
    """MechStatus -> plain data. ops = [[id, why], ...]: the host's answers to the last confirm_home / clear_stop ("" = done)."""
    d = dict(state=m.state, seq=m.seq, action=m.action, result=m.result, ops=[list(o) for o in ops], arm=None)
    a = m.arm
    if a is not None:
        d["arm"] = dict({k: getattr(a, k) for k in _ARM_FIELDS}, servo_deg=None if a.servo_deg is None else [float(x) for x in a.servo_deg],
                        cur=[[s.ts_ms, s.left_mA, s.right_mA, s.total_mA, s.mV, s.t] for s in a.cur])
    return d


def dict_to_mech(d, cur=()):
    """-> MechStatus. `cur` = CurSamples to attach (dict_to_cur: collected over several states by the receiver)."""
    d = d or {}
    a = d.get("arm")
    fb = None if not a else ArmFeedback(servo_deg=a.get("servo_deg"), cur=list(cur), **{k: a[k] for k in _ARM_FIELDS if k in a})
    return MechStatus(d.get("state", "unavailable"), int(d.get("seq", 0)), d.get("action", ""), d.get("result", ""), arm=fb)


def dict_to_cur(d, shift=0.0):
    """The current samples of one state message, their times moved by `shift` (host clock -> ROS time)."""
    from .arm.protocol import CurSample
    rows = ((d or {}).get("arm") or {}).get("cur") or []
    return [CurSample(int(r[0]), *[NAN if x is None else float(x) for x in r[1:5]], t=float(r[5]) + shift if r[5] else 0.0) for r in rows]


def arm_word(d):
    """A message of the brain -> the checked {cmd: arm} message for the host. ValueError for anything else."""
    if not isinstance(d, dict) or d.get("do") not in ARM_WORDS:
        raise ValueError(f"unknown arm message {d!r}")
    return dict(cmd="arm", do=d["do"], id=str(d.get("id") or ""), why=str(d.get("why") or ""), seq=int(d.get("seq") or 0))


# ---------------------------------------------------------------- 2D transforms (TF map -> odom)
def map_to_odom(map_base, odom_base):
    """map_T_odom from map_T_base (pose filter) and odom_T_base (odometry): both (x, y, yaw). map_T_odom o odom_T_base == map_T_base."""
    yaw = math.atan2(math.sin(map_base[2] - odom_base[2]), math.cos(map_base[2] - odom_base[2]))
    c, s = math.cos(yaw), math.sin(yaw)
    return (map_base[0] - (c * odom_base[0] - s * odom_base[1]), map_base[1] - (s * odom_base[0] + c * odom_base[1]), yaw)


def to_world(pose, pts):
    """Robot-frame points (N, 2) -> the frame `pose` = (x, y, yaw) is expressed in."""
    pts = np.asarray(pts, float).reshape(-1, 2)
    c, s = math.cos(pose[2]), math.sin(pose[2])
    return pts @ np.array([[c, s], [-s, c]]) + np.array([pose[0], pose[1]])


# ---------------------------------------------------------------- sockets
class Endpoint:
    """The ROS node's side: listens on one port, serves one peer at a time (a new connection replaces the old one)."""

    def __init__(self, port, on_frame, bind="0.0.0.0", token="", on_link=None, log=lambda m: None, join_timeout_s=2.0):
        self.port, self.on_frame, self.bind, self.token = int(port), on_frame, bind, token
        self.on_link, self.log = on_link, log
        self.join_timeout_s = float(join_timeout_s)       # stop() waits this long per thread; a stuck callback must not hang shutdown
        self.hello = {}
        self._srv = self._sock = None
        self._send_lock = threading.Lock()
        self._readers_lock = threading.Lock()
        self._readers = []
        self._accept_thread = None
        self._run = False

    @property
    def connected(self):
        return self._sock is not None

    def start(self):
        s = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        s.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        s.bind((self.bind, self.port))
        s.listen(2)
        s.settimeout(0.3)
        self._srv, self._run = s, True
        self.port = s.getsockname()[1]
        self._accept_thread = threading.Thread(target=self._accept, daemon=True, name=f"link-accept-{self.port}")
        self._accept_thread.start()
        return self

    def _accept(self):
        while self._run:
            try:
                c, addr = self._srv.accept()
            except socket.timeout:
                continue
            except OSError:
                return
            c.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
            c.settimeout(None)
            reader = threading.Thread(target=self._reader, args=(c, addr), daemon=True, name=f"link-read-{self.port}")
            with self._readers_lock:
                self._readers.append(reader)
            reader.start()

    def _reader(self, c, addr):
        try:
            h, _ = read_frame(c)
            if h.get("ch") != "hello" or (self.token and not auth.tokens_match(h.get("token"), self.token)):
                self.log(f"link: refused a connection from {addr[0]} (no valid hello)")
                return
            old, self._sock, self.hello = self._sock, c, h
            if old is not None:
                _close(old)
            self.log(f"link: hardware host connected on port {self.port} (source {h.get('source')})")
            if self.on_link:
                self.on_link(True, h)
            while self._run and self._sock is c:
                h, payload = read_frame(c)
                try:
                    self.on_frame(h, payload)
                except Exception as e:                    # a bad message must not end the link
                    self.log(f"link: message {h.get('ch')} failed: {e!r}")
        except (OSError, ValueError, ConnectionError, json.JSONDecodeError):
            pass
        finally:
            _close(c)
            if self._sock is c:
                self._sock = None
                self.log(f"link: hardware host disconnected (port {self.port})")
                if self.on_link:
                    self.on_link(False, {})
            with self._readers_lock:
                self._readers = [thread for thread in self._readers if thread is not threading.current_thread()]

    def send(self, obj):
        c = self._sock
        if c is None:
            return False
        try:
            with self._send_lock:
                c.sendall(pack_json(obj))
            return True
        except OSError:
            _close(c)
            return False

    def stop(self):
        self._run = False
        for s in (self._sock, self._srv):
            if s is not None:
                _close(s)
        self._sock = self._srv = None
        accept = self._accept_thread
        with self._readers_lock:
            readers = list(self._readers)
        for th in ([accept] if accept is not None else []) + readers:
            if th is threading.current_thread():
                continue
            th.join(timeout=self.join_timeout_s)
            if th.is_alive():
                self.log(f"link {self.port}: thread {th.name} still running after {self.join_timeout_s:.1f} s "
                         "(a callback is blocked); shutting down anyway")


class Peer:
    """The hardware host's side: connects to one node, reconnects for ever. push() never blocks the control loop: the writer thread
    sends, and encodes lazily (a callable is turned into bytes on that thread). Old frames of a channel are dropped when it is slow."""

    def __init__(self, host, port, hello, on_cmd=None, on_link=None, reconnect_s=0.5, depth=dict(imu=200)):
        self.host, self.port, self.hello = host, int(port), hello
        self.on_cmd, self.on_link, self.reconnect_s = on_cmd, on_link, reconnect_s
        self.depth = depth
        self.q = {}
        self.cond = threading.Condition()
        self._sock = None
        self._run = False
        self.dropped = 0
        self.errors = 0

    @property
    def connected(self):
        return self._sock is not None

    def start(self):
        self._run = True
        threading.Thread(target=self._loop, daemon=True, name=f"peer-{self.port}").start()
        return self

    def push(self, ch, data):
        if self._sock is None:
            return
        with self.cond:
            q = self.q.get(ch)
            if q is None:
                q = self.q[ch] = collections.deque(maxlen=int(self.depth.get(ch, 2)))
            if len(q) == q.maxlen:
                self.dropped += 1
            q.append(data)
            self.cond.notify()

    def _pop(self):
        with self.cond:
            while self._run and self._sock is not None:
                for ch, q in self.q.items():
                    if q:
                        item = q.popleft()
                        self.q[ch] = self.q.pop(ch)          # round robin: this channel goes to the back
                        return item
                self.cond.wait(0.2)
        return None

    def _loop(self):
        while self._run:
            try:
                c = socket.create_connection((self.host, self.port), timeout=2.0)
                c.settimeout(None)
                c.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
                c.sendall(pack_json(dict(self.hello, ch="hello")))
            except OSError:
                time.sleep(self.reconnect_s)
                continue
            self.q.clear()
            self._sock = c
            if self.on_link:
                self.on_link(True)
            reader = threading.Thread(target=self._reader, args=(c,), daemon=True, name=f"peer-read-{self.port}")
            reader.start()
            try:
                while self._run and self._sock is c:
                    item = self._pop()
                    if item is None:
                        continue
                    if callable(item):
                        try:
                            item = item()                    # encode here: a failed frame is skipped, never the end of the sender
                        except Exception as e:               # noqa: BLE001 (cv2.error and friends are not ValueError)
                            self.errors += 1
                            if self.errors <= 3 or self.errors % 100 == 0:
                                print(f"link {self.port}: encoding a frame failed ({self.errors} so far): {e!r}", flush=True)
                            continue
                    c.sendall(item)
            except (OSError, ValueError):
                pass
            self._drop(c)
            reader.join(timeout=1.0)
            time.sleep(self.reconnect_s)

    def _reader(self, c):
        try:
            while self._run:
                h, _ = read_frame(c)
                if self.on_cmd:
                    self.on_cmd(h)
        except (OSError, ValueError, ConnectionError, json.JSONDecodeError):
            pass
        self._drop(c)

    def _drop(self, c):
        _close(c)
        if self._sock is c:
            self._sock = None
            if self.on_link:
                self.on_link(False)
            with self.cond:
                self.cond.notify_all()

    def stop(self):
        self._run = False
        c = self._sock
        if c is not None:
            self._drop(c)


def _close(s):
    try:
        s.shutdown(socket.SHUT_RDWR)
    except OSError:
        pass
    try:
        s.close()
    except OSError:
        pass

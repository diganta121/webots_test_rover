"""Real-rover adapter: motor ESP32 (your motor_esp32.ino protocol), Delta2C LiDAR ESP32 (serial or TCP),
optional IMU lines, optional mechanism ESP32, and a USB webcam."""
import math
import socket
import sys
import threading
import time

import cv2
import numpy as np

import os
sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
from autonomy.delta2c import Delta2CStream
from autonomy.mathutil import clamp
from autonomy.types import DriveCommand, MechStatus, SensorFrame


# ----------------------------------------------------------------------------- links
class LineLink:
    """Text line transport with a background reader. Subclasses implement _open/_read/_write/_close."""

    def __init__(self, name):
        self.name = name
        self.lines = []
        self.lock = threading.Lock()
        self.alive = False
        self.on_line = None
        self.rx_bytes = 0
        self.error = ""

    def start(self):
        self._open()
        self.alive = True
        threading.Thread(target=self._loop, daemon=True, name=f"link-{self.name}").start()
        return self

    def _loop(self):
        buf = b""
        while self.alive:
            try:
                chunk = self._read()
            except Exception as e:
                self.error = repr(e)
                self.alive = False
                break
            if not chunk:
                time.sleep(0.002)
                continue
            self.rx_bytes += len(chunk)
            buf += chunk
            if len(buf) > 65536:
                buf = buf[-4096:]
            while b"\n" in buf:
                line, buf = buf.split(b"\n", 1)
                text = line.decode("ascii", "ignore").strip("\r")
                if self.on_line:
                    self.on_line(text)
                else:
                    with self.lock:
                        self.lines.append(text)
                        self.lines = self.lines[-500:]

    def write_line(self, s):
        try:
            self._write((s + "\n").encode("ascii"))
        except Exception as e:
            self.error = repr(e)
            self.alive = False

    def drain(self):
        with self.lock:
            out, self.lines = self.lines, []
        return out

    def close(self):
        self.alive = False
        try:
            self._close()
        except Exception:
            pass


class SerialLink(LineLink):
    def __init__(self, port, baud):
        super().__init__(port)
        self.port, self.baud = port, baud
        self.ser = None

    def _open(self):
        import serial
        self.ser = serial.Serial(self.port, self.baud, timeout=0.01, write_timeout=0.2)

    def _read(self):
        n = self.ser.in_waiting
        return self.ser.read(n if n else 1) if n else b""

    def _write(self, data):
        self.ser.write(data)

    def _close(self):
        self.ser.close()


class TcpLink(LineLink):
    def __init__(self, host, port):
        super().__init__(f"{host}:{port}")
        self.host, self.port = host, port
        self.sock = None

    def _open(self):
        self.sock = socket.create_connection((self.host, self.port), timeout=4.0)
        self.sock.settimeout(0.01)

    def _read(self):
        try:
            d = self.sock.recv(8192)
            if d == b"":
                raise ConnectionError("TCP closed by LiDAR ESP32")
            return d
        except socket.timeout:
            return b""

    def _write(self, data):
        self.sock.sendall(data)

    def _close(self):
        self.sock.close()


def open_link(spec, baud):
    if spec.startswith("tcp://"):
        host, port = spec[6:].split(":")
        return TcpLink(host, int(port)).start()
    return SerialLink(spec, baud).start()


def _link_failure_message(role, spec, error):
    detail = repr(error)
    if "permissionerror(13" in detail.lower() or "access is denied" in detail.lower():
        return (f"{role} link failed: cannot open {spec}; the port is in use or access was denied. "
                f"Close any serial monitor or other rover process using {spec}, then try again. ({detail})")
    return f"{role} link failed: {detail}"


def list_serial_ports():
    try:
        from serial.tools import list_ports
        return [p.device for p in list_ports.comports()]
    except Exception:
        return []


# ----------------------------------------------------------------------------- motor ESP32
class MotorEsp32:
    """Speaks the protocol of motor_esp32.ino:  HELLO,1 | DRIVE,seq,l,r | STOP,seq  ->  RC,ch5,l,r  ACK/ERR lines.
    The firmware stops by itself after 300 ms without DRIVE, so we resend at cmd_hz and add a host deadman."""

    def __init__(self, link, cfg):
        self.link, self.cfg = link, cfg
        self.h = cfg["hardware"]
        self.seq = 0
        self.rc = (0, 0, 0)
        self.rc_t = 0.0
        self.tele_t = 0.0
        self.acks = self.errs = 0
        self.last_err = ""
        self.target = (0, 0, 0.0)          # target pwm left/right, time stamp
        self.cur = [0.0, 0.0]
        self.sent = (0, 0)
        self.stop_flag = False
        self._run = True
        link.on_line = self._on_line
        threading.Thread(target=self._sender, daemon=True, name="motor-sender").start()

    def _on_line(self, s):
        self.tele_t = time.time()
        if s.startswith("RC,"):
            try:
                p = s.split(",")
                self.rc, self.rc_t = (int(p[1]), int(p[2]), int(p[3])), time.time()
            except (ValueError, IndexError):
                pass
        elif s.startswith("ACK,"):
            self.acks += 1
        elif s.startswith("ERR,"):
            self.errs += 1
            self.last_err = s

    @property
    def manual(self):
        ch5, _, _ = self.rc
        return (time.time() - self.rc_t) < 0.5 and ch5 > 1500

    @property
    def rc_valid(self):
        return (time.time() - self.rc_t) < 0.5 and self.rc[0] != 0

    @property
    def link_ok(self):
        return self.link.alive and (time.time() - self.tele_t) < self.cfg["safety"]["link_timeout_s"]

    def set_pwm(self, left, right):
        self.target = (clamp(left, -255, 255), clamp(right, -255, 255), time.time())

    def emergency_stop(self):
        self.target = (0, 0, time.time())
        self.cur = [0.0, 0.0]
        self.seq += 1
        self.link.write_line(f"STOP,{self.seq}")

    def _ramp(self, i, tgt, dt):
        h, cur = self.h, self.cur[i]
        if cur != 0 and tgt * cur < 0:
            tgt = 0.0                                          # reversing: go through zero first
        pmin = h["pwm_min"]
        if abs(tgt) > abs(cur):                                 # speeding up: steep ramp above the motor deadband
            if abs(cur) < pmin and tgt != 0:
                cur = math.copysign(pmin, tgt)                  # jump over the deadband, it cannot be ramped
            cur = cur + clamp(tgt - cur, -h["ramp_up_pwm_s"] * dt, h["ramp_up_pwm_s"] * dt)
        else:                                                   # slowing down: steeper ramp
            cur = cur + clamp(tgt - cur, -h["ramp_down_pwm_s"] * dt, h["ramp_down_pwm_s"] * dt)
            if 0 < abs(cur) < pmin:
                cur = 0.0
        self.cur[i] = cur
        return int(round(cur))

    def _sender(self):
        period = 1.0 / self.h["cmd_hz"]
        last = time.time()
        while self._run:
            time.sleep(period)
            now = time.time()
            dt, last = now - last, now
            if not self.link.alive:
                continue
            tl, tr, ts = self.target
            if now - ts > self.h["deadman_s"]:                 # host deadman: nobody is commanding
                tl = tr = 0
            l, r = self._ramp(0, tl, dt), self._ramp(1, tr, dt)
            self.seq += 1
            if l == 0 and r == 0 and tl == 0 and tr == 0:
                self.link.write_line(f"STOP,{self.seq}")
            else:
                self.link.write_line(f"DRIVE,{self.seq},{l},{r}")
            self.sent = (l, r)

    def handshake(self, timeout=1.5):
        t0 = time.time()
        while time.time() - t0 < timeout:
            self.link.write_line("HELLO,1")
            time.sleep(0.25)
            if self.tele_t:
                return True
        return False

    def close(self):
        self._run = False
        for _ in range(3):
            self.link.write_line("STOP,0")
            time.sleep(0.02)
        self.link.close()


# ----------------------------------------------------------------------------- mechanism ESP32
class MechanismEsp32:
    """HELLO,1 -> HELLO_ACK,1,ESP32_MECHANISM,1 ; ACTION,seq,ARM_DOWN|ARM_UP|DUMP -> ACK,ACTION,seq ... DONE,seq,NAME | NACK,seq,CODE"""

    def __init__(self, link):
        self.link = link
        self.st = MechStatus("idle")
        self.last_seq = 0
        link.on_line = self._on_line

    def _on_line(self, s):
        p = s.split(",")
        if p[0] == "DONE" and len(p) >= 3:
            self.st = MechStatus("idle", int(p[1]), p[2], "DONE")
        elif p[0] == "NACK" and len(p) >= 3:
            self.st = MechStatus("error", int(p[1]), self.st.action, p[2])

    def request(self, action, seq):
        if seq == self.last_seq:
            return                                             # never replay a command (review: idempotent)
        self.last_seq = seq
        self.st = MechStatus("busy", seq, action, "")
        self.link.write_line(f"ACTION,{seq},{action}")

    def abort(self):
        self.link.write_line(f"ABORT,{self.last_seq}")

    def close(self):
        self.link.close()


# ----------------------------------------------------------------------------- camera
class Webcam:
    def __init__(self, cfg):
        import cv2
        self.cv2 = cv2
        c = cfg["camera"]
        idx = cfg["hardware"]["camera_index"]
        self.cap = cv2.VideoCapture(idx, cv2.CAP_DSHOW) if sys.platform.startswith("win") else cv2.VideoCapture(idx)
        self.cap.set(cv2.CAP_PROP_FRAME_WIDTH, c["width"])
        self.cap.set(cv2.CAP_PROP_FRAME_HEIGHT, c["height"])
        self.cap.set(cv2.CAP_PROP_BUFFERSIZE, 1)
        self.frame, self.id, self.ok = None, 0, False
        self._run = True
        threading.Thread(target=self._loop, daemon=True, name="camera").start()

    def _loop(self):
        while self._run:
            ok, f = self.cap.read()
            if ok:
                self.frame, self.id, self.ok = f, self.id + 1, True
            else:
                self.ok = False
                time.sleep(0.05)

    def close(self):
        self._run = False
        self.cap.release()


# ----------------------------------------------------------------------------- the adapter
class HardwareIO:
    def __init__(self, cfg, log=print):
        self.cfg, self.h, self.log = cfg, cfg["hardware"], log
        self.motor = self.mech = self.cam = None
        self.lidar_link = None
        self.stream = Delta2CStream(cfg)
        self.imu_link = None
        self.last_cam_id = 0
        self.problems = []
        self.t0 = time.time()
        self.cmd_seq_done = 0
        self.truth = None

    # ------------------------------------------------------------ connect
    def connect(self):
        h, cfg = self.h, self.cfg
        ports = list_serial_ports()
        self.log(f"serial ports: {ports}")
        used = set()
        # --- motor ESP32 (HELLO,1 handshake)
        mport = h["motor_port"]
        cands = [mport] if mport not in (None, "auto") else ports
        for p in cands:
            try:
                link = SerialLink(p, h["motor_baud"]).start()
                time.sleep(1.6)                              # opening a port usually resets an ESP32 dev board
                m = MotorEsp32(link, cfg)
                if m.handshake(1.5):
                    self.motor = m
                    used.add(p)
                    self.log(f"motor ESP32 on {p}")
                    break
                m._run = False
                link.close()
            except Exception as e:
                self.log(f"  {p}: {e!r}")
        if self.motor is None:
            self.problems.append("motor ESP32 not found (check USB, port in config hardware.motor_port)")
        # --- LiDAR ESP32 (serial at 921600 or tcp://)
        lport = h["lidar_port"]
        try:
            if lport and lport.startswith("tcp://"):
                self.lidar_link = open_link(lport, 0)
            else:
                for p in ([lport] if lport not in (None, "auto") else [x for x in ports if x not in used]):
                    link = SerialLink(p, h["lidar_baud"]).start()
                    probe = Delta2CStream(cfg)
                    link.on_line = lambda s, pr=probe: pr.feed_line(s)
                    time.sleep(2.5)
                    if probe.lines > 5 and (probe.cur or probe.last_scan is not None or probe.status or probe.stat):
                        self.lidar_link, used = link, used | {p}
                        self.log(f"LiDAR ESP32 on {p}")
                        break
                    link.close()
            if self.lidar_link:
                self.lidar_link.on_line = lambda s: self.stream.feed_line(s)
            else:
                self.problems.append("LiDAR ESP32 not found (set hardware.lidar_port: COMx or tcp://192.168.4.1:8888)")
        except Exception as e:
            self.problems.append(_link_failure_message("LiDAR", lport, e))
        # --- optional separate IMU port
        if h.get("imu_port"):
            try:
                self.imu_link = open_link(h["imu_port"], h["imu_baud"])
                self.imu_link.on_line = lambda s: self.stream.feed_line(s)
            except Exception as e:
                self.problems.append(f"IMU link failed: {e!r}")
        # --- mechanism ESP32 (only when the stage needs it)
        if cfg["features"]["mechanism"]:
            mp = h["mechanism_port"]
            for p in ([mp] if mp not in (None, "auto") else [x for x in ports if x not in used]):
                try:
                    link = SerialLink(p, h["mechanism_baud"]).start()
                    got = []
                    link.on_line = got.append
                    time.sleep(1.6)
                    link.write_line("HELLO,1")
                    time.sleep(0.6)
                    if any("ESP32_MECHANISM" in g for g in got):
                        self.mech = MechanismEsp32(link)
                        self.log(f"mechanism ESP32 on {p}")
                        break
                    link.close()
                except Exception:
                    pass
            if self.mech is None:
                self.problems.append("mechanism ESP32 not found: mechanism actions will be skipped as NACK")
        # --- camera
        if cfg["features"]["camera"]:
            try:
                self.cam = Webcam(cfg)
                if not self.cam.cap.isOpened():
                    self.problems.append(f"camera index {h['camera_index']} did not open (set hardware.camera_index)")
            except Exception as e:
                self.problems.append(f"camera failed: {e!r}")
        return self

    # ------------------------------------------------------------ frame
    def read_frame(self):
        cfg = self.cfg
        f = SensorFrame(t=time.monotonic())
        if self.cam is not None and self.cam.ok and self.cam.id != self.last_cam_id:
            self.last_cam_id = self.cam.id
            fr_ = self.cam.frame
            if self.cfg["camera"].get("rotate_180"):
                fr_ = cv2.rotate(fr_, cv2.ROTATE_180)
            f.image, f.image_new = fr_, True
        scan = self.stream.take_scan()
        if scan is not None:
            f.lidar, f.lidar_new = scan, True
            scan.t = f.t
        imu = self.stream.take_imu()
        if imu is not None:
            ic = cfg["imu"]
            f.imu_yaw = imu["yaw"]
            f.imu_ok = imu["gyro"] >= ic["min_gyro_cal"] and imu["sys"] >= ic["min_sys_cal"]
            self._imu_last = (f.imu_yaw, f.imu_ok, f.t)
        elif getattr(self, "_imu_last", None) and f.t - self._imu_last[2] < 0.2:
            f.imu_yaw, f.imu_ok = self._imu_last[0], self._imu_last[1]       # hold last sample between IMU lines
        if self.motor is not None:
            f.manual, f.link_ok = self.motor.manual, self.motor.link_ok
        else:
            f.link_ok = False
        if self.mech is not None:
            f.mech = self.mech.st
        else:
            f.mech = MechStatus("unavailable")
        return f

    # ------------------------------------------------------------ actuation
    def mix(self, cmd):
        """(v, w) -> (left_pwm, right_pwm) honouring the left/right fixes. See config hardware.*"""
        h, rb = self.h, self.cfg["robot"]
        v, w = cmd.v, cmd.w
        if h["invert_turn"]:
            w = -w
        if cmd.pwm_override and abs(v) < 1e-3 and abs(w) > 1e-3:            # pivot with a raw PWM (search turn knob)
            p = float(cmd.pwm_override)
            l, r = -math.copysign(p, w), math.copysign(p, w)
        else:
            vl, vr = v - w * rb["track_width_m"] / 2.0, v + w * rb["track_width_m"] / 2.0
            ul, ur = vl / h["full_pwm_speed_mps"], vr / h["full_pwm_speed_mps"]
            m = max(abs(ul), abs(ur), 1.0)
            ul, ur = ul / m, ur / m

            def to_pwm(u):
                if abs(u) < 0.02:
                    return 0.0
                return math.copysign(h["pwm_min"] + (h["pwm_max"] - h["pwm_min"]) * abs(u), u)
            l, r = to_pwm(ul), to_pwm(ur)
        if h["swap_sides"]:
            l, r = r, l
        if h["invert_left"]:
            l = -l
        if h["invert_right"]:
            r = -r
        return l, r

    def apply(self, cmd):
        if self.motor is not None:
            l, r = self.mix(cmd)
            self.motor.set_pwm(l, r)
        if cmd.mech_action and cmd.mech_seq:
            if self.mech is not None:
                self.mech.request(cmd.mech_action, cmd.mech_seq)
            else:
                self.cmd_seq_done = cmd.mech_seq

    def emergency_stop(self):
        if self.motor is not None:
            self.motor.emergency_stop()
        if self.mech is not None:
            self.mech.abort()

    # ------------------------------------------------------------ misc
    def health(self):
        now = time.time()
        lb = self.h["lidar_baud"] if self.lidar_link and self.lidar_link.__class__.__name__ == "SerialLink" else None
        d = dict(
            motor=dict(connected=self.motor is not None, link_ok=bool(self.motor and self.motor.link_ok),
                       ch5=self.motor.rc[0] if self.motor else None, rc_valid=bool(self.motor and self.motor.rc_valid),
                       manual=bool(self.motor and self.motor.manual), sent_pwm=list(self.motor.sent) if self.motor else None,
                       acks=self.motor.acks if self.motor else 0, errs=self.motor.errs if self.motor else 0, last_err=self.motor.last_err if self.motor else ""),
            lidar=dict(connected=self.lidar_link is not None, **self.stream.health(lb, now), status=self.stream.status[-3:], net=self.stream.net[-2:]),
            camera=dict(connected=self.cam is not None, ok=bool(self.cam and self.cam.ok)),
            mechanism=dict(connected=self.mech is not None),
            problems=list(self.problems))
        return d

    def raw_scan(self):
        return self.stream.last_scan_raw

    def raw_imu(self):
        return self.stream.imu

    def close(self):
        for x in (self.motor, self.mech, self.cam, self.lidar_link, self.imu_link):
            try:
                x and x.close()
            except Exception:
                pass

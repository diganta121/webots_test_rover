"""Real-rover adapter: motor ESP32 (your motor_esp32.ino protocol), Delta2C LiDAR ESP32 (serial or TCP),
optional IMU lines, optional mechanism ESP32, and a USB webcam."""
import collections
import glob
import math
import socket
import sys
import threading
import time

import numpy as np

import os
sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
from autonomy.bno085 import Bno085Imu
import cv2  # noqa: E402  (after autonomy: it picks the OpenCV that works on Ubuntu)
from autonomy.delta2c import Delta2CStream
from autonomy.rplidar import RPLidarDevice, RPLidarStream
from autonomy.linetap import LineTap
from autonomy.mathutil import clamp
from autonomy.mixer import mix as mix_pwm
from autonomy.types import DepthFrame, DriveCommand, MechStatus, SensorFrame


# ----------------------------------------------------------------------------- links
# Jetson CSI camera (camera.backend: gstreamer, camera.gstreamer empty). For a USB camera through GStreamer use e.g.
# "v4l2src device=/dev/video{index} ! image/jpeg,width={width},height={height},framerate={fps}/1 ! jpegdec ! videoconvert ! video/x-raw,format=BGR ! appsink drop=1"
GST_CSI = ("nvarguscamerasrc sensor-id={index} ! video/x-raw(memory:NVMM),width={width},height={height},framerate={fps}/1 ! "
           "nvvidconv ! video/x-raw,format=BGRx ! videoconvert ! video/x-raw,format=BGR ! appsink drop=1 max-buffers=1")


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
        self.handler_errors = 0                              # lines whose handler raised (shown as the link error)
        self.tap = LineTap(name, 200)                        # last lines both ways (dashboard traffic panel)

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
                self.tap.rx(text)
                if self.on_line:
                    try:                                    # a bad line must never kill the reader (it did: the link stayed
                        self.on_line(text)                  # 'alive' and silently read nothing more; tests/test_robustness.py)
                    except Exception as e:
                        self.handler_errors += 1
                        self.error = f"line handler failed on {text[:60]!r}: {e!r}"
                else:
                    with self.lock:
                        self.lines.append(text)
                        self.lines = self.lines[-500:]

    def write_line(self, s):
        self.tap.tx(s)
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


SENSOR_DATA_PREFIXES = ("P,", "SCAN,", "IMU,", "STAT,", "ENC,")      # counted, not stored (LiDAR points / IMU samples)


def open_link(spec, baud):
    if spec.startswith("tcp://"):
        host, port = spec[6:].split(":")
        link = TcpLink(host, int(port))
    else:
        link = SerialLink(spec, baud)
    link.tap.data_prefixes = SENSOR_DATA_PREFIXES
    return link.start()


def list_serial_ports():
    try:
        from serial.tools import list_ports
        # Linux lists 32 /dev/ttyS* that do not exist (no hardware id). Trying each took 91 s before the USB port (2026-12-26). By name in the settings they still work.
        return [p.device for p in list_ports.comports() if not (p.device.startswith("/dev/ttyS") and p.hwid in (None, "", "n/a"))]
    except Exception:
        return []


def find_camera(name, sys_dir="/sys/class/video4linux"):
    """/dev/videoN whose name contains `name` (hardware.camera_name) -> (index or None, [names of all cameras]). Linux only: elsewhere (None, [])."""
    seen, hit = [], None
    for d in sorted(glob.glob(os.path.join(sys_dir, "video*")), key=lambda p: int("".join(filter(str.isdigit, os.path.basename(p))) or 0)):
        try:
            with open(os.path.join(d, "name"), encoding="utf-8") as a, open(os.path.join(d, "index"), encoding="utf-8") as b:
                label, first = a.read().strip(), b.read().strip() == "0"          # index 1, 2 ... = metadata nodes of the same camera
        except OSError:
            continue
        if first:
            seen.append(label)
            if hit is None and name.lower() in label.lower():
                hit = int(os.path.basename(d)[5:])
    return hit, seen


def make_lidar_stream(cfg):
    """lidar.kind: delta2c (text lines from the sensor ESP32) | rplidar (binary RPLIDAR protocol)."""
    return RPLidarStream(cfg) if str(cfg["lidar"].get("kind", "delta2c")).lower() == "rplidar" else Delta2CStream(cfg)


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
        self._pulse_t0 = None               # hardware.pulse_on_s: when the motion now driven began
        self.duty = 0.0                     # DriveCommand.pulse_duty: on-share of the pulse period for this command (0 = as configured)
        self._run = True
        self.sender_t = time.monotonic()          # heartbeat of the sender thread (watchdog)
        # ---- wheel encoders (motor_esp32_v2: ENC,ts_ms,fl,fr,rl,rr = cumulative signed x4 counts since the board booted)
        self.enc = None                           # last counts (4 ints) as sent by the board
        self.enc_swap = False                     # encoders.swap_sides as it was at the last line
        self.enc_ts_ms = None
        self.enc_t = 0.0                          # host monotonic time of the last ENC line
        self.enc_zero = None                      # counts at the first line: wheel angles start at 0 whatever the board's uptime
        self.enc_n = 0
        self.enc_bad = 0
        self.enc_times = collections.deque(maxlen=60)
        self.enc_fw = None                        # True once an ENC line arrived, False if the firmware does not know ENCRATE (v1)
        self._enc_cmd_t = 0.0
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
        elif s.startswith("ENC,"):
            self._on_enc(s)
        elif s.startswith("ACK,"):
            self.acks += 1
        elif s.startswith("ERR,"):
            if s == "ERR,UNKNOWN_COMMAND" and time.monotonic() - self._enc_cmd_t < 1.0:
                self.enc_fw = False                              # v1 firmware answered our ENCRATE: no encoders, not an error
                return
            self.errs += 1
            self.last_err = s

    def _on_enc(self, s):
        """ENC,ts_ms,fl,fr,rl,rr. A board reboot (ts goes back) keeps the wheel angles continuous."""
        try:
            p = s.split(",")
            if len(p) != 6:
                raise ValueError(s)
            ts, counts = int(p[1]), tuple(int(x) for x in p[2:6])
            swap = bool(self.cfg["encoders"].get("swap_sides", False))
            if swap:                                              # left and right plugs mixed up (found by the automatic check)
                counts = (counts[1], counts[0], counts[3], counts[2])
            if swap != self.enc_swap and self.enc is not None:    # switched live: the wheel angles go on where they were
                e, z = self.enc, self.enc_zero
                self.enc, self.enc_zero = (e[1], e[0], e[3], e[2]), (z[1], z[0], z[3], z[2])
            self.enc_swap = swap
        except ValueError:
            self.enc_bad += 1
            return
        if self.enc is None:
            self.enc_zero = counts
        elif self.enc_ts_ms is not None and ts < self.enc_ts_ms - 1000:
            self.enc_zero = tuple(counts[i] - (self.enc[i] - self.enc_zero[i]) for i in range(4))
        self.enc, self.enc_ts_ms = counts, ts
        self.enc_t = time.monotonic()
        self.enc_n += 1
        self.enc_fw = True
        self.enc_times.append(self.enc_t)

    def request_encoders(self, hz):
        """Ask for ENC lines at `hz` (0 = leave the firmware default). A v1 board answers UNKNOWN_COMMAND, which is swallowed."""
        if hz and hz > 0:
            self._enc_cmd_t = time.monotonic()
            self.link.write_line(f"ENCRATE,{int(hz)}")

    def enc_age(self, now=None):
        """Seconds since the last ENC line (inf before the first)."""
        return (time.monotonic() if now is None else now) - self.enc_t if self.enc is not None else float("inf")

    def enc_rate_hz(self, now=None):
        now = time.monotonic() if now is None else now
        t = [x for x in self.enc_times if now - x < 2.0]
        return (len(t) - 1) / (t[-1] - t[0]) if len(t) > 2 and t[-1] > t[0] else 0.0

    def wheel_angles(self, ec, now=None):
        """-> (angles rad (FL, FR, RL, RR) or None, status dict). status.state: ok | stale | uncalibrated | none (never any ENC line).
        angle = (counts - first counts) * sign * 2 pi / encoders.counts_per_rev."""
        now = time.monotonic() if now is None else now
        if self.enc is None:
            return None, dict(state="none", age_s=None, hz=0.0, note="no ENC line received yet")
        age = now - self.enc_t
        st = dict(state="ok", age_s=round(age, 3), hz=round(self.enc_rate_hz(now), 1), note="")
        cpr = ec.get("counts_per_rev")
        if not cpr:
            st.update(state="uncalibrated", note="encoders.counts_per_rev is not set (CALIBRATE)")
            return None, st
        if age > float(ec["max_age_s"]):
            st.update(state="stale", note=f"no ENC line for {age:.2f} s")
            return None, st
        k = 2 * math.pi / float(cpr)
        inv = list(ec.get("invert") or [False] * 4) + [False] * 4
        return tuple((self.enc[i] - self.enc_zero[i]) * (-k if inv[i] else k) for i in range(4)), st

    @property
    def manual(self):
        ch5, _, _ = self.rc
        return (time.time() - self.rc_t) < 0.5 and ch5 > 1500

    @property
    def rc_valid(self):
        return (time.time() - self.rc_t) < 0.5 and self.rc[0] != 0

    @property
    def link_ok(self):
        # RC is the motor board's periodic heartbeat. ACKs can keep tele_t fresh even if the
        # unsolicited RC stream has stopped, so they must not mask a dead telemetry stream.
        return self.link.alive and self.rc_t > 0 and (time.time() - self.rc_t) < self.cfg["safety"]["link_timeout_s"]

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

    def _pulse_off(self, now, moving):
        """hardware.pulse_on_s / pulse_off_s: motors that only move at a high PWM are switched on and off. True = the off part now.
        Each motion starts with an on part; no ramp through the pause (every pulse starts at pwm_min). pulse_on_s 0 = continuous."""
        on, off = float(self.h.get("pulse_on_s") or 0.0), float(self.h.get("pulse_off_s") or 0.0)
        if self.duty > 0.0 and on > 0.0 and off > 0.0:        # same period, the on part set by the turn tuner
            on, off = (on + off) * self.duty, (on + off) * (1.0 - self.duty)
        if not moving or on <= 0.0 or off <= 0.0:
            self._pulse_t0 = None
            return False
        if self._pulse_t0 is None:
            self._pulse_t0 = now
        return (now - self._pulse_t0 + 1e-6) % (on + off) >= on      # the 1e-6: a tick that lands on a period edge starts the new period

    def _sender(self):
        last = time.time()
        while self._run:
            self.sender_t = time.monotonic()
            hz = float(self.h["cmd_hz"])                                  # read every cycle: hardware.cmd_hz (20 / 50) can change live
            if isinstance(self.link, TcpLink):
                hz = min(hz, float(self.h.get("wifi_cmd_hz") or 10.0))     # Wi-Fi: fewer lines
            time.sleep(1.0 / max(hz, 1.0))
            now = time.time()
            dt, last = now - last, now
            if not self.link.alive:
                continue
            tl, tr, ts = self.target
            if now - ts > self.h["deadman_s"]:                 # host deadman: nobody is commanding
                tl = tr = 0
            if self._pulse_off(now, bool(tl or tr)):
                self.cur = [0.0, 0.0]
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
            if self.rc_t:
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
    """HELLO,1 -> HELLO_ACK,1,ESP32_MECHANISM,1 ; ACTION,seq,ARM_DOWN|ARM_UP|DUMP -> ACK,ACTION,seq ... DONE,seq,NAME | NACK,seq,CODE
    With cfg (connect_mechanism) the 4-DOF board is guarded by autonomy/arm/guard.py; without it this is the bare line protocol."""
    OLD_ARM_ACTIONS = ("ARM_DOWN", "ARM_UP", "DUMP")           # the 4-DOF firmware still has the poses of the previous arm for these
    act_base = 0                                               # board number = act_base + mission number

    def __init__(self, link, cfg=None, v2=False):
        self.link = link
        self.guard = None
        self.board_actions = tuple(((cfg or {}).get("arm") or {}).get("board_actions") or ())     # OLD_ARM_ACTIONS the board does right itself
        if cfg is not None:
            from autonomy.arm.guard import ArmGuard
            self.guard = ArmGuard(cfg)
        self.player = None
        pb = ((cfg or {}).get("arm") or {}).get("playback") or {}
        if pb.get("enabled"):
            from autonomy.arm.playback import Playback
            self.player = Playback(pb)
        self.arm_t = -math.inf                                 # host time of the last ARM line
        self._good = None                                      # (time, angles, state) of the last plausible ARM line
        self._odd = ""                                         # the last ARM line did not fit: a second one in a row = the board restarted
        self._calm = -math.inf                                 # no jump check before this time
        self._reset = ""                                       # the board restarted: for the guard, at the next frame
        self._slew = 120.0                                     # fastest the board can move (deg/s): its MAX_SLEW_DPS until we have sent a SPEED
        self.act_base = int(time.time()) % 2000000 * 1000      # another range for every program start: the board answers a number it had without moving
        self._jrep = None                                      # sequence number of the last ARM line
        self.st = MechStatus("idle")
        self.last_seq = 0
        self.jseq = 0                                          # JOINTS / SPEED / HOLD sequence (v2 board)
        self.arm_lock = threading.Lock()
        self.arm_cur = []                                      # CurSample since the last frame (host monotonic time)
        self.arm_servo = None                                  # last actual servo angles reported by ARM,...
        self.arm_state, self.arm_nack, self.arm_ovl = "", "", ""
        self.v2 = v2                                           # the board said so in HELLO_ACK or has sent a v2 line (CUR / ARM)
        self._sent = (None, None, 0.0)                         # last JOINTS angles, speed, time (re-sent as a heartbeat)
        link.on_line = self._on_line

    def _watch_reset(self, m, now):
        """A restarted board says LOCKED and reports its HOME angles at once. LOCKED can be missing (it takes our next JOINTS first), and lines
        between two frames are never seen by the guard, so this runs on every line (under arm_lock). A healthy arm must never be stopped: an
        angle jump counts only when it is faster than the servos can go, ends at HOME, and is there in two lines in a row."""
        if self._good is not None:
            t, servo, state = self._good
            if now - t > 2.0:
                self._calm = now + 0.5                         # our reader was held up: lines are lost and the rest comes in a burst
            jump = max(abs(a - b) for a, b in zip(m.servo_deg, servo))
            odd = (f"the angles jumped by {jump:.0f} deg to its home" if now >= self._calm and self.guard is not None
                   and jump > max(40.0, self._slew) * (now - t) + 10.0
                   and max(abs(a - h) for a, h in zip(m.servo_deg, self.guard.g["home_deg"])) < 20.0 else "")
            if m.state == "LOCKED" and state != "LOCKED":
                self._reset = "LOCKED"
            elif odd and not self._odd:
                self._odd = odd                                # may be a garbled line: wait for the next one (50 ms)
                return
            elif odd:
                self._reset = odd
        self._odd, self._good = "", (now, m.servo_deg, m.state)

    def _check_reset(self):
        with self.arm_lock:
            why, self._reset = self._reset, ""
        if why and self.guard is not None:
            self.guard.board_reset(why)
            self.halt_motion(f"the arm board restarted ({why})")
            if self.player is not None:
                self.player.forget()

    def _on_line(self, s):
        if "rst:0x" in s:                                      # the boot text of the ESP32
            with self.arm_lock:
                self._reset = "boot message"
            return
        if s[:3] in ("CUR", "ARM", "OVL") or s.startswith("NACKJ"):
            from autonomy.arm.protocol import ArmReport, CurSample, JointNack, Overload, parse_line
            m = parse_line(s)
            with self.arm_lock:
                if isinstance(m, CurSample):
                    m.t = time.monotonic()
                    self.v2 = True
                    self.arm_cur.append(m)
                    if len(self.arm_cur) > 500:
                        del self.arm_cur[:-500]
                elif isinstance(m, ArmReport):
                    self.v2, self.arm_servo, self.arm_state = True, m.servo_deg, m.state
                    self.arm_t = time.monotonic()
                    self._watch_reset(m, self.arm_t)
                    if m.jseq > self.jseq and m.jseq == self._jrep:
                        self.jseq = m.jseq                     # the board counts on from before a host restart (two equal lines: not a garbled one)
                    self._jrep = m.jseq
                    if m.state != "LOCKED":
                        self.arm_nack = ""
                elif isinstance(m, Overload):
                    self.arm_ovl = f"{m.reason} at {m.total_mA:.0f} mA"
                elif isinstance(m, JointNack):
                    self.arm_nack = m.code
            return
        p = s.split(",")
        try:
            seq = int(p[1]) if len(p) >= 3 else None
        except ValueError:
            return                                             # garbled sequence number: ignore the line (the action keeps waiting / times out)
        if seq is not None:
            seq -= self.act_base
            if not 0 < seq <= self.last_seq:
                return                                         # the answer to an action of an earlier program
        if p[0] == "DONE" and seq is not None:
            self.st = MechStatus("idle", seq, p[2], "DONE")
        elif p[0] == "NACK" and seq is not None:
            self.st = MechStatus("error", seq, self.st.action, p[2])

    def request(self, action, seq):
        if action in ("ARM_REJOIN", "ARM_FOLD_END"):           # words of the mission to the guard (mission.py), never written to the board
            if self.guard is not None and self.v2:
                if action == "ARM_REJOIN":
                    self.guard.rejoin(time.monotonic())
                else:
                    self.guard.fold_only = False
            return
        if seq == self.last_seq:
            return                                             # never replay a command (review: idempotent)
        self.last_seq = seq
        why = ""
        if self.player is not None and self.v2:
            return self._play(action, seq)
        if self.v2:
            why = (f"the 4-DOF board would drive {action} to a pose of the old arm" if action in self.OLD_ARM_ACTIONS and action not in self.board_actions
                   else "the arm board was reconnected in this run: fold only" if self.guard is not None and self.guard.fold_only
                   else self.guard.block() if self.guard is not None else "")
        if why:
            self.st = MechStatus("error", seq, action, f"REFUSED, nothing sent: {why}")
            return
        self.st = MechStatus("busy", seq, action, "")
        self.link.write_line(f"ACTION,{self.act_base + seq},{action}")

    # ---- recorded motions and the gate (arm.playback): the host plays them, the board only gets JOINTS
    def _play(self, action, seq):
        now = time.monotonic()
        self._check_reset()
        if self.player.active and action == self.st.action:
            self.st = MechStatus("busy", seq, action, "")      # asked again under a new number: go on, never restart
            return
        self.halt_motion("replaced")
        self.guard.auto_confirm(self.arm_servo)
        why = ("the arm board was reconnected in this run: fold only" if self.guard.fold_only else self.guard.block())
        if not why:
            try:
                self.player.start(action, self.arm_servo, now)
            except ValueError as e:
                why = str(e)
        self.st = MechStatus("error", seq, action, f"REFUSED, nothing sent: {why}") if why else MechStatus("busy", seq, action, "")

    def _play_tick(self, now):
        if self.player is None or not self.player.active:
            return
        if now - self.arm_t > 1.0:
            return self.halt_motion("no report from the arm board")
        if self.guard.block():
            return self.halt_motion(self.guard.block())
        servo, state = self.player.tick(now, self.arm_servo)
        if state not in ("busy", "done"):
            self._hold()
            self.st = MechStatus("error", self.st.seq, self.st.action, state)
            return
        self.send_joints(servo, self.player.speed, now)
        if self.guard.block():
            return self.halt_motion(self.guard.block())
        if state == "done":
            self.st = MechStatus("idle", self.st.seq, self.st.action, "DONE")

    def halt_motion(self, why):
        """Freeze a recorded motion where it is (Stop, manual, E-stop). The next action first goes back the way it came."""
        if self.player is None or not self.player.active:
            return
        self.player.halt()
        self._hold()
        self.st = MechStatus("error", self.st.seq, self.st.action, f"ABORTED: {why}")

    def abort(self):
        self.halt_motion("emergency stop")
        self.link.write_line(f"ABORT,{self.act_base + self.last_seq}")
        if self.guard is not None:
            self.guard.halt()
        if self.v2:
            self._hold()

    def _hold(self):
        self.jseq += 1
        self.link.write_line(f"HOLD,{self.jseq}")
        self._sent = (None, None, 0.0)                         # the next target is new for the board, also when it is the same one

    # ---- v2 board: joint targets and current stream (autonomy/arm/protocol.py)
    def send_joints(self, servo_deg, speed_dps, now=None):
        """Send the target servo angles (and the slew limit when it changed). Re-sent as a heartbeat every 0.25 s, otherwise only when changed.
        False = nothing sent (unchanged, not a number, or the guard refuses: guard.block() says why)."""
        now = time.monotonic() if now is None else now
        servo, speed_dps = [round(float(a), 1) for a in servo_deg], float(speed_dps or 0.0)
        if self.guard is not None:
            self._check_reset()
            why = self.guard.admit(servo, speed_dps, now)
            self._flush_hold()
            if why:
                return False
        elif not all(math.isfinite(a) for a in servo + [speed_dps]):
            return False
        return self._write_joints(servo, speed_dps, now)

    def _flush_hold(self):
        if self.guard.hold_due:
            self.guard.hold_due = False
            self._hold()

    def _write_joints(self, servo, speed_dps, now):
        from autonomy.arm import protocol as ap
        last, lspeed, tl = self._sent
        if servo == last and speed_dps == lspeed and now - tl < 0.25:
            return False
        if speed_dps and speed_dps != lspeed:
            self.jseq += 1
            self.link.write_line(ap.encode_speed(self.jseq, speed_dps))
            self._slew = speed_dps
        self.jseq += 1
        self.link.write_line(ap.encode_joints(self.jseq, servo))
        self._sent = (servo, speed_dps, now)
        return True

    def arm_feedback(self):
        """ArmFeedback for the frame (None for a legacy board), draining the CUR samples."""
        if not self.v2:
            return None
        from autonomy.types import ArmFeedback
        with self.arm_lock:
            cur, self.arm_cur = self.arm_cur, []
            fb = ArmFeedback(servo_deg=list(self.arm_servo) if self.arm_servo else None, cur=cur, state=self.arm_state,
                             limits_ok=self.arm_nack != "LIMITS_NOT_CONFIRMED", nack=self.arm_nack, ovl=self.arm_ovl)
        g = self.guard
        if g is not None:
            now = time.monotonic()
            self._check_reset()
            back = g.poll(now, fb.cur, fb.servo_deg, fb.state, fb.ovl)
            self._flush_hold()
            if back is not None:
                self._write_joints([round(a, 1) for a in back], float(g.g["backoff_dps"]), now)
            fb.block, fb.fold_only = g.block(), g.fold_only
        self._play_tick(time.monotonic())
        return fb

    def operator(self, action):
        """The operator's word from the Arm tab: confirm_home | clear_stop. -> "" (done) or why not."""
        g, now = self.guard, time.monotonic()
        if g is None or not self.v2:
            return "this is not the 4-DOF board"
        if action == "confirm_home":
            return g.confirm_home(self.arm_servo, now)
        why = g.clear_stop(now)
        if not why:
            self.arm_ovl = ""
        return why

    def close(self):
        self.link.close()


# ----------------------------------------------------------------------------- camera
class Webcam:
    """USB webcam on its own thread, at the camera's full rate. Each frame is time-stamped when it is grabbed, minus
    camera.latency_s (exposure + USB transfer, measured by the auto-tuner), so the core can line it up with the IMU.
    720p at 30 fps over USB 2 needs MJPG (raw YUY2 720p is usually limited to ~10 fps); the JPEG is decoded here, in the capture thread.

    Backend (camera.backend): auto = DirectShow first on Windows (MSMF is the fallback when DirectShow cannot open the device),
    dshow | msmf | any. Webcams in dim light with AUTO exposure drop to 8-15 fps (long exposures): a fixed exposure
    (camera.exposure, DirectShow log2 seconds, e.g. -6) keeps 30 fps and also stops motion blur; it is applied live.
    `actual` / `backend` / `fps` say what the camera really delivers (dashboard health panel)."""

    def __init__(self, cfg):
        import cv2
        self.cv2 = cv2
        self.cfg = cfg
        c = cfg["camera"]
        idx = cfg["hardware"]["camera_index"]
        self.index = idx
        self.cap, self.backend, self.tried = None, "", []
        want = str(c.get("backend", "auto")).lower()
        win = sys.platform.startswith("win")
        order = [want] if want in ("dshow", "msmf", "any", "v4l2", "gstreamer") else (["dshow", "msmf"] if win else ["v4l2", "any"])
        if want == "v4l2" and win:
            order = ["dshow", "msmf"]                         # a Jetson setting copied to Windows: use the Windows backends
        ids = {"dshow": getattr(cv2, "CAP_DSHOW", 0), "msmf": getattr(cv2, "CAP_MSMF", 0), "any": 0,
               "v4l2": getattr(cv2, "CAP_V4L2", 0), "gstreamer": getattr(cv2, "CAP_GSTREAMER", 0)}
        for name in order:
            if name == "gstreamer":                           # Jetson CSI camera / custom pipeline (OpenCV built with GStreamer: JetPack's)
                pipe = str(c.get("gstreamer") or GST_CSI).format(index=idx, width=c["width"], height=c["height"], fps=int(c.get("fps") or 30))
                cap = cv2.VideoCapture(pipe, ids["gstreamer"])
            else:
                cap = cv2.VideoCapture(idx, ids[name]) if ids[name] else cv2.VideoCapture(idx)
            self.tried.append(name)
            if cap.isOpened():
                self.cap, self.backend = cap, name
                break
            cap.release()
        if self.cap is None:                                  # keep an unopened capture so callers can test isOpened()
            self.cap = cv2.VideoCapture(idx)
        if c.get("fourcc"):
            self.cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*str(c["fourcc"])[:4].ljust(4)))   # before the size
        self.cap.set(cv2.CAP_PROP_FRAME_WIDTH, c["width"])
        self.cap.set(cv2.CAP_PROP_FRAME_HEIGHT, c["height"])
        if c.get("fps"):
            self.cap.set(cv2.CAP_PROP_FPS, float(c["fps"]))
        self.set_exposure(c.get("exposure"))
        self.cap.set(cv2.CAP_PROP_BUFFERSIZE, 1)
        fc = int(self.cap.get(cv2.CAP_PROP_FOURCC))
        self.actual = dict(width=int(self.cap.get(cv2.CAP_PROP_FRAME_WIDTH)), height=int(self.cap.get(cv2.CAP_PROP_FRAME_HEIGHT)),
                           fps=round(float(self.cap.get(cv2.CAP_PROP_FPS)), 1), backend=self.backend,
                           fourcc="".join(chr((fc >> 8 * i) & 0xFF) for i in range(4)) if fc > 0 else "")
        self.frame, self.id, self.ok = None, 0, False
        self.frame_t = 0.0
        self.last_t = None                                    # monotonic time of the last good frame (heartbeat)
        self.fps = 0.0
        self.decode_ms = 0.0
        self._run = True
        self.opened_t = time.monotonic()
        self._thread = threading.Thread(target=self._loop, daemon=True, name="camera")
        self._thread.start()

    def set_exposure(self, exposure):
        """None = automatic exposure, else a manual value (DirectShow: log2 seconds, -4 = 62 ms ... -8 = 4 ms). Safe to call live."""
        # V4L2 takes its menu numbers (3 = automatic, 1 = manual). OpenCV rounds the DirectShow values 0.75 / 0.25 to 1 / 0 there,
        # so "automatic" locked a webcam at its last short exposure (rear camera much too dark, 2027-01-02)
        auto, manual = (3, 1) if getattr(self, "backend", "") == "v4l2" else (0.75, 0.25)
        try:
            if exposure in (None, 0):
                self.cap.set(self.cv2.CAP_PROP_AUTO_EXPOSURE, auto)
            else:
                self.cap.set(self.cv2.CAP_PROP_AUTO_EXPOSURE, manual)
                self.cap.set(self.cv2.CAP_PROP_EXPOSURE, float(exposure))
        except Exception:
            pass

    def diagnosis(self):
        """A sentence when the camera delivers clearly less than asked (None if fine or not measured yet)."""
        want = float(self.cfg["camera"].get("fps") or 0)
        if not want or self.fps <= 0 or self.fps >= 0.8 * want:
            return None
        hint = ("low light with automatic exposure makes webcams drop their frame rate: set the camera exposure (e.g. -6) or add light"
                if self.cfg["camera"].get("exposure") in (None, 0) else "try another backend (dshow / msmf) or a smaller size")
        return (f"camera delivers {self.fps:.0f} fps (asked {want:.0f}) with {self.backend or '?'} {self.actual.get('fourcc') or 'default format'} "
                f"{self.actual.get('width')}x{self.actual.get('height')}: {hint}; camera.width / height can be lowered to 960x540 or 640x480")

    def _loop(self):
        n, t0 = 0, time.monotonic()
        while self._run:
            ok = self.cap.grab()
            t = time.monotonic()
            if ok:
                ok, f = self.cap.retrieve()                     # MJPG decode happens here, in the capture thread
            if ok:
                self.decode_ms += 0.1 * ((time.monotonic() - t) * 1000.0 - self.decode_ms)
                self.frame, self.frame_t, self.id, self.ok = f, t - float(self.cfg["camera"].get("latency_s", 0.0)), self.id + 1, True
                self.last_t = t
                n += 1
                if t - t0 > 2.0:
                    self.fps, n, t0 = n / (t - t0), 0, t
            else:
                self.ok = False
                time.sleep(0.05)
        self.cap.release()                                  # here: releasing while another thread is inside grab() can crash

    def stalled(self, after_s, now=None):
        """No picture for after_s (twice that before the first one: a camera needs time to start). grab() can block, so `ok` alone does not say."""
        now = time.monotonic() if now is None else now
        return now - self.last_t > after_s if self.last_t is not None else now - self.opened_t > 2.0 * after_s

    def close(self):
        self._run = False
        self.ok = False
        self._thread.join(timeout=12.0)                     # V4L2 gives up a dead device after 10 s


# ----------------------------------------------------------------------------- the adapter
def _imu_line(alive, t_last, why, now):
    """One IMU's health line: alive, age of its last sample (s, None = never), why it is off."""
    age = None if t_last is None else round(now - t_last, 2)
    if not why and not alive:
        why = "no samples yet" if t_last is None else f"silent for {age} s"
    return dict(alive=bool(alive), age_s=age, why="" if alive else why)


def needs_bno085(cfg):
    """The board IMU on the Jetson I2C pins is wanted: on its own, or as the second one of imu.source fused."""
    src = str(cfg["imu"].get("source", "")).lower()
    return src in ("bno085", "bno08x") or (src == "fused" and str((cfg["imu"].get("fusion") or {}).get("primary", "")) == "bno085")


DEFAULT_IMU_SOURCE = "bno055"               # when config has no imu.source (robot.yaml sets auto once the core wiring is in)


class HardwareIO:
    """Owns every device. Each one can be (re)connected on its own from the dashboard Connections tab."""

    def __init__(self, cfg, log=print):
        self.cfg, self.log = cfg, log
        self.motor = self.mech = self.cam = self.rear = None
        self.sensor_link = None
        self.stream = make_lidar_stream(cfg)
        self.imu_link = None
        self.bno = None                     # Bno085Imu when imu.source is bno085
        self.last_cam_id = 0
        self.last_depth_id = 0
        self.problems = []
        self.t0 = time.time()
        self.cmd_seq_done = 0
        self.used = {}
        self.truth = None
        self.only = None                    # set of parts to connect (part tools), None = everything the stage needs
        self._imu_last = None
        self._imu_src = None                # source of _imu_last: "realsense" | "bno055"
        # motor link supervision (supervise_motor): the port is remembered so a lost link is reopened, never re-scanned
        self.motor_link_factory = lambda port, baud: (open_link(port, baud) if str(port).startswith("tcp://") else SerialLink(port, baud).start())     # a seam: tests open fake firmware here
        self._motor_port = None             # set by connect_motor, cleared by a deliberate disconnect("motor")
        self._cam_wanted, self._cam_thread, self._cam_next = False, None, 0.0      # supervise_camera
        self._rc_thread = None
        self._rc_next = 0.0                 # monotonic time of the next reconnect try
        self._rc_fails = 0
        self._rc_lost_t = None              # monotonic time the link was first seen dead (None = healthy)
        self.motor_reconnects = 0
        self.sensor_link_factory = lambda spec, baud: open_link(spec, baud)   # a seam for silent sensor-link recovery tests
        self._sensor_spec = None             # resolved serial port or tcp:// endpoint; never re-scan on recovery
        self._sensor_connected_t = 0.0
        self._sensor_thread = None
        self._sensor_next = 0.0
        self.mech_link_factory = lambda port, baud: SerialLink(port, baud).start()      # a seam for the tests
        self._mech_port = None             # set by connect_mechanism, cleared by a deliberate disconnect("mechanism")
        self._mech_thread, self._mech_next, self._mech_fails = None, 0.0, 0
        self._mech_lost, self._mech_gen = False, 0        # for the mission: link dead now, and how often it died
        self._bno_seen, self._bno_thread, self._bno_next, self._bno_fails = False, None, 0.0, 0
        self._sensor_fails = 0
        self._sensor_lost_t = None
        self._sensor_generation = 0
        self.sensor_reconnects = 0

    @property
    def h(self):
        return self.cfg["hardware"]

    @property
    def lidar_link(self):                   # older name
        return self.sensor_link

    def rebind(self, cfg):
        self.cfg = cfg
        self.stream.lc, self.stream.ic = cfg["lidar"], cfg["imu"]
        if self.motor is not None:
            self.motor.cfg = cfg
        if self.mech is not None and self.mech.guard is not None:
            self.mech.guard.cfg = cfg
        if self.cam is not None and hasattr(self.cam, "reconfigure"):
            try:
                self.cam.reconfigure(cfg)                     # RealSense filters / emitter / preset follow the config live
            except Exception as e:
                self._problem(f"RealSense reconfigure failed: {e!r}", "RealSense reconfigure")

    def _want(self, part):
        return self.only is None or part in self.only

    def _problem(self, msg, prefix):
        """Add / replace a problem. `prefix` must be how the message STARTS: the camera-size message used the prefix "camera size"
        while it starts with "camera delivers", so it was appended again on every frame (found on the rover with a RealSense)."""
        self.problems = [p for p in self.problems if not p.startswith(prefix) and p != msg] + [msg]

    def _clear(self, prefix):
        self.problems = [p for p in self.problems if not p.startswith(prefix)]

    # ------------------------------------------------------------ discovery
    def list_ports(self):
        return list_serial_ports()

    def probe_cameras(self, n=6):
        found = []
        for i in range(n):
            if self.cam is not None and getattr(self.cam, "index", None) == i:
                found.append(dict(index=i, ok=True, size=None, note="in use"))
                continue
            cap = cv2.VideoCapture(i, cv2.CAP_DSHOW) if sys.platform.startswith("win") else cv2.VideoCapture(i)
            if cap.isOpened():
                ok, fr = cap.read()
                found.append(dict(index=i, ok=bool(ok), size=list(fr.shape[1::-1]) if ok else None))
            cap.release()
        return found

    # ------------------------------------------------------------ connect, one device at a time
    def _open_motor(self, port):
        """Open `port`, wait for the board to boot, handshake and ask for encoders. Returns a MotorEsp32, or None when the board does not
        answer. Raises when the port cannot be opened. Used by the first connect AND by the reconnect (the same steps both times)."""
        h = self.h
        link = self.motor_link_factory(port, h["motor_baud"])
        try:
            time.sleep(float(h.get("motor_boot_s", 1.6)))   # opening a port usually resets an ESP32 dev board
            link.tap.data_prefixes = ("ENC,",)               # 50 Hz of counts: counted, not stored
            m = MotorEsp32(link, self.cfg)
            if m.handshake(1.5):
                if self.cfg["features"].get("encoders"):
                    m.request_encoders(self.cfg["encoders"].get("rate_hz", 0))
                return m
            m._run = False
        except Exception:
            link.close()
            raise
        link.close()
        return None

    def connect_motor(self, port="auto"):
        self.disconnect("motor")
        cands = [port] if port not in (None, "", "auto") else [p for p in self.list_ports() if p not in self.used.values()]
        for p in cands:
            try:
                m = self._open_motor(p)
                if m is not None:
                    self.motor, self.used["motor"], self._motor_port = m, p, p
                    self._rc_lost_t, self._rc_fails = None, 0
                    self.log(f"motor ESP32 on {p}")
                    self._clear("motor")
                    return True
            except Exception as e:
                self.log(f"  {p}: {e!r}")
        self._problem("motor ESP32 not found (pick its port in the Connections tab, or check USB)", "motor")
        return False

    # ------------------------------------------------------------ motor link supervision
    def supervise_motor(self):
        """Call every control cycle; never blocks. Reopen the SAME port when the reader dies or the periodic RC heartbeat goes stale.

        Retries run in a background thread with a growing wait. The old handle is closed before reopening the port; a new link starts at
        zero PWM, so reconnecting never adds motion."""
        m, port = self.motor, self._motor_port
        if m is None or port is None:
            return
        now = time.monotonic()
        h = self.h
        if m.link_ok:
            if self._rc_lost_t is not None and (self._rc_thread is None or not self._rc_thread.is_alive()):
                self._rc_lost_t, self._rc_fails = None, 0
                self._clear("motor link lost")
            return
        if self._rc_lost_t is None:
            self._rc_lost_t = now
            self._rc_next = now + float(h.get("motor_reconnect_s", 1.0))
            why = m.link.error or ("RC heartbeat timed out" if m.link.alive else "reader stopped")
            self._problem(f"motor link lost on {port} ({why}): reconnecting", "motor link lost")
            self.log(f"motor link lost on {port}: {why}")
        if (self._rc_thread is not None and self._rc_thread.is_alive()) or now < self._rc_next:
            return
        self._rc_thread = threading.Thread(target=self._reconnect_motor, args=(m, port), daemon=True, name="motor-reconnect")
        self._rc_thread.start()

    def _reconnect_motor(self, old, port):
        if self.motor is not old or self._motor_port != port:
            return
        old._run = False
        old.link.close()                         # a live-but-silent pySerial handle still owns the COM port
        h = self.h
        err = ""
        try:
            new = self._open_motor(port)
            err = "no HELLO_ACK from the board" if new is None else ""
        except Exception as e:
            new, err = None, repr(e)
        if new is not None and (self.motor is not old or self._motor_port != port):      # disconnected meanwhile: do not resurrect it
            new._run = False
            new.link.close()
            return
        if new is None:
            self._rc_fails += 1
            wait = min(float(h.get("motor_reconnect_s", 1.0)) * 2 ** self._rc_fails, float(h.get("motor_reconnect_max_s", 8.0)))
            self._rc_next = time.monotonic() + wait
            self._problem(f"motor link lost on {port} ({err}): retry in {wait:.1f} s", "motor link lost")
            return
        self.motor_reconnects += 1                          # bookkeeping first: whoever sees the new motor sees a finished reconnect
        self._rc_lost_t, self._rc_fails = None, 0
        self._clear("motor link lost")
        self.motor = new
        self.log(f"motor link restored on {port} (reconnect {self.motor_reconnects})")

    def connect_sensor(self, spec="auto"):
        """LiDAR (+ BNO055) ESP32: serial port at lidar_baud, or tcp://host:8888. Found by HELLO_ACK or by its traffic."""
        self.disconnect("sensor")
        cfg = self.cfg
        if str(cfg["lidar"].get("kind", "delta2c")).lower() == "rplidar":
            return self._connect_rplidar(spec)
        try:
            if spec and str(spec).startswith("tcp://"):
                self.sensor_link = self.sensor_link_factory(spec, 0)
                self.stream = make_lidar_stream(cfg)
                self.sensor_link.on_line = lambda s: self.stream.feed_line(s)
                self.sensor_link.write_line("HELLO,1")
                self.used["sensor"] = spec
                self._sensor_spec = spec
                self._sensor_connected_t = time.monotonic()
                self._clear("LiDAR")
                return True
            cands = [spec] if spec not in (None, "", "auto") else [x for x in self.list_ports() if x not in self.used.values()]
            for p in cands:
                link = self.sensor_link_factory(p, self.h["lidar_baud"])
                link.tap.data_prefixes = SENSOR_DATA_PREFIXES
                probe = Delta2CStream(cfg)
                link.on_line = lambda s, pr=probe: pr.feed_line(s)
                time.sleep(1.8)
                link.write_line("HELLO,1")
                time.sleep(0.9)
                if probe.hello or (probe.lines > 5 and (probe.cur or probe.last_scan is not None or probe.status or probe.stat)):
                    self.sensor_link = link
                    self.used["sensor"] = p
                    self._sensor_spec = p
                    self._sensor_connected_t = time.monotonic()
                    self.stream = probe
                    link.on_line = lambda s: self.stream.feed_line(s)
                    imu = probe.caps.get("imu")
                    self.log(f"sensor ESP32 on {p}: LiDAR" + (" + BNO055" if imu == "1" else " (no IMU reported)" if imu == "0" else ""))
                    self._clear("LiDAR")
                    return True
                link.close()
        except Exception as e:
            self._problem(f"LiDAR link failed: {e!r}", "LiDAR")
            return False
        self._problem("LiDAR/IMU ESP32 not found (set its port in Connections, or tcp://192.168.4.1:8888)", "LiDAR")
        return False

    def _connect_rplidar(self, spec):
        """RPLIDAR on a serial port (no sensor ESP32). auto = the first free port that answers GET_INFO."""
        cfg = self.cfg
        self.stream = make_lidar_stream(cfg)
        cands = [spec] if spec not in (None, "", "auto") else [x for x in self.list_ports() if x not in self.used.values()]
        for p in cands:
            try:
                rc = cfg["rplidar"]
                if spec in (None, "", "auto") and not RPLidarDevice.probe(
                        p, int(rc["baud"]), timeout=rc["probe_timeout_s"], passive_s=rc["probe_passive_s"]):
                    continue
                dev = RPLidarDevice(cfg, self.stream, p).start()
                self.sensor_link, self.used["sensor"] = dev, p
                self.log(f"RPLIDAR on {p}")
                self._clear("LiDAR")
                return True
            except Exception as e:
                self.log(f"  {p}: {e!r}")
        self._problem("LiDAR: no RPLIDAR found (set hardware.lidar_port, check rplidar.baud, or pyserial is missing)", "LiDAR")
        return False

    def _open_sensor_stream(self, spec):
        """Open one remembered Delta2C ESP32 endpoint and wait briefly for its handshake or stream."""
        link = self.sensor_link_factory(spec, self.h["lidar_baud"])
        probe = Delta2CStream(self.cfg)
        link.on_line = probe.feed_line
        deadline = time.monotonic() + float(self.h.get("sensor_handshake_s", 3.0))
        next_hello = 0.0
        while time.monotonic() < deadline:
            if not link.alive:
                link.close()
                return None, None
            if probe.hello or (probe.lines > 5 and (probe.cur or probe.last_scan is not None or probe.status or probe.stat)):
                return link, probe
            now = time.monotonic()
            if now >= next_hello:
                link.write_line("HELLO,1")
                next_hello = now + 0.25
            time.sleep(0.02)
        link.close()
        return None, None

    # ------------------------------------------------------------ sensor link supervision
    def supervise_sensor(self):
        """Recover a silent Delta2C serial/TCP stream, or a BNO055 stream the ESP32 advertised but stopped sending.

        Reopening and handshaking run off the control thread. RPLIDAR and RealSense-only paths do not use this supervisor."""
        if str(self.cfg["lidar"].get("kind", "delta2c")).lower() != "delta2c":
            return
        spec = self._sensor_spec
        link = self.sensor_link
        if spec is None:
            return
        out = getattr(self.stream, "outages", None)
        while out:
            self.log(out.pop(0))
        now = time.monotonic()
        reason = ""
        if link is None or not getattr(link, "alive", False):
            reason = f"sensor link lost on {spec} ({getattr(link, 'error', '') or 'reader stopped'})"
        else:
            rx_t = float(getattr(self.stream, "last_rx", 0.0) or 0.0)
            quiet_s = max(1.5, 3.0 * float(self.cfg["lidar"].get("max_scan_age_s", 0.5)))
            if rx_t and now - rx_t > quiet_s:
                reason = f"sensor stream silent on {spec} for {now - rx_t:.1f} s"
            elif not self.imu_link and self.has_bno_board():
                source = str(self.cfg["imu"].get("source", DEFAULT_IMU_SOURCE)).lower()
                caps = getattr(self.stream, "caps", {})
                imu_expected = source in ("bno055", "fused", "auto") and caps.get("imu") != "0"
                imu_seen = bool(getattr(self.stream, "imu_times", ()))
                imu_expected = imu_expected and (caps.get("imu") == "1" or imu_seen)
                if imu_expected:
                    times = getattr(self.stream, "imu_times", ())
                    imu_t = times[-1] if times else self._sensor_connected_t
                    imu_quiet_s = max(8.0, 10.0 * float(self.cfg["imu"].get("max_age_s", 0.3)))
                    if imu_t and now - imu_t > imu_quiet_s:
                        reason = f"BNO055 stream silent on {spec} for {now - imu_t:.1f} s"
        if not reason and self._sensor_lost_t is None:
            return
        if reason and self._sensor_lost_t is None:
            self._sensor_lost_t = now
            self._sensor_next = now + float(self.h.get("sensor_reconnect_s", 1.0))
            self._problem(reason + ": reconnecting", "sensor link lost")
            self.log(reason)
        if not reason and self._sensor_lost_t is not None and (self._sensor_thread is None or not self._sensor_thread.is_alive()):
            if link is not None and getattr(link, "alive", False):
                self._sensor_lost_t, self._sensor_fails = None, 0
                self._clear("sensor link lost")
                return
        if self._sensor_thread is not None and self._sensor_thread.is_alive():
            return
        if now < self._sensor_next:
            return
        generation = self._sensor_generation
        self._sensor_thread = threading.Thread(target=self._reconnect_sensor, args=(link, spec, generation),
                                               daemon=True, name="sensor-reconnect")
        self._sensor_thread.start()

    def _reconnect_sensor(self, old, spec, generation):
        if self._sensor_generation != generation or self._sensor_spec != spec or self.sensor_link is not old:
            return
        if old is not None:
            old.close()                         # release the remembered serial port before reopening it
        self.sensor_link = None
        err = ""
        try:
            new, stream = self._open_sensor_stream(spec)
            if new is None:
                err = "no ESP32_SENSOR handshake or stream"
        except Exception as e:
            new, stream, err = None, None, repr(e)
        if self._sensor_generation != generation or self._sensor_spec != spec:
            if new is not None:
                new.close()
            return
        if new is None:
            self._sensor_fails += 1
            wait = min(float(self.h.get("sensor_reconnect_s", 1.0)) * 2 ** self._sensor_fails,
                       float(self.h.get("sensor_reconnect_max_s", 8.0)))
            self._sensor_next = time.monotonic() + wait
            self._problem(f"sensor link lost on {spec} ({err}): retry in {wait:.1f} s", "sensor link lost")
            return
        self.sensor_link, self.stream = new, stream
        new.on_line = lambda s: self.stream.feed_line(s)
        self.used["sensor"] = spec
        self._sensor_connected_t = time.monotonic()
        self._sensor_lost_t, self._sensor_fails = None, 0
        self.sensor_reconnects += 1
        self._clear("sensor link lost")
        self._clear("LiDAR")
        self.log(f"sensor stream restored on {spec} (reconnect {self.sensor_reconnects})")

    def connect_bno085(self):
        """BNO085 on the Jetson I2C pins. Missing library / bus / chip -> a problem line with the reason, the IMU stays off."""
        if self.bno is not None:
            self.bno.close()
        self.bno = Bno085Imu(self.cfg).start()
        if self.bno.on:
            self._clear("BNO085")
            self.log("BNO085 on I2C")
            return True
        self._problem(f"BNO085 is off: {self.bno.off_reason}", "BNO085")
        return False

    def connect_mechanism(self, port="auto"):
        self.disconnect("mechanism")
        cands = [port] if port not in (None, "", "auto") else [x for x in self.list_ports() if x not in self.used.values()]
        for p in cands:
            try:
                mech = self._open_mechanism(p)
                if mech is not None:
                    self.mech, self.used["mechanism"], self._mech_port = mech, p, p
                    self.log(f"mechanism ESP32 on {p}")
                    self._clear("mechanism")
                    return True
            except Exception:
                pass
        self._problem("mechanism ESP32 not found: mechanism actions will be NACKed", "mechanism")
        return False

    def _open_mechanism(self, port):
        """A greeted MechanismEsp32, or None. Sends only HELLO: a (re)connect never moves the arm."""
        link = self.mech_link_factory(port, self.h["mechanism_baud"])
        got = []
        try:
            link.on_line = got.append
            time.sleep(float(self.h.get("mechanism_boot_s", 1.6)))
            link.write_line("HELLO,1")
            t0 = time.monotonic()
            while not any("ESP32_MECHANISM" in g for g in got) and time.monotonic() - t0 < 0.6:
                time.sleep(0.02)
            if any("ESP32_MECHANISM" in g for g in got):
                return MechanismEsp32(link, self.cfg, v2=not any(x.strip() == "HELLO_ACK,1,ESP32_MECHANISM,1" for x in got))
        except Exception:
            link.close()
            raise
        link.close()
        return None

    def supervise_mechanism(self):
        """Call every control cycle; never blocks. Reopen the SAME port when the mechanism link died, with a growing wait."""
        m, port = self.mech, self._mech_port
        if m is None or port is None or getattr(m.link, "alive", True):
            return
        if not getattr(self, "_mech_lost", False):
            self._mech_lost, self._mech_gen = True, getattr(self, "_mech_gen", 0) + 1
        if (self._mech_thread is not None and self._mech_thread.is_alive()) or time.monotonic() < self._mech_next:
            return
        self._problem(f"mechanism link lost on {port}: reconnecting", "mechanism")
        self._mech_thread = threading.Thread(target=self._reconnect_mechanism, args=(m, port), daemon=True, name="mechanism-reconnect")
        self._mech_thread.start()

    def _reconnect_mechanism(self, old, port):
        old.link.close()                                    # release the port first
        err = "no HELLO_ACK from the board"
        try:
            new = self._open_mechanism(port)
        except Exception as e:
            new, err = None, repr(e)
        if self.mech is not old or self._mech_port != port:  # disconnected meanwhile
            if new is not None:
                new.close()
            return
        if new is None:
            self._mech_fails += 1
            wait = min(float(self.h.get("mechanism_reconnect_s", 1.0)) * 2 ** self._mech_fails, float(self.h.get("mechanism_reconnect_max_s", 8.0)))
            self._mech_next = time.monotonic() + wait
            self.log(f"mechanism link on {port}: {err}; retry in {wait:.1f} s")
            return
        new.reconnected = True                              # its new ArmGuard is unconfirmed: _extra_problems() says so
        self._mech_fails, self.mech = 0, new
        self._mech_lost = False
        self._clear("mechanism")
        self.log(f"mechanism link restored on {port}")

    def _extra_problems(self):
        """Problems read from the present state (they go away by themselves): arm after a reconnect, rear camera."""
        out = []
        mech, rear = self.mech, getattr(self, "rear", None)
        guard = getattr(mech, "guard", None)
        if guard is not None and mech.v2 and getattr(mech, "reconnected", False) and not guard.confirmed:
            out.append('mechanism reconnected: the arm needs confirm_home ("Arm is at home", Arm tab) before it moves again')
        if getattr(rear, "problem", ""):
            out.append(f"rear camera {rear.problem}")
        return out

    def supervise_bno085(self):
        """The BNO085 reader gives up after bno085.max_errors failed reads. Once it has worked, start it again, with a growing wait."""
        b = self.bno
        if b is None:
            return
        if b.running:
            self._bno_seen = True
            return
        if not self._bno_seen or (self._bno_thread is not None and self._bno_thread.is_alive()) or time.monotonic() < self._bno_next:
            return
        wait = min(float(self.h.get("sensor_reconnect_s", 1.0)) * 2 ** self._bno_fails, float(self.h.get("sensor_reconnect_max_s", 8.0)))
        self._bno_fails += 1
        self._bno_next = time.monotonic() + wait

        def again():
            if b.start().running:
                self._bno_fails = 0
                self._clear("BNO085")
                self.log("BNO085 reads again")
            else:
                self._problem(f"BNO085 is off: {b.off_reason} (next try in {wait:.1f} s)", "BNO085")
        self.log(f"BNO085 stopped ({b.off_reason if hasattr(b, 'off_reason') else ''}): starting it again")
        self._bno_thread = threading.Thread(target=again, daemon=True, name="bno085-restart")
        self._bno_thread.start()

    def supervise_camera(self):
        """Call every control cycle; never blocks. A USB webcam that drops off comes back as a new device, the open handle stays dead: close it and
        open the camera again (by hardware.camera_name, else the same index) until it delivers. Not after a deliberate disconnect."""
        cam = self.cam
        if not self._cam_wanted or (cam is not None and not isinstance(cam, Webcam)):
            return
        after = float(self.cfg["camera"].get("stall_reopen_s", 3.0))
        now = time.monotonic()
        if after <= 0 or (cam is not None and not cam.stalled(after, now)):
            return
        if (self._cam_thread is not None and self._cam_thread.is_alive()) or now < self._cam_next:
            return
        self._cam_thread = threading.Thread(target=self._reopen_camera, args=(cam,), daemon=True, name="camera-reopen")
        self._cam_thread.start()

    def _reopen_camera(self, old):
        self._problem("camera stopped delivering pictures: reopening it", "camera")
        if old is not None:
            old.close()                                     # the dead handle keeps the old /dev/video number taken
        if self._cam_wanted and self.cam is old:
            new = self._open_camera()
            if new is not None and (not self._cam_wanted or self.cam is not old):     # disconnected meanwhile
                new.close()
            elif new is not None:
                self.cam = new
                self.log(f"camera reopened (index {new.index})")
                self._clear("camera")
        self._cam_next = time.monotonic() + 2.0

    def _open_camera(self):
        """A new Webcam, or None (not plugged in / does not open)."""
        cfg = self.cfg
        name = str(cfg["hardware"].get("camera_name") or "")
        if name and sys.platform.startswith("linux"):
            dev, seen = find_camera(name)
            if dev is None:                             # never another camera instead: the laptop's own one would look like a working rover camera
                self._problem(f"camera '{name}' is not plugged in (hardware.camera_name). Cameras here: {', '.join(seen) or 'none'}", "camera")
                return None
            cfg["hardware"]["camera_index"] = dev
        cam = Webcam(cfg)
        cam.index = cfg["hardware"]["camera_index"]
        if not cam.cap.isOpened():
            cam.close()
            self._problem(f"camera index {cfg['hardware']['camera_index']} did not open (pick another in Connections)", "camera")
            return None
        return cam

    def connect_camera(self):
        self.disconnect("camera")
        cfg = self.cfg
        self._cam_wanted = cfg["camera"].get("source") != "realsense"
        try:
            if cfg["camera"].get("source") == "realsense":
                from .realsense import RealSenseCamera
                self.cam = RealSenseCamera(cfg)
            else:
                self.cam = self._open_camera()
                if self.cam is None:
                    return False
            self._clear("camera")
            return True
        except Exception as e:
            self._problem(f"camera failed: {e!r}", "camera")
            return False

    def disconnect(self, kind):
        if kind == "camera":
            self._cam_wanted = False
        attr = {"motor": "motor", "mechanism": "mech", "camera": "cam", "rear": "rear", "sensor": "sensor_link", "imu": "imu_link"}.get(kind)
        o = getattr(self, attr, None) if attr else None
        if o is not None:
            try:
                o.close()
            except Exception:
                pass
            setattr(self, attr, None)
        self.used.pop(kind, None)
        if kind == "mechanism":
            self._mech_port, self._mech_lost = None, False
        if kind == "motor":
            self._motor_port = None                 # a deliberate disconnect: the supervisor must not bring it back
            self._rc_lost_t, self._rc_fails = None, 0
        elif kind == "sensor":
            self._sensor_generation += 1             # cancel any in-flight background reopen
            self._sensor_spec = None
            self._sensor_lost_t, self._sensor_fails = None, 0
            self._sensor_next = 0.0

    def connect(self):
        h, cfg = self.h, self.cfg
        self.log(f"serial ports: {self.list_ports()}")
        if self._want("motor"):
            self.connect_motor(h["motor_port"])
        if self._want("sensor"):
            self.connect_sensor(h["lidar_port"])
        if h.get("imu_port") and self._want("sensor"):
            try:
                self.imu_link = open_link(h["imu_port"], h["imu_baud"])
                self.imu_link.on_line = lambda s: self.stream.feed_line(s)
            except Exception as e:
                self._problem(f"IMU link failed: {e!r}", "IMU")
        if needs_bno085(cfg) and self._want("sensor"):
            self.connect_bno085()
        if (cfg["features"]["mechanism"] or self.only) and self._want("mechanism"):
            self.connect_mechanism(h["mechanism_port"])
        if (cfg["features"]["camera"] or self.only) and self._want("camera"):
            self.connect_camera()
            if (cfg.get("camera_rear") or {}).get("enabled") and not self.only:
                self.connect_rear()
        return self

    def connect_rear(self):
        """The backward webcam (camera_rear), also from the Connections tab. An extra: the rover drives without it."""
        self.disconnect("rear")
        if not (self.cfg.get("camera_rear") or {}).get("enabled"):
            self._problem("rear camera is switched off (camera_rear.enabled)", "rear camera")
            return False
        from .rear_camera import RearCameraProcess
        try:
            self.rear = RearCameraProcess(self.cfg, self.log)
            self._clear("rear camera")
            return True
        except Exception as e:
            self._problem(f"rear camera: {e}", "rear camera")
            return False

    # ------------------------------------------------------------ frame
    def read_frame(self):
        cfg = self.cfg
        self.supervise_motor()                  # reopen a dead motor link (non-blocking); every front end (main_real, ROS host) reads frames
        self.supervise_camera()                 # reopen a webcam that dropped off the USB
        self.supervise_sensor()                 # recover a silent sensor/IMU ESP32 stream without blocking this frame
        self.supervise_mechanism()
        self.supervise_bno085()
        f = SensorFrame(t=time.monotonic())
        cam = self.cam
        if cam is not None and hasattr(cam, "depth_on"):
            cam.depth_on = bool(cfg["depth"]["enabled"])             # the RealSense keeps its depth stream; this switch is live
        if cam is not None and cam.ok and cam.id != self.last_cam_id:
            self.last_cam_id = cam.id
            if getattr(cam, "intr", None):
                f.aux["cam_intr"] = cam.intr                          # factory intrinsics (RealSense): the core prefers them to hfov
            f.image, f.image_new = cam.frame, True
            f.image_t = getattr(cam, "frame_t", None) or None
            sh = getattr(cam.frame, "shape", None)
            if sh is not None and (sh[1], sh[0]) != (cfg["camera"]["width"], cfg["camera"]["height"]):
                usb = str(getattr(cam, "usb", "") or "")
                fix = (f"the RealSense is on USB {usb}: plug it into a USB 3 port (blue) with a USB 3 cable" if usb.startswith("2")
                       else "tag ranges will be wrong (set them to what the camera gives)")
                self._problem(f"camera delivers {sh[1]}x{sh[0]} but camera.width/height are {cfg['camera']['width']}x"
                              f"{cfg['camera']['height']}: {fix}", "camera delivers")
            pack = getattr(cam, "pack", None)                         # RealSense: (id, depth, intr, capture t, VIO gray) in one piece
            if pack is None and getattr(cam, "depth", None) is not None:
                pack = (cam.depth_id, cam.depth, cam.depth_intr, None, None)
            if cfg["depth"]["enabled"] and pack is not None and pack[0] != self.last_depth_id:
                self.last_depth_id = pack[0]
                fx, fy, cx, cy = pack[2]
                f.depth, f.depth_new = DepthFrame(t=pack[3] if pack[3] is not None else f.t, depth=pack[1], fx=fx, fy=fy, cx=cx, cy=cy), True
                if pack[4] is not None:
                    f.aux["rs_gray"] = pack[4]                        # (t, gray, (w, h, fx, fy, cx, cy), "ir1" | "color"), registered to f.depth
        if self.rear is not None:
            self.rear.fill(f.aux)
        scan = self.stream.take_scan()
        if scan is not None:
            f.lidar, f.lidar_new = scan, True                         # scan.t = time of its last point (host clock)
        self._route_imu(f)
        cg = getattr(cam, "cam_gravity", None) if cam is not None else None
        if cg is not None:
            f.aux["cam_gravity"] = cg                                 # (t, gx, gy, gz) unit gravity DOWN, camera optical frame
            fg = getattr(getattr(cam, "fusion", None), "gate", None)
            if fg is not None and fg.mean is not None:
                f.aux["cam_acc"] = fg.mean                            # |a| of the same sensor (terrain/attitude.py checks it)
        self._read_wheels(f)
        if self.motor is not None:
            f.manual, f.link_ok = self.motor.manual, self.motor.link_ok
            f.aux["ch5"] = self.motor.rc[0] if self.motor.rc_valid else None
        else:
            f.link_ok = bool(self.only) and "motor" not in self.only    # part tools without a motor board: not "link lost"
        if self.mech is not None:
            if f.manual:
                self.mech.halt_motion("manual (CH5)")
            st = self.mech.st
            f.mech = MechStatus(st.state, st.seq, st.action, st.result, arm=self.mech.arm_feedback())
            if f.mech.arm is not None:
                f.mech.arm.lost, f.mech.arm.link_gen = getattr(self, "_mech_lost", False), getattr(self, "_mech_gen", 0)
        else:
            f.mech = MechStatus("unavailable")
        f.aux["beats"] = self.heartbeats()
        return f

    def _route_imu(self, f):
        """Pick the IMU stream(s) for this frame (imu.source) and hold the last sample between IMU lines. Split out of read_frame so
        the fused path and the per-IMU health can be tested without a device."""
        cfg, cam = self.cfg, self.cam
        ic = cfg["imu"]
        src = self.imu_source(f.t)
        rs_batch = cam.take_imu() if (cam is not None and hasattr(cam, "take_imu")) else []
        bno_batch = self.stream.take_imu_all()                        # always drained (the other source is a cross-check only)
        if src == "fused":                                            # V8: yaw rate of both IMUs fused (autonomy/imu_fusion.py)
            b85 = self.bno.take_all() if self.bno is not None else []
            fz = self._fuser()
            batch, other = fz.feed({"realsense": rs_batch, self._fusion_second: b85 if self._fusion_second == "bno085" else bno_batch}, now=f.t), []
            f.aux["imu_fusion"] = fz.status()
            events = fz.take_events()
            if self._fusion_second == "bno055" and not self.has_bno_board():
                self._clear("IMU fusion")                              # one IMU only: nothing is fused, _imu_problems says if it is silent
            else:
                for ev in events:
                    self._problem(ev, "IMU fusion")
        elif src == "bno085":
            b85 = self.bno.take_all() if self.bno is not None else []
            batch, other = b85, (rs_batch or bno_batch)
        else:
            batch, other = (rs_batch, bno_batch) if src == "realsense" else (bno_batch, rs_batch)
        if other:
            f.aux["imu_other"] = other[-1]                            # latest sample of the source NOT in use (disagreement check)
        if src != self._imu_src:
            self._imu_last, self._imu_src = None, src                 # never hold a sample of the other source
        imu = batch[-1] if batch else None
        f.imu_batch = batch
        f.aux["imu_src"] = src
        if imu is not None:
            self._imu_last = (imu, f.t)
        if self._imu_last and f.t - self._imu_last[1] < 0.2:             # hold the last sample between IMU lines
            s = self._imu_last[0]
            f.imu = s
            f.imu_ok = s.cal[1] >= ic["min_gyro_cal"] and s.cal[0] >= ic["min_sys_cal"]

    def _read_wheels(self, f):
        """frame.wheels (rad, FL FR RL RR) from the motor ESP32's ENC lines (encoders.source motor | auto) or the sensor board's.
        frame.aux["enc"] says what the feed is doing so the core can report a stale feed; stale / uncalibrated -> wheels stay None."""
        ec = self.cfg["encoders"]
        src = str(ec.get("source", "auto")).lower()
        m = self.motor
        use_motor = m is not None and (src == "motor" or (src == "auto" and (m.enc_n > 0 or self.stream.enc_ticks is None)))
        if use_motor:
            ang, st = m.wheel_angles(ec, f.t)
            if st["state"] == "none":
                if src != "motor" or m.enc_fw is None:
                    return                                         # auto, or still waiting for the first line: nothing to report
                st["note"] = "no ENC line received (is this the v1 firmware?)" if m.enc_fw is False else st["note"]
            f.aux["enc"] = dict(st, src="motor")
            if m.enc is not None and m.enc_age(f.t) <= float(ec["max_age_s"]):
                f.aux["enc"]["raw"] = m.enc                        # health checks work without counts_per_rev
            self._clear("encoders")
            if st["state"] == "uncalibrated":
                self._problem(f"encoders: {st['note']}", "encoders")
            if ang is not None:
                f.wheels = ang
                f.wheel_pos = ((ang[0] + ang[2]) / 2, (ang[1] + ang[3]) / 2)
            return
        if src != "motor" and self.stream.enc_ticks is not None and ec.get("counts_per_rev"):
            k = 2 * math.pi / float(ec["counts_per_rev"])
            f.wheels = tuple(x * k for x in self.stream.enc_ticks)
            f.wheel_pos = ((f.wheels[0] + f.wheels[2]) / 2, (f.wheels[1] + f.wheels[3]) / 2)

    def imu_source(self, now=None):
        """Which IMU feeds frame.imu: use RealSense as a live fallback when no BNO055 source is connected."""
        want = str(self.cfg["imu"].get("source", DEFAULT_IMU_SOURCE)).lower()
        cam = self.cam
        rs_alive = cam is not None and hasattr(cam, "imu_alive") and cam.imu_alive(now)
        if want in ("realsense", "rs", "d435i"):
            return "realsense"
        if want in ("bno085", "bno08x"):
            return "bno085"
        if want == "fused":
            return "fused"
        if want == "auto":
            return "realsense" if rs_alive else "bno055"
        if not self.has_bno_board() and rs_alive:
            return "realsense"
        return "bno055"

    def _fuser(self):
        """The yaw-rate fuser (imu.source fused): the D435i IMU + the BNO055 (or the BNO085 when imu.fusion.primary says so). Mounts: the
        BNO's is imu.mount_matrix, the RealSense one rs_imu_mount() (depth.* mount or imu.rs_mount_matrix)."""
        if getattr(self, "_fz", None) is None:
            from adapters.realsense import rs_imu_mount
            from autonomy.imu import ImuMount
            from autonomy.imu_fusion import YawFuser
            fc = self.cfg["imu"].get("fusion") or {}
            self._fusion_second = "bno085" if str(fc.get("primary", "bno055")) == "bno085" or str(self.cfg["imu"].get("source", "")) == "bno085" else "bno055"
            self._fz = YawFuser({"realsense": rs_imu_mount(self.cfg, getattr(self.cam, "R_cam_imu", None)),
                                 self._fusion_second: ImuMount(self.cfg).R_rs}, fc)
        return self._fz

    def heartbeats(self):
        """Seconds since each background piece last did its job (watchdog). Only pieces that were alive are listed: a board that never
        sent anything is a connection problem (problems list), a board that WAS alive and went silent is a fault."""
        now = time.monotonic()
        b = {}
        m = self.motor
        if m is not None:
            b["motor"] = now - m.sender_t
        sl = self.sensor_link
        if sl is not None and self.stream.last_rx:
            b["sensor"] = now - self.stream.last_rx
        if self.stream.scan_times:
            b["lidar"] = now - self.stream.scan_times[-1]
        if self._imu_last is not None:
            # report the age as long as the IMU was alive this session (gating on imu_present, which turns false after 1 s, would
            # hide exactly the stall the watchdog is for). A board that says it has no IMU (caps imu=0) is not watched.
            b["imu"] = None if (self._imu_src != "realsense" and self.stream.caps.get("imu") == "0") else now - self._imu_last[1]
        cam = self.cam
        if cam is not None and getattr(cam, "last_t", None):
            b["camera"] = now - cam.last_t
        return {k: v for k, v in b.items() if v is not None}

    # ------------------------------------------------------------ actuation
    def mix(self, cmd):
        """(v, w) -> (left_pwm, right_pwm) honouring the motion fixes (hardware.swap_sides / invert_*)."""
        return mix_pwm(cmd, self.h, self.cfg["robot"])

    def pwm_to_slots(self, l, r):
        """Slot-level PWM for bench tests: applies swap / invert_forward / invert_left / invert_right (not invert_turn)."""
        h = self.h
        if h.get("invert_forward"):
            l, r = -l, -r
        if h["swap_sides"]:
            l, r = r, l
        if h["invert_left"]:
            l = -l
        if h["invert_right"]:
            r = -r
        return l, r

    def apply(self, cmd):
        if getattr(self, "_fz", None) is not None:                    # imu.source fused: biases are learned only while nothing drives the rover
            self._fz.note_command(time.monotonic(), abs(cmd.v) > 1e-6 or abs(cmd.w) > 1e-6 or bool(getattr(self.motor, "manual", False)))
        if self.motor is not None:
            l, r = self.mix(cmd)
            self.motor.duty = cmd.pulse_duty
            self.motor.set_pwm(l, r)
        if cmd.arm_servo is not None and self.mech is not None:
            self.mech.send_joints(cmd.arm_servo, cmd.arm_speed_dps)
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

    def sensor_cmd(self, line):
        """Send a command to the LiDAR/IMU board (IMU_CAL? / IMU_SAVE / IMU_CLEAR / IMU_REINIT / HELLO,1)."""
        if self.sensor_link is None:
            return False
        self.sensor_link.write_line(line)
        return True

    # ------------------------------------------------------------ misc
    def health(self):
        now = time.time()
        sl = self.sensor_link
        lb = self.h["lidar_baud"] if sl is not None and sl.__class__.__name__ == "SerialLink" else None
        cam = self.cam
        m = self.motor
        guard = getattr(self.mech, "guard", None)
        arm_stop = guard.stop_why if guard is not None and self.mech.v2 else ""
        return dict(
            motor=dict(connected=m is not None, link_ok=bool(m and m.link_ok), ch5=m.rc[0] if m else None, rc_valid=bool(m and m.rc_valid),
                       manual=bool(m and m.manual), sent_pwm=list(m.sent) if m else None, acks=m.acks if m else 0, errs=m.errs if m else 0,
                       last_err=m.last_err if m else "", port=self.used.get("motor"),
                       link_alive=bool(m and m.link.alive), link_error=(m.link.error if m else ""), reconnects=getattr(self, "motor_reconnects", 0),
                       reconnecting=getattr(self, "_rc_lost_t", None) is not None),
            lidar=dict(connected=sl is not None, port=self.used.get("sensor"), link_alive=bool(sl and getattr(sl, "alive", False)),
                       link_error=getattr(sl, "error", "") if sl else "", reconnects=getattr(self, "sensor_reconnects", 0),
                       reconnecting=getattr(self, "_sensor_lost_t", None) is not None, **self.stream.health(lb),
                       status=self.stream.status[-3:], net=self.stream.net[-2:]),
            rear=dict(enabled=bool((self.cfg.get("camera_rear") or {}).get("enabled")), connected=self.rear is not None,
                      ok=getattr(self.rear, "image", None) is not None, problem=getattr(self.rear, "problem", ""),
                      device=str((self.cfg.get("camera_rear") or {}).get("device", "auto"))),
            camera=dict(connected=cam is not None, ok=bool(cam and cam.ok), kind=(cam.__class__.__name__ if cam else None),
                        index=self.h["camera_index"], depth=bool(cam is not None and getattr(cam, "depth", None) is not None),
                        fps=round(getattr(cam, "fps", 0.0), 1) if cam else None, actual=getattr(cam, "actual", None) if cam else None,
                        backend=getattr(cam, "backend", None) if cam else None, decode_ms=round(getattr(cam, "decode_ms", 0.0), 1) if cam else None,
                        requested_fps=self.cfg["camera"].get("fps"), diagnosis=(cam.diagnosis() if cam is not None and hasattr(cam, "diagnosis") else None)),
            encoders=self._encoder_health(),
            mechanism=dict(connected=self.mech is not None, port=self.used.get("mechanism"), stop=arm_stop),
            imu=dict(source=self._imu_src, wanted=str(self.cfg["imu"].get("source", DEFAULT_IMU_SOURCE)), driver=self._imu_driver(),
                     lines=self._imu_lines(time.monotonic()),
                     realsense=cam.imu_status() if (cam is not None and hasattr(cam, "imu_status")) else None),
            bno085=self.bno.status() if self.bno is not None else None,
            realsense=cam.status() if (cam is not None and hasattr(cam, "imu_status")) else None,
            problems=list(self.problems) + ([f"arm: {arm_stop}"] if arm_stop else []) + ([cam.diagnosis()] if (cam is not None and hasattr(cam, "diagnosis") and cam.diagnosis()) else [])
            + self._imu_problems() + self._extra_problems())

    def _encoder_health(self):
        m = self.motor
        if m is None:
            return dict(source=None)
        _, st = m.wheel_angles(self.cfg["encoders"])
        return dict(source="motor" if m.enc_n else None, firmware_enc=m.enc_fw, lines=m.enc_n, bad_lines=m.enc_bad, counts=list(m.enc) if m.enc else None, **st)

    def has_bno_board(self):
        """Whether a connected adapter can provide a BNO055 sample.

        A Delta2C board that explicitly reports ``imu=0`` and an RPLIDAR cannot
        provide one. In those configurations a live RealSense IMU is sufficient.
        """
        if getattr(self, "imu_link", None) is not None:
            return True
        sl = getattr(self, "sensor_link", None)
        if sl is None or isinstance(sl, RPLidarDevice):
            return False
        caps = getattr(getattr(self, "stream", None), "caps", None) or {}
        if isinstance(caps, dict) and str(caps.get("imu", "")).strip().lower() in ("0", "false", "no", "off"):
            return False
        return True

    def _fused_view(self):
        """The fuser, when imu.source is fused and it has been built (None otherwise). Decided by the config, so a switch away from
        fused does not keep showing the fuser's old state."""
        fz = getattr(self, "_fz", None)
        if fz is not None and str(self.cfg["imu"].get("source", DEFAULT_IMU_SOURCE)).lower() == "fused":
            return fz
        return None

    def _imu_driver(self):
        """Which IMU drives the heading right now: the fuser's base (fused), else the source in use."""
        fz = self._fused_view()
        if fz is not None:
            return fz.status().get("base")
        return self._imu_src

    def _imu_lines(self, now):
        """Health of each IMU on its own, for the status dict and the Sensors tab: {name: {alive, age_s, why}}. In fused mode the
        fuser's own view (its alive / why, the time of its last sample); otherwise the BNO055 of the sensor board and the D435i.
        A line is alive when its last sample is younger than imu.max_age_s. No bno055 line without a board that could carry one."""
        fz = self._fused_view()
        if fz is not None:
            lines = {n: _imu_line(v["alive"], v["t_last"], v["why"], now) for n, v in fz.status().items() if isinstance(v, dict)}
            if not self.has_bno_board():
                lines.pop("bno055", None)
            return lines
        max_age = float(self.cfg["imu"].get("max_age_s", 0.3))
        cam = self.cam
        bno_t = self.stream.imu.t if self.stream.imu is not None else None
        rs_t = getattr(cam, "imu_last_t", None) if cam is not None else None
        lines = {"realsense": _imu_line(rs_t is not None and now - rs_t <= max_age, rs_t, "", now)}
        if self.has_bno_board():
            lines["bno055"] = _imu_line(bno_t is not None and now - bno_t <= max_age, bno_t, "", now)
        return lines

    def _imu_problems(self):
        if not self.cfg["features"].get("imu", True):               # e.g. tools/run_part.py motors: no IMU wanted, none missing
            return []
        cam = self.cam
        acc = cam.accel_problem() if hasattr(cam, "accel_problem") else ""
        return ([acc] if acc else []) + self._imu_stream_problems()

    def _imu_stream_problems(self):
        want = str(self.cfg["imu"].get("source", DEFAULT_IMU_SOURCE)).lower()
        cam = self.cam
        if want == "fused":
            # one line per silent IMU; when both are silent the watchdog holds the rover (heartbeat "imu" goes stale)
            lines = self._imu_lines(time.monotonic())
            dead = [n for n, ln in lines.items() if not ln["alive"]]
            if list(lines) == ["realsense"]:
                return ["IMU: the RealSense IMU is not streaming: no heading, the rover holds until it streams again"] if dead else []
            if len(dead) == len(lines):
                return [f"IMU fused: both IMUs not streaming ({', '.join(dead)}): no heading, the rover holds until one streams again"]
            return [f"IMU fused: {n} not streaming ({lines[n]['why'] or 'no samples'}): the other IMU carries the heading" for n in dead]
        if want in ("realsense", "rs", "d435i") and not (cam is not None and hasattr(cam, "imu_alive") and cam.imu_alive()):
            note = getattr(cam, "imu_note", "") if cam is not None else ""
            return [f"imu.source is realsense but the RealSense IMU is not streaming{': ' + note if note else ' (camera.source realsense?)'}"]
        return []

    def traffic(self, since_motor=0, since_sensor=0):
        """Last lines to / from the motor and sensor boards (dashboard traffic panel)."""
        m, sl = self.motor, self.sensor_link
        return dict(simulated=False, motor=m.link.tap.snapshot(since_motor) if m is not None else None,
                    sensor=sl.tap.snapshot(since_sensor) if sl is not None else None)

    def last_line(self):
        m = self.motor
        return m.link.tap.last["TX"] if m is not None else ""

    def raw_scan(self):
        return self.stream.last_scan_raw

    def raw_imu(self):
        """Last sample of the IMU in use (src says which: the BNO055 mount calibration must not run on RealSense samples)."""
        if self._imu_src in ("realsense", "bno085", "fused"):
            s = self._imu_last[0] if self._imu_last else None
        else:
            s = self.stream.imu
        if s is None:
            return None
        return dict(sys=s.cal[0], gyro=s.cal[1], accel=s.cal[2], mag=s.cal[3], sample=s, src=self._imu_src or "bno055")

    def close(self):
        for k in ("motor", "mechanism", "camera", "sensor", "imu"):
            self.disconnect(k)
        if self.rear is not None:
            self.rear.close()
            self.rear = None
        if self.bno is not None:
            self.bno.close()

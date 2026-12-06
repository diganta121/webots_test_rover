"""Slamtec RPLIDAR serial protocol (A1 / A2 / A3 / S1 / C1 family) without the vendor SDK: pyserial only.

Used when `lidar.kind: rplidar` (Jetson build: the RPLidar replaces the Delta2C + sensor ESP32). Everything below the serial port is
pure functions and a byte parser, so it is tested on synthetic bytes; the device class takes an injectable serial opener.

Protocol (little endian):
  request          0xA5, cmd [, payload length, payload..., checksum = XOR of all previous bytes]
  response         descriptor 0xA5 0x5A, u32 (bits 0-29 data length, bits 30-31 send mode: 0 single / 1 multiple), data type byte,
                   then `length` bytes (single) or an endless stream of `length`-byte packets (multiple)
  SCAN        0x20 -> type 0x81, 5-byte nodes:  b0 = quality<<2 | !S<<1 | S   b1 = angle_q6 low 7 bits <<1 | C(=1)   b2 = angle_q6 high 8 bits
                                                b3,b4 = distance_q2 (mm * 4)        angle = angle_q6 / 64 degrees, S = first node of a revolution
  EXPRESS     0x82 -> type 0x82, 84-byte packets (A2M8 and newer, 4 kHz): see decode_express_packet.
  STOP 0x25, RESET 0x40, GET_INFO 0x50, GET_HEALTH 0x52, SET_MOTOR_PWM 0xA8 (A2 / A3 / S1: u16 payload, A1 uses the DTR line instead)
The standard SCAN decoding is the well documented one. The EXPRESS decoding follows the protocol document from memory and has only been
checked against packets built by this module's own encoder (tests/test_rplidar.py): treat it as UNVERIFIED until it ran on a real unit.
Angles run CLOCKWISE seen from above: set lidar.mirror: true (the hardware profile already does for the Delta2C, same direction).
"""
import math
import threading
import time

from .delta2c import Delta2CStream, _now
from .linetap import LineTap

SYNC1, SYNC2 = 0xA5, 0x5A
CMD_STOP, CMD_RESET, CMD_SCAN, CMD_EXPRESS_SCAN, CMD_FORCE_SCAN = 0x25, 0x40, 0x20, 0x82, 0x21
CMD_GET_INFO, CMD_GET_HEALTH, CMD_SET_MOTOR_PWM = 0x50, 0x52, 0xA8
TYPE_SCAN, TYPE_EXPRESS, TYPE_INFO, TYPE_HEALTH = 0x81, 0x82, 0x04, 0x06
SCAN_NODE_BYTES, EXPRESS_PACKET_BYTES = 5, 84
HEALTH_NAMES = {0: "good", 1: "warning", 2: "error"}


# ----------------------------------------------------------------------------- requests
def build_request(cmd, payload=b""):
    """0xA5 cmd [len payload checksum]. The checksum is the XOR of every byte before it."""
    if not payload:
        return bytes((SYNC1, cmd))
    body = bytes((SYNC1, cmd, len(payload))) + bytes(payload)
    cs = 0
    for b in body:
        cs ^= b
    return body + bytes((cs,))


def request_scan(express=False):
    return build_request(CMD_EXPRESS_SCAN, bytes(5)) if express else build_request(CMD_SCAN)    # express working mode 0 + 4 reserved bytes


def request_motor_pwm(pwm):
    return build_request(CMD_SET_MOTOR_PWM, int(max(0, min(1023, pwm))).to_bytes(2, "little"))


# ----------------------------------------------------------------------------- decoding
def decode_scan_node(b):
    """5 bytes -> (new_revolution, quality 0-63, angle_deg, distance_mm) or None if the check bits are wrong (lost byte sync)."""
    s, not_s = b[0] & 1, (b[0] >> 1) & 1
    if s == not_s or not (b[1] & 1):
        return None
    angle_q6 = (b[1] >> 1) | (b[2] << 7)
    dist_q2 = b[3] | (b[4] << 8)
    return bool(s), b[0] >> 2, angle_q6 / 64.0, dist_q2 / 4.0


def encode_scan_node(new_rev, quality, angle_deg, dist_mm):
    """The inverse of decode_scan_node (tests and the fake device)."""
    a, d = int(round((angle_deg % 360.0) * 64)) & 0x7FFF, int(round(dist_mm * 4)) & 0xFFFF
    s = 1 if new_rev else 0
    return bytes(((quality & 0x3F) << 2 | (1 - s) << 1 | s, (a & 0x7F) << 1 | 1, a >> 7, d & 0xFF, d >> 8))


def _sext(v, bits):
    return v - (1 << bits) if v & (1 << (bits - 1)) else v


def express_checksum(pkt):
    cs = 0
    for b in pkt[2:]:
        cs ^= b
    return cs


def parse_express_packet(pkt):
    """84 bytes -> (start_angle_deg, new_revolution, [(dist_mm, dtheta_deg) x 32]) or None when sync / checksum fail.
    Bytes 0-1: 0xA / 0x5 in the high nibbles + the 8-bit checksum split over the low nibbles; bytes 2-3: start angle q6 (15 bit) + start flag
    (bit 7 of byte 3); then 16 cabins of 5 bytes = two measurements: u16 (distance mm << 2 | dtheta high 2 bits) x 2 and one byte with the
    two dtheta low nibbles. dtheta is a signed 6 bit value in 1/8 degree, subtracted from the interpolated angle."""
    if len(pkt) != EXPRESS_PACKET_BYTES or (pkt[0] >> 4) != 0xA or (pkt[1] >> 4) != 0x5:
        return None
    if (pkt[0] & 0xF) | ((pkt[1] & 0xF) << 4) != express_checksum(pkt):
        return None
    start = (pkt[2] | ((pkt[3] & 0x7F) << 8)) / 64.0
    meas = []
    for i in range(16):
        c = pkt[4 + 5 * i:9 + 5 * i]
        d1, d2 = c[0] | (c[1] << 8), c[2] | (c[3] << 8)
        t1 = _sext((c[4] & 0xF) | ((d1 & 3) << 4), 6) / 8.0
        t2 = _sext((c[4] >> 4) | ((d2 & 3) << 4), 6) / 8.0
        meas.append((float(d1 >> 2), t1))
        meas.append((float(d2 >> 2), t2))
    return start, bool(pkt[3] >> 7), meas


def encode_express_packet(start_angle_deg, new_rev, meas):
    """The inverse of parse_express_packet for tests: `meas` = 32 (dist_mm, dtheta_deg)."""
    a = int(round((start_angle_deg % 360.0) * 64)) & 0x7FFF
    body = bytearray((a & 0xFF, (a >> 8) | (0x80 if new_rev else 0)))
    for i in range(16):
        (da, ta), (db, tb) = meas[2 * i], meas[2 * i + 1]
        ta, tb = int(round(ta * 8)) & 0x3F, int(round(tb * 8)) & 0x3F
        body += bytes(((int(da) << 2 | (ta >> 4)) & 0xFF, (int(da) << 2 | (ta >> 4)) >> 8,
                       (int(db) << 2 | (tb >> 4)) & 0xFF, (int(db) << 2 | (tb >> 4)) >> 8, (ta & 0xF) | ((tb & 0xF) << 4)))
    cs = 0
    for b in body:
        cs ^= b
    return bytes((0xA0 | (cs & 0xF), 0x50 | (cs >> 4))) + bytes(body)


def express_points(start, next_start, meas):
    """The 32 (angle_deg, dist_mm) of one express packet: the angle advances evenly towards the NEXT packet's start angle."""
    inc = ((next_start - start) % 360.0) / 32.0
    return [((start + inc * k - meas[k][1]) % 360.0, meas[k][0]) for k in range(32)]


class RPLidarParser:
    """Incremental byte parser. feed(bytes) -> events: ("point", new_rev, angle_deg, dist_mm, quality) | ("info", dict) | ("health", status, code)."""

    def __init__(self):
        self.buf = bytearray()
        self.desc = None              # (data_length, send_mode, data_type) once the descriptor was read
        self.bad_bytes = 0            # bytes dropped to regain sync
        self.bad_packets = 0
        self._prev = None             # express: previous packet (start, new_rev, meas) waiting for the next start angle

    def reset(self):
        self.buf.clear()
        self.desc = None
        self._prev = None

    def feed(self, data):
        self.buf += data
        out = []
        while True:
            if self.desc is None:
                i = self.buf.find(bytes((SYNC1, SYNC2)))
                if i < 0:
                    self.bad_bytes += max(0, len(self.buf) - 1)
                    del self.buf[:max(0, len(self.buf) - 1)]            # keep a possible lone 0xA5
                    break
                if len(self.buf) < i + 7:
                    self.bad_bytes += i
                    del self.buf[:i]
                    break
                self.bad_bytes += i
                length_mode = int.from_bytes(self.buf[i + 2:i + 6], "little")
                self.desc = (length_mode & 0x3FFFFFFF, length_mode >> 30, self.buf[i + 6])
                del self.buf[:i + 7]
                self._prev = None
            n, mode, typ = self.desc
            if mode == 0:                                             # single response (info / health)
                if len(self.buf) < n:
                    break
                body = bytes(self.buf[:n])
                del self.buf[:n]
                self.desc = None
                if typ == TYPE_INFO and n == 20:
                    out.append(("info", dict(model=body[0], firmware=f"{body[2]}.{body[1]:02d}", hardware=body[3], serial=body[4:20].hex())))
                elif typ == TYPE_HEALTH and n == 3:
                    out.append(("health", HEALTH_NAMES.get(body[0], "?"), body[1] | (body[2] << 8)))
                continue
            if typ == TYPE_SCAN and n == SCAN_NODE_BYTES:
                if len(self.buf) < n:
                    break
                node = decode_scan_node(self.buf[:n])
                if node is None:
                    del self.buf[0]
                    self.bad_bytes += 1
                    continue
                del self.buf[:n]
                out.append(("point", node[0], node[2], node[3], node[1]))
            elif typ == TYPE_EXPRESS and n == EXPRESS_PACKET_BYTES:
                if len(self.buf) < n:
                    break
                pk = parse_express_packet(bytes(self.buf[:n]))
                if pk is None:
                    del self.buf[0]
                    self.bad_bytes += 1
                    continue
                del self.buf[:n]
                if self._prev is not None:
                    st, rev, meas = self._prev
                    for k, (a, d) in enumerate(express_points(st, pk[0], meas)):
                        out.append(("point", rev and k == 0, a, d, 47 if d > 0 else 0))
                self._prev = pk
            else:
                self.desc = None                                      # unknown stream: look for the next descriptor
        return out


# ----------------------------------------------------------------------------- stream (same outputs as Delta2CStream)
class RPLidarStream(Delta2CStream):
    """Assembles revolutions from the RPLidar byte stream into LidarScan (mount transform lidar.x_m / y_m / yaw_deg / mirror, t = the last
    point, host clock). A Delta2CStream underneath, so the IMU / ENC line handling (a separate sensor board on `hardware.imu_port`)
    keeps working and HardwareIO does not care which LiDAR is behind `stream`."""

    def __init__(self, cfg):
        super().__init__(cfg)
        self.parser = RPLidarParser()
        self.info = {}
        self.health_state = None
        self.rev = 0
        self.points_total = 0

    def feed_bytes(self, data, now=None):
        now = _now() if now is None else now
        self.bytes += len(data)
        self.last_rx = now
        bm = self.byte_marks
        if not bm or now - bm[-1][0] >= 0.05:
            bm.append((now, self.bytes))
            while bm and now - bm[0][0] > 5.0:
                bm.popleft()
        for ev in self.parser.feed(data):
            kind = ev[0]
            if kind == "point":
                _, new_rev, ang, dist, q = ev
                if new_rev:
                    self._finish(now)
                    self.rev += 1
                    self.cur_id, self.cur_t = self.rev, now
                    self.lines += 1
                if self.cur_id is None:
                    continue                                          # the partial first revolution
                if dist <= 0 or not math.isfinite(ang):
                    continue                                          # no return on this bearing
                self.cur.append((ang, dist, q))
                self.cur_last = now
                self.points_total += 1
            elif kind == "info":
                self.info = ev[1]
                self.status = (self.status + [f"RPLIDAR model {ev[1]['model']} fw {ev[1]['firmware']}"])[-10:]
            elif kind == "health":
                self.health_state = (ev[1], ev[2])
                if ev[1] != "good":
                    self.status = (self.status + [f"RPLIDAR health {ev[1]} code {ev[2]}"])[-10:]
        self.bad = self.parser.bad_bytes + self.parser.bad_packets
        if self.scan_times:
            self.speed_hz = self.rate(self.scan_times, now)


# ----------------------------------------------------------------------------- device
class RPLidarDevice:
    """Owns the serial port and a reader thread that feeds an RPLidarStream. `opener(port, baud)` -> object with read / write / in_waiting /
    close (default pyserial); tests pass a fake. Looks like a link to HardwareIO (alive, error, tap, write_line, close)."""

    def __init__(self, cfg, stream, port, opener=None):
        self.cfg, self.stream, self.port = cfg, stream, port
        self.rc = cfg["rplidar"]
        self.opener = opener or self._open_pyserial
        self.ser = None
        self.alive = False
        self.error = ""
        self.rx_bytes = 0
        self.tap = LineTap(f"rplidar:{port}", 50)
        self._run = False
        self._thread = None

    @staticmethod
    def _open_pyserial(port, baud):
        import serial                                                 # optional dependency, imported only when a real port is opened
        return serial.Serial(port, baud, timeout=0.01, write_timeout=0.5)

    def start(self):
        self.ser = self.opener(self.port, int(self.rc["baud"]))
        self.stream.parser.reset()
        self._send(build_request(CMD_STOP))
        time.sleep(0.01)
        self._drain()
        self._motor(True)
        self._send(build_request(CMD_GET_HEALTH))
        self._send(build_request(CMD_GET_INFO))
        self._read_for(0.4)                                           # health + info arrive as single responses before the scan starts
        self._send(request_scan(str(self.rc.get("mode", "standard")).lower() == "express"))
        self.alive, self._run = True, True
        self._thread = threading.Thread(target=self._loop, daemon=True, name="rplidar")
        self._thread.start()
        return self

    def _send(self, data):
        self.tap.tx(data.hex())
        self.ser.write(data)

    def _drain(self):
        n = getattr(self.ser, "in_waiting", 0)
        if n:
            self.ser.read(n)

    def _motor(self, on):
        mode = str(self.rc.get("motor", "dtr")).lower()
        if mode == "dtr":
            try:
                self.ser.dtr = not on                                 # A1 adapter board: DTR low = motor on
            except Exception as e:                                    # noqa: BLE001
                self.error = f"DTR motor control failed: {e!r}"
        elif mode == "cmd":
            self._send(request_motor_pwm(self.rc.get("motor_pwm", 600) if on else 0))

    def _read_for(self, sec):
        end = time.monotonic() + sec
        while time.monotonic() < end:
            data = self._read_once()
            if not data:
                time.sleep(0.005)

    def _read_once(self):
        n = getattr(self.ser, "in_waiting", 0)
        data = self.ser.read(n if n else 1) if n else b""
        if data:
            self.rx_bytes += len(data)
            self.stream.feed_bytes(data)
        return data

    def _loop(self):
        while self._run:
            try:
                if not self._read_once():
                    time.sleep(0.002)
            except Exception as e:                                    # noqa: BLE001  a pulled USB cable must not kill the thread silently
                self.error, self.alive = f"RPLidar read failed: {e!r}", False
                return

    def write_line(self, line):
        """Sensor-board commands (IMU_CAL? ...) do not exist on an RPLidar."""
        self.tap.tx(f"(ignored for RPLidar) {line}")

    def close(self):
        self._run = False
        self.alive = False
        if self._thread is not None:
            self._thread.join(timeout=0.5)
        if self.ser is not None:
            try:
                self._send(build_request(CMD_STOP))
                self._motor(False)
                self.ser.close()
            except Exception:                                         # noqa: BLE001
                pass

    @staticmethod
    def probe(port, baud, opener=None, timeout=0.6):
        """True if `port` answers GET_INFO with an RPLidar descriptor. Never call it on a port that is already in use."""
        ser = (opener or RPLidarDevice._open_pyserial)(port, baud)
        try:
            ser.write(build_request(CMD_STOP))
            time.sleep(0.01)
            ser.write(build_request(CMD_GET_INFO))
            p, end = RPLidarParser(), time.monotonic() + timeout
            while time.monotonic() < end:
                n = getattr(ser, "in_waiting", 0)
                for ev in p.feed(ser.read(n) if n else b""):
                    if ev[0] == "info":
                        return True
                time.sleep(0.01)
            return False
        finally:
            try:
                ser.close()
            except Exception:                                         # noqa: BLE001
                pass

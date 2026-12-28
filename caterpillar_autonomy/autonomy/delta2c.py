"""Parser for the Delta2C-PRO_D_V001 ESP32 sketch output (USB 921600 baud or TCP port 8888).

Lines produced by the sketch:
  STATUS,<text>                      boot / diagnostic messages
  NET,STA,<ip> | NET,AP,<ip> | NET,TCP_PORT,<port>
  SCAN,<scan_id>,<speed_hz>          marks the start of a revolution
  P,<scan_id>,<angle_deg>,<distance_mm>,<quality>,<esp32_micros>     one point (quality 0 / dist 0 are already dropped)
  STAT,<good_meas_frames>,<speed_frames>,<checksum_errors>,<malformed>,<speed_hz>,<age_ms>
Added by firmware/lidar_imu_esp32 (the same sketch + a BNO055):
  P,<scan_id>,<angle_deg>,<distance_mm>,<quality>                    compact point line (no micros)
  IMU,<ts_us>,<qw>,<qx>,<qy>,<qz>,<gx>,<gy>,<gz>,<lx>,<ly>,<lz>,<ax>,<ay>,<az>,<sys>,<gyro>,<accel>,<mag>   (19 fields)
  IMU,<ts_us>,<qw>,<qx>,<qy>,<qz>,<sys>,<gyro>,<accel>,<mag>        (legacy 10-field form also accepted)
  IMUSTAT,<present>,<mode>,<sys>,<gyro>,<accel>,<mag>,<saved>,<temp>
  HELLO_ACK,1,ESP32_SENSOR,1      CAPS,lidar=1,imu=0|1,...      ACK,<cmd>,<info>  NACK,<cmd>,<reason>   PONG,<seq>
  ENC,<ts>,<fl>,<fr>,<rl>,<rr>    (optional encoder counts, if a board adds them)
"""
import collections
import dataclasses
import math
import time

import numpy as np

from .imu import parse_imu_full
from .types import LidarScan


def _now():
    return time.monotonic()                 # one clock for every host time stamp (frames, scans, IMU samples)


class Delta2CStream:
    """Feed it text lines; it assembles scans and keeps health metrics.

    Speed: called for every line (~3000/s with the LiDAR running), so the bookkeeping is O(1) per line (deques), and
    every IMU sample is queued (take_imu_all) instead of only the newest one being kept. IMU samples get a HOST time
    from the board's microsecond stamp: offset = the smallest (receive - board) time seen, i.e. the least-delayed line,
    tracking slow clock drift. Scan points keep their order within the revolution (frac) for deskewing."""

    def __init__(self, cfg):
        self.lc = cfg["lidar"]
        self.ic = cfg["imu"]
        self.cur_id = None
        self.cur = []                     # (angle_deg, dist_mm, quality)
        self.cur_t = 0.0
        self.last_scan = None             # LidarScan (robot frame)
        self.last_scan_raw = None         # (angles_deg, dist_mm) for the self-test
        self.scan_new = False
        self.scan_times = collections.deque(maxlen=30)
        self.cur_last = 0.0
        self.imu = None                 # ImuSample
        self.imu_new = False
        self.imu_q = collections.deque(maxlen=400)      # every sample since the last take_imu_all() (host time stamps)
        self.imu_off = None             # host - board clock offset (s)
        self.imu_times = collections.deque(maxlen=100)
        self.hello = False              # HELLO_ACK,1,ESP32_SENSOR,1 received
        self.caps = {}                  # CAPS,lidar=1,imu=0,...
        self.imustat = {}               # IMUSTAT,... (presence, mode, calibration, saved offsets)
        self.replies = []               # ACK / NACK / PONG lines for commands we sent
        self.enc_ticks = None
        self.stat = {}
        self.outages = []               # why the LiDAR gave no measurements, in words (the adapter logs and empties it)
        self._outage = None             # STAT counters when the running outage began
        self.status = []
        self.net = []
        self.bytes = 0
        self.byte_marks = collections.deque()
        self.lines = 0
        self.bad = 0
        self.speed_hz = 0.0
        self.last_rx = 0.0

    # ------------------------------------------------------------ geometry
    def to_robot(self, angle_deg, dist_mm):
        """Sensor polar -> robot frame. mirror=True means the sensor's angles run clockwise."""
        lc = self.lc
        a = np.radians(np.asarray(angle_deg, float))
        if lc["mirror"]:
            a = -a
        a = a + math.radians(lc["yaw_deg"])
        r = np.asarray(dist_mm, float) / 1000.0
        return np.stack([r * np.cos(a) + lc["x_m"], r * np.sin(a) + lc["y_m"]], axis=1)

    def _finish(self, now):
        if len(self.cur) >= 20:
            arr = np.asarray(self.cur, float)
            n = len(arr)
            t_end = self.cur_last if self.cur_last > self.cur_t else now
            self.last_scan = LidarScan(t=t_end, xy=self.to_robot(arr[:, 0], arr[:, 1]), n_raw=n,
                                       frac=np.linspace(0.0, 1.0, n), t0=self.cur_t)
            self.last_scan_raw = (arr[:, 0], arr[:, 1], arr[:, 2])
            self.scan_new = True
            self.scan_times.append(now)
        self.cur = []

    def _imu_host_time(self, dev_t, now):
        """Board time -> host time. The smallest observed (now - board) is the least delayed line."""
        off = now - dev_t
        if self.imu_off is None or abs(off - self.imu_off) > 1.0:           # first sample / board rebooted
            self.imu_off = off
        elif off < self.imu_off:
            self.imu_off = off
        else:
            self.imu_off += 0.0005 * (off - self.imu_off)                    # follow slow drift of the two clocks
        return dev_t + self.imu_off

    # ------------------------------------------------------------ line handling
    def feed_line(self, line, now=None):
        now = _now() if now is None else now
        self.lines += 1
        self.bytes += len(line) + 1
        self.last_rx = now
        bm = self.byte_marks
        if not bm or now - bm[-1][0] >= 0.05:                # one mark per 50 ms is plenty for a bytes/s figure
            bm.append((now, self.bytes))
            while bm and now - bm[0][0] > 5.0:
                bm.popleft()
        line = line.strip()
        if not line:
            return
        c = line[0]
        try:
            if c == "P" and line.startswith("P,"):
                p = line.split(",")
                sid, ang, dist = int(p[1]), float(p[2]), float(p[3])
                q = int(p[4]) if len(p) > 4 else 40               # compact lines may omit quality
                if sid != self.cur_id:                       # missed the SCAN marker: new revolution anyway
                    self._finish(now)
                    self.cur_id, self.cur_t = sid, now
                if not (math.isfinite(ang) and math.isfinite(dist)) or dist <= 0:
                    self.bad += 1
                    return
                self.cur.append((ang, dist, q))
                self.cur_last = now
            elif line.startswith("SCAN,"):
                p = line.split(",")
                self._finish(now)
                self.cur_id, self.cur_t = int(p[1]), now
                self.speed_hz = float(p[2])
            elif line.startswith("STAT,"):
                p = line.split(",")
                before, self.stat = self.stat, dict(good=int(p[1]), speed=int(p[2]), checksum_err=int(p[3]), malformed=int(p[4]),
                                                    speed_hz=float(p[5]), age_ms=int(p[6]))
                self._judge(before)
            elif line.startswith("STATUS,"):
                self.status = (self.status + [line[7:]])[-10:]
            elif line.startswith("NET,"):
                self.net = (self.net + [line[4:]])[-6:]
            elif line.startswith("IMU,"):
                d = parse_imu_full(line)
                if d:
                    d = dataclasses.replace(d, t=self._imu_host_time(d.t, now))
                    self.imu, self.imu_new = d, True
                    self.imu_q.append(d)
                    self.imu_times.append(now)
                else:
                    self.bad += 1
            elif line.startswith("IMUSTAT,"):
                p = line.split(",")
                self.imustat = dict(present=int(p[1]), mode=p[2], sys=int(p[3]), gyro=int(p[4]), accel=int(p[5]), mag=int(p[6]),
                                    saved=int(p[7]) if len(p) > 7 else 0, temp=float(p[8]) if len(p) > 8 else None)
            elif line.startswith("HELLO_ACK,"):
                self.hello = "ESP32_SENSOR" in line
            elif line.startswith("CAPS,"):
                self.caps = dict(kv.split("=", 1) for kv in line[5:].split(",") if "=" in kv)
            elif line.startswith(("ACK,", "NACK,", "PONG,")):
                self.replies = (self.replies + [line])[-10:]
            elif line.startswith("ENC,"):
                p = line.split(",")
                self.enc_ticks = tuple(int(x) for x in p[2:6])
            else:
                self.bad += 1
        except (ValueError, IndexError):
            self.bad += 1

    def _judge(self, before):
        """The board's counters (every 2 s): no measurement frame for over a second = an outage; what the counters did says whose fault."""
        s = self.stat
        if s["age_ms"] > 1000:
            if self._outage is None:
                self._outage = before or s
                d = {k: s[k] - self._outage.get(k, s[k]) for k in ("speed", "checksum_err", "malformed")}
                if d["speed"] > 0:
                    why = (f"the LiDAR itself reports a fault ({d['speed']} health frames, sent when its motor is not at speed): check the motor's 5 V "
                           "supply, the connector, and that nothing touches the spinning head")
                elif d["checksum_err"] > 0 or d["malformed"] > 0:
                    why = f"garbled data from the LiDAR ({d['checksum_err']} checksum errors, {d['malformed']} bad frames): loose TX or ground wire, or noise"
                else:
                    why = "nothing at all from the LiDAR (the sensor board itself answers): its power, ground or TX wire to GPIO16"
                self.outages.append("LiDAR stopped measuring: " + why)
                del self.outages[:-10]
        else:
            self._outage = None

    # ------------------------------------------------------------ outputs
    def take_scan(self):
        if self.scan_new:
            self.scan_new = False
            return self.last_scan
        return None

    def take_imu(self):
        if self.imu_new:
            self.imu_new = False
            return self.imu
        return None

    def take_imu_all(self):
        """Every IMU sample since the last call, oldest first (the control loop runs slower than the IMU)."""
        out = []
        q = self.imu_q
        while q:
            out.append(q.popleft())
        if out:
            self.imu_new = False
        return out

    def rate(self, times, now=None):
        now = _now() if now is None else now
        t = [x for x in times if now - x < 5.0]
        return (len(t) - 1) / (t[-1] - t[0]) if len(t) > 2 and t[-1] > t[0] else 0.0

    @property
    def imu_present(self):
        if self.caps.get("imu") == "0" and not self.imu_times:
            return False
        return bool(self.imu_times and _now() - self.imu_times[-1] < 1.0)

    def health(self, link_baud=None, now=None):
        now = _now() if now is None else now
        bps = 0.0
        if len(self.byte_marks) > 2:
            dtm = self.byte_marks[-1][0] - self.byte_marks[0][0]
            bps = (self.byte_marks[-1][1] - self.byte_marks[0][1]) / dtm if dtm > 0 else 0.0
        h = dict(scan_hz=round(self.rate(self.scan_times, now), 2), imu_hz=round(self.rate(self.imu_times, now), 1),
                 bytes_per_s=int(bps), motor_rpm_hz=self.speed_hz, bad_lines=self.bad, stat=self.stat,
                 pts_last=0 if self.last_scan is None else len(self.last_scan.xy), age_s=round(now - self.last_rx, 2) if self.last_rx else None,
                 hello=self.hello, caps=self.caps, imu_present=self.imu_present, imustat=self.imustat, replies=self.replies[-3:])
        if link_baud:
            cap = link_baud / 10.0
            h["link_capacity_bps"] = int(cap)
            h["link_load"] = round(bps / cap, 2)
        return h

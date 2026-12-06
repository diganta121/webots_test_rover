"""A fake motor ESP32 that behaves like firmware/motor_esp32/motor_esp32.ino (HELLO, DRIVE, STOP, RC telemetry,
300 ms host timeout, CH5 > 1500 = manual)."""
import os
import sys
import threading
import time

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
from adapters.hardware import LineLink


class FakeMotorLink(LineLink):
    def __init__(self):
        super().__init__("fake-motor")
        self.out_q = []
        self.applied = (0, 0)
        self.hostL = self.hostR = 0
        self.last_host = 0.0
        self.host_seen = False
        self.ch5 = 1000
        self.rc_valid = True
        self.rcL = self.rcR = 0
        self.history = []             # (time, applied_l, applied_r)
        self._lock = threading.Lock()
        self._stop = False
        self.cmds = []

    def _open(self):
        threading.Thread(target=self._fw, daemon=True).start()

    def _fw(self):
        last_t = 0
        while not self._stop:
            now = time.time()
            manual = self.rc_valid and self.ch5 > 1500
            if manual:
                self.applied = (self.rcL, self.rcR)
            elif not self.host_seen or now - self.last_host > 0.3:
                self.applied = (0, 0)
            else:
                self.applied = (self.hostL, self.hostR)
            if now - last_t >= 0.05:
                last_t = now
                with self._lock:
                    self.out_q.append(f"RC,{self.ch5 if self.rc_valid else 0},{self.rcL},{self.rcR}\n".encode())
                self.history.append((now, *self.applied))
            time.sleep(0.005)

    def _read(self):
        with self._lock:
            if self.out_q:
                return self.out_q.pop(0)
        return b""

    def _write(self, data):
        if self._stop:
            return
        for line in data.decode().splitlines():
            self.cmds.append(line)
            with self._lock:
                if line == "HELLO,1":
                    self.out_q.append(b"HELLO_ACK,1,ESP32_ROVER,1\n")
                elif line.startswith("DRIVE,"):
                    q, l, r = (int(x) for x in line.split(",")[1:4])
                    if abs(l) > 255 or abs(r) > 255:
                        self.out_q.append(b"ERR,DRIVE_RANGE\n")
                    else:
                        self.hostL, self.hostR, self.host_seen, self.last_host = l, r, True, time.time()
                        self.out_q.append(f"ACK,DRIVE,{q},{l},{r}\n".encode())
                elif line.startswith("STOP,"):
                    self.hostL = self.hostR = 0
                    self.host_seen, self.last_host = True, time.time()
                    self.out_q.append(f"ACK,STOP,{line[5:]}\n".encode())
                else:
                    self.out_q.append(b"ERR,UNKNOWN_COMMAND\n")

    def _close(self):
        self._stop = True


class FakeMechV2Link(LineLink):
    """A fake mechanism ESP32 v2 (firmware/mechanism_esp32_v2): same lines as the .ino, the arm itself is autonomy/arm/sim.py (SimArm)
    run in real time. limits_confirmed=False behaves like the shipped firmware (NACKJ,seq,LIMITS_NOT_CONFIRMED)."""

    def __init__(self, cfg, limits_confirmed=True):
        super().__init__("fake-mech2")
        from autonomy.arm.sim import SimArm
        self.arm = SimArm(cfg)
        self.limits_confirmed = limits_confirmed
        self.out_q = []
        self.cmds = []
        self.last_j = 0
        self._lock = threading.Lock()
        self._stop = False

    def _open(self):
        threading.Thread(target=self._fw, daemon=True).start()

    def _fw(self):
        t0 = time.monotonic()
        last_arm = 0.0
        while not self._stop:
            now = time.monotonic() - t0
            with self._lock:
                self.arm.advance(now)
                for s in self.arm.feedback().cur:
                    self.out_q.append(f"CUR,{s.ts_ms},{int(s.left_mA)},{int(s.right_mA)},{int(s.total_mA)},{int(s.mV)}\n".encode())
                if now - last_arm >= 0.05:
                    last_arm = now
                    st = "LOCKED" if not self.limits_confirmed else "MOVING"
                    self.out_q.append(("ARM,%d,%s,%s\n" % (self.last_j, st, ",".join(str(int(a * 10)) for a in self.arm.servo))).encode())
            time.sleep(0.01)

    def _read(self):
        with self._lock:
            if self.out_q:
                return self.out_q.pop(0)
        return b""

    def _write(self, data):
        for line in data.decode().splitlines():
            self.cmds.append(line)
            p = line.split(",")
            with self._lock:
                if line == "HELLO,1":
                    self.out_q.append(b"HELLO_ACK,1,ESP32_MECHANISM,2\n")
                elif p[0] == "JOINTS" and len(p) == 7:
                    seq = int(p[1])
                    if seq <= self.last_j:
                        continue
                    self.last_j = seq
                    if not self.limits_confirmed:
                        self.out_q.append(f"NACKJ,{seq},LIMITS_NOT_CONFIRMED\n".encode())
                    else:
                        self.arm.command([int(x) / 10.0 for x in p[2:]], 0.0)
                elif p[0] == "SPEED" and len(p) == 3:
                    self.arm.speed = int(p[2]) / 10.0
                elif p[0] == "HOLD":
                    self.arm.target = list(self.arm.servo)

    def _close(self):
        self._stop = True

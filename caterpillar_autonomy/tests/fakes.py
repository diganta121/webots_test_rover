"""A fake motor ESP32 that behaves like firmware/motor_esp32/motor_esp32.ino (HELLO, DRIVE, STOP, RC telemetry,
300 ms host timeout, CH5 > 1500 = manual)."""
import os
import sys
import threading
import random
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
            self._tick(now)
            if now - last_t >= 0.05:
                last_t = now
                with self._lock:
                    self.out_q.append(f"RC,{self.ch5 if self.rc_valid else 0},{self.rcL},{self.rcR}\n".encode())
                self.history.append((now, *self.applied))
            time.sleep(0.005)

    def _tick(self, now):
        """Hook for subclasses, called every firmware loop pass."""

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


class FakeMotorV2Link(FakeMotorLink):
    """Fake of firmware/motor_esp32_v2: the v1 behaviour plus ENC,ts_ms,fl,fr,rl,rr integrated from the applied PWM.
    Simulated wheel speed = pwm / 255 * max_rad_s (rad/s); counts = angle * cpr / 2 pi, per-wheel `sign` (+1/-1: encoder wiring)
    and `dead` (that wheel never counts). enc_hz 0 = silent, emit = False freezes the stream (a stale feed)."""

    def __init__(self, cpr=2000.0, max_rad_s=5.0, enc_hz=50.0, sign=(1, 1, 1, 1), dead=(False,) * 4, boot_counts=0,
                 noise_counts=0.0, gain_sigma=0.0, drop_prob=0.0, seed=0):
        super().__init__()
        self._rng = random.Random(seed)
        self.noise_counts = noise_counts               # counts of read jitter per wheel per line (Gaussian sigma): ISR timing / contact bounce
        self.drop_prob = drop_prob                     # share of ENC lines that never arrive (serial drop)
        self.gain = [1.0 + self._rng.gauss(0.0, gain_sigma) for _ in range(4)]     # per-wheel slip: the wheel turns more or less than commanded
        self.cpr, self.max_rad_s, self.enc_hz = cpr, max_rad_s, enc_hz
        self.sign, self.dead = list(sign), list(dead)
        self.angle = [0.0] * 4                         # true wheel angles (rad), FL FR RL RR, forward positive
        self.boot_counts = boot_counts
        self.emit = True
        self.known_encrate = True
        self._t_last = None
        self._t_enc = 0.0
        self.t0 = time.time()

    def counts(self):
        return [self.boot_counts + int(round(self.angle[i] * self.cpr / (2 * 3.141592653589793) * self.sign[i]
                                             + (self._rng.gauss(0.0, self.noise_counts) if self.noise_counts > 0 else 0.0))) if not self.dead[i] else self.boot_counts
                for i in range(4)]

    def reboot(self, boot_counts=0):
        """The board resets: its counters restart and its clock goes back to 0 (the host must treat that as no motion)."""
        self.boot_counts, self.angle, self.t0 = boot_counts, [0.0] * 4, time.time()

    def _tick(self, now):
        if self._t_last is None:
            self._t_last = now
        dt, self._t_last = now - self._t_last, now
        l, r = self.applied
        for i, pwm in enumerate((l, r, l, r)):
            self.angle[i] += pwm / 255.0 * self.max_rad_s * dt * self.gain[i]
        if self.emit and self.enc_hz > 0 and now - self._t_enc >= 1.0 / self.enc_hz:
            self._t_enc = now
            self._push_enc(now)

    def _push_enc(self, now):
        if self.drop_prob > 0 and self._rng.random() < self.drop_prob:
            return
        c = self.counts()
        with self._lock:
            self.out_q.append(f"ENC,{int((now - self.t0) * 1000)},{c[0]},{c[1]},{c[2]},{c[3]}\n".encode())

    def _write(self, data):
        for line in data.decode().splitlines():
            if line.startswith("ENCRATE,"):
                self.cmds.append(line)
                with self._lock:
                    if self.known_encrate:
                        self.enc_hz = float(line.split(",")[1])
                        self.out_q.append(f"ACK,ENCRATE,{line.split(',')[1]}\n".encode())
                    else:
                        self.out_q.append(b"ERR,UNKNOWN_COMMAND\n")
            elif line == "ENC?":
                self.cmds.append(line)
                self._push_enc(time.time())
            else:
                super()._write((line + "\n").encode())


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

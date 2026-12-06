"""BNO085 IMU wired straight to the Jetson I2C pins (imu.source: bno085). No sensor ESP32, no magnetometer.

Reports: game rotation vector (gyro + accelerometer fusion, magnetometer NOT used: the rulebook), gyroscope, linear acceleration and
accelerometer -> ImuSample at ~bno085.rate_hz from a thread (host monotonic time stamps). Optional dependency: with
`adafruit_bno08x` + Blinka missing, the I2C bus absent or the chip silent the object stays OFF and `off_reason` says why; nothing raises.
The backend is injectable (tests use a fake). The smbus2 variant (raw SHTP over I2C) is NOT implemented.

Calibration: the BNO085 gives ONE accuracy value (0-3); it is reported as (sys, gyro, accel) and mag = 0, so imu.min_gyro_cal applies to it.
"""
import collections
import math
import threading
import time

from .types import ImuSample


class AdafruitBackend:
    """Real device through adafruit-circuitpython-bno08x. Imports happen in open() so a missing library is a message, not a crash."""

    def __init__(self, address=0x4A):
        self.address = address
        self.bno = None

    def open(self):
        import board                                              # noqa: PLC0415  (Blinka)
        import busio
        from adafruit_bno08x import (BNO_REPORT_ACCELEROMETER, BNO_REPORT_GAME_ROTATION_VECTOR, BNO_REPORT_GYROSCOPE,
                                     BNO_REPORT_LINEAR_ACCELERATION)
        from adafruit_bno08x.i2c import BNO08X_I2C
        i2c = busio.I2C(board.SCL, board.SDA, frequency=400000)
        self.bno = BNO08X_I2C(i2c, address=self.address)
        for r in (BNO_REPORT_GAME_ROTATION_VECTOR, BNO_REPORT_GYROSCOPE, BNO_REPORT_LINEAR_ACCELERATION, BNO_REPORT_ACCELEROMETER):
            self.bno.enable_feature(r)

    def read(self):
        """-> dict(q=(w,x,y,z), gyro, lin, acc, accuracy) ; the library returns the quaternion as (i, j, k, real)."""
        b = self.bno
        i, j, k, r = b.game_quaternion
        try:
            acc = int(b.calibration_status)
        except Exception:                                         # noqa: BLE001
            acc = 0
        return dict(q=(r, i, j, k), gyro=tuple(b.gyro), lin=tuple(b.linear_acceleration), acc=tuple(b.acceleration), accuracy=acc)

    def close(self):
        self.bno = None


def _finite(v):
    return v is not None and all(math.isfinite(x) for x in v)


class Bno085Imu:
    def __init__(self, cfg, backend=None):
        self.cfg = cfg
        self.bc = cfg["bno085"]
        self.backend = backend
        self.off_reason = "not started"
        self.running = False
        self.q = collections.deque(maxlen=400)
        self.times = collections.deque(maxlen=200)
        self.errors = 0
        self.last_error = ""
        self.last_t = None
        self._thread = None

    @property
    def on(self):
        return self.running

    def start(self):
        if str(self.bc.get("backend", "adafruit")).lower() != "adafruit" and self.backend is None:
            self.off_reason = f"bno085.backend {self.bc.get('backend')!r} is not implemented (only adafruit)"
            return self
        try:
            if self.backend is None:
                self.backend = AdafruitBackend(int(self.bc.get("i2c_address", 0x4A)))
            self.backend.open()
        except ImportError as e:
            self.off_reason = f"library missing ({e}): pip install adafruit-circuitpython-bno08x adafruit-blinka (Jetson: enable I2C, see HARDWARE_V2.md)"
            return self
        except Exception as e:                                    # noqa: BLE001  no bus, wrong address, chip silent ...
            self.off_reason = f"cannot open the BNO085 on I2C: {e!r}"
            return self
        self.off_reason = ""
        self.running = True
        self._thread = threading.Thread(target=self._loop, daemon=True, name="bno085")
        self._thread.start()
        return self

    def _loop(self):
        period = 1.0 / max(float(self.bc.get("rate_hz", 100)), 1.0)
        max_err = int(self.bc.get("max_errors", 20))
        nxt = time.monotonic()
        consecutive = 0
        while self.running:
            nxt += period
            try:
                s = self.sample()
                consecutive = 0
                if s is not None:
                    self.q.append(s)
                    self.times.append(s.t)
                    self.last_t = s.t
            except Exception as e:                                # noqa: BLE001
                consecutive += 1
                self.errors += 1
                self.last_error = repr(e)
                if consecutive >= max_err:
                    self.running, self.off_reason = False, f"{consecutive} failed reads in a row, last: {e!r}"
                    return
            d = nxt - time.monotonic()
            if d > 0:
                time.sleep(d)
            else:
                nxt = time.monotonic()

    def sample(self):
        """One backend read -> ImuSample (host time) or None when the values are not finite / not a unit quaternion."""
        r = self.backend.read()
        if r is None:
            return None
        q = tuple(float(x) for x in r["q"])
        n = math.sqrt(sum(x * x for x in q))
        if not _finite(q) or n < 0.5 or abs(n - 1.0) > 0.2 or not all(_finite(r.get(k)) for k in ("gyro", "lin", "acc")):
            return None
        a = max(0, min(3, int(r.get("accuracy", 0))))
        return ImuSample(t=time.monotonic(), q=tuple(x / n for x in q), gyro=tuple(r["gyro"]), acc=tuple(r["acc"]), lin=tuple(r["lin"]),
                         cal=(a, a, a, 0))

    def take_all(self):
        out = []
        while self.q:
            out.append(self.q.popleft())
        return out

    def rate_hz(self, now=None):
        now = time.monotonic() if now is None else now
        t = [x for x in self.times if now - x < 2.0]
        return (len(t) - 1) / (t[-1] - t[0]) if len(t) > 2 and t[-1] > t[0] else 0.0

    def status(self):
        return dict(on=self.running, off_reason=self.off_reason, rate_hz=round(self.rate_hz(), 1), errors=self.errors, last_error=self.last_error)

    def close(self):
        self.running = False
        if self._thread is not None:
            self._thread.join(timeout=0.5)
        if self.backend is not None:
            try:
                self.backend.close()
            except Exception:                                     # noqa: BLE001
                pass

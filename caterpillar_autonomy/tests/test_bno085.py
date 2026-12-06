"""BNO085 adapter against a fake device: samples, bad data, errors switching it off, a missing library, HardwareIO wiring."""
import math
import os
import sys
import time
import unittest

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
import tests  # noqa: F401,E402
from adapters.hardware import HardwareIO
from autonomy.bno085 import Bno085Imu
from autonomy.config import load_config


class FakeBno:
    def __init__(self, fail_open=None, fail_reads=0, bad=False):
        self.fail_open, self.fail_reads, self.bad, self.n, self.closed = fail_open, fail_reads, bad, 0, False

    def open(self):
        if self.fail_open:
            raise self.fail_open

    def read(self):
        self.n += 1
        if self.fail_reads and self.n > 3:
            raise OSError("i2c nack")
        h = 0.3                                                       # yaw 0.6 rad about z
        q = (math.cos(h), 0.0, 0.0, math.sin(h)) if not self.bad else (float("nan"), 0, 0, 1)
        return dict(q=q, gyro=(0.0, 0.0, 0.5), lin=(0.0, 0.0, 0.0), acc=(0.0, 0.0, 9.81), accuracy=3)

    def close(self):
        self.closed = True


def cfg_bno(**kw):
    cfg = load_config(profile="hardware", stage=2)
    cfg["imu"]["source"] = "bno085"
    cfg["bno085"].update(rate_hz=200, **kw)
    return cfg


class Bno085Tests(unittest.TestCase):
    def test_samples_flow_at_the_asked_rate_with_host_time_and_calibration(self):
        b = Bno085Imu(cfg_bno(), backend=FakeBno()).start()
        self.assertTrue(b.on, b.off_reason)
        time.sleep(0.6)
        got = b.take_all()
        b.close()
        self.assertGreater(len(got), 60)
        s = got[-1]
        self.assertEqual(s.cal, (3, 3, 3, 0))                         # magnetometer never calibrated / used
        self.assertAlmostEqual(math.hypot(s.q[0], s.q[3]), 1.0, places=6)
        self.assertEqual(s.gyro, (0.0, 0.0, 0.5))
        self.assertLess(abs(time.monotonic() - s.t), 1.0)
        self.assertGreater(b.rate_hz(), 100)

    def test_non_finite_samples_are_dropped(self):
        b = Bno085Imu(cfg_bno(), backend=FakeBno(bad=True)).start()
        time.sleep(0.2)
        b.close()
        self.assertEqual(b.take_all(), [])

    def test_repeated_read_errors_switch_it_off_with_a_reason(self):
        b = Bno085Imu(cfg_bno(max_errors=5), backend=FakeBno(fail_reads=1)).start()
        t0 = time.time()
        while b.on and time.time() - t0 < 2:
            time.sleep(0.02)
        self.assertFalse(b.on)
        self.assertIn("failed reads", b.off_reason)
        self.assertIn("i2c nack", b.off_reason)

    def test_missing_library_or_bus_stays_off_and_says_why(self):
        b = Bno085Imu(cfg_bno(), backend=FakeBno(fail_open=ImportError("No module named 'adafruit_bno08x'"))).start()
        self.assertFalse(b.on)
        self.assertIn("library missing", b.off_reason)
        b = Bno085Imu(cfg_bno(), backend=FakeBno(fail_open=OSError("no /dev/i2c-1"))).start()
        self.assertIn("cannot open", b.off_reason)
        b = Bno085Imu(cfg_bno()).start()                              # the real backend on a laptop without Blinka / hardware
        self.assertFalse(b.on)
        self.assertTrue(b.off_reason)

    def test_hardware_io_reads_the_bno085_as_the_imu_source(self):
        cfg = cfg_bno()
        io = HardwareIO(cfg)
        io.bno = Bno085Imu(cfg, backend=FakeBno()).start()
        try:
            self.assertEqual(io.imu_source(), "bno085")
            time.sleep(0.3)
            f = io.read_frame()
            self.assertEqual(f.aux["imu_src"], "bno085")
            self.assertIsNotNone(f.imu)
            self.assertGreater(len(f.imu_batch), 10)
            self.assertTrue(f.imu_ok)
            self.assertTrue(io.health()["bno085"]["on"])
        finally:
            io.bno.close()

    def test_off_bno085_is_reported_as_a_problem(self):
        cfg = cfg_bno()
        io = HardwareIO(cfg)
        self.assertFalse(io.connect_bno085())
        self.assertTrue(any(p.startswith("BNO085 is off") for p in io.health()["problems"]))


if __name__ == "__main__":
    unittest.main()

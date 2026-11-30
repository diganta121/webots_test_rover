"""Robustness findings from tools/fuzz_core.py and the parser fuzz (FINDINGS_FUZZ.md). Each test reproduces one bug that was found."""
import os
import random
import sys
import threading
import time
import unittest

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
import tests  # noqa: F401,E402


class _FeedLink:
    """A LineLink whose serial port is a list of byte chunks."""

    def __new__(cls, chunks):
        from adapters.hardware import LineLink

        class L(LineLink):
            def _open(self):
                self.q = list(chunks)

            def _read(self):
                return self.q.pop(0) if self.q else b""

            def _write(self, b):
                pass

            def _close(self):
                pass
        return L("fuzz")


class ReaderThreadTests(unittest.TestCase):
    def test_a_handler_exception_does_not_kill_the_reader_thread(self):
        """Found by reading: LineLink._loop called on_line unguarded; one garbled line (e.g. 'DONE,x,y' to the mechanism handler)
        killed the reader thread silently: link still 'alive', no error, no more lines ever."""
        link = _FeedLink([b"BOOM\n", b"OK,1\n", b"OK,2\n"])
        got = []

        def handler(s):
            if s == "BOOM":
                raise ValueError("garbled")
            got.append(s)
        link.on_line = handler
        link.start()
        t0 = time.time()
        while len(got) < 2 and time.time() - t0 < 2.0:
            time.sleep(0.01)
        link.alive = False
        self.assertEqual(got, ["OK,1", "OK,2"])
        self.assertIn("garbled", link.error)

    def test_mechanism_board_garbage_does_not_raise(self):
        from adapters.hardware import MechanismEsp32
        m = MechanismEsp32.__new__(MechanismEsp32)
        from autonomy.types import MechStatus
        m.st, m.last_seq = MechStatus("busy", 3, "dig", ""), 3
        for s in ("DONE,x,dig", "NACK,,", "DONE", "NACK,7", "DONE,3,dig"):
            m._on_line(s)                                  # must never raise
        self.assertEqual(m.st.state, "idle")


class CoreInputTests(unittest.TestCase):
    """tools/fuzz_core.py cases replayed: bad sensor values must be ignored, never crash / fault the core or disable a guard."""

    def _run(self, faults, stage=3, secs=40, miscal="none"):
        sys.path.insert(0, os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), "tools"))
        import fuzz_core as fz
        case = dict(i=-1, stage=stage, seed=802, miscal=miscal, faults=faults, tour=[2], clutter=False, secs=secs)
        return fz.run_case(case)

    def test_nan_imu_does_not_fault_the_core_or_poison_the_spin_guard(self):
        """Found: a NaN IMU yaw reached SpinGuard.turned (NaN > cap is always False: the 720 deg cap was off) and faulted the core."""
        r = self._run([dict(kind="nan_imu", t0=5.0, dur=6.0)])
        self.assertEqual([f for f in r["findings"] if f["code"] in ("I1", "I2", "I6")], [], r["findings"])

    def test_garbage_wheels_lidar_and_images_are_ignored(self):
        r = self._run([dict(kind="nan_wheels", t0=3.0, dur=2.0), dict(kind="huge_wheels", t0=6.0, dur=1.0),
                       dict(kind="lidar_nan", t0=4.0, dur=3.0), dict(kind="cam_size", t0=8.0, dur=2.0), dict(kind="inf_imu", t0=11.0, dur=1.0)],
                      stage=5)
        self.assertEqual([f for f in r["findings"] if f["code"] in ("I1", "I2", "I6")], [], r["findings"])


class ParserFuzzTests(unittest.TestCase):
    def test_sensor_board_parser_survives_random_and_mutated_lines(self):
        from autonomy.config import load_config
        from autonomy.delta2c import Delta2CStream
        cfg = load_config(profile="hardware", stage=5)
        d = Delta2CStream(cfg)
        good = ["SCAN,1,6.0", "P,1,10.0,1200,40", "P,1,20.5,1300", "IMU,1000,1,0,0,0,0.01,0,0,0,0,0,0,0,9.8,3,3,3,3",
                "IMU,2000,1,0,0,0,3,3,3,3", "STAT,1,2,3,4,5.5,6", "IMUSTAT,1,IMUPLUS,3,3,3,0,1,25.0", "ENC,1,2,3,4,5",
                "CAPS,a=1,b", "STATUS,ok", "NET,x"]
        rs = random.Random(7)
        alphabet = "0123456789,.-+eEnaNifIMUPSCAT \t"
        t = 0.0
        for _ in range(20000):
            t += 0.001
            if rs.random() < 0.5:
                s = list(rs.choice(good))
                for _k in range(rs.randint(1, 4)):
                    op, i = rs.random(), rs.randrange(len(s) + 1)
                    if op < 0.4 and s:
                        del s[min(i, len(s) - 1)]
                    elif op < 0.8:
                        s.insert(i, rs.choice(alphabet))
                    else:
                        s[i:i] = list(rs.choice(["nan", "inf", "-1e309", "99999999999999999999", ",,,"]))
                line = "".join(s)
            else:
                line = "".join(rs.choice(alphabet) for _ in range(rs.randint(0, 40)))
            d.feed_line(line, now=t)                         # must never raise
            sc = d.take_scan()
            if sc is not None and len(sc.xy):
                import numpy as np
                self.assertTrue(np.isfinite(sc.xy).all(), f"non-finite LiDAR point from {line!r}")
            im = d.take_imu()
            if im is not None:
                import math
                vals = list(im.q) + [x for v in (im.gyro, im.acc, im.lin) if v for x in v]
                self.assertTrue(all(math.isfinite(x) for x in vals), f"non-finite IMU from {line!r}")


if __name__ == "__main__":
    unittest.main()

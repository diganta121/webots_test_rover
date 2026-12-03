"""A5: the control loop at other rates. The same mission must end the same way at 20 / 50 / 100 Hz (filter noise, IMU yaw updates, ramps and
integrators are per second, not per cycle), the tick must stay cheap, and App.run_forever must reach the rate it is given.
python -m unittest tests.test_rates -v"""
import os
import sys
import unittest

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
import tests  # noqa: F401,E402
from tests import IsolatedTest
from tools.bench_rates import run_rate, run_realtime


class RateTests(IsolatedTest):
    def test_same_mission_same_outcome_at_20_50_100_hz(self):
        res = [run_rate(hz, 30.0, "inline") for hz in (20, 50, 100)]
        for r in res:
            self.assertEqual(r["state"], "DONE", r)
            self.assertLess(r["arrived"]["pos_err"], 0.25, r)
        errs = [r["arrived"]["pos_err"] for r in res]
        self.assertLess(max(errs) - min(errs), 0.08, errs)
        ts = [r["arrived"]["t"] for r in res]
        self.assertLess(max(ts) - min(ts), 1.0, ts)
        print("same mission at 20/50/100 Hz, inline vision (core.step ms p50/p95):", [(r["hz"], r["p50"], r["p95"]) for r in res])

    def test_tick_is_cheap_with_the_vision_worker_threaded(self):
        for hz in (50, 100):
            r = run_rate(hz, 30.0, "thread")
            self.assertEqual(r["state"], "DONE", r)
            self.assertLess(r["p95"], 6.0, r)                      # the plan's budget at 100 Hz: tick p95 < 6 ms

    def test_run_forever_reaches_the_rate(self):
        r = run_realtime(50, secs=4.0)
        self.assertGreater(r["achieved_hz"], 45.0, r)
        self.assertLess(r["overruns"], 10, r)

    def test_control_hz_can_be_changed_live(self):
        from tests.apprun import SimApp
        sa = SimApp(stage=2, speed=20).start()
        try:
            sa.wait_sim(0.5)
            self.assertEqual(sa.app.set_control_hz(100, persist=False), 100.0)
            self.assertEqual(sa.core.control_hz, 100.0)
            self.assertEqual(sa.app.set_control_hz(1000, persist=False), 250.0)       # clamped
        finally:
            sa.stop()


class FilterRateTests(unittest.TestCase):
    def test_noise_floor_is_per_second(self):
        """The filter's process noise floor is chosen per 0.05 s step; at another rate the variance added per SECOND must be the same."""
        import numpy as np
        from autonomy.config import load_config
        from autonomy.ukf import make_pose_filter
        cfg = load_config(profile="webots", stage=4)
        out = {}
        for hz in (20, 100):
            f = make_pose_filter(cfg)
            f.init_pose(0, 0, 0, 0.01, 0.01, 0.0)
            for _ in range(hz * 10):
                f.predict(0.0, 0.0, 1.0, 1.0 / hz)
            out[hz] = float(np.trace(f.P[:2, :2]))
        self.assertAlmostEqual(out[20], out[100], delta=0.15 * out[20], msg=out)


if __name__ == "__main__":
    unittest.main()

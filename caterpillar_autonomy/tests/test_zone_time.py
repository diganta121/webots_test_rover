"""Time lost in a zone mission (Webots logs of 2026-12-23): turns taken for stalls, dig spots behind a wall's margin, waiting where nothing can improve."""
import unittest

from autonomy import navigator as nv
from autonomy.config import load_config
from tests import IsolatedTest
from tests.harness import test_overrides


class PivotWatch(IsolatedTest):
    def pivot(self, wz, rate, measured=True, secs=6.0):
        n, dt = nv.Navigator(load_config(profile="webots", overrides=test_overrides())), 0.064
        for i in range(int(secs / dt)):
            n._pivot_watch(nv.make_ctx(t=i * dt, dt=dt, dth=rate * dt, wz=wz, imu=True, measured=measured), 0.0, 0.6)
        return n.guard.exceeded

    def test_a_turn_the_heading_shows_is_no_stall_when_the_gyro_reads_zero(self):
        self.assertFalse(self.pivot(wz=0.0, rate=0.5))

    def test_no_rotation_is_still_a_stall(self):
        self.assertTrue(self.pivot(wz=0.0, rate=0.0))
        self.assertTrue(self.pivot(wz=0.02, rate=0.02))

    def test_a_heading_made_up_from_the_commands_proves_nothing(self):
        self.assertTrue(self.pivot(wz=0.0, rate=0.5, measured=False))


if __name__ == "__main__":
    unittest.main()

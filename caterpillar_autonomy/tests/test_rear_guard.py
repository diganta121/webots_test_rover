"""The avoid back-off must not reverse over floor that no sensor has seen.   python -m unittest tests.test_rear_guard -v"""
import math
import os
import sys
import unittest

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
import tests  # noqa: F401,E402  (keeps your real settings and data/ out of the tests)
from autonomy.config import load_config  # noqa: E402
from autonomy.lidar_proc import OccupancyGrid, rear_known_free  # noqa: E402
from autonomy.mathutil import Pose2D  # noqa: E402


class RearKnownFreeTests(unittest.TestCase):
    def setUp(self):
        self.cfg = load_config(profile="webots")
        self.g = OccupancyGrid(self.cfg)
        self.pose = Pose2D(2.0, 2.0, 0.0)            # facing +x: "behind" is -x
        self.L, self.W = 0.5, 0.45

    def mark_free_behind(self, x_from, x_to):
        """Mark a strip behind the rover (world x in [x_from, x_to], the body width) as observed free."""
        for x in np.arange(x_from, x_to, self.g.res / 2):
            for y in np.arange(2.0 - 0.4, 2.0 + 0.4, self.g.res / 2):
                ix, iy = self.g.world_to_cell(x, y)
                self.g.L[iy, ix] = -1.0

    def test_unseen_floor_behind_is_not_ok(self):
        ok, unk = rear_known_free(self.g, self.pose, self.L, self.W, 0.4)
        self.assertFalse(ok)
        self.assertEqual(unk, 1.0)                    # a fresh grid: every cell is unknown

    def test_floor_seen_free_behind_is_ok(self):
        self.mark_free_behind(1.2, 1.8)
        ok, unk = rear_known_free(self.g, self.pose, self.L, self.W, 0.4)
        self.assertTrue(ok, unk)

    def test_a_single_unseen_gap_is_not_ok(self):
        self.mark_free_behind(1.2, 1.8)
        ix, iy = self.g.world_to_cell(1.5, 2.0)
        self.g.L[iy, ix] = 0.0                        # one cell nobody saw
        self.assertFalse(rear_known_free(self.g, self.pose, self.L, self.W, 0.4)[0])

    def test_an_obstacle_behind_is_not_ok(self):
        self.mark_free_behind(1.2, 1.8)
        ix, iy = self.g.world_to_cell(1.6, 2.0)
        self.g.L[iy, ix] = 5.0                        # a hit
        self.assertFalse(rear_known_free(self.g, self.pose, self.L, self.W, 0.4)[0])

    def test_leaving_the_grid_is_not_ok(self):
        edge = Pose2D(self.g.ox + 0.1, 2.0, 0.0)      # the tail is outside the mapped area
        self.assertFalse(rear_known_free(self.g, edge, self.L, self.W, 0.4)[0])

    def test_no_grid_or_pose_is_not_ok(self):
        self.assertFalse(rear_known_free(None, self.pose, self.L, self.W, 0.4)[0])
        self.assertFalse(rear_known_free(self.g, None, self.L, self.W, 0.4)[0])

    def test_it_follows_the_heading(self):
        self.mark_free_behind(1.2, 1.8)               # free to the west only
        turned = Pose2D(2.0, 2.0, math.pi)            # now facing west: behind is EAST (never seen)
        self.assertFalse(rear_known_free(self.g, turned, self.L, self.W, 0.4)[0])


if __name__ == "__main__":
    unittest.main()

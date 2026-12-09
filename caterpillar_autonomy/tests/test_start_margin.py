"""A* from a start that stands inside the inflation margin (autonomy/lidar_proc.astar, lidar.start_keepout_m).

Found in the depth_yolo sim (seed 1): the rover parked 0.14 m from a stamped crater, the lethal radius is 0.30 m, the old fixed clearing
only 0.18 m: A* could not leave, the 12 s no-path timer faulted the mission. The planner may now leave the margin, but never plans
through occupied cells nor closer to them than the body keep-out (or than where it already stands)."""
import math
import os
import sys
import unittest

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
import tests  # noqa: F401,E402
from autonomy.lidar_proc import astar  # noqa: E402
from autonomy.config import load_config  # noqa: E402
from autonomy.lidar_proc import OccupancyGrid  # noqa: E402
from tests.test_potential import put  # noqa: E402


def make_grid(mode="potential"):
    """The grid of these tests needs the WIDE margin they are about (lethal radius ~0.30 m). The planner inflates by safety.margin_m, which the owner
    loosened from 0.12 to 0.08 on 2026-12-09; pin the old value here so the scenario (a lane narrower than the margin) stays what it says."""
    ov = {"sim": {"obstacles": [], "craters": []}, "lidar": dict(map_mode=mode), "slam": {"use_prior_map": False}, "safety": {"margin_m": 0.12}}
    cfg = load_config(profile="webots", stage=5, overrides=ov)
    return OccupancyGrid(cfg), cfg


def wall(g, x0, y0, x1, y1, step=0.05):
    n = int(math.hypot(x1 - x0, y1 - y0) / step) + 1
    for k in range(n + 1):
        put(g, x0 + (x1 - x0) * k / n, y0 + (y1 - y0) * k / n, 0.04)


def path_clear_of_occupied(g, path):
    occ = g.occupied()
    for a, b in zip(path, path[1:]):
        for t in np.linspace(0, 1, max(2, int(math.hypot(b[0] - a[0], b[1] - a[1]) / (g.res * 0.5)))):
            ix, iy = g.world_to_cell(a[0] + (b[0] - a[0]) * t, a[1] + (b[1] - a[1]) * t)
            if occ[iy, ix]:
                return False
    return True


class StartInsideMarginTests(unittest.TestCase):
    def test_leaves_a_narrow_lane_inside_the_margin(self):
        """Lane 0.28 m wide and 0.4 m long (0.14 m clearance each side, margin 0.30 m, keep-out 0.18 m): the old planner was boxed in."""
        g, cfg = make_grid()
        self.assertGreater(g.field().rad, 0.25)
        wall(g, 3.0, 2.86, 3.4, 2.86)
        wall(g, 3.0, 3.14, 3.4, 3.14)
        p = astar(g, (3.35, 3.0), (5.5, 3.0))
        self.assertIsNotNone(p)
        self.assertGreater(p[-1][0], 5.0)
        self.assertTrue(path_clear_of_occupied(g, p))

    def test_never_plans_through_occupied_cells_when_the_keepout_overlaps_them(self):
        """Start 0.10 m from a wall (inside the keep-out): the goal behind the wall must not be reached through it."""
        g, cfg = make_grid()
        wall(g, 4.0, 1.0, 4.0, 5.0)
        p = astar(g, (3.9, 3.0), (4.6, 3.0))
        if p is not None:                                 # a detour round the wall is fine, a path through it is not
            self.assertTrue(path_clear_of_occupied(g, p))
        occ_only = astar(g, (3.9, 3.0), (3.2, 3.0))        # away from the wall: possible
        self.assertIsNotNone(occ_only)
        self.assertTrue(path_clear_of_occupied(g, occ_only))

    def test_start_outside_the_margin_is_unchanged(self):
        g, cfg = make_grid()
        put(g, 5.0, 3.0, 0.1)
        base = astar(g, (2.0, 3.0), (7.5, 3.0))
        self.assertIsNotNone(base)
        cfg["lidar"]["start_keepout_m"] = 0.18
        self.assertEqual(astar(g, (2.0, 3.0), (7.5, 3.0)), base)


if __name__ == "__main__":
    unittest.main()

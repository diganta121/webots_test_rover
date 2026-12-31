"""After a pose fix of more than terrain.anchor.max_jump_m the route planner's own track lies in the old place: route.solve would open the
moved craters under it (core._terrain_anchor).
python -m unittest tests.test_route_trail_jump"""
import unittest
from types import SimpleNamespace as NS

import numpy as np

from autonomy.core import AutonomyCore
from autonomy.terrain.route import own_track


class TrailAfterFixTests(unittest.TestCase):
    TRAIL = [(1.0, 0.0), (1.3, 0.0), (1.6, 0.0)]

    def fix(self, pre, post):
        """-> the route's track after core._terrain_anchor(pre) with the filter now at `post`."""
        def failed(where, e):
            raise e

        core = NS(cfg={"terrain": {"anchor": {"max_jump_m": 1.0}}}, ekf=NS(initialised=True, x=np.array(post, float)), lanes=None,
                  terrain=NS(anchor=lambda *a: None, restart=lambda: None), route=NS(trail=list(self.TRAIL)), _terrain_fail=failed)
        AutonomyCore._terrain_anchor(core, None if pre is None else np.array(pre, float))
        return core.route.trail

    def test_a_big_fix_drops_the_track_a_small_one_keeps_it(self):
        self.assertEqual(self.fix((2.0, 0.0, 0.0), (2.0, 1.2, 0.0)), [])
        self.assertEqual(self.fix((2.0, 0.0, 0.0), (2.0, 0.3, 0.0)), self.TRAIL)
        self.assertEqual(self.fix(None, (2.0, 0.0, 0.0)), [])

    def test_the_old_track_no_longer_opens_cells(self):
        def opened(trail):
            return own_track(trail, (40, 60), 0.05, (0.0, -1.0), 0.18)[20, 26]      # the cell at (1.3, 0.0), where a moved crater may now lie

        self.assertTrue(opened(self.TRAIL))
        self.assertFalse(opened(self.fix((2.0, 0.0, 0.0), (2.0, 1.2, 0.0))).any())


if __name__ == "__main__":
    unittest.main()

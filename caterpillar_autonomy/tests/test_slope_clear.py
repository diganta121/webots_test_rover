"""Slope-aware map: walkable 3D-map cells erase 2D range hits (phantom walls); LiDAR off = no LiDAR input in the core."""
import unittest

import numpy as np

from autonomy.lidar_proc import OccupancyGrid
from autonomy.terrain.runtime import TerrainRuntime
from tests import IsolatedTest


class ClearMask(IsolatedTest):
    def _grid(self):
        from autonomy.config import load_config
        return OccupancyGrid(load_config(stage=4))

    def test_clears_only_masked_occupied_cells(self):
        g = self._grid()
        g.L[10, 10] = 5.0
        g.L[20, 20] = 5.0
        m = np.zeros(g.L.shape, bool)
        m[10, 10] = True
        self.assertEqual(g.clear_mask(m, -0.4), 1)
        self.assertAlmostEqual(float(g.L[10, 10]), -0.4)
        self.assertEqual(float(g.L[20, 20]), 5.0)

    def test_wrong_shape_or_none_is_a_no_op(self):
        g = self._grid()
        g.L[3, 3] = 5.0
        self.assertEqual(g.clear_mask(None), 0)
        self.assertEqual(g.clear_mask(np.ones((2, 2), bool)), 0)
        self.assertEqual(float(g.L[3, 3]), 5.0)


class WalkableMask(IsolatedTest):
    def test_none_until_the_map_is_known(self):
        from autonomy.config import load_config
        rt = TerrainRuntime(load_config(stage=4))
        g = OccupancyGrid(load_config(stage=4))
        self.assertIsNone(rt.walkable_mask(g))


if __name__ == "__main__":
    unittest.main()

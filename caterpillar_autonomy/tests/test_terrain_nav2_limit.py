"""The Nav2 terrain profile's strict 25 degree dangerous-slope boundary."""
import math
import os
import sys
import unittest

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
import tests  # noqa: F401,E402
from autonomy.terrain.elevation import ElevationMap
from autonomy.terrain.traversability import Traversability


def sloped_map(angle_deg):
    limits = {"max_slope_deg": 25.0, "max_side_slope_deg": 25.0, "max_step_m": 5.0,
              "max_drop_m": 5.0, "max_roughness_m": 5.0, "unknown": "cost"}
    cfg = {"terrain": {"limits": limits, "window_m": 0.45, "ground_win_m": 0.5,
                       "min_fit_frac": 0.3, "max_std_m": 0.05}}
    emap = ElevationMap(cfg, res=0.05, origin=(-2.0, -2.0), size=(4.0, 4.0))
    x = emap.ox + (np.arange(emap.nx, dtype=np.float32) + 0.5) * emap.res
    emap.h[:] = np.tan(math.radians(angle_deg)) * x[None, :]
    emap.seen[:] = True
    emap.var[:] = 1e-5
    emap.rev += 1
    trav = Traversability(cfg)
    trav.update(emap)
    return trav


class Nav2SlopeLimitTests(unittest.TestCase):
    def test_exactly_25_degrees_is_not_lethal(self):
        trav = sloped_map(25.0)
        self.assertFalse(trav.lethal[40, 40], float(trav.slope[40, 40]))

    def test_steeper_than_25_degrees_is_lethal(self):
        trav = sloped_map(25.5)
        self.assertTrue(trav.lethal[40, 40], float(trav.slope[40, 40]))
        self.assertEqual(trav.reason[40, 40], 1)


if __name__ == "__main__":
    unittest.main()

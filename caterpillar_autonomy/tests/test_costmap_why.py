"""Which layer stopped Nav2 (autonomy/costmap_why.py), and the ring that lets its hazard layer forget."""
import math
import unittest

import numpy as np
import yaml

from autonomy.costmap_why import RING_M, clearing_ring, first_hits, text

BOX = (0.235, 0.255)


class WhyTests(unittest.TestCase):
    def test_names_the_nearest_layer_and_the_cell(self):
        L = {"hazard_layer terrain": [(0.40, 0.10)], "terrain_layer": [(0.335, -0.2)], "beside": [(0.0, 0.40)], "too far": [(1.5, 0.0)]}
        h = first_hits(L, 0.3, 0.0, *BOX)
        self.assertEqual([x[1] for x in h], ["terrain_layer", "hazard_layer terrain"])
        self.assertAlmostEqual(h[0][0], 0.25, delta=0.06)
        self.assertIn("terrain_layer at (+0.34, -0.20)", text(h, 0.3, 0.0))

    def test_a_turn_on_the_spot_sweeps_the_corner(self):
        """The corner reaches 0.347 m, the sides 0.255 m: free to drive past, not to turn beside."""
        p = {"terrain_layer": [(0.0, 0.33)]}
        self.assertEqual(first_hits(p, 0.3, 0.0, *BOX), [])
        self.assertEqual(len(first_hits(p, 0.0, 1.0, *BOX)), 1)

    def test_nothing_there(self):
        self.assertIn("no layer", text(first_hits({"a": np.zeros((0, 2))}, 0.3, 0.0, *BOX), 0.3, 0.0))


class RingTests(unittest.TestCase):
    def test_the_ring_clears_but_never_marks(self):
        """Farther than any hazard is marked, and the rays leave no gap in the local window (4 m)."""
        import os
        f = os.path.join(os.path.dirname(__file__), "..", "ros2_ws", "src", "caterpillar_ros", "config", "nav2_explorer.yaml")
        with open(f, encoding="utf-8") as h:
            t = h.read()
        part = t[t.index("      hazard_layer:"):]
        cfg = yaml.safe_load(part[:part.index("inflation_layer:")].rsplit("\n", 2)[0])["hazard_layer"]["hazards"]
        r = clearing_ring()
        self.assertGreater(float(np.hypot(r[:, 0], r[:, 1]).min()), cfg["obstacle_max_range"])
        self.assertGreater(cfg["raytrace_max_range"], 2.0 * math.sqrt(2.0))
        self.assertTrue(cfg["min_obstacle_height"] <= r[0, 2] <= cfg["max_obstacle_height"])
        self.assertLess(2.0 * math.pi / len(r) * 2.0 * math.sqrt(2.0), 0.05)
        self.assertGreater(RING_M, 5.0)


if __name__ == "__main__":
    unittest.main()

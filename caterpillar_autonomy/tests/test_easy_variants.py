"""The easy2 / easy3 terrain variants (owner 2026-12-16): they build, keep the start clear and have scenarios for the eval tool."""
import math
import os
import sys
import unittest

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
import tests  # noqa: F401,E402
from autonomy.sim.terrain import PRESETS, WORLDS, world_overrides  # noqa: E402
from tools.terrain_eval import SCENARIOS  # noqa: E402

START = (0.9606, 4.1938)
VARIANTS = ("easy2", "easy3")


class EasyVariants(unittest.TestCase):
    def test_registered_with_their_own_seed(self):
        seeds = [WORLDS[n][1] for n in WORLDS]
        self.assertEqual(len(seeds), len(set(seeds)))
        for n in VARIANTS:
            self.assertEqual(WORLDS[n][0], n)
            self.assertEqual(world_overrides(n, WORLDS[n][1])["sim"]["terrain"]["preset"], n)

    def test_start_disc_and_zone_points_are_clear(self):
        for n in VARIANTS:
            for f in PRESETS[n]:
                if "x" not in f:
                    continue
                reach = max(f.get("r", 0.0), f.get("top_m", 0.0) / 2 + f.get("width_m", 0.0) / 2)
                self.assertGreater(math.hypot(f["x"] - START[0], f["y"] - START[1]), 1.2 + reach, (n, f))

    def test_slopes_stay_in_the_easy_class(self):
        for n in VARIANTS:
            for f in PRESETS[n]:
                self.assertLessEqual(f.get("angle_deg", 0), 10, (n, f))
                if f["type"] == "bump":
                    self.assertLessEqual(abs(f["h"]), 0.06, (n, f))

    def test_eval_scenarios_exist(self):
        for n in VARIANTS:
            self.assertEqual(set(SCENARIOS[n]), set(SCENARIOS["easy"]))


if __name__ == "__main__":
    unittest.main()

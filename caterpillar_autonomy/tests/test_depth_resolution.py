"""Depth resolution (autonomy/depth.py `_stride`, depth.target_rows, docs/PLAN_ROCKS.md Task 4): a small rock far away needs enough pixels."""
import os
import sys
import unittest

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
import tests  # noqa: F401,E402

import numpy as np  # noqa: E402

from autonomy.config import load_config  # noqa: E402
from autonomy.depth import DepthProcessor  # noqa: E402
from tests.harness import test_overrides  # noqa: E402
from tests.test_rockmap import _render  # noqa: E402


def _cfg(**depth):
    ov = test_overrides()
    ov["depth"] = dict({"enabled": True}, **depth)
    return load_config(profile="webots", stage=6, overrides=ov)


class _Fr:
    def __init__(self, rows, cols):
        self.depth = np.zeros((rows, cols), np.float32)


class StrideTests(unittest.TestCase):
    def test_target_rows_decides_the_step(self):
        dp = DepthProcessor(_cfg(target_rows=60))
        for (rows, cols), step in {(60, 106): 1, (120, 160): 2, (240, 320): 4, (240, 424): 4, (480, 640): 8, (30, 53): 1, (45, 80): 1}.items():
            self.assertEqual(dp._stride(_Fr(rows, cols)), step, f"{cols}x{rows}")

    def test_the_ros_link_picture_keeps_80_x_60_and_not_40_x_30(self):
        dp = DepthProcessor(_cfg(target_rows=60, stride=4))
        self.assertEqual(120 // dp._stride(_Fr(120, 160)), 60)

    def test_without_target_rows_the_old_rule_holds(self):
        for off in (0, None):
            dp = DepthProcessor(_cfg(target_rows=off, stride=4))
            self.assertEqual(dp._stride(_Fr(60, 106)), 1)
            self.assertEqual(dp._stride(_Fr(120, 160)), 4)
            self.assertEqual(dp._stride(_Fr(240, 320)), 4)

    def test_the_webots_profile_stride_is_2(self):
        self.assertEqual(load_config(profile="webots", stage=6)["depth"]["stride"], 2)


class RockAt25mTests(unittest.TestCase):
    """The same rock 2.5 m from the camera, on a grid of positions, at the sizes the real paths deliver."""
    ROCK_DIST = 2.5

    def _found(self, size, stride):
        cfg = _cfg(target_rows=0, stride=stride)
        dp = DepthProcessor(cfg)
        dc = cfg["depth"]
        hits = total = 0
        for lat in np.arange(-0.6, 0.61, 0.15):
            for dd in (-0.1, 0.0, 0.1):
                fr = _render(cfg, (0.0, 0.0, 0.0), [(dc["x_m"] + self.ROCK_DIST + dd, dc["y_m"] + lat)], size=size)
                res = dp.process(fr, 0.0)
                near = np.hypot(res.obstacles[:, 0] - (dc["x_m"] + self.ROCK_DIST + dd), res.obstacles[:, 1] - (dc["y_m"] + lat)) < 0.3 if len(res.obstacles) else []
                hits += int(np.any(near))
                total += 1
        return hits / total

    def test_80_x_60_finds_it_more_often_than_40_x_30(self):
        small = self._found((160, 120), 4)             # what the real rover got before: 160 x 120, every 4th pixel = 40 x 30
        better = self._found((160, 120), 2)            # target_rows 60: 80 x 60
        full = self._found((106, 60), 1)               # Webots camera
        print(f"found at 2.5 m: 40x30 {small:.0%}, 80x60 {better:.0%}, Webots 106x60 {full:.0%}")
        self.assertGreaterEqual(better, small)
        self.assertGreaterEqual(better, 0.90)
        self.assertGreaterEqual(full, 0.90)


if __name__ == "__main__":
    unittest.main()

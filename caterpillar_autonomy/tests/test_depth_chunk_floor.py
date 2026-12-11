"""Local chunked floor baseline of the depth processor (depth.py `_chunk_floor`) and the crater / obstacle rules built on it.
python -m unittest tests.test_depth_chunk_floor -v"""
import os
import sys
import time
import unittest

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
import tests  # noqa: F401,E402
from autonomy.depth import DepthProcessor  # noqa: E402

CFG = dict(x_m=0.35, y_m=0.0, z_m=0.45, pitch_deg=18.0, stride=1, min_range_m=0.3, max_range_m=4.0,
           obstacle_min_h=0.06, obstacle_max_h=0.5, az_bin_deg=1.0, crater_min_depth=0.20, crater_max_range_m=3.0,
           crater_cell_m=0.1, crater_min_pts=3, crater_floor_chunk_m=0.4, crater_floor_fit_band_m=0.18, edge_detect=False)


def reference_chunk_floor(x, y, hgt, chunk_m, fit_band_m=0.18):
    """The straightforward per-chunk loop (the first version): the vectorised code must give the same numbers."""
    chunk_m, fit_band_m = max(0.1, float(chunk_m)), max(0.05, float(fit_band_m))
    keys = np.stack([np.floor(x / chunk_m).astype(int), np.floor(y / chunk_m).astype(int)], axis=1)
    unique, inverse = np.unique(keys, axis=0, return_inverse=True)
    inverse = np.asarray(inverse).reshape(-1)
    near = np.abs(hgt) <= fit_band_m
    med = {}
    for i, k in enumerate(unique):
        s = hgt[(inverse == i) & near]
        if len(s):
            med[tuple(k)] = float(np.median(s))
    base = np.zeros(len(unique))
    for i, (cx, cy) in enumerate(unique):
        nb = [med[(cx + dx, cy + dy)] for dx in (-1, 0, 1) for dy in (-1, 0, 1) if (dx or dy) and (cx + dx, cy + dy) in med]
        base[i] = float(np.median(nb)) if len(nb) >= 3 else 0.0
    return base[inverse]


def grid_points(h_of_xy, x0=0.5, x1=3.0, y0=-1.0, y1=1.0, step=0.05):
    xs, ys = np.meshgrid(np.arange(x0, x1, step), np.arange(y0, y1, step))
    x, y = xs.ravel(), ys.ravel()
    return x, y, np.array([h_of_xy(a, b) for a, b in zip(x, y)], dtype=float)


class ChunkFloorTests(unittest.TestCase):
    def test_flat_floor_baseline_is_zero(self):
        x, y, h = grid_points(lambda a, b: 0.0)
        self.assertLess(float(np.abs(DepthProcessor._chunk_floor(x, y, h, 0.4)).max()), 1e-9)

    def test_gentle_slope_is_followed_so_it_is_neither_crater_nor_obstacle(self):
        x, y, h = grid_points(lambda a, b: 0.05 * a)                # 5 cm per metre: 0.15 m over the grid, a global plane would flag it
        local = h - DepthProcessor._chunk_floor(x, y, h, 0.4)
        inner = (x > 1.0) & (x < 2.5)                               # edge chunks have no neighbours and fall back to 0
        self.assertLess(float(np.abs(local[inner]).max()), 0.05)

    def test_rock_does_not_lift_the_baseline_of_its_neighbours(self):
        x, y, h = grid_points(lambda a, b: 0.30 if (1.6 < a < 2.0 and -0.2 < b < 0.2) else 0.0)
        base = DepthProcessor._chunk_floor(x, y, h, 0.4)
        ring = (np.hypot(x - 1.8, y) > 0.35) & (np.hypot(x - 1.8, y) < 0.8)
        self.assertLess(float(np.abs(base[ring]).max()), 0.02)      # the 30 cm rock is outside the fit band
        self.assertGreater(float((h - base)[(np.hypot(x - 1.8, y) < 0.15)].min()), 0.25)   # and still sticks out of it

    def test_matches_the_reference_loop_on_random_terrain(self):
        rng = np.random.default_rng(3)
        n = 6000
        x, y = rng.uniform(0.3, 3.5, n), rng.uniform(-1.5, 1.5, n)
        h = 0.04 * x + rng.normal(0, 0.01, n)
        h[rng.random(n) < 0.05] += 0.4                              # rocks
        h[rng.random(n) < 0.03] -= 0.5                              # holes / out-of-band returns
        for chunk in (0.3, 0.4, 0.7):
            np.testing.assert_allclose(DepthProcessor._chunk_floor(x, y, h, chunk), reference_chunk_floor(x, y, h, chunk), atol=1e-9)

    def test_empty_and_far_off_inputs(self):
        e = np.zeros(0)
        self.assertEqual(len(DepthProcessor._chunk_floor(e, e, e, 0.4)), 0)
        x, y, h = np.array([1.0, 1.01]), np.array([0.0, 0.0]), np.array([0.0, 0.0])
        self.assertEqual(DepthProcessor._chunk_floor(x, y, h, 0.4).tolist(), [0.0, 0.0])    # one chunk, no neighbours -> 0

    def test_speed_on_a_full_cloud(self):
        rng = np.random.default_rng(1)
        n = 120000
        x, y, h = rng.uniform(0.3, 4.0, n), rng.uniform(-2, 2, n), rng.normal(0, 0.01, n)
        t0 = time.perf_counter()
        DepthProcessor._chunk_floor(x, y, h, 0.4)
        self.assertLess(time.perf_counter() - t0, 0.08, "chunk floor too slow for the control path")


class CraterRuleTests(unittest.TestCase):
    def _process(self, depth_m, **over):
        """A flat floor with a square hole `depth_m` deep at x 1.8..2.2, through DepthProcessor.process (cloud stubbed)."""
        cfg = dict(CFG, **over)
        x, y, h = grid_points(lambda a, b: -depth_m if (1.8 < a < 2.2 and -0.2 < b < 0.2) else 0.0)
        dp = DepthProcessor({"depth": cfg})
        dp._update_floor = lambda fr: None
        dp.points_robot = lambda fr, stride=None: (x, y, h, np.hypot(x, y), 1.0)
        return dp.process(None)

    def test_deep_hole_is_a_crater(self):
        self.assertGreater(len(self._process(0.35).craters), 0)

    def test_hole_shallower_than_the_configured_depth_is_ignored(self):
        self.assertEqual(len(self._process(0.15).craters), 0)

    def test_configured_depth_is_honoured_below_20_cm(self):
        """crater_min_depth is the real threshold (not a hard-coded 20 cm floor): at 0.08 a 12 cm hole is a crater."""
        self.assertGreater(len(self._process(0.12, crater_min_depth=0.08).craters), 0)
        self.assertEqual(len(self._process(0.12, crater_min_depth=0.20).craters), 0)


if __name__ == "__main__":
    unittest.main()

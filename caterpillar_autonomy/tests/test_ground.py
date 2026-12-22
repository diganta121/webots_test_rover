"""Ground surface from one depth frame (autonomy/ground.py). python -m unittest tests.test_ground -v"""
import math
import unittest

import numpy as np

from autonomy.ground import GroundModel

C = {"obstacle_min_h": 0.06, "edge_min_drop_m": 0.15}


def scene(f, seed=0, cam_h=0.58):
    """What a camera cam_h up sees of the surface z = f(x, y): points on a fan of rays, nothing hidden behind something higher."""
    rng = np.random.default_rng(seed)
    out = []
    for az in np.radians(np.arange(-34, 34.1, 0.5)):
        r = np.arange(0.5, 4.0, 0.01)
        x, y = r * math.cos(az), r * math.sin(az)
        z = f(x, y)
        ang = (z - cam_h) / r
        seen = ang >= np.maximum.accumulate(ang) - 1e-9
        out.append(np.stack([x[seen], y[seen], z[seen]], 1))
        k = np.flatnonzero(np.diff(z) > 0.03)                       # steep faces: points all the way up
        for i in k[seen[k + 1]]:
            zz = np.arange(z[i], z[i + 1], 0.01)
            out.append(np.stack([np.full(len(zz), x[i + 1]), np.full(len(zz), y[i + 1]), zz], 1))
    p = np.vstack(out)
    return p[:, 0], p[:, 1], p[:, 2] + rng.normal(0, 0.004, len(p))


def obstacles(f):
    x, y, z = scene(f)
    lev, off = GroundModel(C).level(x, y, z)
    return x, y, z, z - lev, off


class GroundTests(unittest.TestCase):
    def test_a_wrong_camera_angle_is_not_an_obstacle(self):
        """2026-12-22 on the rover: bare lab floor 1.1 m ahead was an obstacle in 38 of 39 directions."""
        for deg in (-10, -4, 4, 10):
            t = math.tan(math.radians(deg))
            _, _, _, up, _ = obstacles(lambda x, y: x * t)
            self.assertLess(up.max(), 0.05, f"{deg} deg")

    def test_a_side_slope_and_dunes_are_ground(self):
        _, _, _, up, _ = obstacles(lambda x, y: y * math.tan(math.radians(12)))
        self.assertLess(up.max(), 0.06)
        _, _, _, up, _ = obstacles(lambda x, y: 0.05 * np.sin(2 * math.pi * x / 1.4) + 0.03 * np.sin(2 * math.pi * y / 1.1))
        self.assertLess(up.max(), 0.06)

    def test_rocks_on_a_slope_are_obstacles(self):
        """A straight-sided and a rounded rock, 12 cm high, on a 12 deg slope."""
        t = math.tan(math.radians(12))
        for name, h in (("block", lambda d: np.where(d < 0.1, 0.12, 0.0)), ("dome", lambda d: 0.12 * np.sqrt(np.clip(1 - (d / 0.12) ** 2, 0, 1)))):
            for at in (0.9, 1.5, 2.2):
                x, y, _, up, _ = obstacles(lambda a, b: a * t + h(np.hypot(a - at, b)))
                near = np.hypot(x - at, y) < 0.16
                self.assertGreater(int((up[near] > 0.06).sum()), 5, f"{name} at {at} m")
                self.assertLess(up[np.hypot(x - at, y) > 0.3].max(), 0.06, f"{name} at {at} m")

    def test_a_wall_across_the_view_is_an_obstacle(self):
        x, _, _, up, _ = obstacles(lambda x, y: np.where(x > 1.5, 0.45, 0.0))
        self.assertGreater(int(((up > 0.06) & (x < 1.6)).sum()), 50)

    def test_all_ground_far_above_the_plane_is_still_ground(self):
        """The plane fit found nothing and the camera setting is 9 deg off: the first ground in view, 1.4 m ahead, is 0.2 m too high."""
        x, y, z = scene(lambda x, y: x * math.tan(math.radians(9)))
        far = x > 1.3
        lev, _ = GroundModel(C).level(x[far], y[far], z[far])
        self.assertLess((z[far] - lev).max(), 0.05)

    def test_a_pit_and_a_platform_edge_are_kept_a_descent_is_not(self):
        x, y, z, _, off = obstacles(lambda x, y: np.where(np.hypot(x - 1.5, y) < 0.3, -0.3, 0.0))
        self.assertGreater(int((off & (z < -0.15)).sum()), 5)
        x, y, z, _, off = obstacles(lambda x, y: np.where(x > 1.5, -0.4, 0.0))
        self.assertTrue(off[z < -0.15].all())
        _, _, z, _, off = obstacles(lambda x, y: -np.clip(x - 0.6, 0, None) * math.tan(math.radians(9)))
        self.assertFalse((off & (z < -0.15)).any())


if __name__ == "__main__":
    unittest.main()

"""Pseudo-LiDAR scan from the gravity-aligned cloud (depth SLAM / grid input).
python -m unittest tests.test_terrain_scan -v"""
import math
import os
import sys
import unittest

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
import tests  # noqa: F401,E402
from autonomy.terrain import synth  # noqa: E402
from autonomy.terrain.cloud import align_gravity, depth_to_cloud  # noqa: E402
from autonomy.terrain.elevation import LocalMap  # noqa: E402
from autonomy.terrain.scan import cloud_to_scan  # noqa: E402
from autonomy.types import LidarScan  # noqa: E402

MOUNT = dict(x_m=0.35, y_m=0.0, z_m=0.45, pitch_deg=18.0)
NOISE = (0.002, 0.004)


def cloud(scene, x=0.0, pitch_up=0.0, roll=0.0, seed=0, noise=NOISE, w=212, h=120, t=0.0):
    zg = float(scene.height(x, 0.0))
    C, R = synth.camera_pose((x, 0.0, zg), 0.0, MOUNT, pitch_up, roll)
    fr = synth.render_depth(scene, C, R, w, h, noise=noise, seed=seed, t=t)
    r, p = synth.imu_attitude(0.0, pitch_up, roll)
    return align_gravity(depth_to_cloud(fr, MOUNT, 0.0, (0.3, 4.0)), r, p, "test")


class ScanTests(unittest.TestCase):
    def test_uphill_floor_gives_no_points_but_a_box_on_it_does(self):
        ramp = synth.Scene().ramp(0.8, 4.5, -4, 4, 10.0)
        for seed in range(3):
            c = cloud(ramp, seed=seed)
            self.assertEqual(len(cloud_to_scan(c).xy), 0, f"seed {seed}")             # a slope is ground, not a wall
        # the same with an elevation-map ground (local map crop)
        lm = LocalMap(None)
        for k in range(3):
            lm.add(cloud(ramp, seed=10 + k, t=0.1 * k), (0.0, 0.0, 0.0), t=0.1 * k)
        self.assertEqual(len(cloud_to_scan(cloud(ramp, seed=20), ground=lm.crop((0.0, 0.0, 0.0))).xy), 0)
        # the flat-floor band of the old depth processor DOES see the ramp as an obstacle (why this module exists)
        from autonomy.depth import DepthProcessor
        C, R = synth.camera_pose((0, 0, 0), 0.0, MOUNT)
        fr = synth.render_depth(ramp, C, R, 212, 120, noise=NOISE)
        old = DepthProcessor({"depth": dict(MOUNT, stride=1, min_range_m=0.3, max_range_m=4.0, obstacle_min_h=0.06, obstacle_max_h=0.5,
                                            az_bin_deg=1.0, crater_min_depth=0.05, crater_max_range_m=2.5, crater_cell_m=0.1,
                                            crater_min_pts=4, edge_detect=False)}).process(fr)
        self.assertGreater(len(old.obstacles), 20)
        box = synth.Scene().ramp(0.8, 4.5, -4, 4, 10.0).box(1.8, 2.1, -0.25, 0.25, 0.15)
        s = cloud_to_scan(cloud(box, seed=5))
        self.assertGreater(len(s.xy), 8)
        self.assertTrue((np.abs(s.xy[:, 1]) < 0.3).all(), s.xy)
        self.assertLess(float(np.abs(s.xy[:, 0] - 1.8).max()), 0.06)                   # on the box face

    def test_flat_floor_box_and_free_ends(self):
        sc = synth.Scene().box(1.5, 1.8, -0.3, 0.3, 0.15).disc(2.6, 0.9, 0.12, 0.12)
        c = cloud(sc, seed=1)
        s, free = cloud_to_scan(c, with_free=True)
        self.assertIsInstance(s, LidarScan)
        self.assertEqual(s.xy.shape[1], 2)
        box = (np.abs(s.xy[:, 1]) < 0.32) & (np.abs(s.xy[:, 0] - 1.5) < 0.05)
        rock = np.hypot(s.xy[:, 0] - 2.6, s.xy[:, 1] - 0.9) < 0.17
        self.assertGreater(int(box.sum()), 10)
        self.assertGreater(int(rock.sum()), 2)
        self.assertEqual(int((~box & ~rock).sum()), 0, s.xy[~box & ~rock])           # nothing else (floor noise to 4 m)
        az = lambda xy: np.round(np.degrees(np.arctan2(xy[:, 1], xy[:, 0] - MOUNT["x_m"])))   # noqa: E731
        self.assertEqual(len(set(az(free)) & set(az(s.xy))), 0)                       # free ends only in bins without a hit
        self.assertGreater(len(free), 40)
        self.assertGreater(float(np.median(np.hypot(free[:, 0] - MOUNT["x_m"], free[:, 1]))), 2.5)   # out to where the floor was seen

    def test_tilted_robot_flat_floor_no_points_after_alignment(self):
        for pu, ro in ((math.radians(9), 0.0), (math.radians(-8), math.radians(6))):
            c = cloud(synth.Scene(), pitch_up=pu, roll=ro, seed=3)
            self.assertEqual(len(cloud_to_scan(c).xy), 0)

    def test_matches_the_lead_s_interim_depth_scan_on_flat_ground(self):
        """On flat ground the terrain scan finds the same obstacle as DepthProcessor.res.scan / .obstacles (drop-in replacement)."""
        from autonomy.depth import DepthProcessor
        sc = synth.Scene().disc(1.9, -0.3, 0.15, 0.18)
        C, R = synth.camera_pose((0, 0, 0), 0.0, MOUNT)
        fr = synth.render_depth(sc, C, R, 212, 120, noise=NOISE, seed=2)
        old = DepthProcessor({"depth": dict(MOUNT, stride=1, min_range_m=0.3, max_range_m=4.0, obstacle_min_h=0.06, obstacle_max_h=0.5,
                                            az_bin_deg=1.0, crater_min_depth=0.05, crater_max_range_m=2.5, crater_cell_m=0.1,
                                            crater_min_pts=4, edge_detect=False)}).process(fr)
        new = cloud_to_scan(align_gravity(depth_to_cloud(fr, MOUNT, 0.0, (0.3, 4.0)), 0.0, 0.0, "static"))
        self.assertGreater(len(new.xy), 5)
        d_new = np.hypot(new.xy[:, 0] - 1.9, new.xy[:, 1] + 0.3)
        self.assertTrue((d_new < 0.2).all())                                           # only the rock
        d_old = np.hypot(old.obstacles[:, 0] - 1.9, old.obstacles[:, 1] + 0.3)
        self.assertLess(abs(float(np.min(d_new)) - float(np.min(d_old))), 0.03)

    def test_output_feeds_the_grid_and_the_scan_matcher(self):
        from autonomy.config import load_config
        from autonomy.lidar_proc import OccupancyGrid
        from autonomy.mathutil import Pose2D
        from autonomy.slam import Slam
        cfg = load_config(profile="webots", stage=5, overrides={"sim": {"obstacles": [], "craters": []}})
        s = cloud_to_scan(cloud(synth.Scene().box(1.5, 1.8, -0.3, 0.3, 0.15), seed=4))
        g = OccupancyGrid(cfg)
        g.lx, g.ly = MOUNT["x_m"], MOUNT["y_m"]                                         # rays from the camera (as core._fresh_grid)
        g.integrate(Pose2D(3.0, 2.0, 0.0), s.xy)
        ix, iy = g.world_to_cell(3.0 + 1.5, 2.0)
        self.assertGreater(float(g.L[iy - 1:iy + 2, ix - 1:ix + 2].max()), 0.0)
        self.assertLess(float(g.L[iy, ix - 10]), 0.0)                                   # free space in front of the box
        pts, w = Slam(cfg).prep_points(s.xy, (MOUNT["x_m"], MOUNT["y_m"]))
        self.assertEqual(len(pts), len(s.xy))


if __name__ == "__main__":
    unittest.main()

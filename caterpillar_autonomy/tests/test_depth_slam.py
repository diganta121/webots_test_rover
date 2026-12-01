"""Depth camera as the range sensor (V7 SLAM-D1). The owner's rover runs with the LiDAR feature OFF and the RealSense on; before V7 that
meant: no occupancy grid, no SLAM, no A* avoidance (the depth points only stopped the rover). With `slam.range_source: auto` the depth
pseudo-scan takes the LiDAR's place in the grid, the scan matcher and the avoidance planner. With the LiDAR on nothing changes."""
import math
import os
import sys
import unittest

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
import tests  # noqa: F401,E402

from autonomy.config import load_config  # noqa: E402
from autonomy.core import AutonomyCore  # noqa: E402
from tests.harness import run_mission, test_overrides  # noqa: E402


def _core(lidar, depth, src="auto"):
    ov = test_overrides()
    ov["features"] = {"lidar": lidar}
    ov["depth"] = {"enabled": depth}
    ov["slam"] = {"range_source": src}
    core = AutonomyCore(load_config(profile="webots", stage=6, overrides=ov))
    return core


class StructureTests(unittest.TestCase):
    def test_lidar_off_depth_on_builds_grid_and_slam_from_depth(self):
        c = _core(False, True)
        self.addCleanup(c.close)
        self.assertEqual(c.range_src, "depth")
        self.assertIsNotNone(c.grid)
        self.assertIsNotNone(c.slam)

    def test_lidar_on_is_unchanged(self):
        c = _core(True, True)
        self.addCleanup(c.close)
        self.assertEqual(c.range_src, "lidar")
        self.assertIsNotNone(c.slam)

    def test_no_range_sensor_no_grid(self):
        c = _core(False, False)
        self.addCleanup(c.close)
        self.assertIsNone(c.range_src)
        self.assertIsNone(c.grid)
        self.assertIsNone(c.slam)

    def test_range_source_can_be_forced_off(self):
        c = _core(False, True, src="lidar")             # 'lidar' with the LiDAR feature off = no range source for the map
        self.addCleanup(c.close)
        self.assertIsNone(c.range_src)
        self.assertIsNone(c.slam)


class DepthOnlyMissionTests(unittest.TestCase):
    def test_goes_around_a_rock_with_depth_only_and_maps_it(self):
        rock = dict(x=4.0, y=2.5, r=0.25, h=0.3)
        ov = {"features": {"lidar": False}, "depth": {"enabled": True}, "tasks": {"g": dict(x=6.0, y=2.5, yaw=0.0)},
              "mission": {"tour": ["p:g"], "mode": "tour"}, "sim": {"obstacles": [rock], "craters": []}}
        modes = []

        def hook(i, t, cfg, io, core, cmd):
            modes.append(core.nav.mode)
        r = run_mission(6, seed=2, secs=120, start=dict(x=2.0, y=2.5, yaw=0.0), overrides=ov, hook=hook)
        core = r["core"]
        self.assertEqual(r["state"], "DONE", r["reason"])
        self.assertFalse(r["collided"])
        self.assertIn("AVOID", modes)                   # the planner was used: the depth points reached the grid
        g = core.grid
        ix, iy = g.world_to_cell(rock["x"] - rock["r"], rock["y"])
        occ = g.occupied()[max(iy - 3, 0):iy + 4, max(ix - 3, 0):ix + 4]
        self.assertTrue(occ.any(), "the rock face is not in the map")
        self.assertGreater(core.slam.stats["matches"], 0)


if __name__ == "__main__":
    unittest.main()

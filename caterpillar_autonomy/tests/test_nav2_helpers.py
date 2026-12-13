"""Pure tests for the map and waypoint data sent into Nav2."""
import os
import sys
import unittest
from types import SimpleNamespace

import numpy as np

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
ROS_PACKAGE = os.path.join(ROOT, "ros2_ws", "src", "caterpillar_ros")
sys.path.insert(0, ROS_PACKAGE)

from caterpillar_ros.nav2_goals import waypoint_goal  # noqa: E402
from caterpillar_ros.nav2_terrain import elevation_points, mask_blind_sectors, terrain_costs, terrain_reasons  # noqa: E402


class Nav2TerrainTests(unittest.TestCase):
    def test_terrain_costs_preserve_soft_cost_and_hard_lethal_values(self):
        terrain = SimpleNamespace(
            emap=SimpleNamespace(nx=3, ny=2),
            trav=SimpleNamespace(cost=np.array([[0.0, 0.5, 1.0], [0.2, 0.8, 0.4]]),
                                 lethal=np.array([[False, False, False], [False, True, False]])),
        )
        result = terrain_costs(terrain)
        self.assertEqual(result.shape, (2, 3))
        self.assertEqual(int(result[0, 0]), 0)
        self.assertGreater(int(result[0, 1]), 0)
        self.assertLess(int(result[0, 1]), 100)
        self.assertEqual(int(result[1, 1]), 100)

    def test_initial_unknown_map_has_configured_nonlethal_cost(self):
        terrain = SimpleNamespace(emap=SimpleNamespace(nx=2, ny=2), trav=None, tc={"unknown_cost": 0.6})
        result = terrain_costs(terrain)
        self.assertTrue(np.all(result == 59), result)

    def test_reason_map_keeps_traversability_codes_and_starts_unknown(self):
        reasons = np.array([[0, 5], [6, 7]], dtype=np.uint8)
        terrain = SimpleNamespace(emap=SimpleNamespace(nx=2, ny=2), trav=SimpleNamespace(reason=reasons))
        np.testing.assert_array_equal(terrain_reasons(terrain), reasons)
        np.testing.assert_array_equal(terrain_reasons(SimpleNamespace(emap=SimpleNamespace(nx=2, ny=2), trav=None)), 6)

    def test_elevation_cloud_has_map_frame_cell_centres_and_only_seen_cells(self):
        h = np.arange(16, dtype=np.float32).reshape(4, 4)
        seen = np.zeros((4, 4), bool)
        seen[0, 0] = seen[0, 2] = seen[2, 0] = seen[2, 2] = True
        emap = SimpleNamespace(nx=4, ny=4, res=0.5, ox=-1.0, oy=2.0, h=h, seen=seen)
        xyz = elevation_points(emap, stride=2)
        np.testing.assert_allclose(xyz, [[-0.75, 2.25, 0.0], [0.25, 2.25, 2.0],
                                         [-0.75, 3.25, 8.0], [0.25, 3.25, 10.0]])

    def test_blind_sectors_do_not_create_clearing_beams_and_support_wraparound(self):
        ranges = np.ones(8, dtype=np.float32)
        result = mask_blind_sectors(ranges, [[135, -135]])
        self.assertTrue(np.isnan(result[[0, 1, 7]]).all(), result)
        self.assertTrue(np.isfinite(result[2:7]).all(), result)
        self.assertTrue(np.isfinite(ranges).all(), "masking must not mutate a caller's scan")


class DirectWaypointTests(unittest.TestCase):
    def test_goal_uses_exact_saved_coordinate_and_heading(self):
        cfg = {"waypoints": {"finish": {"x": 1.234, "y": -0.82, "yaw": 0.5}}}
        self.assertEqual(waypoint_goal(cfg, "finish", current_yaw=-1.0), ("finish", 1.234, -0.82, 0.5))

    def test_goal_preserves_current_heading_when_waypoint_heading_is_unspecified(self):
        cfg = {"waypoints": {"finish": {"x": 1.0, "y": 2.0, "yaw": None}}}
        self.assertEqual(waypoint_goal(cfg, "finish", current_yaw=-1.2), ("finish", 1.0, 2.0, -1.2))

    def test_unknown_waypoint_is_reportable(self):
        with self.assertRaisesRegex(KeyError, "missing"):
            waypoint_goal({"waypoints": {}}, "missing")


if __name__ == "__main__":
    unittest.main()

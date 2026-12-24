"""Explorer sensor modes (docs/PLAN_NAV.md): RealSense only, LiDAR only, both; a sensor dying while driving; which Nav2 costmap layers each mode gets;
costmaps cleared after a failed try. No ROS needed (caterpillar_ros/params.py is plain Python).
python -m unittest tests.test_explorer_modes -v"""
import copy
import importlib.util
import os
import sys
import types
import unittest
import xml.etree.ElementTree as ET

import numpy as np
import yaml

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, ROOT)
import tests  # noqa: F401,E402
from tests import IsolatedTest  # noqa: E402
from autonomy import navigator as nv  # noqa: E402
from autonomy.config import deep_merge, load_config  # noqa: E402
from autonomy.core import AutonomyCore  # noqa: E402
from autonomy.explorer import BOTH, LIDAR, NO_SENSOR, REALSENSE, ExternalDrive, SensorWatch, terrain_cost_grid, terrain_cost_table  # noqa: E402
from autonomy.mathutil import Pose2D  # noqa: E402
from autonomy.types import DriveCommand, LidarScan  # noqa: E402
from tests.harness import test_overrides  # noqa: E402

PKG = os.path.join(ROOT, "ros2_ws", "src", "caterpillar_ros")
spec = importlib.util.spec_from_file_location("caterpillar_ros_params", os.path.join(PKG, "caterpillar_ros", "params.py"))
params = importlib.util.module_from_spec(spec)
spec.loader.exec_module(params)


def config(depth, lidar, controller="pursuit", terrain=True, required=True):
    ov = deep_merge(test_overrides(), {
        "explorer": {"enabled": True, "controller": controller, "odom_source": "fused"}, "depth": {"enabled": depth}, "features": {"lidar": lidar},
        "lidar": {"required": required}, "terrain": {"enabled": terrain, "use": {"planner": True, "safety": True}, "route": {"enabled": True}},
        "runtime": {"deterministic": True}})
    return load_config(profile="webots", stage=5, overrides=ov)


def nav2(cfg):
    """config/nav2_explorer.yaml filled and parsed as launch/explorer.launch.py does it."""
    with open(os.path.join(PKG, "config", "nav2_explorer.yaml"), encoding="utf-8") as f:
        text = params.fill(params.select_blocks(f.read(), params.explorer_blocks(cfg)), params.values(cfg, use_sim_time=True))
    d = yaml.safe_load(text)
    return d, d["local_costmap"]["local_costmap"]["ros__parameters"], d["global_costmap"]["global_costmap"]["ros__parameters"]


class Nav2TemplateTests(IsolatedTest):
    def test_realsense_only_plans_on_the_floor_map_alone(self):
        d, loc, glo = nav2(config(True, False))
        self.assertEqual(glo["plugins"], ["terrain_layer", "hazard_layer", "inflation_layer"])      # no depth marks of its own
        self.assertNotIn("obstacle_layer", glo)
        self.assertEqual(glo["hazard_layer"]["hazards"]["topic"], "/hazards_hard")
        self.assertEqual(loc["plugins"], ["terrain_layer", "obstacle_layer", "hazard_layer", "inflation_layer"])     # the near protection stays
        self.assertEqual((loc["obstacle_layer"]["observation_sources"], loc["hazard_layer"]["hazards"]["topic"]), ("depth", "/hazards"))
        for block in (glo, d["bt_navigator"]["ros__parameters"], d["behavior_server"]["ros__parameters"]):
            self.assertEqual(block["global_frame"], "odom")

    def test_lidar_only_uses_the_slam_grid_and_the_scan(self):
        cfg = config(False, True)
        d, loc, glo = nav2(cfg)
        self.assertEqual(glo["plugins"], ["static_layer", "hazard_layer", "inflation_layer"])
        self.assertEqual(glo["static_layer"]["map_topic"], "/core/map")
        self.assertEqual(loc["plugins"], ["obstacle_layer", "hazard_layer", "inflation_layer"])
        self.assertEqual(loc["obstacle_layer"]["observation_sources"], "scan")
        self.assertNotIn("depth", loc["obstacle_layer"])
        self.assertEqual(loc["obstacle_layer"]["scan"]["topic"], "/scan")
        self.assertEqual(glo["global_frame"], "odom")
        cfg["explorer"]["odom_source"] = "raw"                       # nothing else corrects the odometry then
        self.assertTrue(params.odom_fused(cfg) and params.lidar_only(cfg))

    def test_both_sensors_feed_the_local_costmap(self):
        _, loc, glo = nav2(config(True, True))
        self.assertEqual(loc["obstacle_layer"]["observation_sources"], "depth scan")
        self.assertEqual({"depth", "scan"} & set(loc["obstacle_layer"]), {"depth", "scan"})
        self.assertEqual(glo["plugins"], ["terrain_layer", "hazard_layer", "inflation_layer"])

    def test_without_the_floor_map_nothing_changed(self):
        for ctl in ("dwb", "pursuit"):
            d, loc, glo = nav2(config(True, False, controller=ctl, terrain=False))
            self.assertEqual(glo["plugins"], ["static_layer", "obstacle_layer", "hazard_layer", "inflation_layer"])
            self.assertNotIn("map_topic", glo["static_layer"])
            self.assertEqual((glo["global_frame"], glo["hazard_layer"]["hazards"]["topic"], glo["obstacle_layer"]["observation_sources"]), ("map", "/hazards", "depth"))
            self.assertEqual("default_nav_to_pose_bt_xml" in d["bt_navigator"]["ros__parameters"], ctl == "pursuit")

    def test_no_range_sensor_is_an_error(self):
        with self.assertRaises(ValueError):
            params.explorer_blocks(config(False, False))

    def test_the_behaviour_tree_never_reverses_or_spins(self):
        path = nav2(config(True, False))[0]["bt_navigator"]["ros__parameters"]["default_nav_to_pose_bt_xml"]
        self.assertTrue(os.path.isfile(path), path)
        tags = {e.tag for e in ET.parse(path).iter()}
        self.assertFalse(tags & {"BackUp", "Spin", "DriveOnHeading"})
        self.assertTrue({"ComputePathToPose", "FollowPath", "ClearEntireCostmap"} <= tags)
        waits = [float(e.get("wait_duration")) for e in ET.parse(path).iter("Wait")]
        self.assertLessEqual(max(waits, default=0.0), 1.0)
        with open(os.path.join(PKG, "setup.py"), encoding="utf-8") as f:
            self.assertIn("config/*.xml", f.read())                  # else the installed package has no tree


class SensorWatchTests(IsolatedTest):
    def watch(self, depth, lidar, required=True):
        return SensorWatch(config(depth, lidar, required=required), depth, lidar)

    def test_realsense_only(self):
        s = self.watch(True, False)
        s.update(0.0, None, None)
        self.assertEqual((s.mode, s.hold, s.v_cap), (REALSENSE, "", None))
        self.assertTrue(s.update(5.0, 1.0, None))
        self.assertEqual(s.mode, NO_SENSOR)
        self.assertIn("no range sensor", s.hold)

    def test_lidar_only_is_slow_and_stops_without_scans(self):
        s = self.watch(False, True, required=False)                  # even with lidar.required off: it is the only one
        s.update(0.0, None, 0.0)
        self.assertEqual((s.mode, s.hold, s.v_cap), (LIDAR, "", 0.15))
        v, w = s.cap(0.3, 0.6)
        self.assertAlmostEqual(v, 0.15)
        self.assertAlmostEqual(w, 0.3)                               # same curve
        self.assertEqual(s.cap(-0.3, 0.0)[0], -0.15)
        self.assertEqual(s.cap(0.1, 0.9), (0.1, 0.9))
        s.update(2.0, None, 0.0)
        self.assertTrue(s.hold)

    def test_both_then_the_depth_camera_dies(self):
        s = self.watch(True, True)
        s.update(0.0, 0.0, 0.0)
        self.assertEqual((s.mode, s.hold, s.v_cap), (BOTH, "", None))
        s.update(2.0, 0.5, 2.0)
        self.assertEqual(s.mode, LIDAR)
        self.assertIn("waiting", s.hold)                             # a restart takes 2-3 s
        s.update(6.9, 0.5, 6.9)
        self.assertTrue(s.hold)
        s.update(7.1, 0.5, 7.1)
        self.assertEqual((s.hold, s.v_cap), ("", 0.15))
        s.update(8.0, 8.0, 8.0)                                      # back again
        self.assertEqual((s.mode, s.hold, s.v_cap), (BOTH, "", None))

    def test_both_then_the_lidar_dies(self):
        s = self.watch(True, True, required=True)
        s.update(0.0, 0.0, 0.0)
        s.update(2.0, 2.0, 0.0)
        self.assertIn("lidar.required", s.hold)
        s = self.watch(True, True, required=False)
        s.update(0.0, 0.0, 0.0)
        s.update(2.0, 2.0, 0.0)
        self.assertEqual((s.mode, s.hold, s.v_cap), (REALSENSE, "", None))
        s.update(4.0, 2.0, 0.0)
        self.assertIn("no range sensor", s.hold)


class CoreModeTests(IsolatedTest):
    """The real core: the watch reaches the drive command and the safety supervisor, the LiDAR-only route planner answers."""

    def core(self, depth, lidar, **kw):
        core = AutonomyCore(config(depth, lidar, **kw))
        core.start(0.0)
        return core

    def test_the_watch_follows_the_features(self):
        for depth, lidar, name in ((True, False, REALSENSE), (False, True, LIDAR), (True, True, BOTH)):
            core = self.core(depth, lidar)
            self.assertEqual(core.sensors.setup, name)
            self.assertEqual(core.terrain is not None, depth)

    def test_command_is_slowed_on_the_lidar_alone(self):
        core = self.core(False, True)
        core.safety.set_scan(LidarScan(t=1.0, xy=np.array([[3.0, 0.0]]), n_raw=1))
        raw = core._sensor_watch(1.1, DriveCommand(v=0.3, w=0.2, reason="x"))
        self.assertAlmostEqual(raw.v, 0.15)
        self.assertEqual(raw.reason, "x")
        raw = core._sensor_watch(9.0, DriveCommand(v=0.3))
        self.assertTrue(core.sensors.hold)

    def test_a_dead_sensor_holds_the_rover_through_the_safety_supervisor(self):
        from autonomy.sim.kinsim import SimIO
        core = self.core(True, True, required=False)
        io = SimIO(core.cfg, seed=1, start=core.cfg["start_pose"])
        held = None
        for i in range(120):
            io.advance(0.05)
            fr = io.read_frame()
            if i > 40:
                fr.lidar, fr.depth = None, None
                fr.lidar_new = fr.depth_new = False
            cmd = core.step(fr)
            held = core.safety.hold
        self.assertIn("no range sensor", held)
        self.assertEqual((cmd.v, cmd.w), (0.0, 0.0))

    def test_lidar_only_route_goes_around_a_wall_and_never_through_it(self):
        core = self.core(False, True)
        g = core.grid
        x, y = g.ox + (np.arange(g.nx) + 0.5) * g.res, g.oy + (np.arange(g.ny) + 0.5) * g.res
        X, Y = np.meshgrid(x, y)
        g.prior[:] = False
        wall = (np.abs(X - 4.5) < 0.06) & (Y < 3.2)
        g.L[wall] = 3.0
        g._dirty()
        core.nav.goal_w, core.nav.goal_t = (7.5, 1.5), 10.0
        core.mission = types.SimpleNamespace(running=True)
        r = core._route_update(10.0, Pose2D(1.5, 1.5, 0.0))
        self.assertIsNotNone(r)
        self.assertTrue(r["ok"], r["why"])
        at_wall = [p[1] for p in r["path"] if abs(p[0] - 4.5) < 0.1]
        self.assertTrue(at_wall and min(at_wall) > 3.2 + 0.2, at_wall)


class LidarInTheFloorMapTests(unittest.TestCase):
    def test_solid_cells_of_the_lidar_are_lethal_and_nothing_is_cleared(self):
        costs = {"easy": 0, "unknown": 15, "medium": 30, "hard": 60, "suspect": 60, "remembered": 60, "impassable": 100}
        table = terrain_cost_table({"explorer": {"terrain_costs": costs}})
        cls, seen = np.array([[1, 4, 0]], np.uint8), np.array([[True, True, False]])
        self.assertEqual(terrain_cost_grid(cls, seen, None, table).tolist(), [[0, 100, 15]])
        self.assertEqual(terrain_cost_grid(cls, seen, None, table, np.array([[True, False, False]])).tolist(), [[100, 100, 15]])


class ClearAfterFailureTests(IsolatedTest):
    def test_a_failed_try_asks_once_for_clean_costmaps(self):
        cfg = config(True, False)
        e = ExternalDrive(cfg)
        self.assertFalse(e.take_clear())
        e.drive(0.0, ("w:g", 1), (4.0, 0.0), None, Pose2D(1.0, 2.0, 0.0))
        e.on_result(e.goal["seq"], False, 1.0, "aborted")
        self.assertTrue(e.take_clear())
        self.assertFalse(e.take_clear())
        e.on_result(99, False, 1.0, "aborted")                       # an old goal's result
        self.assertFalse(e.take_clear())

    def test_blocked_by_our_safety_too(self):
        cfg = copy.deepcopy(config(True, False))
        e = ExternalDrive(cfg)
        for i in range(200):
            e.drive(0.05 * i, ("w:g", 1), (4.0, 0.0), None, Pose2D(1.0, 2.0, 0.0), blocked=True, dt=0.05)
            if e.fails:
                break
        self.assertTrue(e.fails and e.take_clear())
        self.assertNotEqual(nv.NO_PATH, nv.MAP)


if __name__ == "__main__":
    unittest.main()

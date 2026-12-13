"""Keep the ROS sensor bridge processes recoverable after exit."""
import ast
from pathlib import Path
import unittest


class SensorNodeRespawnTests(unittest.TestCase):
    def test_imu_and_lidar_nodes_respawn_after_exit(self):
        launch = (Path(__file__).resolve().parents[1] / "ros2_ws" / "src" / "caterpillar_ros" / "launch" /
                  "bringup.launch.py")
        tree = ast.parse(launch.read_text(encoding="utf-8"))
        build = next(node for node in tree.body if isinstance(node, ast.FunctionDef) and node.name == "build")
        calls = [node for node in ast.walk(build)
                 if isinstance(node, ast.Call) and isinstance(node.func, ast.Name) and node.func.id == "device_node"]
        by_name = {call.args[0].value: call for call in calls
                   if call.args and isinstance(call.args[0], ast.Constant) and isinstance(call.args[0].value, str)}

        for name in ("imu_node", "lidar_node"):
            with self.subTest(node=name):
                kws = {kw.arg: kw.value for kw in by_name[name].keywords}
                self.assertIsInstance(kws.get("respawn"), ast.Constant)
                self.assertIs(kws["respawn"].value, True)
                self.assertEqual(ast.literal_eval(kws["respawn_delay"]), 1.0)

        self.assertNotIn("respawn", {kw.arg for kw in by_name["base_node"].keywords})

    def test_depth_cloud_has_a_separate_configured_tf_mount(self):
        root = Path(__file__).resolve().parents[1]
        launch = (root / "ros2_ws" / "src" / "caterpillar_description" / "launch" / "description.launch.py").read_text(encoding="utf-8")
        xacro = (root / "ros2_ws" / "src" / "caterpillar_description" / "urdf" / "rover.urdf.xacro").read_text(encoding="utf-8")
        cloud = (root / "ros2_ws" / "src" / "caterpillar_ros" / "caterpillar_ros" / "depth_cloud_node.py").read_text(encoding="utf-8")
        self.assertIn('lid, cam, dep, rb = cfg["lidar"], cfg["camera"], cfg["depth"], cfg["ros_bridge"]', launch)
        self.assertIn('("depth_pitch", math.radians(dep["pitch_deg"]))', launch)
        self.assertIn('<parent link="base_link"/>\n    <child link="depth_link"/>', xacro)
        self.assertIn('<parent link="depth_link"/>\n    <child link="depth_optical"/>', xacro)
        self.assertIn('OPTICAL = "depth_optical"', cloud)

    def test_raw_depth_cloud_clears_but_terrain_relative_hits_mark_obstacles(self):
        import yaml
        params = (Path(__file__).resolve().parents[1] / "ros2_ws" / "src" / "caterpillar_ros" / "config" / "nav2_params.yaml")
        config = yaml.safe_load(params.read_text(encoding="utf-8"))
        stvl = config["local_costmap"]["local_costmap"]["ros__parameters"]["stvl_layer"]
        self.assertFalse(stvl["depth_mark"]["marking"])
        self.assertTrue(stvl["depth_mark"]["clearing"])
        self.assertTrue(stvl["hazards_mark"]["marking"])

    def test_bringup_defaults_to_nav2(self):
        launch = (Path(__file__).resolve().parents[1] / "ros2_ws" / "src" / "caterpillar_ros" / "launch" /
                  "bringup.launch.py")
        tree = ast.parse(launch.read_text(encoding="utf-8"))
        nav = next(node for node in ast.walk(tree) if isinstance(node, ast.Call)
                   and isinstance(node.func, ast.Name) and node.func.id == "DeclareLaunchArgument"
                   and node.args and isinstance(node.args[0], ast.Constant) and node.args[0].value == "nav")
        defaults = {kw.arg: kw.value for kw in nav.keywords}
        self.assertEqual(ast.literal_eval(defaults["default_value"]), "nav2")


if __name__ == "__main__":
    unittest.main()

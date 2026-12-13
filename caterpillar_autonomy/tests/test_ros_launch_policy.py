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


if __name__ == "__main__":
    unittest.main()

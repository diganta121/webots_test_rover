"""ros2_ws caterpillar_ros/common.py: the CATERPILLAR_OVERRIDES environment variable is merged into load_for (ROS invariant b: the brain
and the host load the same config). common.py imports only numpy, so it loads on Windows without rclpy."""
import json
import os
import sys
import unittest

from tests import IsolatedTest  # noqa: F401  (temp CATERPILLAR_CONFIG_DIR / DATA_DIR before autonomy.config is loaded)

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
PKG = os.path.join(ROOT, "ros2_ws", "src", "caterpillar_ros")
ENV = "CATERPILLAR_OVERRIDES"

try:
    if PKG not in sys.path:
        sys.path.insert(0, PKG)
    from caterpillar_ros import common as C
    IMPORT_ERROR = None
except Exception as e:  # pragma: no cover - only when numpy or the package layout is missing
    C = None
    IMPORT_ERROR = repr(e)


@unittest.skipIf(C is None, f"caterpillar_ros.common cannot be imported here: {IMPORT_ERROR}")
class RosCommonOverridesTests(unittest.TestCase):
    def setUp(self):
        self._saved = {k: os.environ.get(k) for k in (ENV, "CATERPILLAR_STACK")}
        os.environ["CATERPILLAR_STACK"] = ROOT
        os.environ.pop(ENV, None)

    def tearDown(self):
        for k, v in self._saved.items():
            if v is None:
                os.environ.pop(k, None)
            else:
                os.environ[k] = v

    def test_unset_variable_gives_the_ros_profile_only(self):
        cfg, ov, _ = C.load_for("webots", 4)
        self.assertEqual(cfg["explorer"]["retry_s"], 2.0)
        self.assertEqual(C.env_overrides(), {})

    def test_variable_is_deep_merged_into_load_for(self):
        os.environ[ENV] = json.dumps({"explorer": {"retry_s": 5.0}})
        cfg, ov, _ = C.load_for("webots", 4)
        self.assertEqual(cfg["explorer"]["retry_s"], 5.0)
        self.assertEqual(ov["explorer"]["retry_s"], 5.0)
        self.assertEqual(ov["dashboard"], {"enabled": False})            # the ROS profile keys survive the merge

    def test_invalid_json_and_non_object_raise_value_error(self):
        os.environ[ENV] = "{not json"
        with self.assertRaisesRegex(ValueError, "not valid JSON"):
            C.load_for("webots", 4)
        os.environ[ENV] = "[1, 2]"
        with self.assertRaisesRegex(ValueError, "must be a JSON object"):
            C.load_for("webots", 4)


if __name__ == "__main__":
    unittest.main()

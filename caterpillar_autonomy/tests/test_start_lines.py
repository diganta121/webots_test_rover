"""Start lines: what may move the position (no-walls proof), and a warning for settings older than the defaults."""
import os
import tempfile
import unittest
from unittest import mock

from autonomy.config import load_config
from autonomy.core import AutonomyCore


class StartLineTests(unittest.TestCase):
    def setUp(self):
        d = tempfile.TemporaryDirectory()
        self.addCleanup(d.cleanup)
        self.dir = d.name
        env = mock.patch.dict(os.environ, {"CATERPILLAR_CONFIG_DIR": d.name, "CATERPILLAR_DATA_DIR": d.name})
        env.start()
        self.addCleanup(env.stop)

    def _overrides(self, mtime):
        path = os.path.join(self.dir, "user_overrides.yaml")
        with open(path, "w", encoding="utf-8") as f:
            f.write("webots:\n  safety:\n    margin_m: 0.123\n")
        os.utime(path, (mtime, mtime))

    def _old_note(self):
        return [n for n in load_config(profile="webots")["_config_notes"] if "older than robot.yaml" in n]

    def test_old_user_settings_are_named_and_new_ones_are_not(self):
        self._overrides(1_000_000)
        self.assertEqual(len(self._old_note()), 1)
        self._overrides(4_000_000_000)
        self.assertEqual(self._old_note(), [])

    def test_no_walls_start_says_no_wall_source_is_on(self):
        cfg = load_config(profile="webots", overrides={"competition": {"no_walls": True}})
        line = AutonomyCore(cfg)._sources_line()
        self.assertIn("wall fix off, LiDAR odometry off, any wall use off", line)


if __name__ == "__main__":
    unittest.main()

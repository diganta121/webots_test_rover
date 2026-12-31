"""The competition preflight (tools/comp_preflight.py): the field setup passes, the default setup does not."""
import os
import tempfile
import unittest
from unittest import mock

from autonomy.config import load_config
from tools.comp_preflight import check


class CompPreflightTests(unittest.TestCase):
    def setUp(self):
        d = tempfile.TemporaryDirectory()
        self.addCleanup(d.cleanup)
        p = mock.patch.dict(os.environ, {"CATERPILLAR_CONFIG_DIR": d.name, "CATERPILLAR_DATA_DIR": d.name, "CATERPILLAR_NO_WALLS": "",
                                         "CATERPILLAR_BOT": ""})       # never the real user_overrides.yaml or data/
        p.start()
        self.addCleanup(p.stop)

    def load(self, arena, **extra):
        return load_config(profile="hardware", overrides={"world": {"arena_file": arena}, "vision": {"tag_size_m": 0.185},
                                                          "competition": {"no_walls": True}, "depth": {"enabled": True}, "features": {"lidar": True}, "mission": {"profiles": {"use": "cac10"}}, **extra})

    def test_field_arena_without_walls_is_a_go(self):
        self.assertEqual(check(self.load("config/arena_2026_zones.yaml"))[0], [])

    def test_default_arena_is_a_no_go(self):
        fails = " | ".join(check(self.load("config/arena.yaml"))[0])
        for word in ("outside the start zone", "at most 0.25", "rocks / craters"):
            self.assertIn(word, fails)

    def test_walls_in_use_is_a_no_go(self):
        fails = check(self.load("config/arena_2026_zones.yaml", competition={"no_walls": False}))[0]
        self.assertEqual(len(fails), 1, fails)
        self.assertIn("--no-walls", fails[0])


if __name__ == "__main__":
    unittest.main()

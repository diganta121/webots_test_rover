"""STVL can be switched on from the dashboard (feature switch 'stvl' -> stvl.enabled, rebuilds the controller). It is OFF on the rover by default
because the flat-floor phantom / tick-time measurement is not done on the rover yet (MAPPING.md).   python -m unittest tests.test_stvl_toggle -v"""
import os
import sys
import unittest

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
import tests  # noqa: F401,E402
from autonomy.app import FEATURES, FEATURE_PATH  # noqa: E402
from autonomy.config import load_config  # noqa: E402
from tests.apprun import SimApp  # noqa: E402


class StvlSwitchTests(unittest.TestCase):
    def test_the_switch_exists_and_maps_to_the_config_key(self):
        self.assertIn("stvl", FEATURES)
        self.assertEqual(FEATURE_PATH["stvl"], "stvl.enabled")

    def test_the_feature_flag_follows_the_config(self):
        self.assertFalse(load_config(profile="hardware")["features"]["stvl"])          # off on the rover until measured there
        on = load_config(profile="hardware", overrides={"stvl": {"enabled": True}})
        self.assertTrue(on["features"]["stvl"])

    def test_switching_it_on_builds_the_voxel_layer_and_off_removes_it(self):
        sa = SimApp(stage=5, overrides={"depth": {"enabled": True}}, speed=20.0).start()
        self.addCleanup(sa.stop)
        self.assertIsNone(sa.app.core.stvl)
        sa.app.command("feature", {"name": "stvl", "on": True})
        self.assertIsNotNone(sa.app.core.stvl)
        self.assertTrue(sa.app.core.status.get("features", {}).get("stvl", sa.app.core.f.get("stvl")))
        sa.app.command("feature", {"name": "stvl", "on": False})
        self.assertIsNone(sa.app.core.stvl)


if __name__ == "__main__":
    unittest.main()

"""config/*.yaml must not contain duplicate keys: YAML silently keeps the LAST one, which dropped `scan_first` from the hardware profile once
(two `search:` keys in the same mapping).   python -m unittest tests.test_config_yaml -v"""
import os
import sys
import unittest

import yaml
from yaml.constructor import ConstructorError

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
import tests  # noqa: F401,E402

CONFIG_DIR = os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), "config")


class _StrictLoader(yaml.SafeLoader):
    pass


def _no_duplicates(loader, node, deep=False):
    seen = set()
    for key_node, _ in node.value:
        if key_node.tag == "tag:yaml.org,2002:merge":             # `<<: *anchor`: its keys may be overwritten, that is what it is for
            continue
        key = loader.construct_object(key_node, deep=deep)
        if key in seen:
            raise ConstructorError(None, None, f"duplicate key {key!r}", key_node.start_mark)
        seen.add(key)
    return yaml.SafeLoader.construct_mapping(loader, node, deep)


_StrictLoader.add_constructor(yaml.resolver.BaseResolver.DEFAULT_MAPPING_TAG, _no_duplicates)


class DuplicateKeyTests(unittest.TestCase):
    def test_no_config_file_has_a_duplicate_key(self):
        names = [n for n in sorted(os.listdir(CONFIG_DIR)) if n.endswith(".yaml") and n != "user_overrides.yaml"]
        self.assertIn("robot.yaml", names)
        for name in names:
            with open(os.path.join(CONFIG_DIR, name), encoding="utf8") as f:
                try:
                    yaml.load(f, _StrictLoader)
                except ConstructorError as e:
                    self.fail(f"{name}: {e}")

    def test_the_checker_itself_catches_a_duplicate(self):
        with self.assertRaises(ConstructorError):
            yaml.load("a:\n  search: {x: 1}\n  search: {y: 2}\n", _StrictLoader)


class HardwareProfileLandsTests(unittest.TestCase):
    """A value written in the wrong mapping (a platforms.* overlay, a second `search:` key) looks set but never reaches the rover. These are
    the rover values decided on 2026-12-09 / 12-10; the simulator profile must keep its own."""

    def setUp(self):
        from autonomy.config import load_config
        self.hw = load_config(profile="hardware")
        self.sim = load_config(profile="webots")

    def test_measured_tag_size_and_depth_height_reach_the_hardware_profile_only(self):
        self.assertEqual(self.hw["vision"]["tag_size_m"], 0.18)
        self.assertEqual(self.hw["depth"]["z_m"], 0.66)                        # recordings of 2026-12-12 / 12-16 (docs/REAL_DATA_FLOOR_MAP.md)
        self.assertEqual(self.hw["depth"]["crater_max_range_m"], 1.5)
        self.assertNotEqual(self.sim["vision"]["tag_size_m"], 0.18)

    def test_the_first_360_scan_is_on_for_the_rover_and_off_in_the_simulator(self):
        self.assertTrue(self.hw["search"]["scan_first"])
        self.assertFalse(self.sim["search"]["scan_first"])

    def test_the_a2m12_and_fused_imu_are_the_hardware_defaults(self):
        self.assertEqual(self.hw["lidar"]["kind"], "rplidar")
        self.assertEqual(self.hw["rplidar"]["baud"], 256000)
        self.assertEqual(self.hw["rplidar"]["motor"], "dtr+cmd")      # the A2M12 adapter needs DTR low AND the PWM command (measured)
        self.assertEqual(self.hw["imu"]["source"], "fused")

    def test_the_loosened_safety_margin_is_for_the_rover_only(self):
        """The margin also sets how far A* keeps routes from obstacles: the simulator profile keeps 0.12, the rover uses 0.08."""
        self.assertEqual(self.hw["safety"]["margin_m"], 0.08)
        self.assertEqual(self.sim["safety"]["margin_m"], 0.12)

    def test_the_stvl_clearing_keys_the_ghost_fix_reads_are_present(self):
        self.assertIn("free_stride", self.hw["stvl"]["clear"])


if __name__ == "__main__":
    unittest.main()

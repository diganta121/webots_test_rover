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


if __name__ == "__main__":
    unittest.main()

"""The per-cycle timing log (zone_run.time_kind / time_text)."""
import unittest

from autonomy.zone_run import time_kind, time_text


class CycleTimeTests(unittest.TestCase):
    def test_kinds(self):
        self.assertEqual(time_kind("DUMP", "dump", None, 0.0, 0.0, 0.1), "dump")
        self.assertEqual(time_kind("EXC_ARM_DOWN", "dig", None, 0.0, 0.0, 0.1), "dig")
        self.assertEqual(time_kind("GOTO", "reloc", None, 0.02, 0.0, 0.1), "tags")
        self.assertEqual(time_kind("RECOVER", "dump", "look", 0.0, 0.1, 0.1), "tags")
        self.assertEqual(time_kind("GOTO", "dump", None, -0.01, 0.0, 0.1), "drive")
        self.assertEqual(time_kind("GOTO", "dig", None, 0.0, 0.04, 0.1), "turn")
        self.assertEqual(time_kind("GOTO", "dig", None, 0.0, 0.0, 0.1), "stand")

    def test_text_sums(self):
        self.assertTrue(time_text({"drive": 100.0, "dig": 30.0}).endswith("all 130 s"))


if __name__ == "__main__":
    unittest.main()

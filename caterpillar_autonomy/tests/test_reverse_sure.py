"""Reversing farther than 1.5 m needs mapped ground AND a position that is sure (safety.reverse_max_sure_m, core._position_sure)."""
import unittest
from types import SimpleNamespace

from autonomy.config import load_config
from autonomy.core import AutonomyCore
from autonomy.safety import SafetySupervisor


class ReverseSureTests(unittest.TestCase):
    def setUp(self):
        self.cfg = load_config(profile="webots")
        self.cfg["safety"]["reverse_max_sure_m"] = 8.0

    def limit(self, seen, sure):
        s = SafetySupervisor(self.cfg)
        s._rear_ok, s.rear_sure = seen, sure
        return s.reverse_limit(False)

    def test_long_only_when_seen_and_sure(self):
        self.assertEqual(self.limit(True, True), 8.0)
        self.assertEqual(self.limit(True, False), 1.5)
        self.assertEqual(self.limit(False, True), 0.5)

    def test_sure_needs_a_small_error_and_a_recent_accepted_tag(self):
        def sure(std, fixes, t=100.0):
            core = SimpleNamespace(cfg=self.cfg, ekf=SimpleNamespace(initialised=True, pos_std=std), tag_fixes=fixes)
            return AutonomyCore._position_sure(core, t)
        good = (90.0, 0, 0, 0, 0, 0, True)
        self.assertTrue(sure(0.1, [good]))
        self.assertFalse(sure(0.3, [good]), "error too large")
        self.assertFalse(sure(0.1, []), "no tag")
        self.assertFalse(sure(0.1, [good], t=200.0), "tag too long ago")
        self.assertFalse(sure(0.1, [good[:6] + (False,)]), "refused sighting")


if __name__ == "__main__":
    unittest.main()

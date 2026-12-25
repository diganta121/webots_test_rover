"""zone_eval.more_scores: a run driven with a mission profile is judged by the sand on the berm, not by the distance to a point."""
import json
import os
import sys
import tempfile
import unittest

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, ROOT)
sys.path.insert(0, os.path.join(ROOT, "tools"))
import tests  # noqa: F401,E402
import zone_eval as Z  # noqa: E402

CASE = dict(W=9.0, H=5.0)


class HookTests(unittest.TestCase):
    def call(self, profile, rows, fails):
        tmp = tempfile.mkdtemp()
        with open(os.path.join(tmp, "rover_overrides.json"), "w", encoding="utf-8") as fh:
            json.dump({"mission": {"profiles": {"use": profile}}}, fh)
        return Z.more_scores(rows, {}, CASE, dict(fails=fails, digs=[1, 1, 1], limit_s=600), tmp)

    def test_without_a_profile_nothing_changes(self):
        self.assertEqual(self.call(None, [], ["dump 1 is 0.5 m off"]), {})

    def test_the_distance_rule_goes_and_the_berm_rule_comes(self):
        r = self.call("cac10", [], ["dump 1 is 0.5 m off", "3 digs, planned 6", "touched a rock"])
        self.assertIn("touched a rock", r["fails"])
        self.assertNotIn("dump 1 is 0.5 m off", r["fails"])
        self.assertNotIn("3 digs, planned 6", r["fails"])
        self.assertIn("the mission never started", r["fails"])


if __name__ == "__main__":
    unittest.main()

"""Random clutter courses (tools/zone_eval.py, case option `clutterN`): random rocks and craters, a new layout per seed, always with a way through."""
import math
import os
import sys
import tempfile
import unittest

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, ROOT)
sys.path.insert(0, os.path.join(ROOT, "tools"))
import tests  # noqa: F401,E402
import zone_eval as Z  # noqa: E402


class ClutterTests(unittest.TestCase):
    def run_(self, text, seed):
        return Z.make_run(Z.parse_case(text), seed, tempfile.mkdtemp())

    def test_more_things_different_per_seed_and_a_way_through(self):
        plain = self.run_("easy3:9x5", 1)
        seen = []
        for seed in (1, 2):
            r = self.run_("easy3:9x5:clutter12", seed)
            T = r["T"]
            craters = [f for f in T.features if f["type"] == "crater"]
            self.assertGreaterEqual(len(T.rocks), len(plain["T"].rocks) + 6)
            self.assertGreaterEqual(len(craters), 1)
            things = [(o["x"], o["y"], o["r"]) for o in list(T.rocks) + craters]
            for i, a in enumerate(things):
                for b in things[:i]:
                    self.assertGreater(math.hypot(a[0] - b[0], a[1] - b[1]) - a[2] - b[2], 0.55)
            for a, b in ((r["start"], r["dig"]), (r["dig"], r["dump"])):
                self.assertIsNotNone(Z.shortest(r["layers"], T.rocks, a, b, 0.31, 9.0, 5.0))
            self.assertNotIn("sim", r["rover"])                      # the rover is told nothing about them
            seen.append(sorted((round(x, 3), round(y, 3)) for x, y, _ in things))
        self.assertNotEqual(seen[0], seen[1])

    def test_the_same_seed_gives_the_same_course(self):
        a, b = self.run_("easy:9x5:clutter6", 3), self.run_("easy:9x5:clutter6", 3)
        self.assertEqual([(o["x"], o["r"]) for o in a["T"].rocks], [(o["x"], o["r"]) for o in b["T"].rocks])


if __name__ == "__main__":
    unittest.main()

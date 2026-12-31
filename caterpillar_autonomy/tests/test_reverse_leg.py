"""Backing to the dump (autonomy/reverse_leg.py): only for that target, only over ground measured as good, never to and fro."""
import math
import unittest

from autonomy.reverse_leg import ReverseLeg

BACK = math.pi


def leg(on=True):
    return ReverseLeg({"mission": {"reverse_dump": {"enabled": on}}})


class ReverseLegTests(unittest.TestCase):
    def test_backs_over_good_ground_after_lining_up(self):
        r, asked = leg(), []
        v, w = r.step(1, "w:z_dump", 2.0, BACK - 0.6, lambda m: True)
        self.assertEqual(v, 0.0)
        self.assertLess(w, 0.0)
        v, w = r.step(1, "w:z_dump", 2.0, BACK, lambda m: asked.append(m) or True)
        self.assertLess(v, 0.0)
        self.assertAlmostEqual(asked[0], 1.2)

    def test_unknown_ground_ends_it_for_the_whole_leg(self):
        r = leg()
        self.assertIsNone(r.step(1, "w:z_dump", 2.0, BACK, lambda m: False))
        self.assertIsNone(r.step(1, "w:z_dump", 2.0, BACK, lambda m: True))
        self.assertIsNotNone(r.step(2, "w:z_dump", 2.0, BACK, lambda m: True))

    def test_not_for_other_targets_far_away_ahead_or_off(self):
        good = lambda m: True
        self.assertIsNone(leg().step(1, "w:z_dig_1", 2.0, BACK, good))
        self.assertIsNone(leg().step(1, "w:z_dump", 9.0, BACK, good))
        self.assertIsNone(leg().step(1, "w:z_dump", 2.0, 0.0, good))
        self.assertIsNone(leg().step(1, "w:z_dump", 2.0, BACK, None))
        self.assertIsNone(leg(on=False).step(1, "w:z_dump", 2.0, BACK, good))


if __name__ == "__main__":
    unittest.main()

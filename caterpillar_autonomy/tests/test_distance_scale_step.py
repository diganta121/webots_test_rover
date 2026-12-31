"""A short stretch between two tag fixes may move the distance scale only a little (pose_error.py). python -m unittest tests.test_distance_scale_step"""
import unittest

from autonomy.pose_error import SHORT_STEP, PoseError


def leg(p, x, odo_m, true_m):
    """Drive odo_m by the wheels, then a tag says the rover is true_m further than at x."""
    for _ in range(int(round(odo_m / 0.05))):
        p.moved(0.05 * p.factor("enc"), 0.0, "enc")
    p.tag_fix(x + true_m, 0.0, 0.04)
    return x + true_m


class ShortStretchTests(unittest.TestCase):
    def start(self):
        p = PoseError()
        p.tag_fix(0.0, 0.0, 0.04)
        return p

    def test_one_bad_fix_after_a_short_stretch_moves_the_scale_little(self):
        p = self.start()
        leg(p, 0.0, 1.1, 1.3)                                   # 20 cm off
        self.assertAlmostEqual(p.factor("enc"), 1.0 + SHORT_STEP, delta=1e-9)

    def test_a_really_wrong_scale_is_still_found_in_a_few_short_stretches(self):
        p, x = self.start(), 0.0
        for _ in range(4):
            x = leg(p, x, 1.1, 1.32)
        self.assertAlmostEqual(p.factor("enc"), 1.2, delta=0.02)

    def test_a_long_stretch_is_not_bounded(self):
        p = self.start()
        leg(p, 0.0, 3.0, 3.9)
        self.assertGreater(p.factor("enc"), 1.25)


if __name__ == "__main__":
    unittest.main()

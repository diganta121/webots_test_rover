"""The mono image registered to the depth (camera_node, registered_gray): common.registered_image is the pure part, no ROS needed.
python -m unittest tests.test_registered_gray -v"""
import os
import sys
import unittest

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
import tests  # noqa: F401,E402
ROS_SRC = os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), "ros2_ws", "src", "caterpillar_ros")
sys.path.insert(0, ROS_SRC)
from caterpillar_ros.common import registered_image  # noqa: E402

FX, FY, CX, CY = 50.0, 51.0, 26.0, 14.5


def _depth(h=30, w=53, value=2.0):
    return np.full((h, w), value, np.float64)


class SynthesisedImageTests(unittest.TestCase):
    def test_shape_follows_the_depth(self):
        img, _ = registered_image(_depth(30, 53), FX, FY, CX, CY, equalize=False)
        self.assertEqual(img.shape, (30, 53))
        self.assertEqual(img.dtype, np.uint8)

    def test_invalid_pixels_are_zero(self):
        d = _depth(4, 4, 1.0)
        d[0, 0] = 0.0
        d[1, 1] = np.nan
        d[2, 2] = np.inf
        d[3, 3] = -1.0
        img, _ = registered_image(d, FX, FY, CX, CY, range_m=4.0, equalize=False)
        for r, c in [(0, 0), (1, 1), (2, 2), (3, 3)]:
            self.assertEqual(img[r, c], 0)
        self.assertGreater(img[0, 1], 0)

    def test_far_pixels_saturate_before_equalisation(self):
        img, _ = registered_image(_depth(value=10.0), FX, FY, CX, CY, range_m=4.0, equalize=False)
        self.assertTrue((img == 255).all())

    def test_brightness_is_linear_in_depth(self):
        img, _ = registered_image(_depth(value=1.0), FX, FY, CX, CY, range_m=4.0, equalize=False)
        self.assertEqual(int(img[0, 0]), 64)        # 1/4 of 255 = 63.75 -> rounded to 64

    def test_equalisation_keeps_invalid_pixels_zero(self):
        d = _depth(20, 20, 2.0)
        d[5, 5] = 0.0
        img, _ = registered_image(d, FX, FY, CX, CY, range_m=4.0, equalize=True)
        self.assertEqual(img[5, 5], 0)
        self.assertEqual(img.shape, (20, 20))

    def test_intrinsics_are_the_depth_ones(self):
        _img, intr = registered_image(_depth(), FX, FY, CX, CY, equalize=False)
        self.assertEqual(intr, (FX, FY, CX, CY))

    def test_bad_range_and_shape_are_refused(self):
        with self.assertRaises(ValueError):
            registered_image(_depth(), FX, FY, CX, CY, range_m=0.0)
        with self.assertRaises(ValueError):
            registered_image(np.zeros((3,)), FX, FY, CX, CY)


class RegisteredGrayTests(unittest.TestCase):
    def test_gray_with_matching_ratio_is_used_with_its_intrinsics(self):
        gray_img = np.arange(40 * 80, dtype=np.uint8).reshape(40, 80)       # ratio 2 to a 20 x 40 depth
        gray = (1.0, gray_img, (80, 40, 100.0, 101.0, 40.0, 20.0), "vio")
        img, intr = registered_image(_depth(20, 40), FX, FY, CX, CY, gray=gray)
        np.testing.assert_array_equal(img, gray_img)
        self.assertEqual(intr, (100.0, 101.0, 40.0, 20.0))

    def test_mismatched_ratio_falls_back_to_the_synthesised_image(self):
        gray_img = np.full((40, 60), 7, np.uint8)                            # ratio 1.5, not 2
        gray = (1.0, gray_img, (60, 40, 100.0, 101.0, 30.0, 20.0), "vio")
        img, intr = registered_image(_depth(20, 40), FX, FY, CX, CY, gray=gray, range_m=4.0, equalize=False)
        self.assertEqual(img.shape, (20, 40))
        self.assertFalse((img == 7).all())
        self.assertEqual(intr, (FX, FY, CX, CY))

    def test_no_gray_is_synthesised(self):
        img, intr = registered_image(_depth(), FX, FY, CX, CY, gray=None, equalize=False)
        self.assertEqual(img.shape, (30, 53))
        self.assertEqual(intr, (FX, FY, CX, CY))


if __name__ == "__main__":
    unittest.main()

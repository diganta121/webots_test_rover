"""tools/terrain_eval.py pure helpers of the ROS explorer backend (RX): the RTAB-Map vs truth alignment from the ALIGN log lines, the WSL path
of the stack, and the start pose written into the world file. No ROS, no Webots."""
import json
import math
import os
import sys
import unittest

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(ROOT, "tools"))
import terrain_eval as T  # noqa: E402  (imports tests/ first: temp config and data folders)


def align_line(rtab, truth, core=None):
    """One ALIGN line as brain_node writes it (prefixed like a ROS log line)."""
    d = dict(rtab=None if rtab is None else [round(v, 3) for v in rtab], core=core, truth=None if truth is None else [round(v, 3) for v in truth])
    return "[INFO] [1700000000.1] [brain_node]: ALIGN " + json.dumps(d, allow_nan=False)


def rotate(x, y, a):
    c, s = math.cos(a), math.sin(a)
    return c * x - s * y, s * x + c * y


class AlignErrorsTests(unittest.TestCase):
    def test_identity_frames_give_zero_error(self):
        truth = [(1.0, 2.0, 0.3), (2.0, 2.5, 0.3), (2.0, 3.5, 1.0)]
        lines = [align_line(t, t) for t in truth] + ["unrelated line", "[WARN] something else"]
        out = T.align_errors(lines)
        self.assertEqual(out["align_n"], 3)
        self.assertAlmostEqual(out["align_err_mean_m"], 0.0)
        self.assertAlmostEqual(out["align_err_max_m"], 0.0)

    def test_rotated_and_shifted_map_frame_gives_zero_error(self):
        a = 0.7                                       # truth yaw0 - rtab yaw0: the map frame is turned by -a against the truth
        truth = [(1.0, 2.0, 0.3), (2.0, 2.5, 0.3), (2.0, 3.5, 1.0), (0.5, 3.0, -0.4)]
        lines = []
        for x, y, yaw in truth:
            dx, dy = rotate(x - truth[0][0], y - truth[0][1], -a)
            rtab = (5.0 + dx, -3.0 + dy, yaw - a)     # displacement in the map frame = R(-a) * displacement in the truth frame
            lines.append(align_line(rtab, (x, y, yaw)))
        out = T.align_errors(lines)
        self.assertEqual(out["align_n"], 4)
        self.assertAlmostEqual(out["align_err_max_m"], 0.0, places=2)

    def test_half_metre_drift_at_the_end_is_the_max(self):
        truth = [(0.0, 0.0, 0.0), (1.0, 0.0, 0.0), (2.0, 0.0, 0.0)]
        rtab = [(0.0, 0.0, 0.0), (1.0, 0.0, 0.0), (2.5, 0.0, 0.0)]     # 0.5 m drift on the last sample only
        out = T.align_errors([align_line(r, t) for r, t in zip(rtab, truth)])
        self.assertAlmostEqual(out["align_err_max_m"], 0.5, places=2)
        self.assertAlmostEqual(out["align_err_mean_m"], 0.167, places=2)

    def test_lines_without_both_poses_are_skipped(self):
        out = T.align_errors([align_line(None, (1.0, 1.0, 0.0)), align_line((1.0, 1.0, 0.0), None), "ALIGN {broken json"])
        self.assertEqual(out, dict(align_n=0, align_err_mean_m=None, align_err_max_m=None))

    def test_first_usable_line_is_the_origin_of_both_frames(self):
        # the first line with no rtab is skipped; the origin is the first line that has BOTH poses
        lines = [align_line(None, (9.0, 9.0, 0.0)), align_line((4.0, 4.0, 0.0), (1.0, 1.0, 0.0)), align_line((5.0, 4.0, 0.0), (2.0, 1.0, 0.0))]
        out = T.align_errors(lines)
        self.assertEqual(out["align_n"], 2)
        self.assertAlmostEqual(out["align_err_max_m"], 0.0)


class HelperTests(unittest.TestCase):
    def test_win_to_wsl_maps_the_drive_letter(self):
        self.assertEqual(T.win_to_wsl("C:\\Users\\dutta\\projects\\caterpillar_autonomy"), "/mnt/c/Users/dutta/projects/caterpillar_autonomy")
        self.assertEqual(T.win_to_wsl("D:/work/x"), "/mnt/d/work/x")
        self.assertEqual(T.win_to_wsl("/home/u/stack"), "/home/u/stack")               # already a POSIX path: unchanged

    def test_place_robot_replaces_the_first_translation_and_rotation(self):
        world = "#VRML\nWorld {\n}\nRobot {\n  translation 0.9606 4.1938 0.0020\n  rotation 0 0 1 -0.78540\n  children [\n  ]\n}\n"
        out = T.place_robot(world, 1.5, 2.5, 0.3, 0.25)
        self.assertIn("  translation 1.5000 2.5000 0.3000\n", out)
        self.assertIn("  rotation 0 0 1 0.25000\n", out)
        self.assertNotIn("0.9606", out)
        self.assertEqual(out.count("  translation "), 1)
        with self.assertRaises(ValueError):
            T.place_robot("World {\n}\n", 0, 0, 0, 0)                                   # no Robot node

    def test_wslenv_keeps_existing_names_once(self):
        self.assertEqual(T._wslenv(None), "CATERPILLAR_OVERRIDES")
        self.assertEqual(T._wslenv("FOO/p:CATERPILLAR_OVERRIDES"), "FOO/p:CATERPILLAR_OVERRIDES")
        self.assertEqual(T._wslenv("FOO"), "FOO:CATERPILLAR_OVERRIDES")


if __name__ == "__main__":
    unittest.main()

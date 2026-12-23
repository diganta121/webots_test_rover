"""tools/ros_calib_check.py: the operator that runs the calibration steps through the website. Fast simulator with the layout's rocks.
python -m unittest tests.test_ros_calib_check -v"""
import math
import os
import re
import socket
import sys
import unittest

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, ROOT)
import tests  # noqa: F401,E402
from tests import IsolatedTest
from tests.apprun import SimApp
from tools import ros_calib_check as R

OLD_START = (5.6, 2.5, 0.0)                    # the start of the failed Webots run (calib_f6): rock_15 0.4 m ahead


def _world():
    with open(os.path.join(ROOT, "worlds", "lunar_arena.wbt"), encoding="utf-8") as f:
        return f.read()


def _gap(pose, length):
    """Smallest distance from the straight way ahead of `pose` to the edge of a rock of the Webots world."""
    x, y, th = pose
    out = math.inf
    for rx, ry, r in re.findall(r'translation (\S+) (\S+) 0\.09\n.*?Cylinder \{ height 0\.18 radius (\S+) \}', _world(), re.S):
        dx, dy = float(rx) - x, float(ry) - y
        s = min(max(dx * math.cos(th) + dy * math.sin(th), 0.0), length)
        out = min(out, math.hypot(dx - s * math.cos(th), dy - s * math.sin(th)) - float(r))
    return out


class WorldTests(unittest.TestCase):
    def test_the_way_to_the_tag_is_free_and_the_old_start_was_not(self):
        self.assertLess(_gap(OLD_START, 2.0), 0.1)
        self.assertGreater(_gap(R.start_pose(R.VO_START_M), 2.5), 0.3)

    def test_only_the_rover_moves_in_the_world_copy(self):
        old, pose = _world(), R.start_pose()
        new = R.place_robot(old, pose)
        diff = [(a, b) for a, b in zip(old.splitlines(), new.splitlines()) if a != b]
        self.assertEqual(len(old.splitlines()), len(new.splitlines()))
        self.assertEqual(len(diff), 2)
        self.assertIn(f"translation {pose[0]:.4f} {pose[1]:.4f}", diff[0][1])


class VerdictTests(unittest.TestCase):
    GOOD = [dict(step=s, status="pass", msg="", fixes={"camera.hfov_rad": 1.045}) for s in R.MUST_PASS]

    def test_a_wrong_pass_or_a_missing_step_is_not_a_confirmation(self):
        self.assertEqual(R.verdict(self.GOOD), [])
        self.assertTrue(R.verdict(self.GOOD[:2]))
        self.assertTrue(R.verdict([dict(r, fixes={"camera.hfov_rad": 0.94}) for r in self.GOOD]))
        self.assertTrue(R.verdict(self.GOOD + [dict(step="imu", status="fail", msg="x")]))
        self.assertTrue(R.verdict([dict(r, status="warn", msg="x") for r in self.GOOD]))


class OperatorTests(IsolatedTest):
    def _sim(self, pose):
        with socket.socket() as so:
            so.bind(("127.0.0.1", 0))
            port = so.getsockname()[1]
        ov = {"dashboard": {"enabled": True, "port": port}, "vo": {"enabled": True}, "depth": {"enabled": True},
              "sim": {"marker_noise_m": 0.0, "marker_noise_deg": 0.0, "floor_texture": True, "depth_tag_boards": True}}
        sa = SimApp(stage=6, speed=3, start=dict(x=pose[0], y=pose[1], yaw=pose[2]), overrides=ov, clutter=True)
        sa.app.cfg["dashboard"]["enabled"] = True
        sa.app.start_dashboard()
        sa.start()
        self.addCleanup(sa.stop)
        self.addCleanup(sa.app.dashboard.stop)
        sa.wait_sim(2.0)
        return sa, R.Operator(f"http://127.0.0.1:{port}", face=0.0)

    def test_the_three_steps_measure_at_really_different_places(self):
        sa, op = self._sim(R.start_pose(face=0.0))
        r = {s: op.run_step(s) for s in ("depth_floor", "cam_focal", "vo_scale")}
        self.assertEqual(r["depth_floor"]["status"], "pass", r["depth_floor"]["msg"])
        self.assertEqual(r["cam_focal"]["status"], "pass", r["cam_focal"]["msg"])
        self.assertEqual([round(p["d"], 1) for p in r["cam_focal"]["data"]["points"]], [3.0, 2.4, 1.8])
        self.assertAlmostEqual(r["cam_focal"]["fixes"]["camera.hfov_rad"], 1.04, delta=0.03)
        self.assertGreater(r["vo_scale"]["data"]["tag_range_change_m"], 1.3, r["vo_scale"]["msg"])
        self.assertEqual(sa.cfg["vision"]["tag_size_m"], 0.40)

    def test_a_blocked_rover_is_reported_and_nothing_is_stored(self):
        """The failed Webots run: a rock in front. The operator says so, and vo_scale names the safety stop."""
        sa, op = self._sim(OLD_START)
        with self.assertRaises(R.Blocked):
            for _ in range(6):                          # straight ahead, as the old script did
                d = op.truth()
                op.drive(0.12, 0.0, 1.0)
                if math.dist(d[:2], op.truth()[:2]) < 0.01:
                    raise R.Blocked("stopped")
        stt = sa.app.selftest
        stt.auto_answer = lambda text, opts: "Skip" if "Skip" in opts else opts[0]
        stt.run("vo_scale")
        sa.wait_thread(lambda: stt.worker, 120)
        s = stt.step("vo_scale")
        self.assertEqual(s["status"], "fail", s["msg"])
        self.assertIn("safety stop held the rover", s["msg"])
        self.assertEqual(stt.fixes, {})


if __name__ == "__main__":
    unittest.main()

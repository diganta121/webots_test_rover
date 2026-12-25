"""autonomy/simspeed.py and its users: Webots at 1.5x / 2x real time. At 1.0 and on the real rover everything is as it was."""
import importlib.util
import os
import sys
import tempfile
import time
import unittest

import yaml

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, ROOT)
sys.path.insert(0, os.path.join(ROOT, "tools"))
import tests  # noqa: F401,E402
import sim_queue as Q  # noqa: E402
from adapters.ros_io import RosIO  # noqa: E402
from autonomy import simspeed as S  # noqa: E402
from autonomy.config import load_config  # noqa: E402

PKG = os.path.join(ROOT, "ros2_ws", "src", "caterpillar_ros")
spec = importlib.util.spec_from_file_location("caterpillar_ros_params_speed", os.path.join(PKG, "caterpillar_ros", "params.py"))
params = importlib.util.module_from_spec(spec)
spec.loader.exec_module(params)
FAST = {"webots": {"speed_factor": 2.0}}


def run_paced(factor, step_s=0.016, compute_s=0.001, steps=2000, stall=None):
    """Simulated / real seconds of a loop under the pacer; stall = (step, seconds) of one hang."""
    p, wall = S.Pacer(factor), 100.0
    for i in range(1, steps + 1):
        wall += compute_s + (stall[1] if stall and i == stall[0] else 0.0)
        while True:                                                          # one sleep is 0.1 s at most: the loop comes back on the next step
            d = p.pause(i * step_s, wall)
            wall += d
            if d < 0.1:
                break
    return steps * step_s / (wall - 100.0)


class FactorTest(unittest.TestCase):
    def test_default_is_real_time_and_the_very_same_clock(self):
        self.assertEqual(S.speed_factor(load_config(profile="webots")), 1.0)
        self.assertIs(S.clock(1.0), time.monotonic)

    def test_never_on_the_rover(self):
        cfg = load_config(profile="hardware", overrides=FAST)
        self.assertEqual(S.speed_factor(cfg), 1.0)
        self.assertEqual(S.speed_factor(load_config(profile="webots", overrides=FAST)), 2.0)

    def test_nonsense_is_refused(self):
        for f in (0.0, -1.0, 50.0):
            with self.assertRaises(ValueError):
                S.speed_factor({"webots": {"speed_factor": f}})

    def test_the_clock_runs_faster(self):
        self.assertEqual(S.clock(2.0, lambda: 7.0)(), 14.0)


class PacerTest(unittest.TestCase):
    def test_holds_the_asked_speed(self):
        for f in (1.0, 1.5, 2.0, 3.0):
            self.assertAlmostEqual(run_paced(f), f, delta=0.02 * f)

    def test_a_slow_computer_stays_slow_and_a_hang_is_not_caught_up(self):
        self.assertLess(run_paced(2.0, compute_s=0.016), 1.05)
        self.assertLess(run_paced(2.0, stall=(500, 4.0)), 32.0 / (16.0 + 3.7))

    def test_at_one_it_is_the_old_rule(self):
        """The lines that stood in caterpillar_controller.run_io_server before."""
        t_wall, t_sim, wall, p = None, 0.0, 5.0, S.Pacer(1.0)
        for i, spent in enumerate([0.001] * 50 + [0.9] + [0.001] * 50 + [0.03] * 40):
            now, wall = i * 0.016, wall + spent
            old = 0.0
            if t_wall is None or now - t_sim < wall - t_wall - 0.5:
                t_wall, t_sim = wall, now
            elif now - t_sim > wall - t_wall:
                old = min(now - t_sim - (wall - t_wall), 0.1)
            self.assertAlmostEqual(p.pause(now, wall), old, places=9)
            wall += old


class UsersTest(unittest.TestCase):
    def test_a_lost_state_is_stale_after_the_same_simulated_time(self):
        real = [10.0]
        io = RosIO(load_config(profile="webots", overrides=FAST), lambda c, e: None, state_timeout_s=0.5, wall=S.clock(2.0, lambda: real[0]))
        io.on_state(3.0, dict(link_ok=True))
        real[0] += 0.2                                                        # 0.4 s for the rover
        self.assertTrue(io.read_frame().link_ok)
        real[0] += 0.1                                                        # 0.6 s
        f = io.read_frame()
        self.assertFalse(f.link_ok)
        self.assertAlmostEqual(f.t, 3.6)

    def test_nav2_keeps_its_rates_per_simulated_second(self):
        cfg = load_config(profile="webots", overrides={"explorer": {"enabled": True, "controller": "pursuit", "odom_source": "fused"}})
        with tempfile.TemporaryDirectory() as d:
            def fill(name, **kw):
                p = params.fill_file(os.path.join(PKG, "config", "nav2_explorer.yaml"), params.values(cfg, True), out_dir=d, name=name,
                                     blocks=params.explorer_blocks(cfg), **kw)
                with open(p, encoding="utf-8") as fh:
                    return fh.read()
            before, one, two = fill("a.yaml"), fill("b.yaml", speed=1.0), yaml.safe_load(fill("c.yaml", speed=2.0))
            self.assertEqual(before, one)
            old = yaml.safe_load(one)
            changed = set()

            def compare(a, b, path=()):
                if isinstance(a, dict):
                    self.assertEqual(set(a), set(b))
                    for k in a:
                        compare(a[k], b[k], path + (k,))
                elif a != b:
                    changed.add(path[-1])
                    if path[-1] != "default_nav_to_pose_bt_xml":
                        self.assertEqual([2 * v for v in a] if isinstance(a, list) else 2 * a, b)
            compare(old, two)
            self.assertEqual(changed, {"controller_frequency", "max_angular_accel", "smoothing_frequency", "max_accel", "max_decel", "update_frequency",
                                       "publish_frequency", "default_nav_to_pose_bt_xml"})
            with open(two["bt_navigator"]["ros__parameters"]["default_nav_to_pose_bt_xml"], encoding="utf-8") as fh:
                self.assertIn('<RateController hz="2">', fh.read())

    def test_slow_means_slower_than_asked(self):
        self.assertIn("SLOW", Q.marks("PASS ... speed=1.7 berm=[]", 0, 0.9, 2.0))
        self.assertEqual(Q.marks("PASS ... speed=1.85 berm=[]", 0, 0.9, 2.0), "")
        self.assertEqual(Q.marks("PASS ... speed=0.95 berm=[]", 0, 0.9), "")

    def test_zone_eval_adds_nothing_at_real_time(self):
        import zone_eval as Z
        self.assertEqual(Z.speed_overrides(1.0), {})
        self.assertEqual(Z.speed_overrides(2.0), FAST)
        with self.assertRaises(ValueError):
            Z.speed_overrides(0.0)


if __name__ == "__main__":
    unittest.main()

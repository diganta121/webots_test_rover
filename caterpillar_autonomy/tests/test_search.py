"""Search behaviour: one-direction sweeps (no +x/-x oscillation), map-hinted aiming, retracing, recovery,
task-point targets and recovery from a wrong start pose.      python -m unittest tests.test_search -v"""
import math
import os
import sys
import unittest

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
import tests  # noqa: F401,E402  (keeps your real settings and data/ out of the tests)
from tests.harness import front_of_cfg, run_mission

SEARCH_MODES = ("SEARCH_AIM", "SEARCH_SWEEP", "SEARCH_TURN", "SEARCH_DWELL")


def search_run(stage, start, overrides, secs=60, seed=2, setup=None):
    st = dict(ws=[], t_found=None, modes=set())

    def hook(i, t, cfg, io, core, cmd):
        st["modes"].add(core.nav.mode)
        if st["t_found"] is None:
            if any(o.id == core.nav.target for o in core.obs_all):
                st["t_found"] = t
            elif core.nav.mode in SEARCH_MODES and abs(cmd.w) > 0.05:
                st["ws"].append(cmd.w)
    r = run_mission(stage, seed=seed, secs=secs, start=start, overrides=overrides, hook=hook, setup=setup)
    flips = sum(1 for a, b in zip(st["ws"], st["ws"][1:]) if a * b < 0)
    return r, st["t_found"], flips, st["modes"]


class SweepTests(unittest.TestCase):
    def test_hinted_search_finds_a_tag_behind_quickly_without_oscillating(self):
        r, t, flips, modes = search_run(1, front_of_cfg(1, 3.0, yaw_err=math.pi), {"mission": {"tour": [1]}})
        self.assertEqual(r["state"], "DONE", r["reason"])
        self.assertLess(t, 8.0)
        self.assertEqual(flips, 0)
        self.assertIn("SEARCH_AIM", modes)

    def test_unhinted_sweep_is_one_direction_and_faster_than_stepping(self):
        ov = {"mission": {"tour": [1]}, "world": {"use_start_pose": False}}
        r1, t_cont, flips, modes = search_run(1, front_of_cfg(1, 3.0, yaw_err=2.5), ov)
        self.assertEqual(r1["state"], "DONE", r1["reason"])
        self.assertEqual(flips, 0)
        self.assertIn("SEARCH_SWEEP", modes)
        r2, t_step, flips2, _ = search_run(1, front_of_cfg(1, 3.0, yaw_err=2.5), {**ov, "search": {"mode": "stepped"}})
        self.assertEqual(flips2, 0)
        self.assertLess(t_cont, t_step)

    def test_sweep_respects_camera_frame_rate(self):
        """At a low camera rate the sweep slows down so the tag stays in view for enough frames."""
        r, t, flips, modes = search_run(1, front_of_cfg(1, 3.0, yaw_err=2.5),
                                        {"mission": {"tour": [1]}, "world": {"use_start_pose": False}, "sim": {"camera_hz": 3.0},
                                         "search": {"sweep_rate_rad_s": 1.5}})
        self.assertEqual(r["state"], "DONE", r["reason"])
        self.assertLess(r["core"].nav._sweep_rate(type("C", (), {"fov": 1.04, "cam_fps": 3.0})()), 0.6)


class LostTagTests(unittest.TestCase):
    def test_retrace_to_last_sighting_when_tag_disappears(self):
        state = dict(hidden_at=None)

        def setup(cfg, io, core):
            orig = io.read_frame

            def rf():
                f = orig()
                s = io.sim
                if state["hidden_at"] is None and s.t > 3.0:
                    state["hidden_at"] = s.t                               # tag disappears; the rover keeps going blind for 3 s
                    s.hidden.add(1)
                if state["hidden_at"] is not None and s.t > state["hidden_at"] + 12.0:
                    s.hidden.discard(1)
                return f
            io.read_frame = rf
        r, t, flips, modes = search_run(2, front_of_cfg(1, 5.0, off=0.6), {"mission": {"tour": [1]}, "world": {"use_start_pose": False},
                                                                            "approach": {"max_blind_dist_m": 10.0, "max_blind_s": 3.0}},
                                        secs=150, setup=setup)
        self.assertEqual(r["state"], "DONE", r["reason"])
        self.assertIn("RETRACE", modes)                                    # drove back to where the tag was last seen

    def test_recovery_moves_instead_of_giving_up(self):
        def setup(cfg, io, core):
            io.sim.hidden.add(1)
        r, t, flips, modes = search_run(1, front_of_cfg(1, 3.5), {"mission": {"tour": [1]}, "search": {"max_recoveries": 2}},
                                        secs=400, setup=setup)
        self.assertEqual(r["state"], "FAULT")
        self.assertIn("RECOVER_MOVE", modes)
        self.assertEqual(r["core"].nav.recoveries, 3)


class PoseTests(unittest.TestCase):
    def test_wrong_start_pose_is_corrected_by_close_tags(self):
        st = front_of_cfg(1, 2.0)
        wrong = dict(st, x=st["x"] + 0.9, y=st["y"] - 0.6, sigma_m=0.05, sigma_yaw=0.05)

        def setup(cfg, io, core):
            core.ekf.init_pose(wrong["x"], wrong["y"], st["yaw"], 0.05, 0.05)
        r = run_mission(4, seed=1, secs=120, start=st, overrides={"mission": {"tour": [1]}}, setup=setup)
        self.assertEqual(r["state"], "DONE", r["reason"])
        self.assertGreaterEqual(r["core"].ekf.reinits, 1)
        self.assertLess(r["arrivals"][0]["pos_err"], 0.25)


class PointTargetTests(unittest.TestCase):
    def test_drive_to_task_point(self):
        r = run_mission(4, seed=0, secs=150, overrides={"mission": {"tour": ["p:dump"]}})
        self.assertEqual(r["state"], "DONE", r["reason"])
        self.assertLess(r["arrivals"][0]["pos_err"], 0.3)


if __name__ == "__main__":
    unittest.main()

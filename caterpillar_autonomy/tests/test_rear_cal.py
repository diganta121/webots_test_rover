"""Self-test 'Rear camera': the simulated rear camera sits and looks differently from the settings; the step must find where it really is, within the
uncertainty it states, and must change nothing when it could not measure. Simulator only. python -m unittest tests.test_rear_cal -v"""
import math
import os
import sys
import types
import unittest

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
import tests  # noqa: F401,E402
from tests import IsolatedTest
from tests.apprun import SimApp
from tests.harness import front_of_cfg
from autonomy import rear_cal
from autonomy.rear_cal import KEYS
from autonomy.rear_tags import RearTrust, same_mount
from autonomy.selftest import FAIL, PASS, SKIPPED, SelfTest

SET = dict(x_m=0.18, y_m=0.16, z_m=0.60, pitch_deg=5.0, yaw_deg=180.0, hfov_rad=1.04)
FRONT = dict(x_m=0.2, y_m=0.16, z_m=0.6, pitch_deg=20.0, yaw_deg=0.0)


def true_mount(fwd, side=0.05, yaw=4.0, pitch=5.0, fov=1.08):
    return dict(x_m=SET["x_m"] + fwd, y_m=SET["y_m"] + side, z_m=SET["z_m"], pitch_deg=SET["pitch_deg"] + pitch, yaw_deg=SET["yaw_deg"] + yaw, hfov_rad=SET["hfov_rad"] * fov)


class StepTests(IsolatedTest):
    def go(self, true=None, dist=3.0, turned_deg=0.0, answer=None, prepare=None, turn=True, set_=None, during=None):
        start = dict(front_of_cfg(1, dist))
        start["yaw"] += math.radians(turned_deg)
        self.sa = sa = SimApp(stage=5, speed=20, start=start, overrides={
            "sim": {"marker_noise_m": 0.0, "marker_noise_deg": 0.0, "obstacles": [], "craters": [], "rear_camera": True, "camera_rear_true": true or {}},
            "camera_rear": dict(SET, enabled=True, verified=False, **(set_ or {}))}).start()
        self.addCleanup(sa.stop)
        sa.wait_sim(1.0)
        st, self.asked = sa.app.selftest, []
        st.auto_answer = lambda t, o: self.asked.append(t) or (answer(t, o) if answer else o[0])
        if prepare:
            prepare(sa)
        self.saved = []
        real = sa.app._persist
        sa.app._persist = lambda p, v: self.saved.append(p) or real(p, v)
        self.way, last, t0 = 0.0, sa.sim.yaw, sa.io.t
        self.assertTrue(st.run("rear_cal", turn=turn))
        while st.worker.is_alive() and sa.io.t - t0 < 400:
            sa.wait_sim(0.1)
            y1 = sa.sim.yaw
            self.way += abs(math.degrees(math.remainder(y1 - last, 2 * math.pi)))
            last = y1
            if during:
                during(sa, st)
        self.assertFalse(st.worker.is_alive())
        self.st = st
        return st.step("rear_cal")

    def assertNothingToSave(self, s):
        self.assertEqual(s["changes"], [])
        self.assertEqual(self.st.fixes, {})
        self.assertEqual(self.saved, [])
        for k in KEYS:
            self.assertEqual(self.sa.app.cfg["camera_rear"][k], SET[k])
        self.assertFalse(self.sa.app.cfg["camera_rear"]["verified"])

    def check_found(self, s, true):
        self.assertEqual(s["status"], PASS, s["msg"])
        for k in KEYS:
            self.assertLessEqual(abs(s["data"][k] - true[k]), s["data"][k + "_pm"], (k, s["data"][k], true[k]))
            self.assertAlmostEqual(self.st.fixes["camera_rear." + k], s["data"][k], delta=0.01)
        self.assertIs(self.st.fixes["camera_rear.verified"], True)
        self.assertEqual(self.saved, [])                                     # shown, not saved
        self.assertIn("NOT saved yet", s["msg"])

    def test_it_finds_a_mount_10_cm_further_back_and_turned(self):
        t = true_mount(-0.10)
        s = self.go(t)
        self.check_found(s, t)
        self.assertEqual(len(self.asked), 1)                                 # only before it drives, no Ready button
        self.assertIn("TOWARDS the tag", self.asked[0])
        self.assertGreater(abs(s["data"]["direction_off_before_deg"]), 2.0)
        self.assertLess(abs(s["data"]["direction_off_deg"]), 1.0)
        self.assertLess(self.way, 3 * 400)

    def test_it_finds_a_mount_10_cm_further_forward_and_a_narrower_lens(self):
        t = true_mount(0.10, -0.05, -4.0, -5.0, 0.92)
        self.check_found(self.go(t, dist=2.6), t)

    def test_it_looks_for_the_tag_by_itself(self):
        t = true_mount(-0.10)
        self.check_found(self.go(t, turned_deg=100.0), t)

    def test_no_tag(self):
        s = self.go(prepare=lambda sa: sa.sim.hidden.update(sa.sim.truth_markers))
        self.assertEqual(s["status"], FAIL)
        self.assertIn("no tag", s["msg"])
        self.assertNothingToSave(s)
        self.assertLess(self.way, 420.0)

    def test_one_distance(self):
        s = self.go(true_mount(-0.10), answer=lambda t, o: "Stop here")
        self.assertEqual(s["status"], FAIL)
        self.assertIn("1 distance(s) only", s["msg"])
        self.assertNothingToSave(s)

    def test_too_near_for_a_second_distance_is_said_before_the_lap(self):
        s = self.go(dist=1.5)
        self.assertEqual(s["status"], FAIL)
        self.assertIn("one distance is not enough", s["msg"])
        self.assertNothingToSave(s)
        self.assertLess(self.way, 5.0)

    def test_turn_blocked(self):
        def stuck(sa):
            sa.sim.stall_left = sa.sim.stall_right = True
        s = self.go(prepare=stuck)
        self.assertEqual(s["status"], FAIL)
        self.assertIn("did not turn", s["msg"])
        self.assertNothingToSave(s)

    def test_e_stop_and_cancel_end_it(self):
        def estop(sa, st):
            if "of 360 deg" in st.step("rear_cal")["msg"]:
                sa.core.estop = True
        s = self.go(during=estop)
        self.assertEqual(s["status"], FAIL)
        self.assertNothingToSave(s)
        self.assertLess(self.way, 60.0)
        self.sa.stop()

        def cancel(sa, st):
            if "of 360 deg" in st.step("rear_cal")["msg"]:
                st.cancel()
        s = self.go(during=cancel)
        self.assertEqual(s["status"], SKIPPED)
        self.assertNothingToSave(s)

    def test_not_without_leave_to_turn_nor_with_an_unmeasured_front_camera(self):
        s = self.go(turn=False)
        self.assertEqual(s["status"], SKIPPED)
        self.assertLess(self.way, 1.0)
        self.assertNothingToSave(s)
        self.sa.stop()
        s = self.go(prepare=lambda sa: setattr(sa.io, "health_links", True) or sa.app.cfg.update(profile="hardware"))
        self.assertEqual(s["status"], FAIL)
        self.assertIn("front camera", s["msg"])
        self.assertLess(self.way, 1.0)
        self.assertNothingToSave(s)

    def test_turning_allowed_at_one_spot_is_kept(self):
        s = self.go(true_mount(0.0), prepare=lambda sa: sa.app.cfg["search"].update(spin_cap_deg=300.0))
        self.assertEqual(s["status"], FAIL)
        self.assertIn("allowed at one spot", s["msg"])
        self.assertLess(self.way, 300.0)
        self.assertNothingToSave(s)


def made_up(rng, dists, true, angles=(0, 20, 162, 180, 198, 340, 360), sigma=rear_cal.SIGMA):
    """Views with every error the solver allows for, drawn at random: front mount, gyro, turning point, slip, ground, tag size, lens rotation."""
    g = lambda k: rng.normal(0, sigma[k])                                    # noqa: E731
    f = dict(FRONT, x_m=FRONT["x_m"] + g("front_xy"), y_m=FRONT["y_m"] + g("front_xy"), z_m=FRONT["z_m"] + g("front_z"),
             pitch_deg=FRONT["pitch_deg"] + g("front_pitch"), yaw_deg=g("front_yaw"))
    fr, kf, size, gyro, c, roll, lean = g("front_roll"), 1 + g("front_f"), 0.4 * (1 + g("tag")), 1 + g("gyro"), (g("centre_x"), g("centre_y")), rng.normal(0, 1), rng.normal(0, 1)
    out = []
    for k, d in enumerate(dists):
        C = rear_cal.tag_corners(dict(x=d, y=rng.normal(0, 0.05), z=0.45, normal_yaw=math.pi + rng.normal(0, 0.15), tilt_deg=lean, size_m=size))
        for a in angles:
            th = math.radians(a)
            cs, sn = math.cos(th), math.sin(th)
            o = np.array([c[0] - cs * c[0] + sn * c[1] + g("slip_xy"), c[1] - sn * c[0] - cs * c[1] + g("slip_xy"), 0.0])
            P = (C - o) @ rear_cal._rot(th + math.radians(g("slip_yaw")), math.radians(g("ground")), math.radians(g("ground")))
            if 90 < a < 270:
                uv = rear_cal._look(P, *(true[q] for q in ("x_m", "y_m", "z_m", "yaw_deg", "pitch_deg")), roll) * math.tan(SET["hfov_rad"] / 2) / math.tan(true["hfov_rad"] / 2)
            else:
                uv = rear_cal._look(P, *(f[q] for q in ("x_m", "y_m", "z_m", "yaw_deg", "pitch_deg")), fr) * kf
            out.append(dict(station=k, cam="rear" if 90 < a < 270 else "front", pose=(0.0, 0.0, th / gyro), turned=th / gyro, uv=uv + rng.normal(0, 0.2, (4, 2)) / 560.0, f=560.0))
    return out


class SolverTests(unittest.TestCase):
    def test_the_stated_uncertainty_is_honest(self):
        """20 rovers with other errors each: at least 90 % of the true values lie inside the stated range (95 % expected), and the ranges are useful."""
        inside, pm = [], []
        for i in range(20):
            rng = np.random.default_rng(i)
            t = true_mount(0.1 * (-1) ** i)
            r = rear_cal.solve(made_up(rng, (3.2, 2.3, 1.4), t), FRONT, SET, 0.4, SET["hfov_rad"])
            self.assertEqual(r["open"], [])
            inside.append([abs(r["value"][k] - t[k]) <= r["unc"][k] for k in KEYS])
            pm.append([r["unc"][k] for k in KEYS])
        self.assertGreaterEqual(np.mean(inside), 0.90)
        self.assertTrue(np.all(np.median(pm, axis=0) < [0.06, 0.05, 0.04, 0.6, 1.0, 0.02]), np.median(pm, axis=0))

    def test_what_cannot_be_separated_is_asked_from_the_tape(self):
        t = true_mount(-0.10)
        v = made_up(np.random.default_rng(1), (2.3,), t)
        r = rear_cal.solve(v, FRONT, SET, 0.4, SET["hfov_rad"])
        self.assertIn("z_m", r["open"])
        self.assertEqual(r["mixed"]["z_m"], "pitch_deg")
        asked = []
        r = rear_cal.solve(v, FRONT, SET, 0.4, SET["hfov_rad"], tape=lambda k: asked.append(k) or (t[k], 0.01))
        self.assertIn("z_m", asked)
        self.assertEqual(sorted(r["taped"]), sorted(asked))
        for k in KEYS:
            self.assertLessEqual(abs(r["value"][k] - t[k]), 1.5 * r["unc"][k], k)
        self.assertNotIn("pitch_deg", r["open"])
        r = rear_cal.solve(v, FRONT, SET, 0.4, SET["hfov_rad"], tape=lambda k: None)       # no tape at hand: said, not invented
        self.assertIn("z_m", r["open"])
        self.assertEqual(r["taped"], [])

    def test_a_rover_that_slid_in_the_lap_does_not_fit(self):
        t = true_mount(0.0)
        v = made_up(np.random.default_rng(2), (3.2, 2.3, 1.4), t)
        good = rear_cal.solve(v, FRONT, SET, 0.4, SET["hfov_rad"])
        self.assertLess(good["chi"], 1.5)
        v[10]["pose"] = (0.3, -0.3, v[10]["pose"][2])                            # as good as a slide of 40 cm that nobody measured
        self.assertGreater(rear_cal.solve(v, FRONT, SET, 0.4, SET["hfov_rad"])["chi"], 2.0)

    def test_a_wrong_tag_size_hardly_moves_the_result(self):
        """Both cameras look at the same tag: 10 % on its size moves the lens a few centimetres, not the angles or the field of view."""
        t = true_mount(0.0)
        v = made_up(np.random.default_rng(2), (3.2, 2.3, 1.4), t)
        a, b = (rear_cal.solve(v, FRONT, SET, q, SET["hfov_rad"])["value"] for q in (0.4, 0.44))
        self.assertTrue(all(abs(a[k] - b[k]) < 0.08 for k in rear_cal.LENGTHS), (a, b))
        self.assertLess(abs(a["yaw_deg"] - b["yaw_deg"]) + abs(a["pitch_deg"] - b["pitch_deg"]), 0.5)
        self.assertLess(abs(a["hfov_rad"] / b["hfov_rad"] - 1), 0.01)

    def test_corner_order_of_the_detector_does_not_matter(self):
        c = np.array([[10.0, 12.0], [50.0, 9.0], [52.0, 55.0], [11.0, 50.0]])
        for q in (c, c[::-1], np.roll(c, 1, axis=0), np.roll(c[::-1], 2, axis=0)):
            np.testing.assert_allclose(rear_cal.upright(q), c)


class WholeTagTests(unittest.TestCase):
    def test_a_tag_whose_white_border_is_cut_at_the_side_is_not_measured(self):
        """2026-12-26: the detector put the lower left corner about 20 px off here, and the whole measurement failed."""
        whole = lambda c: SelfTest._whole(np.array(c) + [320.0, 240.0], 640, 480)             # noqa: E731
        self.assertFalse(whole([[-311.3, -221.3], [-185.5, -220.2], [-172.1, -94.5], [-308.0, -85.1]]))
        self.assertTrue(whole([[-299.9, -216.2], [-197.5, -215.5], [-187.1, -122.6], [-282.9, -117.6]]))


class AfterwardsTests(unittest.TestCase):
    def test_a_measured_camera_that_was_knocked_gives_a_warning_and_stays_in_use(self):
        o, m = types.SimpleNamespace(bearing=math.pi, range_m=2.0), dict(x=0.0, y=0.0)
        t = RearTrust(True)
        self.assertFalse(any(t.check(o, m, (2.0, 0.0, 0.0), True) for _ in range(40)))
        self.assertEqual(sum(t.check(o, m, (2.0, 0.0, math.radians(8)), True) for _ in range(60)), 1)
        self.assertIn("do NOT agree", t.text)
        self.assertTrue(t.ok)
        self.assertEqual(sum(t.check(o, m, (2.0, 0.0, 0.0), True) for _ in range(40)), 1)
        self.assertEqual(t.text, "")

    def test_numbers_of_the_old_mount_do_not_count_after_saving(self):
        d = dict(mount=[SET[k] for k in ("x_m", "y_m", "z_m", "pitch_deg", "yaw_deg", "hfov_rad")])
        self.assertTrue(same_mount(d, SET))
        self.assertFalse(same_mount(d, dict(SET, yaw_deg=184.0)))
        self.assertTrue(same_mount({}, SET))


if __name__ == "__main__":
    unittest.main()

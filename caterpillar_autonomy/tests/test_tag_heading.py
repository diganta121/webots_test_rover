"""Heading and position from the tags together (autonomy/tag_heading.py): a wrong heading must not confirm itself, and the filter must say how unsure it is.
python -m unittest tests.test_tag_heading -v"""
import math
import os
import sys
import types
import unittest
from types import SimpleNamespace

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
import tests  # noqa: F401,E402
from tests import IsolatedTest  # noqa: E402
from tests.tag_heading_sim import legs, make_core, run, sight, stand  # noqa: E402

D8 = (0.0, 0.0, math.radians(8.0))
FAR = (5.3, 2.6, math.pi - 0.35)                      # 5.4 m from the tag corner, looking at it
NO_GUARD = {"ekf": {"tag_guard": {"enabled": False}}}      # on in the webots profile since 2026-12-28
OLD = {"ekf": {"tag_heading": {"enabled": False}, **NO_GUARD["ekf"]}}


def honest(o):
    return float(np.mean(o[:, 1] > 3.0 * o[:, 3] + 0.05))


class WrongHeadingTests(IsolatedTest):
    def test_the_fault_a_wrong_heading_confirmed_itself(self):
        """The code before 2026-12-25, kept behind the switch: 1.3 m off, sure to 0.05 m, with a tag in view all the time."""
        o = run(make_core(**OLD), *stand(200, *FAR), seed=1, start_err=D8, drift_deg_min=1.4, only=(0,))
        self.assertGreater(o[-1, 1], 1.0)
        self.assertLess(o[-1, 3], 0.15)
        self.assertGreater(abs(o[-1, 2]), 10.0)

    def test_one_far_tag_and_a_known_place_correct_the_heading(self):
        for seed in (1, 2, 3):
            o = run(make_core(), *stand(200, *FAR), seed=seed, start_err=D8, drift_deg_min=1.4, only=(0,))
            self.assertLess(o[200:, 1].max(), 0.3)
            self.assertLess(abs(o[200:, 2]).max(), 2.5)

    def test_one_far_tag_and_an_unknown_place_leave_it_open_and_say_so(self):
        """Place and heading both wrong, turned round the tag: one tag cannot tell. The claimed error must cover it."""
        m = make_core().cfg["markers"][0]
        a = math.radians(12.0)
        dx, dy = FAR[0] - m["x"], FAR[1] - m["y"]
        off = (math.cos(a) * dx - math.sin(a) * dy - dx, math.sin(a) * dx + math.cos(a) * dy - dy, a)
        o = run(make_core(), *stand(60, *FAR), seed=1, start_err=off, start_sigma=(0.8, 0.2), only=(0,))
        self.assertEqual(honest(o), 0.0)
        self.assertGreater(o[-1, 3], 0.2)

    def test_two_tags_fix_heading_and_place_from_far(self):
        for only in ((0, 1), (1, 2), (0, 1, 2)):
            o = run(make_core(), *stand(60, *FAR), seed=2, start_err=(0.5, -0.5, math.radians(12)), start_sigma=(0.8, 0.2), only=only)
            self.assertLess(abs(o[400:, 2]).max(), 4.0, only)
            self.assertLess(o[400:, 1].max(), 0.4, only)

    def test_tags_beyond_six_metres_pull_a_wrong_heading_back(self):
        """Webots medium, 2026-12-25: wedged at (6.13, 1.83), heading 9 deg off, three tags in view at 5.5, 6.3 and 6.6 m for 250 s, but only the one nearer
        than ekf.tag_max_range_m (6 m) was used: 0.7 m off to the end."""
        for seed in (1, 2, 3):
            o = run(make_core(), *stand(120, 6.13, 1.83, math.radians(163)), seed=seed, start_err=(-0.45, -0.42, math.radians(-9)), start_sigma=(0.45, 0.06), rmax=8.0)
            self.assertLess(np.median(o[1200:, 1]), 0.3, seed)
            self.assertLess(abs(np.median(o[1200:, 2])), 3.0, seed)

    def test_the_rear_camera_reaches_as_far_as_the_front_camera(self):
        """_rear dropped everything beyond ekf.tag_max_range_m (6 m) before the filter, whose own limit is tag_heading.max_range_m (8 m)."""
        core = make_core(camera_rear={"enabled": True, "verified": True})
        x, y, yaw = 6.8, 2.6, -0.3                                                # driving away from the tag corner
        run(core, *stand(1, x, y, yaw), seed=1, only=())
        t = core.t_prev
        for i in (0, 1):
            m, n = core.cfg["markers"][i], core.ekf.accepted
            dx, dy = m["x"] - x, m["y"] - y
            r, b = math.hypot(dx, dy), math.atan2(dy, dx) - yaw
            self.assertGreater(r, 6.0)
            t += 0.05
            o = dict(id=i, p_robot=(r * math.cos(b), r * math.sin(b)), normal_heading=m["normal_yaw"] - yaw, range_m=r, bearing=b, quality=60.0, err=0.2, view_angle=0.3, size_px=30.0)
            core.imu.update(core.imu.raw, True, t)
            core._rear(types.SimpleNamespace(aux={"rear_tags": dict(t=t, obs=[o])}))
            self.assertEqual(core.ekf.accepted - n, 1, i)
        self.assertEqual([o.id for o in core.rear_obs], [1])
        core._rear(types.SimpleNamespace(aux={"rear_tags": dict(t=t + 0.05, obs=[])}))
        self.assertEqual(core.rear_obs, [])                                       # a picture without a tag: the log must not go on showing the last one

    def test_the_claimed_heading_error_covers_a_constant_angle_error_of_the_camera(self):
        """Baseline 983a025: at the last tag before the dig point the heading was 1.9 deg off (rms of 80 drives) and called 1.0 - 1.3 deg good."""
        core = make_core()
        o = run(core, *stand(60, *FAR), seed=1, bear_bias=math.radians(2.5), rmax=7.0)
        off, said = abs(o[-1, 2]), math.degrees(math.sqrt(core.ekf.P[2, 2]))
        self.assertGreater(off, 1.5)
        self.assertLess(off, 2.0 * said, said)

    def test_a_shuttle_run_stays_honest_with_the_measured_drift(self):
        t = legs([(1.0, 3.0), (7.5, 2.8), (1.2, 2.2)] * 2, pause=15.0)
        new, old = [], []
        for seed in (1, 2, 3):
            new.append(run(make_core(), *t, seed=seed, drift_deg_min=-2.27))
            old.append(run(make_core(**OLD), *t, seed=seed, drift_deg_min=-2.27))
        n, o = np.concatenate(new), np.concatenate(old)
        self.assertLess(np.percentile(n[:, 1], 95), np.percentile(o[:, 1], 95))
        self.assertLess(np.percentile(abs(n[:, 2]), 95), np.percentile(abs(o[:, 2]), 95))
        self.assertLess(honest(n), 0.01)
        self.assertGreater(honest(o), 0.05)


class MisreadTests(IsolatedTest):
    def test_single_wrong_angles_move_nothing(self):
        """18 cm tag, a picture whose angle is 30 deg off, near and far: the pose stays."""
        for x, y, a in ((1.2, 3.4, math.pi), FAR):
            quiet = run(make_core(), *stand(30, x, y, a), seed=3)
            o = run(make_core(), *stand(30, x, y, a), seed=3, misread_at=(10.0, 14.0, 20.0))
            self.assertLess(o[:, 1].max(), quiet[:, 1].max() + 0.05)
            self.assertLess(abs(o[:, 2]).max(), 3.5)

    def test_one_look_after_a_long_leg_does_not_turn_the_heading(self):
        """Real sighting, Webots 2026-12-25: 90 s without a tag, then one picture 3.8 deg off (the rover was turning) moved a right heading by 6 deg."""
        core = make_core()
        run(core, *stand(90, 4.0, 2.5, 0.0), seed=1)                              # no tag in view
        core.ekf.x[:], core.ekf.P[:2, :2] = FAR, np.eye(2) * 0.15 ** 2
        obs = sight(core, (FAR[0], FAR[1], FAR[2] - math.radians(3.8)), np.random.default_rng(0), 90.0, only=(1,), noise=0.0)
        r = core.tagh.update(core.ekf, [(o, core.cfg["markers"][1], 0.18) for o in obs], 90.0)
        self.assertTrue(r["used"])
        self.assertLess(abs(math.degrees(r["yaw"])), 2.5)

    def test_one_picture_that_does_not_fit_is_refused_but_a_row_of_them_opens_the_filter(self):
        core = make_core()
        run(core, *stand(10, *FAR), seed=1)
        m, rng = core.cfg["markers"], np.random.default_rng(0)
        elsewhere = (FAR[0] - 1.2, FAR[1] + 0.8, FAR[2] + math.radians(20))       # where the rover really is now (carried)
        before, x0, t0 = core.ekf.pos_std, core.ekf.x.copy(), 10.0
        obs = sight(core, elsewhere, rng, t0)
        core._joint_tags([(o, m[o.id]) for o in obs], t0)
        np.testing.assert_allclose(core.ekf.x, x0)                                # one: a misread
        self.assertAlmostEqual(core.ekf.pos_std, before, places=6)
        for k in range(1, 8):
            core._joint_tags([(o, m[o.id]) for o in sight(core, elsewhere, rng, t0 + k * 0.12)], t0 + k * 0.12)
        self.assertGreater(core.tagh.opened, 0)
        peak = core.ekf.pos_std
        self.assertTrue(peak > 0.3 or np.hypot(*(core.ekf.x[:2] - elsewhere[:2])) < 0.4)
        for k in range(8, 60):
            core._joint_tags([(o, m[o.id]) for o in sight(core, elsewhere, rng, t0 + k * 0.12)], t0 + k * 0.12)
        self.assertLess(np.hypot(*(core.ekf.x[:2] - elsewhere[:2])), 0.35)

    def test_one_wrong_tag_among_three_costs_only_itself(self):
        core = make_core()
        run(core, *stand(10, *FAR), seed=1)
        obs = sight(core, FAR, np.random.default_rng(0), 10.0, noise=0.0)
        self.assertEqual(len(obs), 3)
        b = math.radians(25)
        x, y = obs[1].p_robot
        obs[1].p_robot = (math.cos(b) * x - math.sin(b) * y, math.sin(b) * x + math.cos(b) * y)
        r = core.tagh.update(core.ekf, [(o, core.cfg["markers"][o.id], 0.18) for o in obs], 10.1)
        self.assertTrue(r["used"])
        self.assertLess(np.hypot(core.ekf.x[0] - FAR[0], core.ekf.x[1] - FAR[1]), 0.2)

    def test_a_tag_that_stays_wrong_does_not_throw_the_rover(self):
        """2026-12-28: with ekf.tag_guard on, a tag 25 deg off in every picture moved the rover 1.1 - 1.4 m although the two others were right."""
        for guard in (True, False):
            for bad in (0, 1, 2):
                core = make_core(ekf={"tag_guard": {"enabled": guard}})
                run(core, *stand(10, *FAR), seed=1)
                rng, b = np.random.default_rng(0), math.radians(25)
                for k in range(60):
                    t = 10.0 + k * 0.12
                    obs = sight(core, FAR, rng, t)
                    for o in obs:
                        if o.id == bad:
                            x, y = o.p_robot
                            o.p_robot = (math.cos(b) * x - math.sin(b) * y, math.sin(b) * x + math.cos(b) * y)
                    core.tagh.update(core.ekf, [(o, core.cfg["markers"][o.id], 0.18) for o in obs], t)
                    self.assertLess(np.hypot(core.ekf.x[0] - FAR[0], core.ekf.x[1] - FAR[1]), 0.2, (guard, bad, k))


class DriftTests(IsolatedTest):
    def test_drift_is_learned_at_stops_and_taken_out(self):
        for d in (-2.27, 4.1):
            core = make_core()
            run(core, *stand(60, 4.0, 2.5, 0.0), seed=1, drift_deg_min=d)         # no tag in view
            self.assertAlmostEqual(math.degrees(core.imu.drift_rate) * 60.0, d, delta=0.8)

    def test_drift_is_learned_from_tags_when_the_rover_never_stands(self):
        """Webots medium 2, 2026-12-25: -2.07 deg/min, no stop longer than 5.1 s before 366 s, the last tags at 174 s: heading > 10 deg off for 247 s."""
        t = legs([(1.0, 3.0), (4.5, 2.8), (1.2, 2.2)] * 3 + [(7.5, 2.0)] + [(7.5, 3.5), (7.5, 2.0)] * 10)
        end, rates = {True: [], False: []}, []
        for on in (True, False):
            for seed in (1, 2, 3):
                core = make_core(ekf={"tag_heading": {"drift_from_tags": on}})
                o = run(core, *t, seed=seed, drift_deg_min=-2.07)
                end[on].append(abs(o[-200:, 2]).mean())
                rates += [math.degrees(core.imu.drift_rate) * 60.0] if on else []
        self.assertLess(np.mean(end[True]), 0.7 * np.mean(end[False]), (end, rates))
        self.assertLess(np.mean(rates), -0.6, rates)                             # about 40 % of it: three tag visits, the prior says 1.5

    def test_tags_teach_no_drift_that_is_not_there(self):
        t = legs([(1.0, 3.0), (4.5, 2.8), (1.2, 2.2)] * 5)
        for seed in (1, 2, 3):
            core = make_core()
            run(core, *t, seed=seed, drift_deg_min=0.0)
            self.assertLess(abs(math.degrees(core.imu.drift_rate)) * 60.0, 0.8, seed)

    def wedged(self, creep_deg_min=0.0, picture=True, secs=150.0, **over):
        """The wheels turn, the rover hangs on a stone; the gyro drifts -2.07 deg/min, the body itself turns by creep. The picture sees the creep (vo.GroundVO._standing)."""
        core, t = make_core(**over), np.arange(0.0, secs, 0.05)
        core.vo = SimpleNamespace(prev_t=None, last={})
        for k in range(len(t)):
            if k % 3 == 0:
                q = dict(t0=0.0, t=t[k], need_m=0.05, turn=math.radians(creep_deg_min) * t[k] / 60.0)
                core.vo.prev_t, core.vo.last = t[k], dict(still=q if picture else None)
            core.imu.update(math.radians(creep_deg_min - 2.07) * t[k] / 60.0, True, t[k])
            core._heading_still(t[k], 0.05, False)
        return math.degrees(core.imu.drift_rate) * 60.0

    def test_drift_is_learned_while_wedged_with_turning_wheels(self):
        """Webots easy3 layout 2, 2026-12-26: wedged for 300 s, the wheels never stood 5 s, the heading ran 13 deg away."""
        self.assertAlmostEqual(self.wedged(), -2.07, delta=0.3)
        self.assertAlmostEqual(self.wedged(creep_deg_min=3.0), -2.07, delta=0.3)      # the body turns slowly against the stone: not taken for drift
        self.assertEqual(self.wedged(picture=False), 0.0)                              # wheels turn and no picture says it stands: nothing is learned
        self.assertEqual(self.wedged(ekf={"tag_heading": {"still_by_camera": False}}), 0.0)

    def test_being_turned_while_standing_is_no_drift(self):
        core = make_core()
        t = np.arange(0, 20, 0.05)
        a = np.radians(np.clip((t - 8.0) * 10.0, 0.0, 30.0))                      # somebody turns the rover by 30 deg
        for k in range(len(t)):
            core.imu.update(a[k], True, t[k])
            core._heading_still(t[k], 0.05, True)
        self.assertLess(abs(math.degrees(core.imu.drift_rate)) * 60.0, 0.5)


if __name__ == "__main__":
    unittest.main()

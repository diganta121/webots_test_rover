"""Tags correct the pose but never throw it away, and the four test-bot tags as two rigid pairs (owner 2026-12-28: one far tag moved the position 2.59 m).
Errors that grow towards the picture edge come from autonomy/sim/tag_errors.py. Simulator only, UNVERIFIED on the rover.
python -m unittest tests.test_tag_pairs"""
import math
import os
import shutil
import tempfile
import unittest
from unittest import mock

import numpy as np
import yaml

from tests import IsolatedTest
from autonomy.config import ROOT, load_config
from autonomy.core import AutonomyCore
from autonomy.mathutil import wrap
from autonomy.sim.tag_errors import bend, bend_obs
from autonomy.start_fix import StartFix
from autonomy.types import TagObs

TRUTH = (2.6, 0.6, math.pi)          # the test-bot course (internal frame, flip_v): 2.6 m in front of tags 0 and 1, facing them


def config(extra=None):
    ov = {"world": {"flip_v": True}, "log": {"enabled": False}, "memory": {"autosave": False}, "dashboard": {"enabled": False}}
    for k, v in (extra or {}).items():
        ov[k] = {**ov.get(k, {}), **v}
    with mock.patch.dict(os.environ, {"CATERPILLAR_BOT": "testbot"}):
        return load_config(profile="hardware", overrides=ov)


def sight(cfg, pose, tid, t, range_err=0.0, angle_err=0.0):
    """What a true lens reports of tag tid from pose."""
    m = cfg["markers"][tid]
    dx, dy = m["x"] - pose[0], m["y"] - pose[1]
    r, b = math.hypot(dx, dy), wrap(math.atan2(dy, dx) - pose[2])
    nh = wrap(m["normal_yaw"] - pose[2] + angle_err)
    r *= 1.0 + range_err
    return TagObs(id=tid, t=t, p_robot=(r * math.cos(b), r * math.sin(b)), normal_heading=nh, range_m=r, bearing=b, quality=60.0, err=0.2,
                  view_angle=abs(wrap(m["normal_yaw"] - math.atan2(-dy, -dx))))


def seen(core, pose, ids, t, bent=(0.0, 0.0), **kw):
    return [bend_obs(sight(core.cfg, pose, i, t, **kw), core.cam, *bent) for i in ids]


class Rig:
    """The real tag code of the core without pictures. mission: the path of a zone mission (position and heading together, tag_heading.py),
    else the idle path (one update per tag)."""

    def __init__(self, mission, believed=TRUTH, sigma=(0.05, 0.03), truth=TRUTH):
        self.core = c = AutonomyCore(config())
        self.truth, self.mission, self.t = truth, mission, 100.0
        if mission:
            m = c.mission
            m.running, m.idx, m.plan = True, 0, [dict(kind="goto_waypoint", target="w:z_dig_0", cycle=0, phase="dig")]
        c.start_fix, c.pose_found = None, True
        c.ekf.init_pose(*believed, *sigma, self.t)
        c.imu.update(truth[2], True, self.t)                                    # the bot has an IMU: true turns, zeroed to the believed heading
        c.imu.zero_world(believed[2], 1.0, self.t)

    def picture(self, obs, dt=0.1):
        c = self.core
        self.t += dt
        c.t_prev = self.t
        c.imu.update(self.truth[2], True, self.t)
        c._filter_step(self.t, dt, 0.0, 0.0, 1.0, 0.0)
        c._use_tags(obs, obs, (0.0, 0.0, 0.0), self.t)

    def off(self):
        e = self.core.ekf.x
        return math.hypot(e[0] - self.truth[0], e[1] - self.truth[1])

    def yaw_off(self):
        return abs(math.degrees(wrap(float(self.core.ekf.x[2]) - self.truth[2])))


class NeverThrownTests(IsolatedTest):
    def noisy_far_tag(self, mission):
        """One tag 2.6 m away, near the picture edge of a bent lens (distance 27 % too long), its face angle wild: 20 s of it."""
        rig, rng = Rig(mission), np.random.default_rng(1)
        rig.truth = pose = (TRUTH[0], TRUTH[1], math.pi - math.radians(33))       # turned: tag 0 stands near the edge of the picture
        rig.core.ekf.init_pose(*pose, 0.05, 0.03, rig.t)
        rig.core.imu.offset = None
        rig.core.imu.update(pose[2], True, rig.t)
        rig.core.imu.zero_world(pose[2], 1.0, rig.t)
        worst = worst_yaw = 0.0
        for k in range(200):
            o = seen(rig.core, pose, (0,), rig.t, bent=(0.45, 0.03), range_err=float(rng.normal(0, 0.03)), angle_err=float(rng.normal(0, 0.4)))
            rig.picture(o)
            worst, worst_yaw = max(worst, rig.off()), max(worst_yaw, rig.yaw_off())
        return worst, worst_yaw

    def test_a_noisy_far_tag_at_the_edge_does_not_throw_the_pose_idle(self):
        worst, yaw = self.noisy_far_tag(False)
        self.assertLessEqual(worst, 0.5, "one far tag moved the position")
        self.assertLess(yaw, 8.0)

    def test_a_noisy_far_tag_at_the_edge_does_not_throw_the_pose_on_a_mission(self):
        worst, yaw = self.noisy_far_tag(True)
        self.assertLessEqual(worst, 0.5, "one far tag moved the position")
        self.assertLess(yaw, 8.0)

    def test_one_far_tag_cannot_jump_even_when_the_filter_is_unsure(self):
        for mission in (False, True):
            rig = Rig(mission, sigma=(0.8, 0.05))                              # after a long leg without tags: std 1.1 m
            for _ in range(60):
                rig.picture(seen(rig.core, TRUTH, (0,), rig.t, range_err=1.0))     # "2.6 m farther back than you think"
                self.assertLessEqual(rig.off(), 0.05, f"mission {mission}")

    def test_one_far_tag_moves_by_capped_steps_and_no_more_than_the_cap(self):
        for mission in (False, True):
            rig = Rig(mission, sigma=(0.6, 0.05))
            last = rig.core.ekf.x[:2].copy()
            for _ in range(60):
                rig.picture(seen(rig.core, TRUTH, (0,), rig.t, range_err=0.15))    # 0.4 m: inside jump_m, so it is followed, slowly
                self.assertLessEqual(float(np.hypot(*(rig.core.ekf.x[:2] - last))), 0.101, f"mission {mission}")
                last = rig.core.ekf.x[:2].copy()
            self.assertLessEqual(rig.off(), 0.51, f"mission {mission}")
            self.assertGreater(rig.off(), 0.1, f"mission {mission}: a small correction is still made")

    def test_two_tags_bent_at_the_edges_while_turning(self):
        for mission in (False, True):
            worst = worst_yaw = 0.0
            for deg in (-30, -20, 0, 20, 30):
                pose = (TRUTH[0], TRUTH[1], math.pi + math.radians(deg))
                rig = Rig(mission, believed=pose, truth=pose)
                for _ in range(60):
                    rig.picture(seen(rig.core, pose, (0, 1), rig.t, bent=(0.45, 0.03)))
                    worst, worst_yaw = max(worst, rig.off()), max(worst_yaw, rig.yaw_off())
            self.assertLessEqual(worst, 0.5, f"mission {mission}")
            self.assertLess(worst_yaw, 6.0, f"mission {mission}")

    def test_a_wrong_start_pose_is_recovered_with_two_tags(self):
        for mission in (False, True):
            rig = Rig(mission, believed=(0.9, 2.3, math.pi - 0.1), sigma=(0.15, 0.1))     # 2.3 m off and sure of it
            for _ in range(40):
                rig.picture(seen(rig.core, TRUTH, (0, 1), rig.t))
            self.assertLess(rig.off(), 0.15, f"mission {mission}")
            self.assertLess(rig.yaw_off(), 4.0, f"mission {mission}")

    def test_a_wrong_heading_is_recovered_with_two_tags(self):
        for mission in (False, True):
            rig = Rig(mission, believed=(TRUTH[0], TRUTH[1], math.pi - 0.7), sigma=(0.15, 0.1))
            for _ in range(60):
                rig.picture(seen(rig.core, TRUTH, (0, 1), rig.t))
            self.assertLess(rig.off(), 0.15, f"mission {mission}")
            self.assertLess(rig.yaw_off(), 5.0, f"mission {mission}")

    def test_a_carried_bot_is_recovered_by_one_near_tag_seen_again_and_again(self):
        near = (1.2, 0.45, math.pi)                                            # 1.15 m from tag 0
        for mission in (False, True):
            rig = Rig(mission, believed=(2.3, 0.7, math.pi), sigma=(0.15, 0.05), truth=near)
            rig.picture(seen(rig.core, near, (0,), rig.t))
            self.assertGreater(rig.off(), 0.9, f"mission {mission}: one picture is not enough")
            for _ in range(20):
                rig.picture(seen(rig.core, near, (0,), rig.t))
            self.assertLess(rig.off(), 0.15, f"mission {mission}")

    def test_without_an_imu_the_single_updates_are_guarded_too(self):
        rig = Rig(False, sigma=(0.8, 0.05))
        rig.core.f["imu"] = False                                              # no IMU: one update per tag (core._guarded_fix)
        for _ in range(60):
            rig.picture(seen(rig.core, TRUTH, (0,), rig.t, range_err=1.0))
        self.assertLessEqual(rig.off(), 0.05)
        rig = Rig(False, believed=(0.9, 2.3, math.pi - 0.1), sigma=(0.15, 0.1))
        rig.core.f["imu"] = False
        for _ in range(40):
            rig.picture(seen(rig.core, TRUTH, (0, 1), rig.t))
        self.assertLess(rig.off(), 0.15)
        self.assertLess(rig.yaw_off(), 4.0)

    def test_every_pose_filter_holds_a_far_tag_and_takes_two(self):
        from autonomy.ekf import PoseEKF
        from autonomy.filters import FilterBank, PosePF
        from autonomy.ukf import PoseUKF
        cfg = config({"ekf": {"mode": "shadow", "bank": ["ekf", "pf"]}})
        for f in (PoseEKF(cfg), PoseUKF(cfg), PosePF(cfg, seed=2), FilterBank(cfg)):
            name = f.kind
            f.init_pose(1.0, 1.0, 0.0, 0.1, 0.05)
            for k in range(30):
                f.predict(0.0, 0.0, 1.0, 0.1)
                self.assertFalse(f.update_tag((3.0, 1.0, 0.0), 2.6, 0.1 * k), name)
            self.assertLess(math.hypot(f.x[0] - 1.0, f.x[1] - 1.0), 0.05, name)
            for k in range(30):
                f.update_tag((3.0, 1.0, 0.0), 2.6, 3.0 + 0.1 * k, n_tags=2)
            self.assertLess(math.hypot(f.x[0] - 3.0, f.x[1] - 1.0), 0.1, name)

    def test_the_guard_is_on_for_the_test_bot_the_rover_and_webots(self):
        self.assertTrue(config()["ekf"]["tag_guard"]["enabled"])
        self.assertTrue(load_config(profile="hardware")["ekf"]["tag_guard"]["enabled"])
        self.assertTrue(load_config(profile="webots")["ekf"]["tag_guard"]["enabled"])        # owner 2026-12-28: carried over to the simulator
        self.assertEqual(load_config(profile="hardware")["ekf"]["tag_pairs"], [])


class NoiseTests(IsolatedTest):
    def test_noise_grows_towards_the_edge_and_with_the_view_angle(self):
        from autonomy.tag_guard import guard_cfg, noise_factor
        from autonomy.vision import CameraModel
        c = guard_cfg(config())
        cam = CameraModel.from_fov(640, 480, 1.6)
        o = TagObs(id=0, t=0.0, p_robot=(2.0, 0.0), normal_heading=math.pi, range_m=2.0, bearing=0.0, quality=1.0, err=0.0, center_px=(320.0, 240.0))
        import dataclasses
        k = [noise_factor(dataclasses.replace(o, center_px=(u, 240.0)), cam, c) for u in (320.0, 420.0, 520.0, 630.0)]
        self.assertAlmostEqual(k[0], 1.0, places=2)
        self.assertEqual(k, sorted(k))
        self.assertGreater(k[-1], 2.0)
        self.assertGreater(noise_factor(dataclasses.replace(o, view_angle=math.radians(60)), cam, c), 1.4)
        bent = CameraModel(640, 480, cam.fx, cam.fy, 320.0, 240.0, [-0.3, 0.08, 0.0, 0.0, 0.0])
        edge = dataclasses.replace(o, center_px=(560.0, 240.0))
        self.assertGreater(noise_factor(edge, bent, c), noise_factor(edge, cam, c))            # through normalize(): a barrel pixel lies farther out
        self.assertEqual(noise_factor(edge, bent, c, undistorted=True), noise_factor(edge, cam, c))

    def test_the_simulator_can_bend_the_picture(self):
        from autonomy.vision import CameraModel
        cam = CameraModel.from_fov(160, 120, 1.6)
        img = np.zeros((120, 160), np.uint8)
        img[58:63, 138:143] = 255                                            # a dot right of the centre
        img[58:63, 78:83] = 255
        out = bend(img, cam, 0.2)
        x = lambda im, lo: float(np.nonzero(im[60, lo:])[0].mean()) + lo      # noqa: E731
        self.assertGreater(x(out, 100), x(img, 100) + 3.0)                   # towards the edge: farther out
        self.assertAlmostEqual(x(out[:, :100], 60), x(img[:, :100], 60), delta=0.5)

    def test_tags_close_together_still_give_a_heading_with_a_larger_error(self):
        from autonomy.ekf import pair_yaw
        from autonomy.tag_guard import pair_sigma
        o = lambda i, y: (TagObs(id=i, t=0.0, p_robot=(2.0, y), normal_heading=math.pi, range_m=2.0, bearing=0.0, quality=1.0, err=0.0),   # noqa: E731
                          dict(x=0.0, y=-y, normal_yaw=0.0))
        a, b = o(0, 0.0), o(1, 0.3)
        self.assertIsNone(pair_yaw([a, b], 0.5))
        got = pair_yaw([a, b], 0.15)
        self.assertIsNotNone(got)
        self.assertGreater(pair_sigma(a[0], b[0], 0.3, 0.5), 2.0 * pair_sigma(a[0], b[0], 0.6, 0.5))

    def test_a_pair_goes_before_two_tags_of_two_pairs(self):
        from autonomy.ekf import pair_yaw
        places = {0: (0.0, 0.0), 1: (0.0, 0.7), 2: (0.5, -0.4)}
        seen_ = [(TagObs(id=i, t=0.0, p_robot=(3.0 - x, -y), normal_heading=0.0, range_m=3.0, bearing=0.0, quality=1.0, err=0.0),
                  dict(x=x, y=y, normal_yaw=0.0)) for i, (x, y) in places.items()]
        self.assertEqual(set(pair_yaw(seen_, 0.15)[2]), {1, 2})
        self.assertEqual(set(pair_yaw(seen_, 0.15, rigid=[(0, 1, None)])[2]), {0, 1})


FOUR = {0: dict(x=0.05, y=2.75, normal_yaw=0.0, sigma_m=0.03), 1: dict(x=0.05, y=2.05, normal_yaw=0.0, sigma_m=0.03),
        2: dict(x=0.6, y=3.1, normal_yaw=-math.pi / 2, sigma_m=0.03), 3: dict(x=1.3, y=3.1, normal_yaw=-math.pi / 2, sigma_m=0.03)}


class PairStartTests(IsolatedTest):
    def look(self, real):
        """StartFix of the test bot fed from (1.0, 2.0); real: id -> where the tag really stands (those not listed are not there)."""
        c = config()
        sf = StartFix(FOUR, c)
        pose = (1.0, 2.0, 2.2)
        for n in range(12):
            for i, (x, y) in real.items():
                dx, dy = x - pose[0], y - pose[1]
                p = (math.cos(pose[2]) * dx + math.sin(pose[2]) * dy, -math.sin(pose[2]) * dx + math.cos(pose[2]) * dy)
                sf.add(i, p, FOUR[i]["normal_yaw"] - pose[2], math.hypot(dx, dy), pose, 0.1 * n)
        return sf.solve(pose), pose

    def test_two_pairs_a_few_cm_off_are_tolerated_and_one_pair_is_strict(self):
        real = {i: (m["x"], m["y"]) for i, m in FOUR.items()}
        shifted = {**real, 2: (real[2][0] + 0.08, real[2][1] + 0.03), 3: (real[3][0] + 0.08, real[3][1] + 0.03)}
        r, pose = self.look(shifted)
        self.assertEqual(r["bad"], "")
        self.assertLess(math.hypot(r["x"] - pose[0], r["y"] - pose[1]), 0.1)
        r, _ = self.look({**real, 1: (real[1][0], real[1][1] - 0.08)})               # inside pair 0-1: 5 cm and no more
        self.assertIn("arena file", r["bad"])
        r, _ = self.look({**real, 3: (real[3][0] + 0.08, real[3][1])})               # inside pair 2-3 too
        self.assertIn("arena file", r["bad"])

    def test_it_works_without_tag_3(self):
        real = {i: (m["x"], m["y"]) for i, m in FOUR.items() if i != 3}
        r, pose = self.look(real)
        self.assertEqual((r["bad"], r["tags"]), ("", [0, 1, 2]))
        self.assertLess(math.hypot(r["x"] - pose[0], r["y"] - pose[1]), 0.05)


class PairCalibrationTests(IsolatedTest):
    def setUp(self):
        super().setUp()
        self.dir = tempfile.mkdtemp()
        self.arena = os.path.join(self.dir, "arena.yaml")
        shutil.copy(os.path.join(ROOT, "config", "arena_testbot.yaml"), self.arena)

    def calibrate(self, ids, spacing=(None, None), noise_deg=4.0):
        """'Calibrate tags' fed with sightings of tags that really stand a little differently from the file (layout frame)."""
        from autonomy.tagcal import TagCalibration
        c = config({"world": {"arena_file": self.arena, "flip_v": True},
                    "ekf": {"tag_pairs": [{"ids": [0, 1], "spacing_m": spacing[0]}, {"ids": [2, 3], "spacing_m": spacing[1]}]}})
        real = {0: (0.05, 0.25, 0.0), 1: (0.05, 0.95, 0.0), 2: (0.66, -0.05, 90.0), 3: (1.40, -0.05, 90.0)}
        tc, rng = TagCalibration(c), np.random.default_rng(4)
        tc.start()
        w = c["_world"]
        stand = dict(x=1.1, y=0.8)                                            # layout
        for _ in range(120):
            obs = []
            sx, sy = w.l2i(stand["x"], stand["y"])
            for i in ids:
                x, y, f = real[i]
                xi, yi = w.l2i(x, y)
                dx, dy = xi - sx, yi - sy
                yaw = w.yaw_from_display_heading(w.heading_l2d(f))
                obs.append(TagObs(id=i, t=0.0, p_robot=(-dx + rng.normal(0, 0.005), -dy + rng.normal(0, 0.005)),
                                  normal_heading=wrap(yaw - math.pi + (rng.normal(0, math.radians(noise_deg)) if i == 0 else 0.0) + (math.radians(noise_deg) if i == 0 else 0.0)),
                                  range_m=math.hypot(dx, dy), bearing=0.0, quality=1.0, err=0.0))
            tc.add(obs, True)
        return c, tc.result()

    def test_the_line_of_the_pair_beats_the_reference_tags_own_angle(self):
        _, r = self.calibrate((0, 1, 2, 3))                                   # tag 0's face angle reads 4 deg wrong, every time
        new = {t["id"]: t["new"] for t in r["tags"]}
        for i, want in ((1, (0.05, 0.95)), (2, (0.66, -0.05)), (3, (1.40, -0.05))):
            self.assertLess(math.hypot(new[i]["x"] - want[0], new[i]["y"] - want[1]), 0.03, (i, new[i]))

    def test_entered_spacings_are_held_and_the_miss_is_recorded(self):
        from autonomy.tagcal import write_arena
        from autonomy.world import WorldMap
        c, r = self.calibrate((0, 1, 2, 3), spacing=(0.70, 0.70))             # pair 2-3 measures 0.74
        new = {t["id"]: t["new"] for t in r["tags"]}
        self.assertAlmostEqual(math.hypot(new[1]["x"] - 0.05, new[1]["y"] - 0.25), 0.70, delta=0.002)
        self.assertAlmostEqual(math.hypot(new[3]["x"] - new[2]["x"], new[3]["y"] - new[2]["y"]), 0.70, delta=0.002)
        pair = next(p for p in r["pairs"] if p["ids"] == [2, 3])
        self.assertAlmostEqual(pair["residual_m"], 0.04, delta=0.012)
        self.assertGreater(new[2]["sigma_m"], 0.045)
        self.assertNotIn(3, c["markers"])                                     # a placeholder is not used ...
        write_arena(c, r["tags"])
        m = WorldMap.load(c).markers_internal()
        self.assertIn(3, m)                                                   # ... until it was measured
        self.assertAlmostEqual(m[3]["sigma_m"], new[3]["sigma_m"], places=3)

    def test_without_tag_3_nothing_is_made_up(self):
        from autonomy.tagcal import write_arena
        c, r = self.calibrate((0, 1, 2), spacing=(0.70, 0.70))
        self.assertTrue(r["ok"], r)
        self.assertEqual([t["id"] for t in r["tags"]], [1, 2])
        self.assertEqual([p["ids"] for p in r["pairs"]], [[0, 1]])
        self.assertIn("tag 3 not measured", r["why"])
        write_arena(c, r["tags"])
        with open(self.arena) as f:
            self.assertTrue(yaml.safe_load(f)["markers"][3]["placeholder"])


if __name__ == "__main__":
    unittest.main()

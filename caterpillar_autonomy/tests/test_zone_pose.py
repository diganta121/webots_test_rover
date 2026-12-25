"""Position in a zone mission (tags only in the start zone): walls, distance scale, error ellipse, limits at the excavation point."""
import math
import unittest

import numpy as np

import tests  # noqa: F401
from autonomy.config import load_config
from autonomy.core import AutonomyCore, camera_stall_check
from autonomy.ekf import PoseEKF
from autonomy.pose_error import PoseError
from autonomy.types import SensorFrame
from autonomy.wall_fix import WallFix, find_wall, one_line

W, H = 9.0, 5.0


def ekf_at(x, y, yaw, std=0.05):
    e = PoseEKF(load_config())
    e.x, e.P, e.initialised = np.array([x, y, yaw], float), np.diag([std ** 2, std ** 2, 0.02 ** 2]), True
    return e


def wall_view(x, y, yaw, wall, half=1.2, n=40, noise=0.0, seed=0):
    """Range points on one outer wall as the camera at the TRUE pose sees them (robot frame)."""
    s = np.linspace(-half, half, n)
    pw = {"E": (np.full(n, W), y + s), "W": (np.zeros(n), y + s), "N": (x + s, np.full(n, H)), "S": (x + s, np.zeros(n))}[wall]
    rel = np.stack(pw, 1) - (x, y) + np.random.default_rng(seed).normal(0, noise, (n, 2))
    c, si = math.cos(yaw), math.sin(yaw)
    return np.stack([c * rel[:, 0] + si * rel[:, 1], -si * rel[:, 0] + c * rel[:, 1]], 1)


class WallTests(unittest.TestCase):
    def test_every_wall_gives_place_and_heading(self):
        for wall, x, y, yaw, axis in (("E", 7.0, 2.5, 0.0, 0), ("W", 2.0, 2.5, math.pi, 0), ("N", 4.0, 3.2, math.pi / 2, 1), ("S", 4.0, 1.8, -math.pi / 2, 1)):
            for err in (-0.05, 0.05):
                r = find_wall(wall_view(x, y, yaw, wall, noise=0.01), (x + 0.3, y + 0.3, yaw + err), np.eye(2) * 0.2 ** 2, W, H)
                self.assertIsNotNone(r, wall)
                self.assertEqual(r[0], axis)
                self.assertAlmostEqual(r[1], (x, y)[axis], delta=0.04)
                self.assertAlmostEqual(r[3], -err, delta=0.02, msg=wall)

    def test_a_line_far_from_any_wall_is_not_a_wall(self):
        pts = wall_view(7.0, 2.5, 0.0, "E")
        pts[:, 0] -= 1.0                                                    # a long block 1 m in front of where the wall must be
        self.assertIsNone(find_wall(pts, (7.0, 2.5, 0.0), np.eye(2) * 0.05 ** 2, W, H))

    def test_a_short_or_rocky_piece_is_not_a_wall(self):
        self.assertIsNone(find_wall(wall_view(7.0, 2.5, 0.0, "E", half=0.4), (7.0, 2.5, 0.0), np.eye(2) * 0.1 ** 2, W, H))
        rng = np.random.default_rng(1)
        self.assertIsNone(find_wall(np.stack([rng.uniform(1.4, 2.6, 30), rng.uniform(-1.2, 1.2, 30)], 1), (7.0, 2.5, 0.0), np.eye(2) * 0.1 ** 2, W, H))

    def test_fix_moves_only_its_own_axis_and_keeps_the_other_uncertain(self):
        e, p, wf = ekf_at(6.4, 2.5, 0.0), PoseError(), WallFix(W, H)
        p.moved(5.0, 0.0, "enc")
        p.S[1, 1] = 0.3 ** 2
        for i in range(8):
            wf.update(wall_view(7.0, 2.5, 0.0, "E"), e, p, i * 0.3)
        self.assertAlmostEqual(e.x[0], 7.0, delta=0.06)
        self.assertAlmostEqual(e.x[1], 2.5, delta=0.02)
        self.assertAlmostEqual(p.S[1, 1], 0.09, delta=1e-6)
        self.assertLess(e.P[1, 1], 0.06 ** 2)                               # the unmeasured axis was not opened up


class ScaleTests(unittest.TestCase):
    def drive(self, p, true_scale, d, src="enc"):
        for _ in range(int(d / 0.05)):
            k = p.factor(src)
            p.moved(0.05 / true_scale * k, 0.0, src)

    def test_scale_from_two_tags(self):
        for true in (0.8, 1.0, 1.43):
            p = PoseError()
            p.tag_fix(1.0, 1.0, 0.04)
            self.drive(p, true, 4.0)
            p.tag_fix(5.0, 1.0, 0.04)
            self.assertAlmostEqual(p.factor("enc"), true, delta=0.06 * true)

    def test_scale_survives_moments_of_another_source(self):
        p = PoseError()
        p.tag_fix(1.0, 1.0, 0.04)
        self.drive(p, 1.3, 2.0)
        p.moved(0.01, 0.0, "imu")
        self.drive(p, 1.3, 2.0)
        p.tag_fix(5.01, 1.0, 0.04)
        self.assertAlmostEqual(p.factor("enc"), 1.3, delta=0.08)

    def test_ellipse_grows_and_shrinks(self):
        e, p = ekf_at(1.0, 1.0, 0.0), PoseError()
        a = [p.ellipse(e)]
        for _ in range(3):
            self.drive(p, 1.0, 3.0)
            a.append(p.ellipse(e))
        self.assertEqual(sorted(x["a"] for x in a), [x["a"] for x in a])
        self.assertEqual((a[0]["level"], a[-1]["level"]), ("green", "red"))
        p.tag_fix(10.0, 1.0, 0.04)
        self.assertEqual(p.ellipse(e)["level"], "green")


class VisualOdometryDistanceTests(unittest.TestCase):
    def test_distance_is_counted_once_at_any_camera_rate(self):
        """vo.use_for_odometry with wheel data: 50 Hz control and a 15 Hz camera had counted 2.55 m for 1.50 m."""
        for ctl, cam in ((50, 15), (50, 30), (20, 30), (20, 15)):
            cfg = load_config(profile="hardware", overrides={"vo": {"enabled": True, "use_for_odometry": True}, "yolo": {"enabled": False},
                                                             "features": {"encoders": True, "imu": False, "lidar": False, "camera": True}, "depth": {"enabled": False}})
            core, v, ang, tot, due = AutonomyCore(cfg), 0.15, 0.0, 0.0, 0.0
            for i in range(10 * ctl):
                t = i / ctl
                ang += v / ctl / cfg["robot"]["wheel_radius_m"]
                if t >= due - 1e-9:
                    core.vo.last = dict(ok=True, dx=v / cam, dy=0.0, dth=0.0, speed=v, _fresh=True, reason="")
                    due += 1.0 / cam
                f = SensorFrame(t=t)
                f.wheel_pos = (ang, ang)
                core.v_prev = v
                tot += core._odometry(f, 1.0 / ctl, t)[0]
            self.assertAlmostEqual(tot, 1.5, delta=0.03, msg=(ctl, cam))


    def test_a_late_first_camera_distance_takes_nothing_back(self):
        """2026-12-22 (Webots, the rover's saved settings): the first usable frame after 30 s moved the rover 5.4 m back in one step."""
        cfg = load_config(profile="hardware", overrides={"vo": {"enabled": True, "use_for_odometry": True}, "yolo": {"enabled": False},
                                                         "features": {"encoders": True, "imu": False, "lidar": False, "camera": True}, "depth": {"enabled": False}})
        core, v, ang, tot = AutonomyCore(cfg), 0.15, 0.0, 0.0
        for i in range(600):
            t = i / 20
            ang += v / 20 / cfg["robot"]["wheel_radius_m"]
            if (t >= 10.0 and i % 2 == 0 and t < 15.0) or t >= 25.0:          # ... and a gap in the middle
                core._vo_new = dict(ok=True, dx=v / 10, dy=0.0, dth=0.0, speed=v, _fresh=True, reason="")
            f = SensorFrame(t=t)
            f.wheel_pos = (ang, ang)
            core.v_prev = v
            ds = core._odometry(f, 0.05, t)[0]
            self.assertLess(abs(ds), 0.05)
            tot += ds
        self.assertAlmostEqual(tot, 4.5, delta=0.05)


class BlockedArcTests(unittest.TestCase):
    def test_a_blocked_arc_does_not_swing_a_corner_into_a_rock_but_may_turn_away(self):
        from autonomy.safety import SafetySupervisor
        from autonomy.types import DriveCommand
        cfg = load_config(profile="webots", overrides={"features": {"lidar": False}})
        hl, hw = cfg["robot"]["length_m"] / 2, cfg["robot"]["width_m"] / 2
        rock = np.array([[hl + 0.015, hw - 0.01 + 0.002 * i] for i in range(-6, 7)])        # just ahead of the front left corner
        got = {}
        for w in (0.3, -0.3):
            s = SafetySupervisor(cfg)
            for i in range(20):
                s.set_extra("depth", i * 0.05, rock)
                f = SensorFrame(t=i * 0.05)
                f.link_ok = True
                c = s.filter(i * 0.05, 0.05, DriveCommand(v=0.1, w=w), f)
            self.assertEqual(c.v, 0.0)
            got[w] = c.w
        self.assertEqual(sum(abs(v) < 1e-6 for v in got.values()), 1, got)                  # one way closes the gap, the other opens it


class ReverseIntoKnownRockTests(unittest.TestCase):
    def test_backing_up_along_the_own_path_stops_for_a_remembered_rock(self):
        from autonomy.safety import SafetySupervisor
        from autonomy.types import DriveCommand
        cfg = load_config(profile="webots", overrides={"features": {"lidar": False}})
        hl = cfg["robot"]["length_m"] / 2
        for gap, moves in ((0.03, False), (0.6, True)):
            s = SafetySupervisor(cfg)
            for i in range(20):
                s.set_extra("depth_mem", i * 0.05, np.array([[-hl - gap, 0.02 * j] for j in range(-2, 3)]))
                f = SensorFrame(t=i * 0.05)
                f.link_ok = True
                c = s.filter(i * 0.05, 0.05, DriveCommand(v=-0.1, w=0.0, retrace=True), f)
            self.assertEqual(c.v < -0.01, moves, gap)


class SlopeTests(unittest.TestCase):
    def test_a_gentle_slope_is_ground_and_a_rock_on_it_is_not(self):
        from autonomy.depth import DepthProcessor
        r, a = np.meshgrid(np.arange(0.5, 2.0, 0.02), np.radians(np.arange(-20, 21, 1.0)))
        x, y = (r * np.cos(a)).ravel(), (r * np.sin(a)).ravel()
        h = np.maximum(x - 1.0, 0.0) * math.tan(math.radians(12))                            # flat, then 12 deg uphill
        rock = np.hypot(x - 1.5, y) < 0.1
        h = h + 0.12 * rock
        cand = h > 0.06
        ok = DepthProcessor._gentle(x, y, h, cand, 20.0)
        self.assertGreater(ok[cand & (np.abs(np.degrees(np.arctan2(y, x))) > 8)].mean(), 0.95)
        front = rock & (np.hypot(x, y) < 1.45)
        self.assertFalse(ok[front].any())                                                    # the face of the rock stays an obstacle
        near = np.hypot(x, y) > 1.42                                                         # the ground in front of it is out of the picture
        self.assertFalse(DepthProcessor._gentle(x[near], y[near], h[near], front[near], 20.0).any())


class PlatformEdgeTests(unittest.TestCase):
    @staticmethod
    def core(walls):
        core = AutonomyCore(load_config(profile="hardware", overrides={"mission": {"zones": {"enabled": True}}, "arena_edge": {"walls": walls}, "competition": {"no_walls": False}, "yolo": {"enabled": False}}))
        core.ekf.x[:], core.ekf.P[:], core.ekf.initialised = (4.5, 2.5, 0.0), np.diag([1e-4, 1e-4, 1e-4]), True
        core.mission.running, core.mission.idx = True, 0
        core.mission.plan = [dict(kind="goto_waypoint", target="w:z_dig_0", cycle=0, phase="dig")]
        return core

    def test_an_edge_in_the_middle_of_the_arena_is_a_crest_but_never_behind_clear_walls(self):
        near, border = np.array([[0.8, 0.0]]), np.array([[4.3, 0.0]])
        solid, clear = self.core("solid"), self.core("acrylic")
        self.assertTrue(solid.mission.zone.active)
        self.assertEqual(len(solid._real_edges(near)), 0)
        self.assertEqual(len(solid._real_edges(border)), 1)
        self.assertEqual(len(clear._real_edges(near)), 1)


class StallTests(unittest.TestCase):
    @staticmethod
    def samples(r0, moved):
        return [(i * 0.1, 0.15, {1: (r0 - moved * i / 30, 0.0)}) for i in range(31)]

    def test_a_stuck_rover_is_found_near_and_far(self):
        self.assertIsNotNone(camera_stall_check(self.samples(1.5, 0.0), 3.0))
        self.assertIsNotNone(camera_stall_check(self.samples(5.5, 0.03), 3.0))       # far: AutonomyCore asks for it twice in a row
        self.assertIsNone(camera_stall_check(self.samples(1.5, 0.45), 3.0))


class OneLineTests(unittest.TestCase):
    def test_wall_is_a_line_and_a_corner_or_rocks_are_not(self):
        self.assertAlmostEqual(abs(math.sin(one_line(wall_view(7.0, 2.5, 0.2, "E", noise=0.01)) + 0.2)), 1.0, delta=0.01)
        self.assertIsNone(one_line(np.vstack([wall_view(7.8, 3.8, 0.7, "E", half=1.0), wall_view(7.8, 3.8, 0.7, "N", half=1.0)])))
        self.assertIsNone(one_line(np.random.default_rng(0).uniform(-1, 1, (40, 2))))


class EncoderHeadingTests(unittest.TestCase):
    """Webots, 39 runs: the wheels say 1.91 x the real turn (skidding), so every turn was reported as an encoder fault."""
    def turn(self, seen, sign=1.0):
        from autonomy.encoders import EncoderHealth, EncoderOdometry
        cfg = load_config(profile="webots")
        r, T = cfg["robot"]["wheel_radius_m"], cfg["robot"]["track_width_m"]
        odo, h, a, w, states = EncoderOdometry(cfg), EncoderHealth(cfg), 0.0, 0.4, []
        for i in range(100):
            a += seen * w * 0.064 * T / 2 / r
            if odo.update((-a, a), 0.064):
                states.append(h.update(i * 0.064, 0.064, -w * T / 2, w * T / 2, odo, sign * w * 0.064))
        return states, h

    def test_a_normal_turn_is_no_encoder_fault_and_real_slip_still_is(self):
        self.assertEqual(set(self.turn(1.91)[0]), {"OK"})
        self.assertEqual(set(self.turn(1.14)[0]), {"OK"})
        self.assertIn("DEGRADED", self.turn(5.0)[0])                        # beyond any skidding: the wheels spin

    def test_a_change_of_the_ratio_is_slip(self):
        t = 0.0
        from autonomy.encoders import EncoderHealth, EncoderOdometry
        cfg = load_config(profile="webots")
        odo, h = EncoderOdometry(cfg), EncoderHealth(cfg)
        for seen, want in ((1.91, "OK"), (0.0, "DEGRADED")):                # the wheels go on turning, the rover does not
            for _ in range(60):
                t += 0.064
                odo.dth = 1.91 * 0.4 * 0.064
                state = h.update(t, 0.064, 0.0, 0.0, odo, 0.4 * 0.064 if seen else 0.0)
            self.assertEqual(state, want)

    def test_a_wrong_turn_sign_is_still_found(self):
        self.assertTrue(self.turn(1.91, -1.0)[1].opposite)


class UnknownStartTests(unittest.TestCase):
    def test_no_zone_is_claimed_while_the_start_is_being_looked_for(self):
        core = AutonomyCore(load_config(profile="webots", overrides={"yolo": {"enabled": False}}))
        core.ekf.init_pose(0.8, 4.2, 0.0, 0.05, 0.05)
        core._zone_update(0.0)
        self.assertIsNotNone(core.zone)
        core.forget_pose()
        core._zone_update(0.1)
        self.assertIsNone(core.zone)


class ScanMatchTests(unittest.TestCase):
    def test_standing_still_the_same_view_counts_once_even_when_it_moved_the_pose(self):
        core = AutonomyCore(load_config(profile="webots", overrides={"yolo": {"enabled": False}}))
        core.ekf.init_pose(3.0, 2.0, 0.0, 0.3, 0.05)
        core.hist.step(0.0, 0.0, 0.0)
        z = lambda: dict(z=core.ekf.x + (0.07, 0.0, 0.0), sig=(0.02, 0.02, 0.01))          # noqa: E731
        self.assertIsNotNone(core._plausible_match(z(), 0.0))
        core.ekf.x[0] += 0.07                                               # the match moved the pose, the rover stands still
        self.assertIsNone(core._plausible_match(z(), 0.0))
        core.hist.step(0.1, 0.06, 0.0)                                      # 6 cm driven: a new view
        self.assertIsNotNone(core._plausible_match(z(), 0.1))

    def test_a_pose_pulled_by_its_own_map_is_less_sure_until_the_next_fix(self):
        e, p = ekf_at(5.0, 2.5, 0.0), PoseError()
        a0 = p.ellipse(e)["a"]
        for _ in range(100):
            p.pulled(np.array([0.002, 0.0, 0.0]))                           # ordinary small matches add nothing worth seeing
        self.assertLess(p.ellipse(e)["a"], a0 + 0.02)
        p.pulled(np.array([0.3, 0.0, 0.0]))
        self.assertGreater(p.ellipse(e)["a"], 0.7)
        p.tag_fix(5.0, 2.5, 0.04)
        self.assertAlmostEqual(p.ellipse(e)["a"], a0, delta=0.01)


class CreepingWheelTests(unittest.TestCase):
    def counted(self, true_v, wheel_v=0.04, noise=0.0, secs=20.0):
        core = AutonomyCore(load_config(profile="webots", overrides={"yolo": {"enabled": False}, "vo": {"enabled": True}}))
        rng, d, t = np.random.default_rng(0), 0.0, 0.0
        while t < secs:
            t += 0.064
            core.vo.last, core.vo.prev_t = dict(ok=True, speed=true_v + rng.normal(0, noise)), t
            d += core._wheelspin(wheel_v * 0.064, 0.064, t, 1.0)[0]
        return d

    def test_stuck_with_creeping_wheels_is_not_counted_as_driving(self):
        self.assertLess(self.counted(0.0), 0.06)                            # was 0.80 m
        self.assertLess(self.counted(0.0, noise=0.003), 0.15)

    def test_real_creeping_is_counted_also_with_a_noisy_camera(self):
        self.assertAlmostEqual(self.counted(0.04), 0.80, delta=0.02)
        self.assertGreater(self.counted(0.04, noise=0.04), 0.72)


class SlideOnASlope(unittest.TestCase):
    def test_turning_on_a_slope_makes_the_position_less_certain_until_a_fix(self):
        """Webots medium, 2026-12-23: 0.7 m downhill in 4 s of turning on 13 deg, the ellipse said 0.05 m."""
        e = PoseError()
        s0 = e.S.copy()
        for _ in range(100):
            e.slid(0.03, math.radians(1.5))                                     # flat enough: nothing
        self.assertTrue(np.allclose(e.S, s0))
        for _ in range(100):
            e.slid(0.03, math.radians(13.0))                                    # 3 rad
        self.assertTrue(0.4 < math.sqrt(e.S[0, 0]) < 0.8 and 0.4 < math.sqrt(e.S[1, 1]) < 0.8)
        e.tag_fix(0.0, 0.0, 0.05, 1.0)
        self.assertTrue(np.allclose(e.S, 0.0))
        self.assertEqual(e.slide, 0.0)


class WallStretchAfterAFarTag(unittest.TestCase):
    """Webots easy2, 2026-12-23: the last tag fix before the tag-free leg came from 5 m away and was 0.48 m off (the pose only 0.16 m); the arena
    walls seen after it then "measured" right wheels as 0.83 x, and the rover counted 9 % too little way."""

    def _drive(self, true_scale, raw_err, pose_err, near_tags):
        e, x = PoseError(), 0.0
        if near_tags:                                                           # as in that run: near tags had measured the wheels before
            for q in (-3.0, -1.5):
                e.tag_fix(q, 0.0, 0.09, 2.0, pose=(q, 0.0))
                e.moved(1.5 / true_scale * e.factor("enc"), 0.0, "enc")
        e.tag_fix(raw_err, 0.0, 0.18, 5.0, pose=(pose_err, 0.0))
        worst = 0.0
        for k in range(920):                                                    # 4.6 m
            e.moved(0.005 / true_scale * e.factor("enc"), 0.0, "enc")
            x += 0.005
            if k % 40 == 0:
                e.wall_fix(0, x, 0.05)
            worst = max(worst, abs(e.factor("enc") - 1.0))
        return e.factor("enc"), worst

    def test_one_bad_far_fix_does_not_spoil_right_wheel_data(self):
        end, worst = self._drive(1.0, 0.48, 0.16, True)
        self.assertLess(worst, 0.08)                                            # 0.16 m over the first 2 m
        self.assertAlmostEqual(end, 1.0, delta=0.03)

    def test_a_really_wrong_wheel_radius_is_still_found_with_walls(self):
        self.assertAlmostEqual(self._drive(1.25, 0.0, 0.0, False)[0], 1.25, delta=0.10)


if __name__ == "__main__":
    unittest.main()

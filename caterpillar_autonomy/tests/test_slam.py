"""SLAM: scan matcher, circle landmarks, pose graph, loop closure, EKF landmark update, map rebuild.
Run alone:  python -m unittest tests.test_slam -v"""
import math
import os
import sys
import time
import unittest

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
import tests  # noqa: F401,E402  (keeps your real settings and data/ out of the tests)
from autonomy.config import load_config
from autonomy.ekf import PoseEKF
from autonomy.lidar_proc import OccupancyGrid, filter_scan
from autonomy.mathutil import Pose2D, wrap
from autonomy.sim.kinsim import KinSim
from autonomy.slam import PoseGraph, Slam, compose, detect_circles, inverse, relative


def setup(pose=(2.5, 2.0, 0.3), **ov):
    cfg = load_config(profile="webots", stage=5, overrides=ov)
    g = OccupancyGrid(cfg)
    g.set_prior(cfg)
    sim = KinSim(cfg, start=dict(x=pose[0], y=pose[1], yaw=pose[2]))
    sim.truth_markers = {k: dict(v) for k, v in cfg["markers"].items()}       # exact map for matcher accuracy tests
    return cfg, g, sim


class SE2Tests(unittest.TestCase):
    def test_compose_inverse(self):
        a, b = np.array([1.0, 2.0, 0.7]), np.array([0.5, -0.2, -0.3])
        self.assertTrue(np.allclose(relative(a, compose(a, b)), b, atol=1e-9))
        self.assertTrue(np.allclose(compose(a, inverse(a)), 0, atol=1e-9))


class MatcherTests(unittest.TestCase):
    def test_recovers_pose_from_perturbed_estimate_using_prior_map(self):
        cfg, g, sim = setup()
        slam = Slam(cfg)
        sc = filter_scan(sim.lidar_scan(), cfg)
        for dx, dy, dth in ((0.15, -0.1, 0.08), (-0.2, 0.12, -0.1), (0.0, 0.0, 0.0)):
            est = np.array([sim.x + dx, sim.y + dy, sim.yaw + dth])
            r = slam.match_scan(0.0, est, 0.15, 0.06, sc.xy, g, (cfg["lidar"]["x_m"], 0.0))
            self.assertIsNotNone(r, slam.last)
            self.assertLess(math.hypot(r["z"][0] - sim.x, r["z"][1] - sim.y), 0.04)
            self.assertLess(abs(wrap(r["z"][2] - sim.yaw)), math.radians(1.5))

    def test_garbage_scan_is_rejected(self):
        cfg, g, sim = setup()
        slam = Slam(cfg)
        junk = np.random.default_rng(0).uniform(-4, 4, (200, 2))
        r = slam.match_scan(0.0, np.array([sim.x, sim.y, sim.yaw]), 0.1, 0.05, junk, g)
        self.assertTrue(r is None or r["score"] < 0.8)

    def test_far_points_weigh_less(self):
        cfg, g, sim = setup()
        pts, w = Slam(cfg).prep_points(np.array([[0.5, 0.0]] * 3 + [[5.0, 0.0]] * 3))
        self.assertGreater(w[0], 2 * w[-1])

    def test_far_hits_add_less_to_the_map(self):
        cfg, g, sim = setup()
        g2 = OccupancyGrid(cfg)
        g2.integrate(Pose2D(0.0, 0.0, 0.0), np.array([[1.0, 0.0], [5.5, 0.0]]))
        near = g2.L[g2.world_to_cell(1.0, 0.0)[::-1]]
        far = g2.L[g2.world_to_cell(5.5, 0.0)[::-1]]
        self.assertGreater(near, far)


class LandmarkTests(unittest.TestCase):
    def test_circles_found_and_walls_rejected(self):
        cfg, g, sim = setup(pose=(3.4, 2.0, 0.0))
        sim.obstacles = [dict(x=4.4, y=2.0, r=0.15)]
        sim.rng = np.random.default_rng(1)
        circles = detect_circles(filter_scan(sim.lidar_scan(), cfg).xy)
        near = [c for c in circles if abs(c[0] - 1.0) < 0.25 and abs(c[1]) < 0.25]
        self.assertTrue(near, circles)
        self.assertAlmostEqual(near[0][2], 0.15, delta=0.08)
        self.assertFalse([c for c in circles if c[3] > 30])

    def test_ekf_landmark_update_pulls_pose_toward_truth(self):
        e = PoseEKF(load_config(profile="webots"))
        e.init_pose(2.0, 2.0, 0.0, 0.3, 0.1)
        true = np.array([2.2, 1.9, 0.05])
        lm = (3.5, 2.4)
        c, s = math.cos(true[2]), math.sin(true[2])
        meas = (c * (lm[0] - true[0]) + s * (lm[1] - true[1]), -s * (lm[0] - true[0]) + c * (lm[1] - true[1]))
        before = math.hypot(e.x[0] - true[0], e.x[1] - true[1])
        for _ in range(3):
            e.update_landmark(lm, meas, 0.05)
        self.assertLess(math.hypot(e.x[0] - true[0], e.x[1] - true[1]), before)


class GraphTests(unittest.TestCase):
    def test_optimiser_closes_a_drifted_square(self):
        g = PoseGraph()
        truth = [np.array([0.0, 0.0, 0.0]), np.array([2.0, 0.0, math.pi / 2]), np.array([2.0, 2.0, math.pi]),
                 np.array([0.0, 2.0, -math.pi / 2]), np.array([0.0, 0.0, 0.0])]
        odo = [truth[0].copy()]
        for i in range(1, 5):                                     # odometry with scale and heading drift
            rel = relative(truth[i - 1], truth[i])
            rel = np.array([rel[0] * 1.05, rel[1] * 1.05, rel[2] + 0.04])
            odo.append(compose(odo[-1], rel))
            g.add_edge(i - 1, i, rel, [100, 100, 400])
        self.assertGreater(math.hypot(*(odo[-1][:2] - truth[-1][:2])), 0.15)
        g.add_edge(0, 4, [0.0, 0.0, 0.0], [2000, 2000, 4000])     # loop closure: we are back at the start
        g.add_prior(0, truth[0], [1e4, 1e4, 1e4])
        new = g.optimize(np.array(odo))
        self.assertLess(math.hypot(*(new[4][:2] - truth[4][:2])), 0.05)

        def mean(P):
            return float(np.mean([math.hypot(*(P[i][:2] - truth[i][:2])) for i in range(5)]))
        self.assertLess(mean(new), mean(odo))                     # the whole trajectory improves, not just the end


class LoopClosureTests(unittest.TestCase):
    def _wall_nodes(self, **ov):
        """Slam with 14 keyframes that all saw only a straight wall 1 m ahead (a narrow depth pseudo-scan), poses 0.1 m apart along it."""
        cfg = load_config(profile="webots", stage=5, overrides=dict(slam=ov))
        slam = Slam(cfg)
        wall = np.stack([np.full(50, 1.0), np.linspace(-0.6, 0.6, 50)], 1)       # robot frame: wall at x = 1 m, facing +x
        for i in range(14):
            slam.maybe_keyframe(float(i), np.array([0.0, 0.1 * i, 0.0]), wall, min_points=15)
        slam.nodes[-1]["pose"] = slam.nodes[-1]["pose"] + np.array([0.0, 0.3, 0.0])      # the newest keyframe is 0.3 m off along the wall
        return slam

    def test_flat_wall_fragment_is_not_a_loop_closure(self):
        """MAPFIX: a wall fragment fits at any offset along the wall with score ~1.0; accepting it as a loop dragged the pose 1 m (depth-only,
        reloaded map). It must be skipped and counted."""
        slam = self._wall_nodes(kf_dist_m=0.05, loop_radius_m=2.0)
        self.assertIsNone(slam.find_loop())
        self.assertGreater(slam.stats.get("loop_degenerate", 0), 0)
        self.assertEqual(slam.stats["loops"], 0)

    def test_the_degeneracy_check_can_be_switched_off(self):
        slam = self._wall_nodes(kf_dist_m=0.05, loop_radius_m=2.0, loop_max_sigma_m=5.0)
        self.assertIsNotNone(slam.find_loop())

    def test_slam_finds_loop_and_corrects_drift(self):
        cfg, g, sim = setup(pose=(3.0, 1.5, 0.0), sim={"obstacles": [dict(x=4.2, y=1.2, r=0.2), dict(x=5.2, y=2.4, r=0.25), dict(x=3.4, y=2.8, r=0.2)]})
        slam = Slam(cfg)
        sim.rng = np.random.default_rng(3)
        poses = [np.array([3.0, 1.5, 0.0])]
        for k in range(4):                                        # 2 m square, then a bit of the first side again
            for _ in range(4):
                p = poses[-1]
                poses.append(np.array([p[0] + 0.5 * math.cos(k * math.pi / 2), p[1] + 0.5 * math.sin(k * math.pi / 2), wrap(k * math.pi / 2)]))
        drift = np.zeros(3)
        loop = None
        for i, tp in enumerate(poses):
            sim.x, sim.y, sim.yaw = tp
            sc = filter_scan(sim.lidar_scan(), cfg)
            drift = drift + np.array([0.012, -0.01, 0.006])      # accumulating dead-reckoning error
            est = tp + drift * (1 if i else 0)
            est[2] = wrap(est[2])
            if slam.maybe_keyframe(float(i), est, sc.xy, (0.02, 0.0)):
                loop = slam.find_loop() or loop
        self.assertGreaterEqual(len(slam.nodes), 12)
        self.assertIsNotNone(loop, slam.stats)
        n = len(slam.nodes)
        err_before = math.hypot(*(slam.nodes[-1]["odo"][:2] - poses[n - 1][:2]))
        err_after = math.hypot(*(slam.nodes[-1]["pose"][:2] - poses[n - 1][:2]))
        self.assertLess(err_after, err_before)

    def test_rebuild_map_from_keyframes(self):
        cfg, g, sim = setup()
        slam = Slam(cfg)
        for x in (2.0, 2.6, 3.2):
            sim.x = x
            slam.maybe_keyframe(x, np.array([sim.x, sim.y, sim.yaw]), filter_scan(sim.lidar_scan(), cfg).xy, (0.02, 0.0))
        slam.rebuild_async(lambda: OccupancyGrid(cfg))
        t0 = time.time()
        while slam.rebuilt is None and time.time() - t0 < 5:
            time.sleep(0.05)
        g2 = slam.take_rebuilt()
        self.assertIsNotNone(g2)
        self.assertGreater(int((g2.L > g2.thresh).sum()), 20)


if __name__ == "__main__":
    unittest.main()

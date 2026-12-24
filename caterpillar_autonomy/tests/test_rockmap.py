"""Rock memory (autonomy/rockmap.py, docs/PLAN_ROCKS.md Task 1).

The depth pictures are RENDERED here (floor + rock cylinders seen through the configured mount, then the real DepthProcessor), so the
obstacle points, the blind strip and the "was the spot looked at" test all come from the same geometry as on the rover."""
import math
import os
import sys
import unittest

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
import tests  # noqa: F401,E402

import numpy as np  # noqa: E402

from autonomy.config import load_config  # noqa: E402
from autonomy.depth import DepthProcessor  # noqa: E402
from autonomy.rockmap import RockMap  # noqa: E402
from autonomy.terrain.cloud import mount_rotation, mount_translation  # noqa: E402
from autonomy.types import DepthFrame  # noqa: E402
from tests.harness import run_mission, test_overrides  # noqa: E402

W, H, FX = 106, 60, 85.0
ROCK_R, ROCK_H = 0.10, 0.12


def _cfg(**rock):
    ov = test_overrides()
    ov["depth"] = {"enabled": True}
    if rock:
        ov["rockmap"] = rock
    return load_config(profile="webots", stage=6, overrides=ov)


def _render(cfg, pose, rocks, boxes=(), size=None):
    """Depth picture (z-depth, m) of a flat floor with vertical cylinder rocks (world x, y), seen from the robot at `pose`; `boxes` = extra walls
    (world x0, x1, y0, y1, height) that hide things. Same rays as terrain.cloud.depth_to_cloud."""
    dc = cfg["depth"]
    w_px, h_px = size or (W, H)
    fx = FX * w_px / W                                                    # the same field of view at any picture size
    R, t0 = mount_rotation(dc), mount_translation(dc)
    xn, yn = (np.arange(w_px) - w_px / 2) / fx, (np.arange(h_px) - h_px / 2) / fx
    ray = (np.stack([np.broadcast_to(xn[None, :], (h_px, w_px)), np.broadcast_to(yn[:, None], (h_px, w_px)), np.ones((h_px, w_px))], -1) @ R.T).reshape(-1, 3)
    x, y, th = pose
    c, s = math.cos(th), math.sin(th)
    wd = np.stack([c * ray[:, 0] - s * ray[:, 1], s * ray[:, 0] + c * ray[:, 1], ray[:, 2]], 1)        # world direction (z up)
    wo = np.array([x + c * t0[0] - s * t0[1], y + s * t0[0] + c * t0[1], t0[2]])
    best = np.full(len(wd), np.inf)
    with np.errstate(divide="ignore", invalid="ignore"):
        sf = -wo[2] / wd[:, 2]
        best = np.where((wd[:, 2] < 0) & (sf > 0), sf, best)
        for rx, ry in rocks:
            ox, oy = wo[0] - rx, wo[1] - ry
            a = wd[:, 0] ** 2 + wd[:, 1] ** 2
            b = 2 * (ox * wd[:, 0] + oy * wd[:, 1])
            cc = ox * ox + oy * oy - ROCK_R ** 2
            disc = b * b - 4 * a * cc
            ss = (-b - np.sqrt(np.maximum(disc, 0))) / (2 * a)
            zs = wo[2] + ss * wd[:, 2]
            side = (disc > 0) & (ss > 0) & (zs >= 0) & (zs <= ROCK_H)
            best = np.where(side & (ss < best), ss, best)
            st = (ROCK_H - wo[2]) / wd[:, 2]
            top = (st > 0) & (np.hypot(wo[0] + st * wd[:, 0] - rx, wo[1] + st * wd[:, 1] - ry) <= ROCK_R)
            best = np.where(top & (st < best), st, best)
        for x0, x1, y0, y1, hh in boxes:                                  # a wall: the near face x = x0 (rays from the -x side)
            sx = (x0 - wo[0]) / wd[:, 0]
            yy, zz = wo[1] + sx * wd[:, 1], wo[2] + sx * wd[:, 2]
            hit = (sx > 0) & (yy >= y0) & (yy <= y1) & (zz >= 0) & (zz <= hh)
            best = np.where(hit & (sx < best), sx, best)
    d = np.where(np.isfinite(best), best, 0.0).reshape(h_px, w_px).astype(np.float32)
    d[d > dc["max_range_m"]] = 0.0
    return DepthFrame(t=0.0, depth=d, fx=fx, fy=fx, cx=w_px / 2, cy=h_px / 2)


class Rig:
    """A RockMap fed with rendered pictures; `truth` = fused pose = true pose unless a test says otherwise."""

    def __init__(self, cfg=None, **rock):
        self.cfg = cfg or _cfg(**rock)
        self.dp = DepthProcessor(self.cfg)
        self.rm = RockMap(self.cfg)
        self.t = 0.0

    def look(self, pose, rocks, boxes=(), est=None, dt=0.1):
        self.t += dt
        fr = _render(self.cfg, pose, rocks, boxes)
        fr.t = self.t
        res = self.dp.process(fr, self.t)
        self.rm.update(res.obstacles, fr, est or pose, self.t)
        return res

    def near(self, pose, rock, r=0.12):
        p = self.rm.points(pose)
        w = np.stack([pose[0] + np.cos(pose[2]) * p[:, 0] - np.sin(pose[2]) * p[:, 1], pose[1] + np.sin(pose[2]) * p[:, 0] + np.cos(pose[2]) * p[:, 1]], 1)
        return int((np.hypot(w[:, 0] - rock[0], w[:, 1] - rock[1]) <= r).sum()), w


class RockMapTests(unittest.TestCase):
    ROCK = (3.0, 0.2)

    def test_the_renderer_and_the_detector_see_the_rock(self):
        rig = Rig()
        res = rig.look((1.5, 0.0, 0.0), [self.ROCK])
        self.assertGreater(len(res.obstacles), 0)
        w = res.obstacles
        self.assertLess(abs(float(np.min(w[:, 0])) - (self.ROCK[0] - 1.5 - ROCK_R)), 0.2)

    def test_rock_kept_through_the_blind_strip_and_60_s_later(self):
        rig = Rig()
        x = 1.0
        while x < 2.0:                                      # drive up to 1 m, then into the blind strip: the rock leaves the picture
            rig.look((x, 0.0, 0.0), [self.ROCK])
            x += 0.05
        pose = (2.6, 0.0, 0.0)                              # 0.4 m from the rock: below the bottom of the picture
        for _ in range(8):
            rig.look(pose, [self.ROCK])
        n, _ = rig.near(pose, self.ROCK)
        self.assertGreaterEqual(n, 8, "the rock must be in memory (>= 8 cells within 0.12 m) when the camera cannot see it any more")
        for _ in range(600):                                # 60 s standing in front of it, the spot out of view
            rig.look(pose, [self.ROCK])
        n, _ = rig.near(pose, self.ROCK)
        self.assertGreaterEqual(n, 8, "no forgetting by age")

    def test_nothing_in_view_or_a_spot_out_of_view_never_erases_it(self):
        rig = Rig()
        for _ in range(12):
            rig.look((1.8, 0.0, 0.0), [self.ROCK])
        self.assertGreaterEqual(rig.near((1.8, 0.0, 0.0), self.ROCK)[0], 6)
        for _ in range(40):                                  # looking the other way, then looking past it with a wall in front
            rig.look((1.8, 0.0, math.pi), [])
        for _ in range(40):
            rig.look((1.0, 0.0, 0.0), [], boxes=[(1.6, 1.7, -3.0, 3.0, 1.0)])
        self.assertGreaterEqual(rig.near((1.8, 0.0, 0.0), self.ROCK)[0], 6)

    def test_a_removed_rock_is_forgotten_after_a_look(self):
        rig = Rig()
        for _ in range(12):
            rig.look((1.3, 0.0, 0.0), [self.ROCK])
        self.assertGreaterEqual(rig.near((1.3, 0.0, 0.0), self.ROCK)[0], 6)
        for _ in range(8):                                   # the camera looks at the empty floor for 0.8 s: not yet
            rig.look((1.3, 0.0, 0.0), [])
        self.assertGreater(len(rig.rm.points((1.3, 0.0, 0.0))), 0)
        for _ in range(14):
            rig.look((1.3, 0.0, 0.0), [])
        self.assertEqual(rig.near((1.3, 0.0, 0.0), self.ROCK)[0], 0)

    def test_a_pose_jump_moves_the_rock_it_does_not_double_it(self):
        rig = Rig()
        true = (1.6, 0.0, 0.0)
        off = (true[0] - 0.3, true[1] + 0.1, true[2])         # the fused pose is 0.3 m behind and 0.1 m to the side
        for _ in range(15):
            rig.look(true, [self.ROCK], est=off)
        n_off, _ = rig.near(true, self.ROCK, 0.12)
        self.assertEqual(n_off, 0, "placed with the wrong pose it is not at the rock")
        rig.rm.pose_jumped(off, true, rig.t)                  # a tag corrects the pose
        for _ in range(15):
            rig.look(true, [self.ROCK])
        n, w = rig.near(true, self.ROCK, 0.12)
        self.assertGreaterEqual(n, 4)
        far = np.hypot(w[:, 0] - self.ROCK[0], w[:, 1] - self.ROCK[1]) > 0.25
        self.assertEqual(int(far.sum()), 0, "one rock, not two")

    def test_a_one_frame_glimpse_is_not_confirmed(self):
        rig = Rig()
        rig.look((1.6, 0.0, 0.0), [self.ROCK])
        self.assertEqual(len(rig.rm.points((1.6, 0.0, 0.0))), 0)
        for _ in range(30):
            rig.look((1.6, 0.0, 0.0), [])
        self.assertEqual(len(rig.rm.points((1.6, 0.0, 0.0))), 0)
        self.assertEqual(rig.rm.status()["cells"], 0, "an unconfirmed candidate that is not hit again goes")

    def test_a_ghost_is_released_after_holding_the_rover(self):
        rig = Rig()
        for _ in range(12):
            rig.look((1.8, 0.0, 0.0), [self.ROCK])
        pose = (2.5, 0.0, 0.0)
        self.assertGreater(len(rig.rm.points(pose)), 0)
        n_before = rig.rm.status()["confirmed"]
        self.assertEqual(rig.rm.held(19.0, True), 0)
        self.assertEqual(rig.rm.held(0.5, False), 0)         # not held by rocks any more: the clock restarts
        self.assertEqual(rig.rm.held(19.0, True), 0)
        self.assertEqual(rig.rm.held(5.0, True), 0, "seen a moment ago: it is a rock, not a ghost")
        rig.rm._t += 61.0                                     # nobody has looked at it for 61 s
        self.assertEqual(rig.rm.held(0.5, False), 0)
        self.assertEqual(rig.rm.held(19.0, True), 0)
        self.assertEqual(rig.rm.held(1.5, True), n_before)
        self.assertEqual(len(rig.rm.points(pose)), 0)

    def test_bump_confirms_the_cells_at_the_nose_or_adds_a_strip(self):
        rig = Rig()
        pose = (2.5, 0.0, 0.0)
        n = rig.rm.bump(pose, 1.0)                            # nothing known: a strip just in front of the nose
        self.assertGreater(n, 0)
        p = rig.rm.points(pose)
        half_l = 0.5 * rig.cfg["robot"]["length_m"]
        self.assertTrue(np.all(p[:, 0] > half_l) and np.all(p[:, 0] < half_l + 0.2))

    def test_it_never_reads_the_layout_or_the_simulator_truth(self):
        cfg = _cfg()
        cfg["sim"]["obstacles"] = [dict(x=3.0, y=0.2, r=0.1)]
        cfg["_world"] = object()
        rm = RockMap(cfg)
        rm.update(np.zeros((0, 2)), _render(cfg, (1.5, 0.0, 0.0), []), (1.5, 0.0, 0.0), 1.0)
        self.assertEqual(len(rm.points((1.5, 0.0, 0.0))), 0)
        with open(os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), "autonomy", "rockmap.py"), encoding="utf-8") as fh:
            src = fh.read()
        code = src.split('"""', 2)[2]                       # after the module text
        for word in ('["sim"]', '"_world"', "truth", "layout", ".obstacles", "markers"):
            self.assertNotIn(word, code, word)

    def test_a_pose_jump_without_cells_and_a_cap(self):
        rig = Rig(max_cells=50)
        rig.rm.pose_jumped((0, 0, 0), (1, 0, 0.1), 0.0)
        for _ in range(10):
            rig.look((1.0, 0.0, 0.0), [(3.0, y) for y in np.arange(-1.0, 1.0, 0.25)])
        self.assertLessEqual(rig.rm.status()["cells"], 50)


class CoreHookTests(unittest.TestCase):
    def test_an_exception_switches_the_rock_map_off_and_the_rover_goes_on(self):
        def setup(cfg, io, core):
            self.assertIsNotNone(core.rockmap)

            def boom(*a, **k):
                raise RuntimeError("boom")
            core.rockmap.update = boom

        r = run_mission(stage=5, secs=6.0, overrides={"depth": {"enabled": True}, "rockmap": {"enabled": True}}, setup=setup)
        core = r["core"]
        self.assertIsNone(core.rockmap)
        self.assertIn("update", core.rock_off)
        self.assertNotIn("depth_rock", core.safety.extra)
        self.assertNotEqual(r["state"], "FAULT", r["reason"])
        self.assertGreater(r["t"], 5.0)

    def test_the_rock_map_is_a_safety_source_and_status_reports_it(self):
        r = run_mission(stage=5, secs=3.0, overrides={"depth": {"enabled": True}, "rockmap": {"enabled": True}})
        core = r["core"]
        self.assertIsNotNone(core.rockmap)
        self.assertIn("depth_rock", core.safety.extra)
        self.assertIn("rockmap", core.status)

    def test_a_broken_jam_module_leaves_the_core_running(self):
        def setup(cfg, io, core):
            if core.jam is not None:
                def boom(*a, **k):
                    raise RuntimeError("jam boom")
                core.jam.depth = boom

        r = run_mission(stage=5, secs=5.0, overrides={"depth": {"enabled": True}, "jam": {"enabled": True}}, setup=setup)
        self.assertNotEqual(r["state"], "FAULT", r["reason"])
        self.assertIsNone(r["core"].jam)
        self.assertIn("depth", r["core"].jam_off)


if __name__ == "__main__":
    unittest.main()

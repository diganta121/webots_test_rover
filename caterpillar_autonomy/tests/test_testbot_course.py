"""The test bot's course after the failed floor test of 2026-12-27: fence, two agreeing tags, self returns, tag calibration. Simulator only.
python -m unittest tests.test_testbot_course"""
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
from autonomy.keepin import fence_box, goal_problem, outside
from autonomy.lidar_proc import astar, filter_scan
from autonomy.mission import zone_waypoints
from autonomy.safety import SafetySupervisor
from autonomy.sim.kinsim import SimIO
from autonomy.start_fix import StartFix
from autonomy.types import DriveCommand, LidarScan, SensorFrame


def config(extra=None, flip_v=True):
    ov = {"world": {"flip_v": flip_v}, "log": {"enabled": False}, "memory": {"autosave": False}, "dashboard": {"enabled": False},
          "vision": {"fallback_passes": []}, "sim": {"marker_noise_m": 0.0, "marker_noise_deg": 0.0}}
    for k, v in (extra or {}).items():
        ov[k] = {**ov.get(k, {}), **v}
    with mock.patch.dict(os.environ, {"CATERPILLAR_BOT": "testbot"}):
        return load_config(profile="hardware", overrides=ov)


def run(core, io, secs, until=None):
    for _ in range(int(secs / 0.05)):
        io.advance(0.05)
        io.apply(core.step(io.read_frame()))
        if until and until():
            return True
    return False


class GoalAndFenceTests(IsolatedTest):
    def test_the_rover_has_none_of_it(self):
        c = load_config(profile="hardware")
        self.assertIsNone(fence_box(c))
        self.assertEqual((c["mission"]["zones"]["start_fix"]["min_tags"], c["lidar"]["self_sectors"], c["tag_calibration"]["enabled"]), (1, [], False))
        self.assertNotIn("dump_point", c["mission"]["zones"])

    def test_no_fence_under_the_no_walls_rule(self):
        self.assertIsNotNone(fence_box(config()))
        self.assertIsNone(fence_box(config({"competition": {"no_walls": True}})))

    def test_the_dump_goal_is_in_the_course_with_either_flip(self):
        for flip in (True, False):
            c = config(flip_v=flip)
            self.assertEqual(goal_problem(c), "", f"flip_v {flip}")
            w = zone_waypoints(c, 2)["z_dump"]
            self.assertFalse(outside(fence_box(c), w["x"], w["y"]))
        # the old way (offset from the start pose) with the flip: outside, and Start says so
        c = config()
        del c["mission"]["zones"]["dump_point"]
        self.assertIn("z_dump", goal_problem(c))

    def test_start_is_refused_for_a_goal_outside(self):
        c = config({"mission": {}})
        c["mission"]["zones"]["dig_point"] = {"x_m": 6.0, "y_m": 0.5}
        core = AutonomyCore(c)
        core.start(0.0)
        self.assertEqual(core.mission.state, "FAULT")
        self.assertIn("outside the course", core.mission.reason)

    def test_no_route_leads_round_outside_the_course(self):
        core = AutonomyCore(config())
        g = core.grid
        g.set_fence(core.keep_in.mask(g, None))
        for y in np.arange(-0.3, 3.3, 0.05):
            x = 2.0
            g.L[g.world_to_cell(x, y)[1], g.world_to_cell(x, y)[0]] = 5.0         # a wall right across the course
        g._dirty()
        self.assertIsNone(astar(g, (0.7, 0.5), (3.0, 0.5)))                         # not round its ends, beyond the course
        self.assertIsNone(astar(g, (0.7, 0.5), (6.0, 0.5)))

    def test_safety_stops_only_the_way_farther_out(self):
        c = config({"safety": {"sweep": {"enabled": False}}})
        s = SafetySupervisor(c)
        s.set_scan(LidarScan(1.0, np.array([[2.0, 2.0], [2.0, -2.0]]), 2))
        s.keep_out = (1.0, 0.0)                                                     # out is straight ahead
        f = SensorFrame(t=1.0)
        self.assertEqual(s.filter(1.0, 1.0, DriveCommand(0.1, 0.0), f).v, 0.0)
        self.assertEqual(s.info["limit"], "outside the course")
        self.assertLess(s.filter(1.0, 1.0, DriveCommand(-0.05, 0.0), f).v, 0.0)
        self.assertNotEqual(s.filter(1.0, 1.0, DriveCommand(0.0, 0.5), f).w, 0.0)

    def test_believed_outside_it_stops_and_looks_for_the_tags_then_drives_back(self):
        c = config()
        io = SimIO(c, start=dict(x=0.7, y=0.55, yaw=0.0))
        core = AutonomyCore(c)
        core.start(0.0)
        self.assertTrue(run(core, io, 60, lambda: core.mission.state == "GOTO" and io.sim.x > 1.4), core.mission.reason)
        core.ekf.x[1] = -0.6                                                        # the estimate jumps out of the course
        io.advance(0.05)
        cmd = core.step(io.read_frame())
        self.assertEqual((core.keep_in.phase, core.mission.state), ("refind", "RECOVER"))
        io.apply(cmd)
        run(core, io, 0.2)                                                          # the decel ramp
        self.assertEqual(io.last_cmd.v, 0.0)
        self.assertFalse(core.pose_found)
        # fresh tags that still say outside: a way back is opened in the fence
        core.keep_in.phase = "refind"
        self.assertEqual(core.keep_in.update((2.0, -0.6, 0.0), True), "return")
        m = core.keep_in.mask(core.grid, (2.0, -0.6, 0.0))
        ix, iy = core.grid.world_to_cell(2.0, -0.45)
        self.assertFalse(m[iy, ix])
        self.assertTrue(m[core.grid.world_to_cell(3.0, -0.6)[1], core.grid.world_to_cell(3.0, -0.6)[0]])
        self.assertEqual(core.keep_in.update((2.0, 0.4, 0.0), True), "")
        self.assertEqual(core.keep_in.phase, "in")


class TwoTagTests(IsolatedTest):
    def look(self, c, places):
        """StartFix fed from a rover at (1, 0.5) facing the tags; places: id -> (x, y) where each tag REALLY stands."""
        sf = StartFix(c["markers"], c)
        odo = (1.0, 0.5, math.pi)
        for tid, (x, y) in places.items():
            m = c["markers"][tid]
            dx, dy = x - odo[0], y - odo[1]
            for _ in range(10):
                sf.add(tid, (-dx, -dy), m["normal_yaw"] - math.pi, math.hypot(dx, dy), odo)
        return sf

    def test_one_tag_is_not_enough(self):
        c = config()
        sf = self.look(c, {0: (c["markers"][0]["x"], c["markers"][0]["y"])})
        self.assertFalse(sf.ready())
        self.assertIn("only tag 0", sf.solve((1.0, 0.5, math.pi))["bad"])

    def test_tags_that_miss_the_file_are_named_with_both_distances(self):
        c = config()
        p = {k: (m["x"], m["y"]) for k, m in c["markers"].items()}
        self.assertEqual(self.look(c, p).solve((1.0, 0.5, math.pi))["bad"], "")
        p[2] = (p[2][0] - 0.2, p[2][1] + 0.15)
        bad = self.look(c, p).solve((1.0, 0.5, math.pi))["bad"]
        self.assertIn("measured", bad)
        self.assertIn("tags 1-2 measured 0.95 m, arena file 1.17 m", bad)

    def test_sliding_while_turning_does_not_move_the_tags(self):
        """The rover slides 0.4 m that the odometry never learns of (no encoders): first one tag alone, then the other, then both in one picture."""
        c = config()
        sf = StartFix(c["markers"], c)
        odo = (1.0, 0.5, math.pi)
        for n in range(90):
            x = 1.0 if n < 40 else 1.4
            for tid in (1,) if n < 40 else (2,) if n < 80 else (1, 2):
                m = c["markers"][tid]
                dx, dy = m["x"] - x, m["y"] - 0.5
                sf.add(tid, (-dx, -dy), m["normal_yaw"] - math.pi, math.hypot(dx, dy), odo, 0.05 * n)
        p = sf.solve(odo)
        self.assertEqual(p["bad"], "")
        self.assertAlmostEqual(p["x"], 1.4, delta=0.02)
        self.assertAlmostEqual(p["y"], 0.5, delta=0.02)

    def test_no_driving_with_mismatched_tags(self):
        c = config()
        io = SimIO(c, start=dict(x=0.7, y=0.55, yaw=0.0))
        io.sim.truth_markers[1]["y"] += 0.2
        io.sim.truth_markers[2]["x"] += 0.25
        core = AutonomyCore(c)
        core.start(0.0)
        self.assertTrue(run(core, io, 90, lambda: core.mission.state == "FAULT"), core.mission.state)
        self.assertIn("arena file", core.mission.reason)
        self.assertLess(math.hypot(io.sim.x - 0.7, io.sim.y - 0.55), 0.02)          # turned, never drove
        core.retry()                                                                # Retry does not reuse anything
        run(core, io, 3)
        self.assertFalse(core.pose_found)
        self.assertLess(math.hypot(io.sim.x - 0.7, io.sim.y - 0.55), 0.02)

    def test_stop_then_start_looks_again(self):
        c = config()
        io = SimIO(c, start=dict(x=0.7, y=0.55, yaw=0.0))
        core = AutonomyCore(c)
        core.start(0.0)
        self.assertTrue(run(core, io, 60, lambda: core.pose_found), core.mission.reason)
        core.stop()
        core.start(io.sim.t)
        self.assertFalse(core.pose_found)


class SelfReturnTests(IsolatedTest):
    def scan(self, c, r=0.206, bearing=-8.0):
        a = np.radians([bearing - 1, bearing, bearing + 1])
        pts = np.stack([r * np.cos(a), r * np.sin(a)], 1)
        return filter_scan(LidarScan(1.0, np.vstack([pts, [[2.0, 2.0]]]), 4), c)

    def judge(self, c, scan, v, w):
        s = SafetySupervisor(c)
        s.set_scan(scan)
        s.filter(1.0, 1.0, DriveCommand(v, w), SensorFrame(t=1.0))
        return s.info["limit"]

    def test_the_bots_own_part_blocks_without_the_sector_and_not_with_it(self):
        c = config()
        bare = config()
        bare["lidar"]["self_sectors"] = []
        self.assertEqual(self.judge(bare, self.scan(bare), 0.1, 0.0), "obstacle ahead")
        self.assertEqual(self.judge(bare, self.scan(bare), 0.0, 0.5), "pivot blocked")
        self.assertEqual(self.judge(c, self.scan(c), 0.1, 0.0), "")
        self.assertEqual(self.judge(c, self.scan(c), 0.0, 0.5), "")

    def test_the_cable_behind_does_not_stop_a_reverse(self):
        c = config()
        bare = config()
        bare["lidar"]["self_sectors"] = []
        self.assertEqual(self.judge(bare, self.scan(bare, r=0.175, bearing=173.0), -0.1, 0.0), "obstacle behind")
        self.assertEqual(self.judge(c, self.scan(c, r=0.175, bearing=173.0), -0.1, 0.0), "")

    def test_it_stops_well_short_of_what_is_ahead(self):
        c = config()                                         # nose at 0.15 m: 0.18 m of free way is refused, 0.35 m is not
        self.assertEqual(self.judge(c, self.scan(c, r=0.33, bearing=0.0), 0.06, 0.0), "obstacle ahead")
        self.assertEqual(self.judge(c, self.scan(c, r=0.50, bearing=0.0), 0.06, 0.0), "")

    def test_things_beside_the_sector_or_behind_it_stay(self):
        c = config()
        self.assertEqual(len(self.scan(c, bearing=0.0).xy), 4)
        self.assertEqual(len(self.scan(c, r=0.3).xy), 4)


class TagCalibrationTests(IsolatedTest):
    def setUp(self):
        super().setUp()
        self.dir = tempfile.mkdtemp()
        self.arena = os.path.join(self.dir, "arena.yaml")
        shutil.copy(os.path.join(ROOT, "config", "arena_testbot.yaml"), self.arena)

    def measure(self, mirrored_room, file_flip):
        """A room whose tags differ from the file; returns (app, result)."""
        from autonomy.app import App
        c = config({"world": {"arena_file": self.arena, "flip_v": file_flip}})
        yaw = math.radians(-146.0 if mirrored_room else 146.0)
        y = 0.62 if mirrored_room else 2.38
        io = SimIO(c, start=dict(x=0.95, y=y, yaw=yaw))
        # the real room: tag 1 0.62 m from tag 0 (file 0.50), tag 2 nearer; mirrored_room = dump on the robot's left of the excavation line
        side = 1.0 if mirrored_room else -1.0
        y0 = 0.25 if mirrored_room else 2.75
        t = io.sim.truth_markers
        t[0].update(x=0.05, y=y0, normal_yaw=0.0)
        t[1].update(x=0.05, y=y0 + side * 0.62, normal_yaw=0.0)
        t[2].update(x=0.50, y=y0 - side * 0.15, normal_yaw=side * math.pi / 2)
        app = App(c, io, profile="hardware", overrides={"world": {"arena_file": self.arena, "flip_v": file_flip}, "log": {"enabled": False},
                                                        "memory": {"autosave": False}, "dashboard": {"enabled": False}})
        self.addCleanup(app.shutdown)
        self.assertTrue(app.command("tagcal", "start"))
        run(app.core, io, 8)
        self.assertEqual((io.sim.x, io.sim.y), (0.95, y))                          # it stood still
        io.sim.x, io.sim.y, io.sim.yaw = 1.2, 0.56 if mirrored_room else 2.44, math.pi      # carried to where tags 0 and 1 are both in view
        run(app.core, io, 8)
        return app, app.core.tagcal.result()

    def check(self, r, flip):
        self.assertTrue(r["ok"], r)
        self.assertEqual(r["flip_v"], flip)
        new = {t["id"]: t["new"] for t in r["tags"]}
        self.assertLess(math.hypot(new[1]["x"] - 0.05, new[1]["y"] - 0.87), 0.06, new)
        self.assertLess(math.hypot(new[2]["x"] - 0.50, new[2]["y"] - 0.10), 0.08, new)
        self.assertLess(abs(new[2]["facing_deg"] - 90.0), 8.0, new)

    def test_it_measures_the_tags_and_finds_the_dump_on_the_left(self):
        with open(self.arena) as f:
            before = f.read()
        app, r = self.measure(mirrored_room=True, file_flip=False)
        with open(self.arena) as f:
            self.assertEqual(f.read(), before)                                      # nothing is written before Save
        self.check(r, True)
        self.assertTrue(app.command("tagcal", "save"))
        with open(self.arena) as f:
            saved = yaml.safe_load(f)["markers"]
        self.assertEqual((saved[0]["x"], saved[0]["y"]), (0.05, 0.25))              # the taped reference stays
        self.assertAlmostEqual(saved[1]["y"], 0.87, delta=0.06)
        self.assertTrue(app.cfg["world"]["flip_v"])
        self.assertAlmostEqual(math.hypot(app.cfg["markers"][1]["x"] - app.cfg["markers"][0]["x"], app.cfg["markers"][1]["y"] - app.cfg["markers"][0]["y"]), 0.62, delta=0.05)

    def test_it_finds_the_dump_on_the_right(self):
        _, r = self.measure(mirrored_room=False, file_flip=True)
        self.check(r, False)

    def test_save_without_a_measurement_and_on_the_rover_does_nothing(self):
        from autonomy.app import App
        c = load_config(profile="webots", stage=5, overrides={"dashboard": {"enabled": False}, "log": {"enabled": False}})
        app = App(c, SimIO(c), profile="webots")
        self.addCleanup(app.shutdown)
        self.assertFalse(app.command("tagcal", "start"))
        self.assertFalse(app.command("tagcal", "save"))


if __name__ == "__main__":
    unittest.main()

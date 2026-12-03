"""Persistent memory (map, learned obstacles, pose, layout) and Setup-tab edits through the App.
python -m unittest tests.test_memory -v"""
import math
import os
import sys
import tempfile
import unittest

from tests import IsolatedTest

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
import tests  # noqa: F401,E402  (keeps your real settings and data/ out of the tests)
from autonomy.app import App
from autonomy.config import load_config
from autonomy.core import AutonomyCore
from autonomy.sim.kinsim import SimIO


APPS = []


def tearDownModule():
    for a in APPS:
        a.logger.close()


def make_app(mem_dir, stage=5, **extra):
    ov = {"memory": {"dir": mem_dir, "load_map": True, "autosave": False}, "vision": {"fallback_passes": []},
          "dashboard": {"enabled": False}}
    ov.update(extra)
    cfg = load_config(profile="webots", stage=stage, overrides=ov)
    io = SimIO(cfg, seed=0)
    app = App(cfg, io, profile="webots", log_dir=tempfile.mkdtemp(), overrides=ov)
    APPS.append(app)
    return app, io


def run(app, io, n=40):
    for _ in range(n):
        io.advance(0.05)
        app.tick()


class MemoryTests(IsolatedTest):
    def test_map_and_obstacles_survive_a_restart(self):
        d = tempfile.mkdtemp()
        app, io = make_app(d)
        run(app, io, 60)
        app.core.obstacles.observe("crater", 3.0, 2.0, 0.2, 0.9, 1.0, "yolo")
        app.core.obstacles.observe("crater", 3.0, 2.0, 0.2, 0.9, 2.0, "yolo")
        occ = int((app.core.grid.L > app.core.grid.thresh).sum())
        self.assertGreater(occ, 50)
        app.command("memory", "save")
        self.assertTrue(os.path.exists(os.path.join(d, "grid.npz")))
        app2, io2 = make_app(d)
        g2 = app2.core.grid
        self.assertEqual(int((g2.L > g2.thresh).sum()), occ)
        learned = [o for o in app2.core.obstacles.items if o["src"] != "layout"]
        self.assertEqual(len(learned), 1)
        self.assertTrue(g2.blind[g2.world_to_cell(3.0, 2.0)[::-1]])     # remembered crater blocks the planner

    def test_map_ignored_when_arena_flipped(self):
        d = tempfile.mkdtemp()
        app, io = make_app(d)
        run(app, io, 40)
        app.command("memory", "save")
        app2, _ = make_app(d, world={"flip_h": True})
        self.assertEqual(int((app2.core.grid.L > app2.core.grid.thresh).sum()), 0)
        self.assertTrue(any("ignored" in e for e in app2.core.events))

    def test_resume_pose(self):
        d = tempfile.mkdtemp()
        app, io = make_app(d)
        run(app, io, 10)
        app.core.ekf.x[:] = (2.0, 3.0, 0.5)
        app.command("memory", "save")
        app2, _ = make_app(d, memory={"dir": d, "resume_pose": True, "load_map": True, "autosave": False})
        self.assertAlmostEqual(app2.core.ekf.x[0], 2.0, delta=1e-6)
        self.assertAlmostEqual(app2.core.ekf.x[2], 0.5, delta=1e-6)

    def test_clear(self):
        d = tempfile.mkdtemp()
        app, io = make_app(d)
        run(app, io, 30)
        app.command("memory", "save")
        app.command("memory", "clear_map")
        self.assertFalse(os.path.exists(os.path.join(d, "grid.npz")))
        self.assertEqual(int((app.core.grid.L > app.core.grid.thresh).sum()), 0)


class SetupEditTests(IsolatedTest):
    def test_marker_edit_reaches_core_and_simulator(self):
        d = tempfile.mkdtemp()
        app, io = make_app(d)
        app.command("world", dict(op="set_marker", id=2, x=8.5, y=1.0, facing_deg=180, sigma_m=0.1))
        m = app.cfg["markers"][2]
        self.assertAlmostEqual(m["x"], 8.5)
        self.assertAlmostEqual(m["y"], 4.0)
        self.assertAlmostEqual(m["sigma_m"], 0.1)
        self.assertAlmostEqual(io.sim.truth_markers[2]["x"], 8.5, delta=0.1)       # sim follows (+ setup variance)
        self.assertTrue(os.path.exists(os.path.join(d, "layout.json")))

    def test_obstacle_edits_update_prior_map(self):
        d = tempfile.mkdtemp()
        app, io = make_app(d)
        g = app.core.grid
        cell = g.world_to_cell(4.0, 5.0 - 2.0)[::-1]
        self.assertFalse(g.prior[cell])
        app.command("world", dict(op="add_obstacle", kind="rock", x=4.0, y=2.0, r=0.2))
        self.assertTrue(app.core.grid.prior[cell])
        uid = max(o["uid"] for o in app.cfg["_world"].L["obstacles"])
        app.command("world", dict(op="add_obstacle", kind="crater", x=6.0, y=2.0, r=0.3))
        cc = g.world_to_cell(6.0, 3.0)[::-1]
        self.assertTrue(app.core.grid.blind[cc])
        app.command("world", dict(op="del_obstacle", uid=uid))
        self.assertFalse(app.core.grid.prior[cell])

    def test_flip_rebuilds_with_mirrored_world(self):
        d = tempfile.mkdtemp()
        app, io = make_app(d)
        x0 = app.cfg["markers"][0]["x"]
        app.command("world", dict(op="flip", h=True, v=False))
        self.assertAlmostEqual(app.cfg["markers"][0]["x"], 9.0 - x0)
        self.assertTrue(app.cfg["world"]["flip_h"])

    def test_capture_marker_from_camera(self):
        d = tempfile.mkdtemp()
        app, io = make_app(d, stage=1)
        w = app.cfg["_world"]
        true = dict(app.cfg["markers"][0])
        n = true["normal_yaw"]
        rx, ry, ryaw = true["x"] + 2.0 * math.cos(n), true["y"] + 2.0 * math.sin(n), n + math.pi     # 2 m in front, facing it
        w.set_start(*w.i2d(rx, ry), w.display_heading_from_yaw(ryaw))
        w.set_marker(0, 1.5, 1.5, 90)                                                                # wrong guess in the layout
        app.refresh_world()
        io.sim.truth_markers[0].update(x=true["x"], y=true["y"], normal_yaw=n)
        io.sim.x, io.sim.y, io.sim.yaw = rx, ry, ryaw
        run(app, io, 10)
        self.assertTrue(app.capture_marker(0, "start"))
        m = app.cfg["markers"][0]
        self.assertLess(math.hypot(m["x"] - true["x"], m["y"] - true["y"]), 0.1)
        self.assertLess(abs(math.remainder(m["normal_yaw"] - n, 2 * math.pi)), math.radians(5))

    def test_task_point_mission(self):
        d = tempfile.mkdtemp()
        app, io = make_app(d, stage=4, mission={"tour": ["p:goal"], "mode": "tour"}, sim={"obstacles": [], "craters": []})
        app.command("world", dict(op="set_task", name="goal", x=2.5, y=1.2, heading_deg=0))
        app.command("start")
        for _ in range(1200):
            io.advance(0.05)
            app.tick()
            if app.core.mission.state in ("DONE", "FAULT"):
                break
        self.assertEqual(app.core.mission.state, "DONE", app.core.mission.reason)
        s = io.sim
        self.assertLess(math.hypot(s.x - 2.5, s.y - (5.0 - 1.2)), 0.35)


if __name__ == "__main__":
    unittest.main()

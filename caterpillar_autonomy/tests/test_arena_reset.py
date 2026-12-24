"""Arena card (Dashboard home page): clear the learned map / obstacles, or reset everything (map, obstacles, remembered tags, saved
pose, pose filter back to the start pose). Simulator only; refusal while the mission runs; the saved files are really gone and not
reloaded; round trip through POST /api/cmd. python -m unittest tests.test_arena_reset -v"""
import json
import os
import socket
import sys
import unittest
import urllib.request

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
import tests  # noqa: F401,E402
from tests import IsolatedTest
from tests.apprun import SimApp
from tests.harness import front_of_cfg


def sim_app(**kw):
    return SimApp(stage=5, speed=30, start=front_of_cfg(1, 2.0), **kw)


def learned(core):
    return [i for i in core.obstacles.items if i["src"] != "layout"]


class ArenaResetTests(IsolatedTest):
    def _learn(self, sa):
        """Put something learned into every store the reset must clear (the simulator alone does not learn much in a few seconds)."""
        c = sa.core
        sa.wait_sim(3.0)
        sa.stop()                       # the sim loop would keep adding crumbs / markers: the state below must stay as set
        c.obstacles.items.append(dict(src="yolo", kind="rock", x=1.0, y=1.0, r=0.1, label="rock", n=3, conf=0.9))
        c.crumbs = [(0.0, 0.0), (0.5, 0.0), (1.0, 0.0)]
        c.sightings = {1: dict(pose=c.ekf.x.copy(), crumb_seq=2, t=0.0)}
        c.trail = [(0.0, 0.0), (1.0, 0.0)]
        c.coverage.seen[:] = True
        c.markers_mem.items = {1: dict(x=1.0, y=2.0, normal_yaw=0.0, n=5, var=0.01, t=0.0)}
        self.assertTrue(learned(c))
        self.assertGreater(c.coverage.fraction, 0.0)
        return c

    def test_map_level_clears_the_learned_map_and_keeps_the_markers_and_the_layout(self):
        sa = sim_app()
        sa.start()
        try:
            c = self._learn(sa)
            n_layout = len([i for i in c.obstacles.items if i["src"] == "layout"])
            r = sa.app.command("arena_reset", {"level": "map"})
            self.assertTrue(r["ok"], r)
            self.assertEqual(r["cleared"]["learned_obstacles"], 1)
            self.assertEqual(learned(c), [])
            self.assertEqual(len([i for i in c.obstacles.items if i["src"] == "layout"]), n_layout)
            self.assertTrue(np.array_equal(c.grid.L, c._fresh_grid().L), "grid is fresh")
            self.assertEqual(c.coverage.fraction, 0.0)
            self.assertEqual(c.crumbs, [])
            self.assertEqual(c.sightings, {})
            self.assertEqual(c.trail, [])
            self.assertEqual(len(c.markers_mem.items), 1, "map level keeps the remembered tags")
        finally:
            sa.stop()

    def test_all_level_also_forgets_tags_and_puts_the_pose_back_to_the_start_pose(self):
        sa = sim_app()
        sa.start()
        try:
            c = self._learn(sa)
            c.ekf.x[0] = c.ekf.x[0] + 5.0                                     # pretend the filter drifted far away
            r = sa.app.command("arena_reset", {"level": "all"})
            self.assertTrue(r["ok"], r)
            self.assertEqual(c.markers_mem.items, {})
            sp = sa.app.cfg["start_pose"]
            self.assertAlmostEqual(float(c.ekf.x[0]), sp["x"], places=6)
            self.assertAlmostEqual(float(c.ekf.x[1]), sp["y"], places=6)
            self.assertEqual(r["cleared"]["markers"], 1)
        finally:
            sa.stop()

    def test_refused_while_the_mission_runs_and_nothing_changes(self):
        sa = sim_app()
        sa.start()
        try:
            c = self._learn(sa)
            c.mission.running = True
            r = sa.app.command("arena_reset", {"level": "all"})
            self.assertFalse(r["ok"])
            self.assertIn("Stop", r["msg"])
            self.assertEqual(len(learned(c)), 1)
            self.assertEqual(len(c.markers_mem.items), 1)
            self.assertEqual(len(c.crumbs), 3)
        finally:
            sa.stop()

    def test_refused_while_the_self_test_runs(self):
        import threading
        sa = sim_app()
        sa.start()
        try:
            c = self._learn(sa)
            stop = threading.Event()
            sa.app.selftest.worker = threading.Thread(target=stop.wait, daemon=True)
            sa.app.selftest.worker.start()
            try:
                r = sa.app.command("arena_reset", {"level": "map"})
                self.assertFalse(r["ok"])
                self.assertIn("self-test", r["msg"])
                self.assertEqual(len(learned(c)), 1)
            finally:
                stop.set()
        finally:
            sa.stop()

    def test_unknown_level_is_refused(self):
        sa = sim_app()
        try:
            r = sa.app.command("arena_reset", {"level": "layout"})
            self.assertFalse(r["ok"])
            self.assertIn("unknown level", r["msg"])
        finally:
            sa.stop()

    def test_saved_files_are_removed_and_not_reloaded(self):
        sa = sim_app()
        sa.start()
        try:
            c = self._learn(sa)
            sa.app._save_memory(quiet=True)
            mem = c.memory
            for n in ("grid.npz", "obstacles.json", "markers.json", "last_pose.json"):
                self.assertTrue(os.path.exists(mem._p(n)), n)
            layout_before = os.path.exists(mem._p("layout.json"))
            r = sa.app.command("arena_reset", {"level": "all"})
            self.assertTrue(r["ok"], r)
            for n in ("grid.npz", "obstacles.json", "markers.json", "last_pose.json"):
                self.assertFalse(os.path.exists(mem._p(n)), n)
            self.assertEqual(os.path.exists(mem._p("layout.json")), layout_before, "setup edits (layout.json) are not touched")
            sa.app.command("memory", "load")                                  # a restart / manual load must not bring the old arena back
            self.assertEqual(learned(c), [])
            self.assertEqual(c.markers_mem.items, {})
        finally:
            sa.stop()

    def test_the_persistent_3d_map_is_cleared_here_and_its_file_goes_to_one_backup(self):
        """docs/PLAN_MAP3D.md: take_start_fix / a pose correction never clear the 3D map; the operator's Arena card does (map3d.prev.npz stays)."""
        import tempfile
        mem = tempfile.mkdtemp(prefix="cat_m3mem_")
        sa = SimApp(stage=5, speed=30, start=front_of_cfg(1, 2.0),
                    overrides={"depth": {"enabled": True}, "map3d": {"enabled": True}, "memory": {"dir": mem}})
        sa.start()
        try:
            c = sa.core
            sa.wait_sim(4.0)
            sa.stop()
            self.assertGreater(c.map3d.status()["voxels"], 0)
            sa.app._save_memory(quiet=True, wait=True)
            self.assertTrue(os.path.exists(os.path.join(mem, "map3d.npz")))
            c.clear_arena_memory("map")                                       # the 2-D clear that take_start_fix does: the 3-D map stays
            self.assertGreater(c.map3d.status()["voxels"], 0)
            r = sa.app.command("arena_reset", {"level": "map"})
            self.assertTrue(r["ok"], r)
            self.assertEqual(c.map3d.status()["voxels"], 0)
            self.assertFalse(os.path.exists(os.path.join(mem, "map3d.npz")))
            self.assertTrue(os.path.exists(os.path.join(mem, "map3d.prev.npz")), "one backup is kept")
            sa.app._save_memory(quiet=True, wait=True)                         # the autosave of an empty map must not bring a file back
            self.assertFalse(os.path.exists(os.path.join(mem, "map3d.npz")))
        finally:
            sa.stop()


class ArenaResetHttpTests(IsolatedTest):
    def test_round_trip_through_the_http_endpoint(self):
        with socket.socket() as so:
            so.bind(("127.0.0.1", 0))
            port = so.getsockname()[1]
        sa = SimApp(stage=5, speed=30, start=front_of_cfg(1, 2.0),
                    overrides={"dashboard": {"enabled": True, "port": port}})
        sa.app.cfg["dashboard"]["enabled"] = True
        sa.app.start_dashboard()
        sa.start()
        base = f"http://127.0.0.1:{port}"

        def post(body):
            req = urllib.request.Request(base + "/api/cmd", data=json.dumps(body).encode(),
                                         headers={"Content-Type": "application/json"}, method="POST")
            return json.loads(urllib.request.urlopen(req, timeout=10).read())

        try:
            sa.wait_sim(2.0)
            sa.stop()                                       # no sim loop: the state set below stays as set
            page = urllib.request.urlopen(base + "/", timeout=10).read()
            self.assertIn(b'id="arenaRes"', page)                              # the Arena card is on the home page
            self.assertIn(b"arenaReset", urllib.request.urlopen(base + "/app.js", timeout=10).read())
            sa.core.obstacles.items.append(dict(src="yolo", kind="rock", x=1.0, y=1.0, r=0.1, label="rock", n=3, conf=0.9))
            ok = post({"name": "arena_reset", "arg": {"level": "map"}})
            self.assertTrue(ok["ok"], ok)
            self.assertEqual(ok["result"]["cleared"]["learned_obstacles"], 1)
            self.assertEqual(learned(sa.core), [])
            sa.core.mission.running = True
            refused = post({"name": "arena_reset", "arg": {"level": "all"}})
            self.assertFalse(refused["ok"])
            self.assertIn("Stop", refused["result"]["msg"])
        finally:
            sa.app.dashboard.stop()
            sa.stop()


if __name__ == "__main__":
    unittest.main()

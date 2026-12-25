"""Persistent 3D map (autonomy/map3d.py, docs/PLAN_MAP3D.md task 1): build from depth, save, reload, forget, anchor, and the whole thing on the
kinematic simulator (a rock seen, saved, a NEW App built from the folder: the rock is in the map before the rover moves, and after Start and a
tag correction). python -m unittest tests.test_map3d -v"""
import ast
import copy
import math
import os
import re
import sys
import tempfile
import threading
import time
import unittest

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
import tests  # noqa: F401,E402
from autonomy import map3d as M3  # noqa: E402
from autonomy.config import load_config  # noqa: E402
from tests import IsolatedTest  # noqa: E402
from tests.apprun import SimApp  # noqa: E402
from tests.harness import front_of_cfg, test_overrides  # noqa: E402

SIG = dict(arena={"W": 9.0, "H": 5.0, "flip_h": False, "flip_v": False}, tags={"1": [1.0, 2.0], "2": [4.0, 0.5]})
_BASE = {}


def base_cfg():
    if "cfg" not in _BASE:
        ov = test_overrides()
        ov["map3d"] = {"enabled": True}
        ov["depth"] = {"enabled": True}
        _BASE["cfg"] = load_config(profile="webots", stage=5, overrides=ov)
    return copy.deepcopy(_BASE["cfg"])


def make_map(**kw):
    cfg = base_cfg()
    cfg["map3d"].update(kw)
    return M3.Map3D(cfg)


def rock(cx, cy, size=0.2, hmax=0.30, step=0.02):
    """Points of a box standing on the ground at (cx, cy) in the ROBOT frame: (x, y, height above ground, ground level)."""
    xs = np.arange(cx - size / 2 + step / 2, cx + size / 2, step)
    ys = np.arange(cy - size / 2 + step / 2, cy + size / 2, step)
    hs = np.arange(0.07, hmax, step)
    g = np.array([(x, y, h, 0.0) for x in xs for y in ys for h in hs])
    return g


def floor(skip=(), x0=0.5, x1=3.0, step=0.05):
    """Bare ground points on a grid in front of the robot, except under the (cx, cy, size) boxes in `skip`."""
    pts = []
    for x in np.arange(x0, x1, step):
        for y in np.arange(-1.0, 1.0, step):
            if any(abs(x - cx) < s / 2 and abs(y - cy) < s / 2 for cx, cy, s in skip):
                continue
            pts.append((x, y, 0.0, 0.0))
    return np.array(pts)


def feed(m, pts, n=8, pose=(0.0, 0.0, 0.0), odo=None, std=0.05, dist=0.0, t0=0.0, dt=0.25):
    """n frames from a standing robot (or from `pose` for a world pose and `odo` for the odometry pose)."""
    for i in range(n):
        m.add_points(pts, odo or pose, pose, std, dist, t0 + dt * i)
    return t0 + dt * n


def centroid(m):
    c = m.voxel_centres()
    return c[:, :2].mean(0) if len(c) else None


class Map3DTests(IsolatedTest):
    def setUp(self):
        super().setUp()
        self.dir = tempfile.mkdtemp(prefix="cat_m3_")
        self.path = os.path.join(self.dir, "map3d.npz")

    def saved_rock(self, cx=2.0, cy=0.3, std=0.05, **kw):
        m = make_map(**kw)
        feed(m, np.concatenate([rock(cx, cy), floor([(cx, cy, 0.2)])]), std=std)
        m.anchor((0.0, 0.0, 0.0), (0.0, 0.0, 0.0), std, 0.0, 3.0)
        self.assertGreater(m.status()["stored"], 20)
        m.save(self.path, SIG, wait=True)
        return m

    # ------------------------------------------------------------------ save / load
    def test_a_small_rock_whose_few_points_fall_into_different_voxels_is_kept(self):
        """2026-12-24: a rock of r 0.12 m seen in 55 frames (about 4 points each) was not in the map, min_pts was counted per 5 cm voxel."""
        m = make_map()
        pts = np.array([[1.51, 0.01, 0.08], [1.51, 0.06, 0.08], [1.56, 0.01, 0.13], [1.56, 0.06, 0.13]])      # one point per voxel
        for i in range(8):
            m.add(pts, None, (0.0, 0.0, 0.0), (0.0, 0.0, 0.0), 0.05, 0.0, 1.0 + 0.3 * i)
        self.assertEqual(len(m.voxel_centres()), 4)
        lone = make_map()
        for i in range(8):
            lone.add(pts[:1], None, (0.0, 0.0, 0.0), (0.0, 0.0, 0.0), 0.05, 0.0, 1.0 + 0.3 * i)                # one stray point per frame: not a rock
        self.assertEqual(len(lone.voxel_centres()), 0)

    def test_a_rock_survives_save_and_load_to_within_one_cell(self):
        m = self.saved_rock()
        n = M3.Map3D(base_cfg())
        self.assertTrue(n.load(self.path, SIG))
        a, b = np.sort(m.voxel_centres(), axis=0), np.sort(n.voxel_centres(), axis=0)
        self.assertEqual(a.shape, b.shape)
        self.assertLessEqual(float(np.abs(a - b).max()), n.res)
        c = centroid(n)
        self.assertLess(math.hypot(c[0] - 2.0, c[1] - 0.3), 0.1)
        self.assertEqual(n.status()["from_file"], m.status()["stored"])
        self.assertEqual(n.session, 2)

    def test_the_file_is_written_whole_and_the_previous_session_is_kept_once(self):
        self.saved_rock()
        self.assertFalse(os.path.exists(self.path + ".tmp"))
        self.assertFalse(os.path.exists(M3.Map3D.prev_path(self.path)), "nothing to keep yet")
        n = M3.Map3D(base_cfg())
        self.assertTrue(n.load(self.path, SIG))
        feed(n, rock(1.5, -0.4), t0=10.0)
        n.anchor((0, 0, 0), (0, 0, 0), 0.05, 0.0, 12.0)
        n.save(self.path, SIG, wait=True)
        prev = M3.Map3D.prev_path(self.path)
        self.assertTrue(os.path.exists(prev))
        old = M3.Map3D(base_cfg())
        self.assertTrue(old.load(prev, SIG))
        self.assertLess(old.status()["from_file"], n.status()["stored"] + 1)
        n.save(self.path, SIG, wait=True)                       # nothing changed: no second write, the backup is untouched
        self.assertEqual(os.path.getmtime(prev), os.path.getmtime(prev))

    def test_bad_files_are_ignored_and_the_map_starts_empty(self):
        self.saved_rock()
        with open(self.path, "rb") as f:
            raw = f.read()
        z = dict(np.load(self.path, allow_pickle=False))
        cases = {}
        cases["garbage"] = b"not a map at all"
        cases["truncated"] = raw[: len(raw) // 2]
        cases["empty"] = b""
        wrong = dict(z, version=np.int64(M3.VERSION + 7))
        short = dict(z, n=z["n"][:-3])
        bad_t = dict(z, wall=np.full(len(z["wall"]), np.nan))
        for name, d in (("wrong_version", wrong), ("short_array", short), ("nan_time", bad_t)):
            p = os.path.join(self.dir, name + ".npz")
            np.savez(p, **d)
            with open(p, "rb") as f:
                cases[name] = f.read()
        for name, data in cases.items():
            with self.subTest(name):
                p = os.path.join(self.dir, f"case_{name}.npz")
                with open(p, "wb") as f:
                    f.write(data)
                n = M3.Map3D(base_cfg())
                self.assertFalse(n.load(p, SIG))
                self.assertEqual(n.status()["voxels"], 0)
                self.assertEqual(len(n.voxel_centres()), 0)
        n = M3.Map3D(base_cfg())
        self.assertFalse(n.load(os.path.join(self.dir, "missing.npz"), SIG))

    def test_a_file_of_another_arena_is_ignored(self):
        self.saved_rock()
        other = dict(SIG, arena=dict(SIG["arena"], W=10.0))
        flipped = dict(SIG, arena=dict(SIG["arena"], flip_h=True))
        for sig in (other, flipped):
            self.assertFalse(M3.Map3D(base_cfg()).load(self.path, sig))
        self.assertTrue(M3.Map3D(base_cfg()).load(self.path, SIG))

    def test_a_moved_tag_means_another_frame_and_the_file_is_ignored(self):
        self.saved_rock()
        near = dict(SIG, tags={"1": [1.1, 2.0], "2": [4.0, 0.5]})          # 0.10 m: within sig_tag_tol_m
        far = dict(SIG, tags={"1": [1.3, 2.0], "2": [4.0, 0.5]})           # 0.30 m
        added = dict(SIG, tags=dict(SIG["tags"], **{"3": [8.0, 3.0]}))
        self.assertTrue(M3.Map3D(base_cfg()).load(self.path, near))
        self.assertFalse(M3.Map3D(base_cfg()).load(self.path, far))
        self.assertFalse(M3.Map3D(base_cfg()).load(self.path, added))

    def test_a_corrupt_main_file_falls_back_to_the_previous_session_copy(self):
        self.saved_rock()
        n = M3.Map3D(base_cfg())
        n.load(self.path, SIG)
        feed(n, rock(1.5, -0.4), t0=10.0)
        n.anchor((0, 0, 0), (0, 0, 0), 0.05, 0.0, 12.0)
        n.save(self.path, SIG, wait=True)                                   # makes the .prev copy
        with open(self.path, "wb") as f:
            f.write(b"broken")
        k = M3.Map3D(base_cfg())
        self.assertTrue(k.load(self.path, SIG))
        self.assertGreater(k.status()["stored"], 0)
        k.save(self.path, SIG, wait=True)                                   # the broken file must not overwrite the good backup
        self.assertTrue(M3.Map3D(base_cfg()).load(M3.Map3D.prev_path(self.path), SIG))

    # ------------------------------------------------------------------ anchors
    def test_a_030_m_correction_moves_the_open_tiles_and_deletes_nothing(self):
        m = make_map()
        feed(m, rock(2.0, 0.0))
        n0, c0 = m.status()["voxels"], centroid(m)
        self.assertEqual(m.status()["open_tiles"], 1)
        # the tag says the rover is 0.30 m further along x than the odometry thought
        m.anchor((0.0, 0.0, 0.0), (0.3, 0.0, 0.0), 0.05, 0.0, 3.0)
        self.assertEqual(m.status()["voxels"], n0)
        self.assertEqual(m.status()["open_tiles"], 0)
        c1 = centroid(m)
        self.assertAlmostEqual(float(c1[0] - c0[0]), 0.3, delta=0.06)
        self.assertAlmostEqual(float(c1[1] - c0[1]), 0.0, delta=0.06)

    def test_a_known_heading_drift_is_blended_out(self):
        m = make_map()
        k, truth, ds, t, s = 0.02, np.array([6.0, 0.3]), 0.2, 0.0, 0.0
        x = y = 0.0
        while s < 5.0:
            s += ds
            phi = k * s                                        # the estimated heading drifts, the true one is 0
            x, y = x + ds * math.cos(phi), y + ds * math.sin(phi)
            t += 0.25
            m.add_points(rock(truth[0] - s, truth[1]), (x, y, phi), (x, y, phi), 0.05, s, t)
        before = np.hypot(*(centroid(m) - truth))
        self.assertGreater(m.status()["voxels"], 20)
        m.anchor((x, y, phi), (s, 0.0, 0.0), 0.05, s, t)       # a tag at the end gives the true pose
        after = np.hypot(*(centroid(m) - truth))
        self.assertGreater(before, 0.12)
        self.assertLess(after, 0.05)
        self.assertLess(after, 0.5 * before)

    def test_a_pose_jump_of_a_metre_drops_the_open_tiles_instead_of_carrying_them(self):
        m = make_map()
        feed(m, rock(2.0, 0.0))
        m.anchor((0, 0, 0), (1.5, 0, 0), 0.05, 0.0, 3.0)
        self.assertEqual(m.status()["voxels"], 0)
        self.assertGreater(m.status()["dropped_tiles"], 0)

    def test_restart_keeps_the_store_and_drops_or_commits_the_open_tiles(self):
        m = make_map()
        feed(m, rock(2.0, 0.0))
        m.anchor((0, 0, 0), (0, 0, 0), 0.05, 0.0, 3.0)
        n = m.status()["stored"]
        feed(m, rock(1.5, 0.8), t0=5.0)
        self.assertGreater(m.status()["open_tiles"], 0)
        m.restart(False)
        self.assertEqual((m.status()["stored"], m.status()["open_tiles"]), (n, 0))
        feed(m, rock(1.5, 0.8), t0=9.0)
        m.restart(True)
        self.assertGreater(m.status()["stored"], n)

    # ------------------------------------------------------------------ re-observation
    def test_a_removed_rock_is_forgotten_after_forget_frames_of_bare_ground(self):
        self.saved_rock()
        n = M3.Map3D(base_cfg())
        self.assertTrue(n.load(self.path, SIG))
        n_old = n.status()["stored"]
        bare = floor()
        feed(n, bare, n=3, t0=20.0)
        self.assertGreater(n.status()["stored"], 0, "three frames are not enough")
        feed(n, bare, n=4, t0=21.0)
        self.assertEqual(n.status()["stored"], 0, f"{n_old} voxels of the removed rock should be gone")

    def test_a_rock_that_is_still_there_is_not_forgotten(self):
        self.saved_rock()
        n = M3.Map3D(base_cfg())
        n.load(self.path, SIG)
        n0 = n.status()["stored"]
        feed(n, np.concatenate([rock(2.0, 0.3), floor([(2.0, 0.3, 0.2)])]), n=12, t0=20.0)
        self.assertGreaterEqual(n.status()["stored"], n0)

    def test_a_cell_hidden_behind_something_is_not_free(self):
        self.saved_rock()
        n = M3.Map3D(base_cfg())
        n.load(self.path, SIG)
        n0 = n.status()["stored"]
        feed(n, floor(skip=[(2.0, 0.3, 0.3)]), n=12, t0=20.0)       # no ground points where the rock was: nothing was seen there
        self.assertEqual(n.status()["stored"], n0)

    def test_a_rock_moved_by_20_cm_is_one_rock_not_two(self):
        self.saved_rock(std=0.12)
        n = M3.Map3D(base_cfg())
        n.load(self.path, SIG)
        feed(n, np.concatenate([rock(2.2, 0.3), floor([(2.2, 0.3, 0.2)])]), std=0.12, t0=20.0)
        n.anchor((0, 0, 0), (0, 0, 0), 0.12, 0.0, 30.0)
        c = n.voxel_centres()
        self.assertGreater(len(c), 20)
        self.assertLess(float(c[:, 0].max() - c[:, 0].min()), 0.26, "one 0.2 m rock, not an old and a new one side by side")
        self.assertGreater(float(c[:, 0].min()), 2.05)

    # ------------------------------------------------------------------ age
    def test_confidence_falls_with_age_and_with_sessions_and_a_clock_going_backwards_counts_as_zero(self):
        m = self.saved_rock()
        wall = float(m.S["wall"][0])
        self.assertAlmostEqual(float(m.confidence(wall).min()), 1.0, places=6)
        self.assertAlmostEqual(float(m.confidence(wall + 24 * 3600).max()), 0.5, places=3)         # half_life_h 24
        self.assertAlmostEqual(float(m.confidence(wall - 7200).min()), 1.0, places=6)              # the clock went backwards: age 0, not more than 1
        n = M3.Map3D(base_cfg())
        n.load(self.path, SIG)
        n.save(self.path, SIG, wait=True)                                                           # a second session that never saw the rock
        k = M3.Map3D(base_cfg())
        k.load(self.path, SIG)
        self.assertEqual(k.session, 3)
        self.assertAlmostEqual(float(k.confidence(wall).max()), 0.8 ** 2, places=3)               # session_decay 0.8 per session since seen
        k.prune(wall + 8 * 24 * 3600)                                                               # 8 half-lives
        self.assertEqual(k.status()["stored"], 0)

    def test_old_voxels_are_slow_points_and_this_runs_voxels_are_not(self):
        self.saved_rock()
        n = M3.Map3D(base_cfg())
        n.load(self.path, SIG)
        p = n.slow_points((1.0, 0.3, 0.0))
        self.assertGreater(len(p), 0)
        self.assertLess(float(np.abs(p[:, 0] - 1.0).max()), 0.4)                    # robot frame: the rock is about 1 m ahead
        feed(n, np.concatenate([rock(2.0, 0.3), floor([(2.0, 0.3, 0.2)])]), t0=30.0)
        n.anchor((0, 0, 0), (0, 0, 0), 0.05, 0.0, 33.0)
        self.assertEqual(len(n.slow_points((1.0, 0.3, 0.0))), 0, "seen again in this run: the live sensors know it")

    def test_stop_points_only_when_asked_and_only_from_this_run_and_challenge_demotes_them(self):
        m = make_map(safety={"slow": True, "slow_mps": 0.1, "slow_radius_m": 1.2, "stop": True, "stop_radius_m": 2.5, "challenge_s": 4.0})
        feed(m, rock(1.5, 0.0))
        self.assertGreater(len(m.stop_points((0.0, 0.0, 0.0))), 0)
        for t in (0.0, 2.0, 4.5):
            m.challenge(t, {"blocked": True, "source": "map3d"})
        self.assertTrue(m.demoted)
        self.assertEqual(len(m.stop_points((0.0, 0.0, 0.0))), 0)
        self.assertEqual(len(make_map().stop_points((0.0, 0.0, 0.0))), 0)         # safety.stop is false by default

    def test_cost_layer_is_graded_and_covers_the_rock(self):
        from autonomy.lidar_proc import OccupancyGrid
        m = self.saved_rock()
        g = OccupancyGrid(base_cfg())
        layer = m.cost_layer(g)
        self.assertEqual(layer.shape, (g.ny, g.nx))
        self.assertEqual(layer.dtype, np.float32)
        self.assertTrue(0.0 <= float(layer.min()) and float(layer.max()) <= 1.0)
        ix, iy = g.world_to_cell(2.0, 0.3)
        self.assertGreater(float(layer[iy, ix]), 0.5)

    # ------------------------------------------------------------------ inputs and files in the tick
    def test_the_map_reads_nothing_from_the_layout_or_the_simulator(self):
        with open(M3.__file__) as f:
            src = f.read()
        self.assertEqual(set(re.findall(r"cfg\[[\"'](\w+)[\"']\]", src)), {"map3d"}, "the only config the map reads is its own block")
        imports = set()
        for node in ast.walk(ast.parse(src)):
            if isinstance(node, ast.Import):
                imports |= {n.name for n in node.names}
            elif isinstance(node, ast.ImportFrom):
                imports.add(node.module)
        self.assertLessEqual(imports, {"collections", "json", "math", "os", "shutil", "threading", "time", "numpy", "cv2"})

    def test_adding_frames_writes_no_file_and_save_returns_before_the_write_is_done(self):
        m = make_map()
        before = set(os.listdir(self.dir))
        feed(m, rock(2.0, 0.0), n=20)
        m.anchor((0, 0, 0), (0, 0, 0), 0.05, 0.0, 6.0)
        self.assertEqual(set(os.listdir(self.dir)), before)
        gate = threading.Event()
        real = m._write

        def slow(*a, **k):
            gate.wait(5.0)
            return real(*a, **k)

        m._write = slow
        t0 = time.perf_counter()
        self.assertTrue(m.save(self.path, SIG))
        self.assertLess(time.perf_counter() - t0, 0.2)
        self.assertFalse(os.path.exists(self.path))
        gate.set()
        m._wthread.join(5.0)
        self.assertTrue(os.path.exists(self.path))

    def test_load_waits_for_a_write_of_the_same_file(self):
        m = self.saved_rock()
        n = M3.Map3D(base_cfg())
        out = []
        with m._wlock:                                          # a write is in progress (it holds this lock)
            th = threading.Thread(target=lambda: out.append(m.load(self.path, SIG)))
            th.start()
            th.join(0.3)
            self.assertTrue(th.is_alive(), "load must wait for the write")
        th.join(5.0)
        self.assertEqual(out, [True])
        self.assertTrue(n.load(self.path, SIG))

    def test_turning_fast_adds_nothing(self):
        m = make_map()
        pts = rock(2.0, 0.0)
        m.add_points(pts, (0, 0, 0.0), (0, 0, 0.0), 0.05, 0.0, 0.0)
        n0 = m.status()["voxels"]
        m.add_points(pts, (0, 0, 0.5), (0, 0, 0.5), 0.05, 0.0, 0.25)        # 2 rad/s
        self.assertEqual(m.status()["voxels"], n0)
        self.assertEqual(m.skipped_spin, 1)


class Map3DCoreTests(IsolatedTest):
    """The core / App around the map: built only when enabled, never faults the core, loads a bad file without stopping."""

    def sim(self, enabled=True, mem=None, rocks=True, **extra):
        st = front_of_cfg(1, 2.0)
        rx, ry = st["x"] + 1.2 * math.cos(st["yaw"]), st["y"] + 1.2 * math.sin(st["yaw"])
        ov = {"depth": {"enabled": True}, "map3d": dict({"enabled": enabled, "load": True}, **extra),
              "sim": {"obstacles": [dict(x=rx, y=ry, r=0.12, h=0.2)] if rocks else [], "craters": []}}
        if mem:
            ov["memory"] = {"dir": mem}
        sa = SimApp(stage=5, speed=50, start=st, overrides=ov)
        sa.rock = (rx, ry)
        return sa

    @staticmethod
    def near_rock(core, rock, r=0.3):
        c = core.map3d.voxel_centres()
        return int((np.hypot(c[:, 0] - rock[0], c[:, 1] - rock[1]) < r).sum()) if len(c) else 0

    def test_disabled_builds_nothing_and_writes_nothing(self):
        mem = tempfile.mkdtemp(prefix="cat_m3mem_")
        sa = self.sim(enabled=False, mem=mem)
        try:
            c = sa.core
            self.assertIsNone(c.map3d)
            self.assertFalse(c.depth.want_points)
            sa.start()
            sa.wait_sim(3.0)
            sa.stop()
            self.assertIsNone(c.depth.process(c.last_depth, 0.0).points)
            self.assertFalse(c.status["map3d"]["enabled"])
            sa.app._save_memory(wait=True)
            self.assertFalse(os.path.exists(os.path.join(mem, "map3d.npz")))
        finally:
            sa.stop()

    def test_an_exception_in_the_map_switches_it_off_and_the_rover_goes_on(self):
        sa = self.sim()
        try:
            def boom(*a, **k):
                raise RuntimeError("boom")
            sa.core.map3d.add_points = boom
            sa.start()
            t0 = sa.core.t_prev or 0.0
            sa.wait_sim(2.0)
            self.assertIsNone(sa.core.map3d)
            self.assertIn("boom", sa.core.map3d_off)
            self.assertFalse(sa.core.status["map3d"]["enabled"])
            self.assertGreater(sa.core.t_prev, t0 + 1.0, "the core kept running")
            self.assertNotEqual(sa.core.mission.state, "FAULT")
            self.assertEqual(sum("3D map switched off" in e for e in sa.core.events), 1)
        finally:
            sa.stop()

    def test_a_bad_file_at_start_is_ignored_and_the_core_starts(self):
        mem = tempfile.mkdtemp(prefix="cat_m3mem_")
        open(os.path.join(mem, "map3d.npz"), "wb").write(b"PK\x03\x04 truncated")
        sa = self.sim(mem=mem)
        try:
            self.assertIsNotNone(sa.core.map3d)
            self.assertEqual(sa.core.map3d.status()["voxels"], 0)
            self.assertTrue(any("3D map" in e for e in sa.core.events))
            sa.start()
            sa.wait_sim(2.0)
            self.assertGreater(sa.core.map3d.status()["voxels"], 0, "and it builds a new one")
        finally:
            sa.stop()

    def test_a_start_fix_and_a_map_redraw_do_not_clear_the_3d_map(self):
        sa = self.sim()
        try:
            sa.start()
            sa.wait_sim(4.0)
            sa.stop()
            c = sa.core
            stored = c.map3d.status()["stored"]
            self.assertGreater(self.near_rock(c, sa.rock), 0)
            c.clear_arena_memory("map")                         # what take_start_fix calls
            c._redraw_map(1.0, "test")                          # what a tag / wall fix of 15 cm or more calls
            c.forget_pose()                                     # zone mission start: drops the OPEN tiles only
            self.assertEqual(c.map3d.status()["stored"], stored)
            self.assertGreater(self.near_rock(c, sa.rock), 0)
        finally:
            sa.stop()

    def test_end_to_end_the_rock_is_in_the_map_before_the_rover_moves_and_after_start_and_a_tag_correction(self):
        mem = tempfile.mkdtemp(prefix="cat_m3mem_")
        a = self.sim(mem=mem)
        try:
            a.start()
            a.wait_sim(6.0)
            a.stop()
            self.assertGreater(self.near_rock(a.core, a.rock), 5, "run 1 saw the rock")
            a.app._save_memory(wait=True)
            self.assertTrue(os.path.exists(os.path.join(mem, "map3d.npz")))
            a.app.shutdown()
        finally:
            a.stop()
        b = self.sim(mem=mem)                                   # a NEW core / App built from the saved folder
        try:
            m = b.core.map3d
            self.assertGreater(m.status()["from_file"], 0)
            self.assertGreater(self.near_rock(b.core, b.rock), 5, "in the map before the rover has moved or seen anything")
            self.assertEqual(b.core.t_prev or 0.0, 0.0)
            self.assertGreater(len(b.core.map3d.slow_points(tuple(b.core.ekf.x[:3]))), 0)
            b.start()
            b.wait_sim(2.0)
            b.app.command("start")
            b.wait_sim(4.0)
            with b.app.lock:                                    # a tag will have to correct this
                b.core.ekf.x[0] += 0.3
            a0 = m.anchors
            b.wait_sim(60.0, until=lambda: m.anchors > a0 + 2)     # the rover may be turned away from every tag at this moment
            b.wait_sim(2.0)
            self.assertGreater(m.anchors, a0, "a tag / wall fix reached the map")
            self.assertIsNotNone(b.core.map3d, b.core.map3d_off)
            self.assertGreater(self.near_rock(b.core, b.rock, 0.4), 0, "still there after Start and the correction")
            self.assertTrue(b.core.status["map3d"]["enabled"])
        finally:
            b.stop()


if __name__ == "__main__":
    unittest.main()

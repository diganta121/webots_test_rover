"""The floor map got cheaper for the control loop (2026-12-25), its answers must not have changed.

  * the same pictures of a simulated drive over the hills, stones and craters of `medium` go through the code as it was before (commit OLD, taken from git) and
    through the present one: classes, heights, variances, planner masks, safety points and depth obstacles must be EQUAL, bit for bit
  * the rewritten pieces on random maps with holes, against the old ones
  * the worker process for the whole map (judge.py): same answer as in the control loop, a late, broken or outdated answer is never used silently
The attitude tracker, the forgetting in the blind zone (2026-12-25, tests/test_terrain_attitude.py), the hidden edges (tests/test_terrain_hidden.py) and the steps smeared over two cells (test_terrain_elevation.SeamTests) change results ON PURPOSE: they are switched off here
(NEW_RULES_OFF), everything else is still compared.
When another rule of the floor map is changed ON PURPOSE, move OLD to that commit. Without the git history the comparisons are skipped.
python -m unittest tests.test_terrain_speed -v"""
import copy
import importlib
import io
import os
import subprocess
import sys
import tempfile
import time
import types
import unittest
import zipfile

import numpy as np

HERE = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, HERE)
import tests  # noqa: F401,E402
from autonomy import depth as new_depth, ground as new_ground  # noqa: E402
from autonomy.config import deep_merge, load_config  # noqa: E402
from autonomy.terrain import classes as new_classes, elevation as new_elevation, runtime as new_runtime, traversability as new_trav  # noqa: E402
from tests.harness import test_overrides as sim_overrides  # noqa: E402

OLD = "c7bcdd8"
FRAMES = 60
NEW_RULES_OFF = {"attitude": {"tracker": False}, "blind": {"looks": 0}, "hidden": {"enabled": False}, "classes": {"ledge_m": 0.0}}
OLD_PACKAGE = "autonomy_before"


def old_module(name):
    """Module `name` of the package `autonomy` as of commit OLD (imported under another package name)."""
    if OLD_PACKAGE not in sys.modules:
        try:
            z = subprocess.run(["git", "-C", HERE, "archive", "--format=zip", OLD, "autonomy"], capture_output=True, check=True, stdin=subprocess.DEVNULL).stdout
        except (OSError, subprocess.CalledProcessError) as e:
            raise unittest.SkipTest(f"commit {OLD} is not available: {e!r}")
        old_module.dir = tempfile.TemporaryDirectory()
        zipfile.ZipFile(io.BytesIO(z)).extractall(old_module.dir.name)
        os.rename(os.path.join(old_module.dir.name, "autonomy"), os.path.join(old_module.dir.name, OLD_PACKAGE))
        sys.path.append(old_module.dir.name)
    return importlib.import_module(f"{OLD_PACKAGE}.{name}")


def record():
    """The inputs of the floor map in a simulated drive: [("step" | "anchor", what it was called with)], and the config."""
    from autonomy.core import AutonomyCore
    from autonomy.sim.kinsim import SimIO
    st = dict(x=3.0, y=2.6, yaw=0.0)
    cfg = load_config(profile="webots", stage=5, overrides=deep_merge(sim_overrides(st, False, True), {
        "depth": {"enabled": True}, "features": {"lidar": False}, "runtime": {"deterministic": True}, "autonomy": {"mode": "competition"},
        "terrain": {"enabled": True, "use": {"planner": True, "safety": True, "speed": True}, "route": {"enabled": True}, **NEW_RULES_OFF},
        "sim": {"terrain": {"enabled": True, "preset": "medium"}}}))
    sim, core = SimIO(cfg, seed=1, start=st), AutonomyCore(cfg)
    cfg["waypoints"] = {"a": dict(x=8.2, y=2.0, yaw=None, tol_m=0.3, pass_through=False)}
    cfg["mission"]["plan"] = [dict(kind="goto_waypoint", target="w:a")]
    core.mission.reload_plan()
    core.start(0.0)
    out, tr = [], core.terrain
    step, anchor = tr.step, tr.anchor

    def rec_step(fr, frame, c, t):
        h = c.hist
        out.append(("step", dict(fr=fr, t=t, at={fr.t: h.pose_at(fr.t), t: h.pose_at(t)}, delta=h.delta(fr.t), x=np.array(c.ekf.x[:3], float), std=float(c.ekf.pos_std),
                                 roll=float(c.imu.roll), pitch=float(c.imu.pitch), aux=dict(frame.aux or {}))))
        return step(fr, frame, c, t)

    def rec_anchor(pre, post, c):
        out.append(("anchor", dict(pre=pre, post=post, at={float("inf"): c.hist.pose_at(float("inf"))})))
        return anchor(pre, post, c)
    tr.step, tr.anchor = rec_step, rec_anchor
    while sum(k == "step" for k, _ in out) < FRAMES:
        sim.advance(0.04)
        sim.apply(core.step(sim.read_frame()))
    core.close()
    return out, cfg


def fake_core(e):
    core = types.SimpleNamespace(hist=types.SimpleNamespace(pose_at=lambda t: e["at"][t], delta=lambda t: e["delta"]), pose_found=True,
                                 mission=types.SimpleNamespace(zone=types.SimpleNamespace(active=False)),
                                 _event=lambda *a, **k: None, _event_once=lambda *a, **k: None)
    if "x" in e:
        core.ekf = types.SimpleNamespace(initialised=True, x=e["x"], pos_std=e["std"])
        core.imu = types.SimpleNamespace(sample=1, fresh=lambda t: True, roll=e["roll"], pitch=e["pitch"])
    return core


def step(rt, e):
    return rt.step(e["fr"], types.SimpleNamespace(t=e["t"], aux=e["aux"], imu_batch=None), fake_core(e), e["t"])


def scene(rng, n=60, m=80, seen=0.8):
    """Random ground: hills, stones, holes, noise and unseen patches -> (h, seen)."""
    y, x = np.mgrid[0:n, 0:m] * 0.05
    h = 0.12 * np.sin(1.7 * x + rng.uniform(0, 6)) * np.cos(2.1 * y + rng.uniform(0, 6)) + rng.normal(0, 0.004, x.shape)
    for _ in range(14):
        a = np.hypot(x - rng.uniform(0, m * 0.05), y - rng.uniform(0, n * 0.05)) < rng.uniform(0.05, 0.35)
        h[a] += rng.uniform(-0.25, 0.25)
    vis = rng.random(x.shape) < seen
    for _ in range(6):
        vis[np.hypot(x - rng.uniform(0, m * 0.05), y - rng.uniform(0, n * 0.05)) < rng.uniform(0.1, 0.5)] = False
    return h.astype(np.float32), vis


class Base(unittest.TestCase):
    def same(self, a, b, what):
        self.assertEqual(a is None, b is None, what)
        if a is not None:
            np.testing.assert_array_equal(np.asarray(a), np.asarray(b), err_msg=what)


class SameDriveTests(Base):
    @classmethod
    def setUpClass(cls):
        old_module("terrain.runtime")                                # skip before the simulator runs
        cls.events, cls.cfg = record()

    def run_both(self, cfg):
        """-> points per picture, and how often a stone / hole was there."""
        old_rt, new_rt = old_module("terrain.runtime").TerrainRuntime(cfg), new_runtime.TerrainRuntime(cfg)
        old_dp, new_dp = old_module("depth").DepthProcessor(cfg), new_depth.DepthProcessor(cfg)
        grid = types.SimpleNamespace(nx=new_rt.emap.nx, ny=new_rt.emap.ny, res=new_rt.emap.res, ox=new_rt.emap.ox, oy=new_rt.emap.oy)
        points, kinds = [], set()
        for k, (kind, e) in enumerate(self.events):
            if kind == "anchor":
                for rt in (old_rt, new_rt):
                    rt.anchor(e["pre"], e["post"], fake_core(e))
                continue
            a, b = old_dp.process(copy.copy(e["fr"]), e["t"]), new_dp.process(copy.copy(e["fr"]), e["t"])
            for n in ("obstacles", "scan", "craters", "edges"):
                self.same(getattr(a, n), getattr(b, n), f"picture {k}: depth {n}")
            p, q = step(old_rt, e), step(new_rt, e)
            self.same(p, q, f"picture {k}: safety points")
            for n in ("classes", "seen_now", "lethal_world"):
                self.same(getattr(old_rt, n), getattr(new_rt, n), f"picture {k}: {n}")
            for n in ("h", "var", "n", "hmin", "hmax", "last_t", "seen", "low_n", "ds", "edge_n", "close"):
                self.same(getattr(old_rt.emap, n), getattr(new_rt.emap, n), f"picture {k}: map {n}")
            for n in ("h", "var", "last_t", "seen", "low_n", "terr", "edge_n"):
                self.same(getattr(old_rt.local.map, n), getattr(new_rt.local.map, n), f"picture {k}: local map {n}")
            for n in ("cost", "reason", "slope", "gx", "gy", "roughness", "step", "above", "below", "known", "shadow"):
                self.same(getattr(old_rt.trav, n), getattr(new_rt.trav, n), f"picture {k}: traversability {n}")
            for n in ("planner_mask", "drivable_mask", "soft_layer", "walkable_mask"):
                self.same(getattr(old_rt, n)(grid), getattr(new_rt, n)(grid), f"picture {k}: {n}")
            pose = tuple(e["x"])
            self.assertEqual(old_rt.free_behind(pose, 0.5, 0.5, 0.35), new_rt.free_behind(pose, 0.5, 0.5, 0.35))
            self.assertEqual(old_rt.ground_speed(pose, 0.5, 0.3), new_rt.ground_speed(pose, 0.5, 0.3))
            around = np.random.default_rng(k).uniform(-2.0, 2.0, (200, 2)) + pose[:2]
            self.same(old_rt.plain_floor(around), new_rt.plain_floor(around), f"picture {k}: plain floor")
            points.append(len(q))
            kinds |= set(np.unique(new_rt.classes))
        return points, kinds

    def test_the_same_pictures_give_the_same_map_and_the_same_stops(self):
        points, kinds = self.run_both(self.cfg)
        self.assertGreaterEqual(len(points), FRAMES)
        print(f"\n{len(points)} pictures, {sum(n > 0 for n in points)} with safety points (at most {max(points)}), ground classes met: {sorted(map(int, kinds))}")
        self.assertGreater(sum(n > 0 for n in points), 10, "a drive past nothing proves nothing")
        self.assertTrue({new_classes.OBSTACLE, new_classes.HARSH, new_classes.SMOOTH} <= kinds)

    def test_the_plain_judge_too(self):
        cfg = copy.deepcopy(self.cfg)
        cfg["terrain"]["route"]["enabled"] = False                   # without the route planner the safety stop uses the lethal cells
        points, _ = self.run_both(cfg)
        self.assertGreater(sum(n > 0 for n in points), 10)


class SamePiecesTests(Base):
    def test_random_ground(self):
        old_e, old_t, old_c = (old_module(f"terrain.{n}") for n in ("elevation", "traversability", "classes"))
        rng = np.random.default_rng(5)
        for k in range(40):
            h, seen = scene(rng, seen=rng.uniform(0.3, 1.0))
            if k == 0:
                seen[:] = False
            if k == 1:
                seen[:] = True
            maps = []
            for M in (old_e, new_elevation):
                m = M.ElevationMap(None, res=0.05, origin=(0.0, 0.0), size=(4.0, 3.0))
                m.h[:], m.seen[:], m.var[:] = np.where(seen, h, 0.0), seen, np.where(seen, 1e-4, np.inf)
                m.edge_n[:] = np.random.default_rng(k).integers(0, 6, m.h.shape)
                maps.append(m.despeckled())
            a, b = maps
            self.same(a.h, b.h, f"map {k}: despeckled")
            cy, cx = np.nonzero(np.random.default_rng(k).random(h.shape) < 0.5)
            self.same(old_e.ElevationMap.slope(a)[cy, cx], b._slope_at(cy, cx), f"map {k}: slope")
            ta, tb, part = old_t.Traversability(), new_trav.Traversability(), new_trav.Traversability()
            for t, m in ((ta, a), (tb, b)):
                t.update(m, None, 0.3)
            part.update(b, None, 0.3, seen_only=True)
            for n in new_trav.Traversability.RESULT:
                if n != "ms":
                    x, y = getattr(ta, n), getattr(tb, n)
                    self.same(x, y, f"map {k}: {n}") if isinstance(x, np.ndarray) else self.assertEqual(x, y, n)
            self.same(old_c.classify(a, ta), new_classes.classify(b, tb), f"map {k}: classes")
            self.same(old_c.classify(a, ta), new_classes.classify(b, part), f"map {k}: classes from the seen cells alone")
            self.same(ta.reason[ta.known], part.reason[ta.known], f"map {k}: reason of the seen cells")

    def test_ground_of_one_picture(self):
        old_g = old_module("ground")
        old_floor, new_floor = old_module("depth").DepthProcessor._chunk_floor, new_depth.DepthProcessor._chunk_floor
        cfg = load_config(profile="webots", stage=5)
        rng = np.random.default_rng(7)
        for k in range(40):
            r, a = rng.uniform(0.3, 4.0, 3000), rng.uniform(-0.6, 0.6, 3000)
            x, y = r * np.cos(a), r * np.sin(a)
            h = 0.1 * np.sin(1.5 * x + k) + rng.normal(0, 0.01, len(x)) + rng.uniform(-0.1, 0.1) * x
            h[np.hypot(x - rng.uniform(1, 3), y - rng.uniform(-1, 1)) < 0.3] += rng.uniform(-0.4, 0.4)
            for row in (0.0, 0.02):
                p, q = (G.GroundModel(cfg["depth"]).level(x, y, h, row, 0.4) for G in (old_g, new_ground))
                self.same(p[0], q[0], f"picture {k}: ground level")
                self.same(p[1], q[1], f"picture {k}: off the ground")
            self.same(old_floor(x, y, h, 0.4), new_floor(x, y, h, 0.4), f"picture {k}: chunk floor")


class FakeWorker:
    """judge.JudgeWorker without a process: the answer is there when the test says so."""

    def __init__(self):
        self.ready, self.busy_s, self.job, self.done, self.error, self.closed = True, None, None, False, None, False

    def submit(self, *job):
        self.job, self.busy_s, self.done = job, 0.01, False

    def result(self):
        if not self.done:
            return None
        self.busy_s, self.done = None, False
        if self.error:
            raise self.error
        from autonomy.terrain.judge import judge_map
        return judge_map(*self.job)

    def close(self):
        self.closed = True


class WorkerTests(Base):
    CFG = {"lidar": {"grid_origin": (-1.0, -3.0), "grid_size_m": (8.0, 6.0)}, "terrain": {"route": {"enabled": True, "stop_slope_deg": 22.0}}}

    def runtime(self, worker=None):
        self.said = []
        rt = new_runtime.TerrainRuntime(copy.deepcopy(self.CFG), lambda *a, **k: self.said.append(a), worker=worker is not None)
        rt._start_worker = lambda: setattr(rt, "_worker", worker)
        self.k = 0
        return rt

    def look(self, rt, x=0.0, dt=0.6):
        """One picture of a floor with a stone, from x."""
        from autonomy.terrain import synth
        from tests.test_terrain_elevation import MOUNT
        self.k += 1
        t = dt * self.k
        C, R = synth.camera_pose((x, 0.0, 0.0), 0.0, MOUNT, 0.0, 0.0)
        fr = synth.render_depth(synth.Scene().disc(1.6, 0.1, 0.15, 0.2), C, R, 160, 90, noise=(0.002, 0.004), seed=self.k, t=t)
        rt.cfg["depth"] = dict(MOUNT)
        core = fake_core(dict(at={t: (x, 0.0, 0.0), float("inf"): (x, 0.0, 0.0)}, delta=(0.0, 0.0, 0.0), x=np.array([x, 0.0, 0.0]), std=0.02, roll=0.0, pitch=0.0))
        rt.step(fr, types.SimpleNamespace(t=t, aux={}, imu_batch=None), core, t)
        return t

    def test_the_first_map_is_judged_at_once_then_the_worker_answers_the_same(self):
        w = FakeWorker()
        rt, plain = self.runtime(w), None
        self.look(rt)
        self.assertIsNotNone(rt.classes, "no waiting for the first map")
        self.assertIsNone(w.job)
        first, rev = rt.classes, rt.cls_rev
        t = self.look(rt, 0.2)
        self.assertIsNotNone(w.job)
        self.assertIs(rt.classes, first, "until the answer is there the last one holds")
        self.assertEqual(rt.status()["classes_t"], t - 0.6)
        plain = new_runtime.TerrainRuntime(copy.deepcopy(self.CFG))
        self.k = 0
        self.look(plain)
        self.look(plain, 0.2)
        w.done = True
        rt.poll(t + 0.04)
        self.assertEqual((rt.cls_rev, rt.status()["classes_t"]), (rev + 1, t))
        for n in ("classes", "seen_now", "lethal_world"):
            self.same(getattr(plain, n), getattr(rt, n), n)
        for n in new_trav.Traversability.RESULT[7:]:
            self.same(getattr(plain.trav, n), getattr(rt.trav, n), n)
        self.assertEqual(plain.trav.limits, rt.trav.limits)

    def test_the_answer_for_a_map_that_was_cleared_is_not_used(self):
        w = FakeWorker()
        rt = self.runtime(w)
        self.look(rt)
        self.look(rt)
        rt.clear()
        w.done = True
        rt.poll(9.0)
        self.assertIsNone(rt.classes)
        self.look(rt)
        self.assertIsNotNone(rt.classes, "after a clear the next picture is judged at once")

    def test_a_late_answer_is_not_used_and_it_is_said(self):
        w = FakeWorker()
        rt = self.runtime(w)
        self.look(rt)
        self.look(rt)
        w.busy_s = 1.5
        rev = rt.cls_rev
        t = self.look(rt)
        self.assertEqual((rt.cls_rev, rt.cls_t), (rev + 1, t), "judged in the control loop, in the same step")
        self.assertEqual(sum("WARN" in s for s in self.said), 1)
        t = self.look(rt)
        self.assertEqual((rt.cls_rev, rt.cls_t), (rev + 2, t))
        self.assertEqual(sum("WARN" in s for s in self.said), 1, "said once per late answer")
        w.done = True
        rt.poll(t + 0.04)
        self.assertEqual((rt.cls_rev, rt.cls_t), (rev + 2, t), "the late answer is older than what we have")
        w.job = None
        self.look(rt)
        self.assertIsNotNone(w.job, "the worker is free again")
        self.assertFalse(w.closed)
        w.busy_s = 11.0
        self.look(rt)
        self.assertTrue(w.closed, "it does not come back")

    def test_a_broken_worker_is_dropped_and_it_is_said(self):
        w = FakeWorker()
        rt = self.runtime(w)
        self.look(rt)
        self.look(rt)
        w.done, w.error = True, OSError("gone")
        t = self.look(rt)
        self.assertTrue(w.closed)
        self.assertEqual(rt.cls_t, t, "judged in the control loop, in the same step")
        self.assertIn("WARN", self.said[-1])

    def test_the_real_process(self):
        from autonomy.terrain.judge import JudgeWorker, judge_map
        rt = self.runtime()
        self.look(rt)
        e = rt.emap
        job = (new_runtime._plain(rt.trav.cfg_terrain), rt.tc, rt.risk, e.res, (e.ox, e.oy), {k: getattr(e, k).copy() for k in ("h", "var", "seen", "edge_n")})
        w = JudgeWorker()
        try:
            w.submit(*job)
            r, end = None, time.time() + 90.0
            while r is None and time.time() < end:
                time.sleep(0.02)
                r = w.result()
            self.assertIsNotNone(r)
            self.assertTrue(w.ready)
            self.assertIsNone(w.busy_s)
            here = judge_map(*job)
            self.same(here[1], r[1], "classes")
            self.same(here[1], rt.classes, "classes of the control loop")
            for n in ("cost", "reason", "slope", "shadow"):
                self.same(here[0][n], r[0][n], n)
        finally:
            w.close()


if __name__ == "__main__":
    unittest.main()

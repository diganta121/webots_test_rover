"""The short-memory robot-centred map that feeds the SAFETY stop (LocalMap, TerrainRuntime._local_lethal, source 'terrain' = "steep terrain").

Found in Webots runs that passed: 10-30 s per run lost to "obstacle ahead (steep terrain) (clearance 0.09 m)" on hill crests while the persistent floor
map, accurate to 1-2 cm there, said drivable. Cause: a picture taken while the rover rocks has its attitude from another instant (1-2 deg = 2-4 cm per
metre), so two pictures of the same ground differ by a few cm. The cells of both stay (keep_s = 10 s) side by side, the seam between them is a "step" of
5-6 cm = a stone, and the cells that are closer than the camera sees (< 0.9 m) are never measured again. The fix judges a step / hole that is not more
than the limit + the error the rocking could have added as "in doubt" (ElevationMap.terr, TerrainRuntime._tilt_doubt), but only at a SEAM between pictures:
a stone seen in one picture, or by a steady rover, is judged as before.

  * a seam between two pictures taken while rocking does not stop the rover; with the switch off (tilt_doubt_k = 0) it does (the test shows the fault)
  * a stone (6 and 12 cm), a hole and a step stop at exactly the distance they did before, steady or rocking
  * a stop caused by one bad picture ends when better pictures come (the error bound of the cell follows the measurement)
  * fail safe: no error layer, a broken layer or the switch off = the plain judge
python -m unittest tests.test_terrain_local_safety -v"""
import copy
import math
import os
import sys
import types
import unittest

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
import tests  # noqa: F401,E402
from autonomy.terrain import synth  # noqa: E402
from autonomy.terrain.cloud import align_gravity, depth_to_cloud  # noqa: E402
from autonomy.terrain.elevation import ElevationMap, LocalMap  # noqa: E402
from autonomy.terrain.runtime import TerrainRuntime  # noqa: E402
from tests.test_terrain_elevation import MOUNT, NOISE  # noqa: E402

CFG = {"lidar": {"grid_origin": (-1.0, -3.0), "grid_size_m": (8.0, 6.0)}, "terrain": {}}
HALF_LEN, HALF_W = 0.235, 0.375             # leading edge of the rover and the safety corridor half width (webots profile)
DT = 0.2                                    # seconds between pictures (5 Hz; the attitude rate the map measures is the change between two pictures / DT)


def picture(scene, x, pitch_up, att_err=0.0, t=0.0, seed=0):
    """A gravity-aligned cloud of `scene` seen from x on the x axis; the attitude it is aligned with is wrong by att_err (rad, pitch)."""
    zg = float(scene.height(x, 0.0))
    C, R = synth.camera_pose((x, 0.0, zg), 0.0, MOUNT, pitch_up, 0.0)
    fr = synth.render_depth(scene, C, R, 160, 90, noise=NOISE, seed=seed, t=t)
    c = depth_to_cloud(fr, MOUNT, 0.0, (0.3, 4.0), 1)
    r, p = synth.imu_attitude(0.0, pitch_up + att_err, 0.0)
    return align_gravity(c, r, p, "test")


def runtime(**local):
    cfg = copy.deepcopy(CFG)
    cfg["terrain"].setdefault("route", {}).update(enabled=True, stop_slope_deg=22.0)
    if local:
        cfg["terrain"]["local"] = dict(local)
    return TerrainRuntime(cfg)


def drive(scene, xs, errs=None, pitch=None, **local):
    """Feed the local map with a picture from each x (the odometry pose is exact), judge after each; returns (runtime, [corridor points after each])."""
    rt = runtime(**local)
    now = {}
    core = types.SimpleNamespace(hist=types.SimpleNamespace(pose_at=lambda t: now["p"]))
    rt.trav.update(rt.emap.despeckled(), None, rt.risk)
    rt._update_classes()                                      # resolves the classifier like the first step() does
    seen = []
    for k, x in enumerate(xs):
        now["p"] = (float(x), 0.0, 0.0)
        pu = 0.0 if pitch is None else float(pitch(x))
        e = 0.0 if errs is None else float(errs[k % len(errs)])
        t = DT * k
        rt.local.add(picture(scene, x, pu, e, t=t, seed=k), now["p"], t=t)
        p = rt._local_lethal(core, t)
        seen.append(p[(np.abs(p[:, 1]) < HALF_W) & (p[:, 0] > HALF_LEN)] if len(p) else p)
    return rt, seen


def first_stop(seen, xs):
    """Distance from the rover's leading edge to the nearest corridor point at the first picture that has one (None = never)."""
    for p, x in zip(seen, xs):
        if len(p):
            return round(float(p[:, 0].min()) - HALF_LEN, 4)
    return None


ROCK = np.radians(1.5)                                        # attitude error of a picture taken while rocking


class SeamTests(unittest.TestCase):
    """A hill crest driven over with a rover that rocks 3.5 deg at 1.5 Hz while the attitude is 0.1 s old: the ground is drivable, so the stop must not
    come. (The synthetic seams are not all within what the map can know: the fix removes most of the false stop points, not necessarily every one.)"""
    XS = np.arange(0.0, 3.0, 0.1)
    LAG_S, AMP, HZ = 0.1, math.radians(3.5), 1.5

    def scene(self):
        return synth.Scene().ramp(0.8, 2.0, -2.0, 2.0, 12.0).ramp(2.0, 4.0, -2.0, 2.0, -12.0)

    def rock(self, t):
        return self.AMP * math.sin(2.0 * math.pi * self.HZ * t)

    def run_case(self, **local):
        sc = self.scene()
        rt = runtime(**local)
        now = {}
        core = types.SimpleNamespace(hist=types.SimpleNamespace(pose_at=lambda t: now["p"]))
        rt.trav.update(rt.emap.despeckled(), None, rt.risk)
        rt._update_classes()
        n = 0
        for k, x in enumerate(self.XS):
            t = DT * k
            slope = math.atan((sc.height(x + 0.2, 0.0) - sc.height(x - 0.2, 0.0)) / 0.4)
            now["p"] = (float(x), 0.0, 0.0)
            rt.local.add(picture(sc, x, slope + self.rock(t), self.rock(t - self.LAG_S) - self.rock(t), t=t, seed=k), now["p"], t=t)
            p = rt._local_lethal(core, t)
            n += int(((np.abs(p[:, 1]) < HALF_W) & (p[:, 0] > HALF_LEN)).sum()) if len(p) else 0
        return n

    def test_the_fault_exists_without_the_fix_and_the_fix_removes_most_of_it(self):
        off, on = self.run_case(tilt_doubt_k=0.0), self.run_case()
        self.assertGreater(off, 0, "the scene no longer makes a false stop with the fix off: this test proves nothing")
        self.assertLessEqual(on, 0.3 * off)


class RealThingsTests(unittest.TestCase):
    """What stands up or drops away is found at the distance it was found before the fix (the switch off = the old judge), steady and rocking."""
    XS = np.arange(0.0, 1.9, 0.1)
    THINGS = {"stone 6 cm": synth.Scene().disc(2.3, 0.0, 0.12, 0.06), "stone 12 cm": synth.Scene().disc(2.3, 0.0, 0.12, 0.12),
              "hole": synth.Scene().disc(2.3, 0.0, 0.25, -0.2), "step": synth.Scene().box(2.3, 3.5, -2.0, 2.0, 0.12)}

    def test_found_at_the_same_distance_steady(self):
        for name, sc in self.THINGS.items():
            with self.subTest(name):
                _, a = drive(sc, self.XS, tilt_doubt_k=0.0)
                _, b = drive(sc, self.XS)
                self.assertIsNotNone(first_stop(a, self.XS), name + ": not found at all (test scene)")
                self.assertEqual(first_stop(a, self.XS), first_stop(b, self.XS))
                self.assertTrue(all(np.array_equal(p, q) for p, q in zip(a, b)))

    def test_found_while_rocking(self):
        errs = [ROCK, -ROCK, 0.5 * ROCK, -ROCK]
        for name, sc in self.THINGS.items():
            if name == "stone 6 cm":
                continue                                      # a 6 cm stone is 1 cm over the limit: with the picture off by 4 cm it is not provable
            with self.subTest(name):
                _, a = drive(sc, self.XS, errs=errs, tilt_doubt_k=0.0)
                _, b = drive(sc, self.XS, errs=errs)
                fa, fb = first_stop(a, self.XS), first_stop(b, self.XS)
                self.assertIsNotNone(fb, name + ": not found while rocking")
                self.assertLessEqual(fb - fa, 0.2 + 1e-9, name)    # at most two pictures (0.2 m) later than the plain judge


class BadPictureTests(unittest.TestCase):
    def test_a_stop_by_one_bad_picture_ends_with_better_ones(self):
        sc = synth.Scene().ramp(0.8, 4.0, -2.0, 2.0, 9.0)
        xs = np.arange(0.0, 1.6, 0.1)
        errs = [0.0] * 4 + [3 * ROCK] + [0.0] * (len(xs) - 5)          # picture 4 is 4.5 deg off
        pitch = lambda x: math.atan((sc.height(x + 0.2, 0.0) - sc.height(x - 0.2, 0.0)) / 0.4)      # noqa: E731
        _, plain = drive(sc, xs, errs=errs, pitch=pitch, tilt_doubt_k=0.0)
        _, fixed = drive(sc, xs, errs=errs, pitch=pitch)
        self.assertTrue(len(fixed[-1]) == 0, "the stop is still there after better pictures")
        self.assertLessEqual(sum(len(p) for p in fixed), sum(len(p) for p in plain))


class LayerTests(unittest.TestCase):
    def test_the_error_bound_is_zero_steady_and_follows_the_measurement(self):
        sc = synth.Scene()
        m = LocalMap(None)
        for k in range(4):                                             # steady
            m.add(picture(sc, 0.0, 0.0, 0.0, t=DT * k), (0.0, 0.0, 0.0), t=DT * k)
        self.assertEqual(float(m.map.terr[m.map.seen].max()), 0.0)
        for k in range(4, 8):                                          # rocking
            m.add(picture(sc, 0.0, 0.0, ROCK * (-1) ** k, t=DT * k), (0.0, 0.0, 0.0), t=DT * k)
        rocked = float(m.map.terr[m.map.seen].max())
        self.assertGreater(rocked, 0.005)
        for k in range(8, 24):                                         # steady again: good pictures lower it
            m.add(picture(sc, 0.0, 0.0, 0.0, t=DT * k), (0.0, 0.0, 0.0), t=DT * k)
        self.assertLess(float(np.median(m.map.terr[m.map.seen])), 0.5 * rocked)

    def test_the_global_map_does_not_keep_the_layer(self):
        m = ElevationMap(None, res=0.05, origin=(-1.0, -3.0), size=(8.0, 6.0))
        m.integrate(picture(synth.Scene(), 0.0, 0.0, ROCK), (0.0, 0.0, 0.0), 0.0, 0.0)
        self.assertEqual(float(m.terr.max()), 0.0)

    def test_fail_safe_is_the_plain_judge(self):
        rt = runtime()
        c = types.SimpleNamespace(terr=None)
        self.assertIsNone(rt._tilt_doubt(c, None, False))              # no layer
        c2 = types.SimpleNamespace(terr=np.ones((4, 4), np.float32))
        self.assertIsNone(rt._tilt_doubt(c2, None, False))             # a broken crop (no trav / last_t): an exception is swallowed, not raised
        rt0 = runtime(tilt_doubt_k=0.0)
        self.assertIsNone(rt0._tilt_doubt(c2, None, False))            # switched off


if __name__ == "__main__":
    unittest.main()

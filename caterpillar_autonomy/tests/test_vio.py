"""RGB-D VIO (autonomy/vio.py) on the synthetic RGB-D renderer (autonomy/vio_synth.py).

Gates (PLAN_v7 W6): translation drift < 2 % of the distance, yaw drift < 1 deg / 10 m (with the gyro prior, the simulated gyro
has noise AND a residual bias of up to 0.05 deg/s; the run without the gyro is reported and held to the translation gate only), a parked camera for 60 s drifts < 1 cm, p95 < 15 ms at 424x240.
Run: python -m unittest tests.test_vio -v      (about 2-4 min: the renderer is numpy)
Set VIO_TEST_VERBOSE=1 to print every number.
"""
import math
import os
import time
import unittest

import tests  # noqa: F401  (isolated config / data dirs)
import numpy as np

from autonomy import vio_synth as S
from autonomy.vio import DEFAULTS, RgbdVio, VioRunner, fit_plane, integrate_gyro, mount_matrix, vio_config

VERBOSE = bool(os.environ.get("VIO_TEST_VERBOSE"))


def _say(*a):
    if VERBOSE:
        print(*a, flush=True)


def _xy_err(r):
    return float(np.linalg.norm(r["est"][:2, 3] - r["truth"][:2, 3]))


def _sparse_depth(step=6):
    """Depth only on every step-th row and column: no feature has a usable window, but a plane can still be fitted."""
    def f(d):
        out = np.zeros_like(d)
        out[::step, ::step] = d[::step, ::step]
        return out
    return f


def _no_depth(d):
    return np.zeros_like(d)


class UnitTests(unittest.TestCase):
    def test_config_defaults_merge(self):
        c = vio_config({"vio": {"min_inliers": 7}})
        self.assertEqual(c["min_inliers"], 7)
        self.assertEqual(c["max_gyro_disagree_deg"], DEFAULTS["max_gyro_disagree_deg"])
        self.assertFalse(vio_config({})["use_yaw"])

    def test_integrate_gyro_constant_rate(self):
        w = 0.5
        samples = [(k / 200.0, 0.0, 0.0, w) for k in range(0, 41)]
        R = integrate_gyro(samples, 0.013, 0.113)
        ang = math.atan2(R[1, 0], R[0, 0])
        self.assertAlmostEqual(ang, w * 0.1, places=9)
        self.assertIsNone(integrate_gyro([], 0.0, 0.1))

    def test_integrate_gyro_matches_the_trajectory(self):
        scene, traj = S.make_sequence("arc")
        M = mount_matrix(S.default_dcfg())
        t0, t1 = 2.0, 2.0 + 1 / 30.0
        R = integrate_gyro(S.gyro_samples(traj, M, t0 - 0.01, t1 + 0.01), t0, t1)
        Rt = (traj.pose(t0) @ M)[:3, :3].T @ (traj.pose(t1) @ M)[:3, :3]
        err = math.degrees(np.linalg.norm(cv2_rodrigues(R.T @ Rt)))
        self.assertLess(err, 1e-3)

    def test_mount_matrix_frames(self):
        M = mount_matrix(dict(x_m=0.5, z_m=0.37, pitch_deg=90.0))      # looking straight down
        self.assertTrue(np.allclose(M[:3, :3] @ [0, 0, 1], [0, 0, -1], atol=1e-9))   # optical z = robot down
        M = mount_matrix(dict(pitch_deg=0.0))
        self.assertTrue(np.allclose(M[:3, :3] @ [1, 0, 0], [0, -1, 0]))              # optical x = robot right
        self.assertTrue(np.allclose(M[:3, :3] @ [0, 1, 0], [0, 0, -1]))              # optical y = robot down

    def test_fit_plane_from_depth(self):
        dcfg = S.default_dcfg()
        scene = S.Scene(seed=3, boxes=[])
        intr = S.d435_intr()
        g, d = scene.render(S.robot_pose(0, 0, 0, 0, 0, 0) @ mount_matrix(dcfg), intr, depth_noise=True)
        n, h, rms, k = fit_plane(d, intr)
        self.assertAlmostEqual(h, dcfg["z_m"], delta=0.005)
        pitch = math.degrees(math.atan2(-n[2], -n[1]))                     # same formula as depth.fit_floor
        self.assertAlmostEqual(pitch, dcfg["pitch_deg"], delta=0.3)

    def test_forward_step_is_robot_dx(self):
        dcfg = S.default_dcfg()
        scene = S.Scene(seed=1, boxes=S.default_boxes())
        intr = S.d435_intr()
        M = mount_matrix(dcfg)
        v = RgbdVio({"depth": dcfg})
        rs = np.random.default_rng(0)
        out = []
        for k in range(4):
            g, d = scene.render(S.robot_pose(0.01 * k, 0, 0, 0, 0, 0) @ M, intr, depth_noise=True, rng=rs)
            out.append(v.update(g, d, intr, k / 30.0, np.eye(3)))
        self.assertEqual(out[0]["reason"], "first frame")
        for r in out[1:]:
            self.assertTrue(r["ok"], r["reason"])
            self.assertEqual(r["mode"], "rgbd")
            self.assertAlmostEqual(r["dx"], 0.01, delta=0.001)
            self.assertAlmostEqual(r["dy"], 0.0, delta=0.001)
            self.assertAlmostEqual(r["dz"], 0.0, delta=0.001)
            self.assertLess(abs(math.degrees(r["dyaw"])), 0.1)
            self.assertEqual(r["cov"].shape, (6, 6))
            self.assertTrue(np.all(np.diag(r["cov"]) > 0))
            self.assertTrue(np.allclose(r["T_robot"], M @ r["T"] @ np.linalg.inv(M), atol=1e-9))
            self.assertGreater(r["quality"], 0.5)

    def test_gyro_disagreement_rejects(self):
        dcfg = S.default_dcfg()
        scene = S.Scene(seed=1, boxes=S.default_boxes())
        intr = S.d435_intr()
        M = mount_matrix(dcfg)
        v = RgbdVio({"depth": dcfg})
        bad = cv2_rot(np.array([0.0, math.radians(6.0), 0.0]))            # a 6 deg 'turn' the camera never made
        for k in range(3):
            g, d = scene.render(S.robot_pose(0.01 * k, 0, 0, 0, 0, 0) @ M, intr)
            r = v.update(g, d, intr, k / 30.0, bad if k == 2 else np.eye(3))
        self.assertFalse(r["ok"])
        self.assertIn("gyro", r["reason"])
        self.assertGreater(r["gyro_err_deg"], 4.0)

    def test_uint16_depth_and_848_input_are_downscaled(self):
        dcfg = S.default_dcfg()
        scene, traj = S.make_sequence("straight5")
        intr = S.d435_intr(848, 480)
        M = mount_matrix(dcfg)
        v = RgbdVio({"depth": dcfg})
        rs = np.random.default_rng(0)
        for k in range(12):
            g, d = scene.render(traj.pose(k / 30.0) @ M, intr, depth_noise=True, rng=rs)
            r = v.update(g, np.round(d * 1000).astype(np.uint16), intr, k / 30.0, None)
        self.assertTrue(r["ok"], r["reason"])
        self.assertAlmostEqual(r["dx"], 0.25 / 30.0, delta=0.001)
        self.assertEqual(v.prev_gray.shape, (240, 424))

    def test_garbage_input_never_raises(self):
        v = RgbdVio({"depth": S.default_dcfg()})
        intr = S.d435_intr()
        for k in range(5):
            r = v.update(np.zeros((240, 424), np.uint8), np.zeros((240, 424), np.float32), intr, k / 30.0, None)
            self.assertFalse(r["ok"])
        r = v.update(np.zeros((240, 424), np.uint8), None, intr, 1.0, None)
        self.assertFalse(r["ok"])


def cv2_rodrigues(R):
    import cv2
    return cv2.Rodrigues(R)[0].ravel()


def cv2_rot(rv):
    import cv2
    return cv2.Rodrigues(np.asarray(rv, float).reshape(3, 1))[0]


class SyntheticDriftTests(unittest.TestCase):
    """One render per frame, the VIO with and without the gyro prior on the same frames."""

    results = {}

    BIAS = (0.03, -0.03, 0.05)        # deg/s: residual gyro bias after the RealSense ZUPT estimate (W1 gate: < 0.05 deg/s)

    def _run(self, name, **kw):
        kw.setdefault("gyro_bias_dps", self.BIAS)
        scene, traj = S.make_sequence(name)
        dcfg = S.default_dcfg()
        res = S.run_variants(scene, traj, S.d435_intr(), {g: dict(vio=RgbdVio({"depth": dcfg}), gyro=g) for g in (True, False)}, **kw)
        for g, r in res.items():
            _say(f"{name} gyro={g}: len {r['length']:.2f} m, turn {r['turn_deg']:.0f} deg, pos err {100 * r['pos_err']:.2f} cm "
                 f"({r['drift_pct']} %), yaw err {r['yaw_err_deg']:.3f} deg ({r['yaw_per10m']} /10 m), fail {r['fail']}, "
                 f"modes {r['modes']}, p95 {np.percentile(r['ms'], 95):.1f} ms")
        return res

    def _gate_drive(self, res):
        for g in (True, False):
            r = res[g]
            self.assertLess(r["drift_pct"], 2.0, f"gyro={g}: translation drift {r['drift_pct']:.2f} % of {r['length']:.2f} m")
            self.assertEqual(r["fail"], 0)
        self.assertLess(res[True]["yaw_per10m"], 1.0, f"yaw drift {res[True]['yaw_per10m']:.3f} deg / 10 m")

    def test_straight_5m(self):
        self._gate_drive(self._run("straight5"))

    def test_arc(self):
        self._gate_drive(self._run("arc"))

    def test_slope_10deg(self):
        res = self._run("slope10")
        self._gate_drive(res)
        # the rover climbed: z must follow (10 deg over ~2.6 m of ramp = ~0.4 m)
        r = res[True]
        self.assertGreater(r["truth"][2, 3], 0.3)
        self.assertLess(abs(r["est"][2, 3] - r["truth"][2, 3]), 0.02 * r["length"])

    def test_pivot_360(self):
        res = self._run("pivot360")
        for g in (True, False):
            r = res[g]
            self.assertLess(abs(r["yaw_err_deg"]), 1.0, f"gyro={g}: yaw error after {r['turn_deg']:.0f} deg = {r['yaw_err_deg']:.3f} deg")
            self.assertLess(r["pos_err"], 0.02)
            self.assertEqual(r["fail"], 0)

    def test_stationary_60s_does_not_drift(self):
        res = self._run("static60")
        for g in (True, False):
            r = res[g]
            self.assertLess(r["pos_err"], 0.01, f"gyro={g}: parked camera drifted {100 * r['pos_err']:.2f} cm in 60 s")
            self.assertLess(abs(r["yaw_err_deg"]), 0.1)
            self.assertGreater(r["modes"].get("zupt", 0), 0.95 * (r["frames"] - 1), r["modes"])


class FallbackTests(unittest.TestCase):
    def test_floor_flow_with_sparse_depth(self):
        """Depth missing at every feature (sparse grid): the floor-flow fallback with the plane fitted to the depth."""
        scene, traj = S.make_sequence("straight5")
        dcfg = S.default_dcfg()
        res = S.run_variants(scene, traj, S.d435_intr(), {
            "sparse": dict(vio=RgbdVio({"depth": dcfg}), gyro=True, depth_mask=_sparse_depth())}, max_frames=301)
        r = res["sparse"]
        _say("sparse depth:", r["modes"], f"xy err {100 * _xy_err(r):.2f} cm of {r['length']:.2f} m, fail {r['fail']}")
        self.assertGreater(r["modes"].get("flow_plane", 0), 0.9 * (r["frames"] - 1), r["modes"])
        self.assertLess(_xy_err(r) / r["length"], 0.05)

    def test_plane_from_depth_beats_the_configured_mount(self):
        """The real camera sits higher and steeper than the config says: the configured flat floor gets the scale wrong,
        the floor plane fitted to the depth does not."""
        scene, traj = S.make_sequence("straight5")
        told = S.default_dcfg()
        true = dict(told, z_m=0.45, pitch_deg=26.0)
        res = S.run_variants(scene, traj, S.d435_intr(), {
            "plane": dict(vio=RgbdVio({"depth": told}), gyro=True, depth_mask=_sparse_depth()),
            "cfg": dict(vio=RgbdVio({"depth": told}), gyro=True, depth_mask=_no_depth),
            "rgbd": dict(vio=RgbdVio({"depth": told}), gyro=True)}, render_dcfg=true, max_frames=241)
        for k, r in res.items():
            _say(f"wrong mount, {k}: modes {r['modes']}, xy err {100 * _xy_err(r):.2f} cm of {r['length']:.2f} m")
        self.assertGreater(res["cfg"]["modes"].get("flow_cfg", 0), 0.9 * (res["cfg"]["frames"] - 1))
        self.assertLess(_xy_err(res["plane"]), 0.5 * _xy_err(res["cfg"]))
        self.assertLess(_xy_err(res["plane"]) / res["plane"]["length"], 0.05)


class RunnerTests(unittest.TestCase):
    def test_runner_inline_and_threaded_give_the_same_steps(self):
        dcfg = S.default_dcfg()
        intr = S.d435_intr()
        scene, traj = S.make_sequence("arc")
        M = mount_matrix(dcfg)
        frames = [scene.render(traj.pose(k / 30.0) @ M, intr) for k in range(8)]
        gyro = S.gyro_samples(traj, M, 0.0, 8 / 30.0)
        sums = {}
        for threaded in (False, True):
            run = VioRunner(RgbdVio({"depth": dcfg}), threaded=threaded)
            res = []
            for k, (g, d) in enumerate(frames):
                t = k / 30.0
                run.submit(g, d, intr, t, [s for s in gyro if s[0] <= t])
                if threaded:                                   # wait for it (the test wants every frame processed)
                    t0 = time.monotonic()
                    while (run.busy or run.job is not None) and time.monotonic() - t0 < 2.0:
                        time.sleep(0.002)
                res += run.poll()
            run.close()
            self.assertIsNone(run.error)
            self.assertEqual(len(res), 8)
            self.assertTrue(all(r["ok"] for r in res[1:]))
            self.assertTrue(all(r["gyro_err_deg"] is not None and r["gyro_err_deg"] < 0.2 for r in res[1:]))
            sums[threaded] = (sum(r["dx"] for r in res), sum(r["dyaw"] for r in res))
        self.assertAlmostEqual(sums[False][0], sums[True][0], places=6)
        self.assertAlmostEqual(sums[False][0], 0.2 * 7 / 30.0, delta=0.003)

    def test_submit_never_raises(self):
        run = VioRunner(RgbdVio({}), threaded=False)
        run.submit(None, None, None, 0.0, None)
        run.submit(np.zeros((10, 10), np.uint8), None, (10, 10, 5, 5, 5, 5), 0.1, [(0.0, "x")])
        run.close()
        self.assertTrue(True)


class EvalToolTests(unittest.TestCase):
    def test_vio_eval_reads_a_recording_directory(self):
        """tools/vio_eval.py on a small synthetic static recording in the documented file layout (npz + meta.json + imu.jsonl)."""
        import json
        import sys
        import tempfile
        sys.path.insert(0, os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), "tools"))
        import vio_eval
        root = tempfile.mkdtemp(prefix="vio_rec_")
        d = os.path.join(root, "static_a")
        os.makedirs(d)
        intr = S.d435_intr(424, 240)
        scene = S.Scene(seed=2, boxes=S.default_boxes())
        g0, d0 = scene.render_clean(mount_matrix(S.default_dcfg()), intr)
        rs = np.random.default_rng(0)
        with open(os.path.join(d, "meta.json"), "w") as f:
            json.dump(dict(depth_scale=0.001, streams=dict(ir1=dict(w=424, h=240, fx=intr[2], fy=intr[3], cx=intr[4], cy=intr[5]))), f)
        with open(os.path.join(d, "imu.jsonl"), "w") as f:
            for k in range(200 * 2):
                f.write(json.dumps(dict(t=5.0 + k / 200.0, gyro=[0.0, 0.0, 0.0])) + "\n")
        for k in range(40):
            g, dd = scene.add_noise(g0, d0, 1.5, True, rs)
            np.savez(os.path.join(d, f"{k:06d}.npz"), depth=np.round(dd * 1000).astype(np.uint16), ir1=g, t=5.0 + k / 30.0)
        rows = vio_eval.evaluate(d, {}, S.default_dcfg())
        self.assertEqual(len(rows), 2)
        for r in rows:
            self.assertEqual(r["frames"], 40)
            self.assertEqual(r["fail"], 0)
            self.assertLess(r["drift_cm"], 1.0)
            self.assertGreater(r["tracked_med"], 50)
        self.assertTrue(rows[0]["gyro"])
        self.assertEqual(vio_eval.main(["--root", os.path.join(root, "none")]), 2)


class TimingTests(unittest.TestCase):
    def test_p95_at_424x240(self):
        scene, traj = S.make_sequence("arc")
        intr = S.d435_intr()
        dcfg = S.default_dcfg()
        M = mount_matrix(dcfg)
        rs = np.random.default_rng(0)
        frames = [scene.render(traj.pose(k / 30.0) @ M, intr, depth_noise=True, rng=rs) for k in range(150)]
        best = None
        for _ in range(2):                                    # the second pass is warm (the first may share the CPU with the renders)
            v = RgbdVio({"depth": dcfg})
            r = S.run_variants(scene, traj, intr, {"v": dict(vio=v, gyro=True)}, frames=frames)["v"]
            p95 = float(np.percentile(r["ms"], 95))
            best = p95 if best is None else min(best, p95)
        _say(f"424x240 p50 {np.percentile(r['ms'], 50):.2f} ms, p95 {best:.2f} ms")
        self.assertLess(best, 15.0)


if __name__ == "__main__":
    unittest.main()

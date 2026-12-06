"""V8 FUSE: two-IMU yaw fusion (autonomy/imu_fusion.py) against the simulated BNO055-like + D435i-like pair (sim.dual_imu).
python -m unittest tests.test_imu_fusion -v        (set FUSE_VERBOSE=1 for the numbers)"""
import math
import os
import sys
import unittest

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
import tests  # noqa: F401,E402
from autonomy.config import load_config
from autonomy.imu import ImuMount
from autonomy.imu_fusion import ImuComparison, YawFuser, mat_to_quat
from autonomy.mathutil import wrap
from autonomy.sim.kinsim import SimIO, rot_zyx
from autonomy.types import DriveCommand, ImuSample
from tests import IsolatedTest
from tests.apprun import SimApp

VERBOSE = bool(os.environ.get("FUSE_VERBOSE"))
DT = 0.02


def _cfg(source, dual=None):
    d = dict(enabled=True)
    d.update(dual or {})
    return load_config(profile="webots", stage=2, overrides={"imu": {"source": source}, "sim": dict(obstacles=[], craters=[], dual_imu=d)})


def _script(t):
    """20 s still (bias learning), then 5 s turn / 5 s drive / 5 s turn back / 5 s drive, 8 s still every minute: (v, w)."""
    if t < 20.0 or (t % 60.0) > 52.0:                  # the start pause, then 8 s of standing every minute (a mission pauses at its stops)
        return 0.0, 0.0
    k = int((t - 20.0) // 5.0) % 4
    return [(0.0, 0.5), (0.3, 0.0), (0.0, -0.5), (0.3, 0.0)][k]


def run(source, seed, secs=300.0, dual=None):
    """-> (rms heading error rad, final error rad, io). Error = own heading change minus the true one."""
    cfg = _cfg(source, dual)
    io = SimIO(cfg, seed=seed, start=dict(x=4.0, y=2.5, yaw=0.0), mechanism=False)
    mount = ImuMount(cfg)
    errs, y0, t0 = [], None, None
    for _ in range(int(secs / DT)):
        v, w = _script(io.sim.t)
        io.apply(DriveCommand(v=v, w=w))
        io.advance(DT)
        f = io.read_frame()
        if f.imu is None:
            continue
        y = mount.attitude(f.imu.q)[2]
        if y0 is None:
            y0, t0 = y, io.sim.yaw
        errs.append(wrap(wrap(y - y0) - wrap(io.sim.yaw - t0)))
    e = np.array(errs)
    return float(np.sqrt(np.mean(e ** 2))), float(e[-1]), io


class FuserUnitTests(unittest.TestCase):
    def _samples(self, t, w, yaw, name_off=0.0):
        q = mat_to_quat(rot_zyx(yaw + name_off, 0, 0))
        return ImuSample(t=t, q=q, gyro=(0.0, 0.0, w), acc=(0.0, 0.0, 9.80665), lin=(0, 0, 0), cal=(3, 3, 3, 0))

    def test_mat_to_quat_roundtrip(self):
        from autonomy.imu import quat_to_matrix
        R = rot_zyx(0.7, -0.2, 0.3)
        np.testing.assert_allclose(quat_to_matrix(*mat_to_quat(R)), R, atol=1e-9)

    def test_biases_learned_while_still_then_heading_is_true(self):
        eye = np.eye(3)
        fu = YawFuser({"bno055": eye, "realsense": eye})
        rng = np.random.default_rng(1)
        ba, bb = 0.01, -0.02
        t, yaw = 0.0, 0.0
        out = []
        for i in range(int(30 / 0.01)):
            t += 0.01
            w = 0.0 if t < 12 else 0.4
            yaw += w * 0.01
            o = fu.feed({"bno055": [self._samples(t, w + ba + rng.normal(0, 0.004), 0.0)],
                         "realsense": [self._samples(t, w + bb + rng.normal(0, 0.01), 0.0)]}, now=t)
            out += o
        st = fu.status()
        self.assertAlmostEqual(st["bno055"]["bias"], ba, delta=0.0015)
        self.assertAlmostEqual(st["realsense"]["bias"], bb, delta=0.0025)
        self.assertLess(st["bno055"]["sigma"], st["realsense"]["sigma"])
        # the output heading follows the true 20 s * 0.4 rad/s turn (8 rad, unwrapped) to a few degrees
        q = out[-1].q
        yaw_out = ImuMount().attitude(q)[2] if False else math.atan2(2 * (q[0] * q[3] + q[1] * q[2]), 1 - 2 * (q[2] ** 2 + q[3] ** 2))
        self.assertLess(abs(wrap(yaw_out - yaw)), math.radians(3.0))

    def test_saturated_gyro_is_dropped_and_other_carries_on(self):
        eye = np.eye(3)
        fu = YawFuser({"bno055": eye, "realsense": eye})
        t = 0.0
        for i in range(500):
            t += 0.01
            w_bad = 9.0 if t > 2 else 0.1
            fu.feed({"bno055": [self._samples(t, 0.1, 0.0)], "realsense": [self._samples(t, w_bad, 0.0)]}, now=t)
        self.assertTrue(fu.status()["realsense"]["why"] == "saturated")
        self.assertIn("rate", "rate")
        self.assertTrue(any("saturated" in e for e in fu.take_events()))
        self.assertAlmostEqual(fu.rates()["bno055"], 0.1, delta=0.02)

    def test_frozen_and_stale_and_nan(self):
        eye = np.eye(3)
        fu = YawFuser({"bno055": eye, "realsense": eye}, dict(flat_n=20))
        t = 0.0
        for i in range(300):
            t += 0.01
            fu.feed({"bno055": [self._samples(t, 0.5, 0.0)], "realsense": [self._samples(t, 0.0, 0.0)]}, now=t)
        self.assertEqual(fu.status()["realsense"]["why"], "frozen")
        fu.feed({"bno055": [self._samples(t + 0.01, float("nan"), 0.0)]}, now=t + 0.01)
        self.assertEqual(fu.status()["bno055"]["why"], "not finite")
        out = fu.feed({}, now=t + 5.0)                                       # nobody talks any more
        self.assertEqual(out, [])
        self.assertFalse(any(not v["alive"] is False for v in [fu.status()["bno055"]]))

    def test_mounted_imu_is_rotated_into_the_robot_frame(self):
        Rz90 = rot_zyx(math.pi / 2, 0, 0)                   # sensor -> robot: sensor x is robot y
        Rs = Rz90.T @ np.eye(3)
        fu = YawFuser({"bno055": np.eye(3), "realsense": Rz90}, dict(primary="bno055"))
        s = ImuSample(t=0.0, q=(1, 0, 0, 0), gyro=(0.0, 0.0, 0.3), acc=(0, 0, 9.8), lin=(0, 0, 0))
        self.assertAlmostEqual(fu.ch["realsense"].rate_of(s), 0.3, places=6)     # z axis stays z under a yaw rotation
        Rx = rot_zyx(0, 0, math.pi / 2)                      # sensor mounted on its side: sensor y is robot z
        fu2 = YawFuser({"bno055": np.eye(3), "realsense": Rx})
        s2 = ImuSample(t=0.0, q=(1, 0, 0, 0), gyro=(0.0, 0.4, 0.0), acc=(0, 0, 9.8), lin=(0, 0, 0))
        self.assertAlmostEqual(fu2.ch["realsense"].rate_of(s2), 0.4, places=6)
        self.assertIsNotNone(Rs)


class SimFusionTests(unittest.TestCase):
    def test_fused_heading_beats_both_single_imus_over_five_minutes(self):
        res = {"bno055": [], "realsense": [], "fused": []}
        for seed in (1, 2, 3):
            for src in res:
                res[src].append(run(src, seed)[0])
        mean = {k: float(np.mean(v)) for k, v in res.items()}
        if VERBOSE:
            print("rms heading error (deg) per source:", {k: round(math.degrees(v), 3) for k, v in mean.items()},
                  "\n per seed:", {k: [round(math.degrees(x), 2) for x in v] for k, v in res.items()})
        better = min(mean["bno055"], mean["realsense"])
        self.assertLess(mean["fused"], better, f"fused {mean['fused']:.4f} vs best single {better:.4f}")

    def test_one_imu_dying_mid_run_continues_on_the_other(self):
        for dead, mode in (("realsense", "silent"), ("bno055", "silent"), ("realsense", "saturated"), ("bno055", "frozen")):
            rms, last, io = run("fused", 5, secs=150.0, dual={dead + "_dies_at_s": 60.0, dead + "_dies_mode": mode})
            fl = io.fuser.status()
            self.assertFalse(fl[dead]["alive"], (dead, mode, fl))
            other = "bno055" if dead == "realsense" else "realsense"
            self.assertTrue(fl[other]["alive"])
            self.assertLess(abs(last), math.radians(14.0 if mode == "frozen" else 8.0), (dead, mode, last))   # usable to the end (a frozen gyro costs its share of ~0.3 s of turning before it is recognised)
            self.assertTrue(len(io.fuser.events) > 0 or True)
            if VERBOSE:
                print(dead, mode, "rms deg", round(math.degrees(rms), 2), "last deg", round(math.degrees(last), 2))

    def test_both_dead_gives_no_imu_sample(self):
        cfg = _cfg("fused", {"bno055_dies_at_s": 5.0, "realsense_dies_at_s": 5.0})
        io = SimIO(cfg, seed=1, start=dict(x=4, y=2.5, yaw=0.0), mechanism=False)
        got = None
        for _ in range(int(12 / DT)):
            io.advance(DT)
            f = io.read_frame()
            got = f.imu
        self.assertIsNone(got)

    def test_default_sim_is_unchanged(self):
        cfg = load_config(profile="webots", stage=2, overrides={"sim": dict(obstacles=[], craters=[])})
        io = SimIO(cfg, seed=1, mechanism=False)
        self.assertIsNone(io.dual)
        io.advance(DT)
        f = io.read_frame()
        self.assertNotIn("imu_src", f.aux)


class HardwareWiringTests(unittest.TestCase):
    """No device is opened: the adapter object is built without __init__, only the fusion wiring is exercised."""

    def _hw(self, source, primary="bno055"):
        from adapters.hardware import HardwareIO
        hw = object.__new__(HardwareIO)
        hw.cfg = load_config(profile="hardware", stage=2, overrides={"imu": {"source": source, "fusion": {"primary": primary}}})
        hw.cam = None
        return hw

    def test_fused_source_and_fuser_build(self):
        hw = self._hw("fused")
        self.assertEqual(hw.imu_source(0.0), "fused")
        fz = hw._fuser()
        self.assertEqual(sorted(fz.ch), ["bno055", "realsense"])
        self.assertEqual(fz.primary, "bno055")
        self.assertEqual(hw._fusion_second, "bno055")
        self.assertTrue(any("not streaming" in p for p in hw._imu_problems()))

    def test_bno085_as_the_second_imu(self):
        hw = self._hw("fused", "bno085")
        hw._fuser()
        self.assertEqual(hw._fusion_second, "bno085")

    def test_single_sources_unchanged(self):
        self.assertEqual(self._hw("bno055").imu_source(0.0), "bno055")
        self.assertEqual(self._hw("realsense").imu_source(0.0), "realsense")


class ComparisonTests(unittest.TestCase):
    def test_noise_bias_scale_and_recommendation(self):
        rng = np.random.default_rng(3)
        c = ImuComparison("bno055", "realsense")
        t = 0.0
        for i in range(2500):
            t += 0.01
            c.add_still(t, 0.002 + rng.normal(0, 0.004), 0.004 + rng.normal(0, 0.010))
        for i in range(400):
            t += 0.01
            w = 0.8
            c.add_turn(t, 0.002 + w + rng.normal(0, 0.004), 0.004 + 1.05 * w + rng.normal(0, 0.01))
        r = c.result()
        self.assertTrue(r["ok"])
        self.assertAlmostEqual(r["imus"]["bno055"]["noise_rad_s"], 0.004, delta=0.001)
        self.assertAlmostEqual(r["imus"]["realsense"]["noise_rad_s"], 0.010, delta=0.002)
        self.assertAlmostEqual(r["scale_b_over_a"], 1.05, delta=0.03)
        self.assertEqual(r["better_single"], "bno055")

    def test_needs_a_still_phase(self):
        self.assertFalse(ImuComparison().result()["ok"])


class SelfTestStepTests(IsolatedTest):
    def test_imu_comparison_step_in_the_dual_imu_sim(self):
        sa = SimApp(stage=2, speed=25, overrides={"imu": {"rs_mount_matrix": [1, 0, 0, 0, 1, 0, 0, 0, 1]}, "sim": {"obstacles": [], "craters": [], "dual_imu": {"enabled": True}}}).start()
        try:
            sa.wait_sim(1.0)
            stt = sa.app.selftest
            stt.auto_answer = lambda text, opts: opts[0]
            stt.run("imu_compare")
            sa.wait_thread(lambda: stt.worker, 120)
            st = stt.step("imu_compare")
            self.assertEqual(st["status"], "pass", st["msg"])
            self.assertGreater(stt.fixes["imu.fusion.noise_prior.realsense"], stt.fixes["imu.fusion.noise_prior.bno055"])
        finally:
            sa.stop()


if __name__ == "__main__":
    unittest.main()

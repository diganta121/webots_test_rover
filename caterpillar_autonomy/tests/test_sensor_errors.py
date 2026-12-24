"""sim_errors (autonomy/sim/sensor_errors.py): disabled = the same frames, same seed = same output, each model does what it says."""
import copy
import dataclasses
import math
import unittest

import numpy as np

from tests import IsolatedTest
from tests.harness import test_overrides
from autonomy.config import load_config
from autonomy.sim.kinsim import SimIO
from autonomy.sim.sensor_errors import SensorErrors
from autonomy.types import DepthFrame, ImuSample, SensorFrame, TagObs


def make_cfg(**models):
    ov = test_overrides()
    ov["depth"] = {"enabled": True}
    ov["sim_errors"] = dict(enabled=True, **{m: v for m, v in models.items()})
    return load_config(profile="webots", stage=3, overrides=ov)


def imu(t, yaw=0.0):
    h = 0.5 * yaw
    return ImuSample(t=t, q=(math.cos(h), 0.0, 0.0, math.sin(h)), gyro=(0.0, 0.0, 0.1), acc=(0.0, 0.0, 9.8), lin=(0.0, 0.0, 0.0))


def frame(t, yaw=0.0, wheels=(0.0, 0.0, 0.0, 0.0), depth=None, image=None, lidar_ok=False):
    f = SensorFrame(t=t, imu=imu(t, yaw), imu_yaw=yaw, imu_ok=True, wheels=wheels,
                    wheel_pos=((wheels[0] + wheels[2]) / 2, (wheels[1] + wheels[3]) / 2))
    if depth is not None:
        f.depth, f.depth_new = DepthFrame(t=t, depth=depth, fx=1.0, fy=1.0), True
    if image is not None:
        f.image, f.image_new = image, True
    return f


def tag(i=1):
    return TagObs(id=i, t=0.0, p_robot=(1.0, 0.5), normal_heading=0.3, range_m=math.hypot(1.0, 0.5), bearing=math.atan2(0.5, 1.0), quality=50.0, err=0.1)


class DisabledTests(IsolatedTest):
    def test_default_config_is_off_and_simio_has_no_models(self):
        cfg = load_config(profile="webots", stage=3, overrides=test_overrides())
        self.assertFalse(cfg["sim_errors"]["enabled"])
        self.assertIsNone(SimIO(cfg, seed=3).errors)

    def test_neutral_models_give_the_same_sensor_values_as_no_models(self):
        ov = test_overrides()
        ov["depth"] = {"enabled": True}                          # same config in both runs: the depth render uses the sim's random stream
        off = SimIO(load_config(profile="webots", stage=3, overrides=ov), seed=4)
        on = SimIO(make_cfg(), seed=4)                           # enabled, every model at its neutral value
        for _ in range(40):
            off.advance(0.05)
            on.advance(0.05)
            a, b = off.read_frame(), on.read_frame()
            self.assertEqual(a.imu_yaw, b.imu_yaw)
            self.assertEqual(a.wheels, b.wheels)
            self.assertEqual(a.truth, b.truth)
            self.assertEqual(a.image is None, b.image is None)
            if a.image is not None:
                self.assertTrue(np.array_equal(a.image, b.image))
            if a.depth is not None:
                self.assertTrue(np.array_equal(a.depth.depth, b.depth.depth))


class DeterminismTests(IsolatedTest):
    def run_once(self, seed):
        cfg = make_cfg(depth=dict(dropout_frac=0.1, noise_rel=0.02), imu=dict(noise_rad=0.01), encoders=dict(count_loss_prob=0.3),
                       serial=dict(drop_prob=0.2))
        se = SensorErrors(cfg, seed)
        out = []
        for k in range(60):
            f = se.apply(frame(0.05 * k, wheels=(0.1 * k,) * 4, depth=np.full((6, 8), 2.0, np.float32)))
            out.append((f.imu_yaw, f.wheels, None if f.depth is None else f.depth.depth.tobytes()))
        return out

    def test_same_seed_same_output(self):
        self.assertEqual(self.run_once(5), self.run_once(5))

    def test_other_seed_other_output(self):
        self.assertNotEqual(self.run_once(5), self.run_once(6))

    def test_models_have_their_own_streams(self):
        a = SensorErrors(make_cfg(depth=dict(dropout_frac=0.3)), 1)
        b = SensorErrors(make_cfg(depth=dict(dropout_frac=0.3), imu=dict(noise_rad=0.5)), 1)
        d = np.full((20, 20), 2.0, np.float32)
        self.assertTrue(np.array_equal(a.apply(frame(0.0, depth=d.copy())).depth.depth, b.apply(frame(0.0, depth=d.copy())).depth.depth))


class DepthTests(IsolatedTest):
    D = np.full((40, 50), 2.0, np.float32)

    def test_dropout_makes_holes_of_about_the_fraction(self):
        f = SensorErrors(make_cfg(depth=dict(dropout_frac=0.25)), 1).apply(frame(0.0, depth=self.D.copy()))
        self.assertAlmostEqual(float(np.mean(f.depth.depth == 0.0)), 0.25, delta=0.05)

    def test_noise_changes_values_around_the_truth(self):
        a = SensorErrors(make_cfg(depth=dict(noise_rel=0.05)), 1).apply(frame(0.0, depth=self.D.copy())).depth.depth
        self.assertGreater(float(a.std()), 0.05)
        self.assertAlmostEqual(float(a.mean()), 2.0, delta=0.05)

    def test_scale_bias(self):
        f = SensorErrors(make_cfg(depth=dict(scale=1.2)), 1).apply(frame(0.0, depth=self.D.copy()))
        self.assertTrue(np.allclose(f.depth.depth, 2.4))

    def test_stale_frame_repeats_the_previous_pixels_and_stamp(self):
        se = SensorErrors(make_cfg(depth=dict(stale_prob=1.0)), 1)
        first = se.apply(frame(0.0, depth=self.D.copy()))
        self.assertEqual(first.depth.t, 0.0)                     # nothing to repeat yet
        second = se.apply(frame(1.0, depth=self.D * 0 + 3.0))
        self.assertEqual(second.depth.t, 0.0)
        self.assertTrue(np.allclose(second.depth.depth, 2.0))


class ImuTests(IsolatedTest):
    def test_gyro_bias_builds_up_a_yaw_error_and_biases_gyro_z(self):
        se = SensorErrors(make_cfg(imu=dict(gyro_bias_rad_s=0.01)), 1)
        f = se.apply(frame(10.0))
        self.assertAlmostEqual(f.imu_yaw, 0.1, places=6)
        self.assertAlmostEqual(f.imu.gyro[2], 0.11, places=6)
        qz = f.imu.q[3]
        self.assertAlmostEqual(2 * math.asin(qz), 0.1, places=6)

    def test_drift_grows_quadratically(self):
        se = SensorErrors(make_cfg(imu=dict(gyro_drift_rad_s2=0.002)), 1)
        self.assertAlmostEqual(se.apply(frame(10.0)).imu_yaw, 0.5 * 0.002 * 100, places=6)

    def test_noise_moves_yaw(self):
        se = SensorErrors(make_cfg(imu=dict(noise_rad=0.05)), 1)
        ys = [se.apply(frame(0.1 * k)).imu_yaw for k in range(50)]
        self.assertGreater(float(np.std(ys)), 0.02)

    def test_frozen_reading_keeps_the_value_but_advances_the_stamp(self):
        se = SensorErrors(make_cfg(imu=dict(freeze=True, from_s=1.0)), 1)
        se.apply(frame(0.5, yaw=0.2))
        a = se.apply(frame(1.0, yaw=0.3))
        b = se.apply(frame(2.0, yaw=0.9))
        self.assertAlmostEqual(a.imu_yaw, 0.3)
        self.assertAlmostEqual(b.imu_yaw, 0.3)
        self.assertEqual(b.imu.t, 2.0)

    def test_dropout_prob_one_gives_no_sample(self):
        f = SensorErrors(make_cfg(imu=dict(dropout_prob=1.0)), 1).apply(frame(1.0))
        self.assertIsNone(f.imu)
        self.assertIsNone(f.imu_yaw)
        self.assertFalse(f.imu_ok)

    def test_dropout_window_uses_fault_wrap_and_is_silent_inside_it(self):
        se = SensorErrors(make_cfg(imu=dict(dropout_windows=1, dropout_dur_s=4.0)), 1)
        w = se.windows[0]
        self.assertEqual(w.kind, "imu_silence")
        self.assertIsNone(se.apply(frame(w.t + 1.0)).imu)
        self.assertIsNotNone(se.apply(frame(w.t + 5.0)).imu)

    def test_window_start_is_in_the_configured_range_and_seeded(self):
        a = SensorErrors(make_cfg(imu=dict(dropout_windows=3)), 9).windows
        b = SensorErrors(make_cfg(imu=dict(dropout_windows=3)), 9).windows
        self.assertEqual([w.t for w in a], [w.t for w in b])
        self.assertTrue(all(5.0 <= w.t <= 60.0 for w in a))


class EncoderTests(IsolatedTest):
    def run_wheels(self, **enc):
        se = SensorErrors(make_cfg(encoders=enc), 1)
        out = None
        for k in range(11):
            out = se.apply(frame(0.1 * k, wheels=(0.1 * k, 0.2 * k, 0.1 * k, 0.2 * k)))
        return out

    def test_unchanged_counts_pass_through(self):
        f = self.run_wheels()
        self.assertTrue(np.allclose(f.wheels, (1.0, 2.0, 1.0, 2.0)))
        self.assertTrue(np.allclose(f.wheel_pos, (1.0, 2.0)))

    def test_dead_wheel_stays_put(self):
        f = self.run_wheels(dead_wheels=[1])
        self.assertTrue(np.allclose(f.wheels, (1.0, 0.0, 1.0, 2.0)))

    def test_wrong_sign(self):
        self.assertTrue(np.allclose(self.run_wheels(sign=-1.0).wheels, (-1.0, -2.0, -1.0, -2.0)))

    def test_wrong_counts_per_rev(self):
        self.assertTrue(np.allclose(self.run_wheels(cpr_scale=1.5).wheels, (1.5, 3.0, 1.5, 3.0)))

    def test_count_loss_drops_part_of_the_travel(self):
        f = self.run_wheels(count_loss_prob=0.5)
        self.assertLess(f.wheels[0], 1.0)
        self.assertGreater(f.wheels[0], 0.0)

    def test_the_error_starts_at_from_s_without_a_jump_in_the_counts(self):
        se = SensorErrors(make_cfg(encoders=dict(sign=-1.0, from_s=0.5)), 1)
        last = None
        for k in range(11):
            last = se.apply(frame(0.1 * k, wheels=(0.1 * k,) * 4)).wheels[0]
        self.assertAlmostEqual(last, 0.4 - 0.6, places=6)       # 4 steps forward (t < 0.5 s), then the 6 steps from 0.5 s on count backwards


class CameraTests(IsolatedTest):
    IMG = np.random.default_rng(0).integers(0, 255, (48, 64, 3), dtype=np.uint8)

    def test_freeze_repeats_the_last_image(self):
        se = SensorErrors(make_cfg(camera=dict(freeze=True, from_s=1.0)), 1)
        first = self.IMG.copy()
        se.apply(frame(0.5, image=first))
        f = se.apply(frame(2.0, image=255 - first))
        self.assertTrue(np.array_equal(f.image, first))

    def test_dim(self):
        f = SensorErrors(make_cfg(camera=dict(dim=0.5)), 1).apply(frame(0.0, image=self.IMG.copy()))
        self.assertLess(int(f.image.max()), 128)
        self.assertEqual(f.image.dtype, np.uint8)

    def test_blur_lowers_the_detail(self):
        f = SensorErrors(make_cfg(camera=dict(blur_px=7)), 1).apply(frame(0.0, image=self.IMG.copy()))
        self.assertLess(float(f.image.std()), float(self.IMG.std()) * 0.6)

    def test_blackout_window_gives_no_image_and_no_depth(self):
        se = SensorErrors(make_cfg(camera=dict(blackout_windows=1, blackout_dur_s=3.0)), 1)
        w = se.windows[0]
        self.assertEqual(w.kind, "camera_blackout")
        f = se.apply(frame(w.t + 1.0, image=self.IMG.copy(), depth=np.ones((4, 4), np.float32)))
        self.assertIsNone(f.image)
        self.assertIsNone(f.depth)


class TagTests(IsolatedTest):
    def test_miss_prob_one_drops_every_tag(self):
        self.assertEqual(SensorErrors(make_cfg(tags=dict(miss_prob=1.0)), 1).filter_tags([tag(0), tag(1)], 1.0), [])

    def test_wrong_id_comes_from_the_pool_and_differs(self):
        out = SensorErrors(make_cfg(tags=dict(wrong_id_prob=1.0, wrong_id_pool=[1, 2])), 1).filter_tags([tag(1)], 1.0)
        self.assertEqual(out[0].id, 2)

    def test_pose_noise_keeps_range_and_bearing_consistent(self):
        se = SensorErrors(make_cfg(tags=dict(pos_sigma_m=0.1, heading_sigma_rad=0.1)), 1)
        o = se.filter_tags([tag()], 1.0)[0]
        self.assertNotEqual(o.p_robot, (1.0, 0.5))
        self.assertAlmostEqual(o.range_m, math.hypot(*o.p_robot))
        self.assertAlmostEqual(o.bearing, math.atan2(o.p_robot[1], o.p_robot[0]))

    def test_neutral_returns_the_same_list(self):
        obs = [tag()]
        self.assertIs(SensorErrors(make_cfg(), 1).filter_tags(obs, 1.0)[0], obs[0])

    def test_attach_core_wraps_the_detector(self):
        class Det:
            def observe(self, image, t, want_id=None, allow_fallback=True):
                return [tag(1)]

        class Core:
            detector = Det()
        core = Core()
        se = SensorErrors(make_cfg(tags=dict(miss_prob=1.0)), 1)
        se.attach_core(core)
        self.assertEqual(core.detector.observe(None, 0.0), [])
        se.attach_core(core)                                     # twice = still one wrapper
        self.assertEqual(core.detector.observe(None, 0.0), [])


class SerialTests(IsolatedTest):
    def test_drop_loses_imu_wheels_and_lidar_together(self):
        f = frame(1.0)
        f.lidar_new = True
        f = SensorErrors(make_cfg(serial=dict(drop_prob=1.0)), 1).apply(f)
        self.assertIsNone(f.imu)
        self.assertIsNone(f.wheels)
        self.assertFalse(f.lidar_new)

    def test_delay_ticks_hands_over_old_samples(self):
        se = SensorErrors(make_cfg(serial=dict(delay_ticks=2)), 1)
        got = [se.apply(frame(0.1 * k, yaw=0.01 * k, wheels=(float(k),) * 4)) for k in range(5)]
        self.assertIsNone(got[0].imu)
        self.assertIsNone(got[1].wheels)
        self.assertAlmostEqual(got[4].imu_yaw, 0.02)
        self.assertEqual(got[4].wheels[0], 2.0)


class WindowTests(IsolatedTest):
    def test_until_s_ends_the_error(self):
        se = SensorErrors(make_cfg(depth=dict(scale=2.0, until_s=1.0)), 1)
        d = np.full((4, 4), 1.0, np.float32)
        self.assertTrue(np.allclose(se.apply(frame(0.5, depth=d.copy())).depth.depth, 2.0))
        self.assertTrue(np.allclose(se.apply(frame(1.5, depth=d.copy())).depth.depth, 1.0))

    def test_heartbeats_are_supplied_for_the_watchdog(self):
        f = SensorErrors(make_cfg(), 1).apply(frame(1.0))
        self.assertIn("imu", f.aux["beats"])


if __name__ == "__main__":
    unittest.main()

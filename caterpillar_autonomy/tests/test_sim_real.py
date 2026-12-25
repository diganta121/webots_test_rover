"""The realistic Webots mode (config `sim_real:`, sensor_errors.RealWorld, zone_eval options `real` / `real-*`): off = nothing changes, on = the stated errors,
the same seed = the same errors, and the rover is never told."""
import dataclasses
import json
import math
import os
import re
import sys
import tempfile
import unittest

import numpy as np

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, ROOT)
sys.path.insert(0, os.path.join(ROOT, "tools"))
import tests  # noqa: F401,E402
import zone_eval as Z  # noqa: E402
from adapters.fault_wrap import FaultWrap, RealWrap, maybe_wrap  # noqa: E402
from autonomy.config import deep_merge, load_config  # noqa: E402
from autonomy.sim import sensor_errors as S  # noqa: E402
from autonomy.types import DepthFrame, DriveCommand, ImuSample, SensorFrame  # noqa: E402

DT = 0.032


def cfg(*switches, seed=1, **over):
    return load_config(profile="webots", overrides=deep_merge({"sim_real": {"enabled": True, "seed": seed, "switches": list(switches)}}, over))


def floor_depth(w=212, h=120, fx=112.0, z=0.6, pitch=math.radians(12.0)):
    """Depth picture of a flat floor (z along the optical axis)."""
    v = (np.arange(h) - h / 2.0) / fx
    down = math.sin(pitch) + v * math.cos(pitch)
    d = np.where(down > 0.02, z / np.maximum(down, 0.02), 0.0)
    d = np.where(d < 6.0, d, 0.0)
    return DepthFrame(t=0.0, depth=np.repeat(d[:, None], w, 1).astype(np.float32), fx=fx, fy=fx, cx=w / 2.0, cy=h / 2.0)


class IO:
    """A perfect adapter on level ground: heading 0, wheels turning with the last command."""

    def __init__(self, pitch=0.0):
        self.n, self.cmd, self.wheel, self.estop, self.pitch = 0, DriveCommand(0.0, 0.0), np.zeros(4), False, pitch

    def read_frame(self):
        t = self.n * DT
        self.n += 1
        vl, vr = self.cmd.v - 0.3 * self.cmd.w, self.cmd.v + 0.3 * self.cmd.w
        self.wheel = self.wheel + np.array([vl, vr, vl, vr]) / 0.0845 * DT
        f = SensorFrame(t=t)
        f.imu = ImuSample(t=t, q=(math.cos(-self.pitch / 2), 0.0, math.sin(-self.pitch / 2), 0.0), gyro=(0.0, 0.0, 0.0), acc=(0.0, 0.0, 9.81))
        f.imu_yaw, f.imu_ok = 0.0, True
        f.wheels = tuple(self.wheel)
        f.wheel_pos = (self.wheel[0], self.wheel[1])
        f.image, f.image_new = np.full((4, 6, 4), self.n % 250, np.uint8), True
        f.depth, f.depth_new = dataclasses.replace(floor_depth(), t=t), True
        f.truth = (2.0, 2.0, 0.0)
        return f

    def apply(self, cmd):
        self.cmd = cmd


def tilt(q):
    w, x, y, z = q
    return math.degrees(math.atan2(2 * (w * x + y * z), 1 - 2 * (x * x + y * y))), math.degrees(math.asin(max(-1.0, min(1.0, 2 * (w * y - z * x)))))


class OffTests(unittest.TestCase):
    def test_off_by_default_and_the_adapter_is_not_touched(self):
        io = IO()
        self.assertFalse(load_config(profile="webots")["sim_real"]["enabled"])
        self.assertFalse(load_config(profile="hardware")["sim_real"]["enabled"])
        self.assertIs(maybe_wrap(io, load_config(profile="webots")), io)

    def test_switched_on_without_a_sensor_switch_frames_are_identical(self):
        a, b = IO(), maybe_wrap(IO(), cfg("walls", "tags", "slow", "mount", "start", "grip"))
        self.assertIsInstance(b, RealWrap)
        for io in (a, b):
            io.apply(DriveCommand(0.2, 0.3))
        for _ in range(20):
            f, g = a.read_frame(), b.read_frame()
            self.assertEqual(f.imu, g.imu)
            self.assertEqual((f.wheels, f.wheel_pos, f.imu_yaw, f.image_t), (g.wheels, g.wheel_pos, g.imu_yaw, g.image_t))
            self.assertEqual(f.depth.depth.tobytes(), g.depth.depth.tobytes())
            self.assertEqual(f.image.tobytes(), g.image.tobytes())

    def test_attributes_and_faults_go_through(self):
        io = IO()
        w = maybe_wrap(io, cfg("imu", faults=[{"kind": "link_loss", "t": 1.0, "dur": 1.0}]))
        self.assertIsInstance(w, FaultWrap)
        w.estop = True
        self.assertTrue(io.estop)

    def test_one_switch_changes_one_sensor_and_does_not_move_another_ones_numbers(self):
        only, both = maybe_wrap(IO(), cfg("imu")), maybe_wrap(IO(), cfg("imu", "depth"))
        plain = IO()
        for _ in range(10):
            f, g, p = only.read_frame(), both.read_frame(), plain.read_frame()
            self.assertEqual(f.imu, g.imu)
            self.assertNotEqual(f.imu, p.imu)
            self.assertEqual(f.depth.depth.tobytes(), p.depth.depth.tobytes())
            self.assertNotEqual(g.depth.depth.tobytes(), p.depth.depth.tobytes())

    def test_same_seed_same_errors_other_seed_others(self):
        def run(seed):
            io = maybe_wrap(IO(), cfg("imu", "depth", "slip", "time", seed=seed))
            io.apply(DriveCommand(0.2, 0.3))
            fs = [io.read_frame() for _ in range(25)]
            return [(f.imu.q, f.wheels, f.image_t, None if f.depth is None else f.depth.depth.tobytes()) for f in fs]
        self.assertEqual(run(3), run(3))
        self.assertNotEqual(run(3), run(4))


class SizeTests(unittest.TestCase):
    def test_imu(self):
        c = cfg("imu")["sim_real"]["imu"]
        move, still = [], []
        for seed in range(12):
            io = RealWrap(IO(), cfg("imu", seed=seed))
            T = np.array([tilt(io.read_frame().imu.q) for _ in range(300)])                   # standing: the constant error and next to no noise
            still.append(T.std(0))
            b = np.abs(T.mean(0))
            self.assertTrue(c["roll_bias_deg"][0] - 0.05 <= b[0] <= c["roll_bias_deg"][1] + 0.05, b)
            self.assertTrue(c["pitch_bias_deg"][0] - 0.05 <= b[1] <= c["pitch_bias_deg"][1] + 0.05, b)
            io.apply(DriveCommand(0.2, 0.0))
            D = np.array([tilt(io.read_frame().imu.q) for _ in range(3000)])[300:] - T.mean(0)
            move.append((D ** 2).mean(0))
            lag = int(2.0 / DT)
            x = D[:, 1] - D[:, 1].mean()
        self.assertAlmostEqual(float(np.mean(still)), c["still_err_deg"], delta=0.005)
        for k in (0, 1):
            self.assertAlmostEqual(math.sqrt(np.mean([m[k] for m in move])) / c["move_err_deg"][k], 1.0, delta=0.25)
        self.assertGreater(float((x[lag:] * x[:-lag]).mean() / (x * x).mean()), 0.2, "still alike after 2 s")
        rates = []
        for seed in range(8):
            io = RealWrap(IO(), cfg("imu", seed=seed))
            y = np.unwrap([io.read_frame().imu_yaw for _ in range(1000)])
            rates.append(abs(math.degrees(y[-1] - y[0])) / (999 * DT / 60.0))
        self.assertLess(max(rates), c["yaw_drift_deg_per_min"][1] + 0.15)
        self.assertGreater(max(rates), 1.5)

    def test_depth_noise_holes_and_patches(self):
        cc = cfg("depth")
        w = S.RealWorld(cc)
        w.patches = w.patches[:0]
        d = floor_depth()
        Zs = np.array([w.depth(d) for _ in range(60)])
        true = d.depth
        for z0 in (1.5, 3.0):
            m = np.abs(true - z0) < 0.15 * z0
            e = np.where(Zs[:, m] > 0, Zs[:, m] - w.scale * true[m], np.nan) / true[m] ** 2
            q = cc["sim_real"]["depth"]
            self.assertAlmostEqual(float(np.nanmedian(np.nanstd(e, axis=0))) / q["flicker_z2"], 1.0, delta=0.1, msg="new in every picture")
            self.assertAlmostEqual(float(np.nanstd(np.nanmean(e, axis=0))) / float(np.interp(z0, q["fixed_z"], q["fixed_k"])), 1.0, delta=0.2, msg="stays")
        mid = np.arange(212)[None, :] >= 11                                                 # (right of the blind columns)
        near, far = (true > 0.5) & (true < 2.4) & mid, (true > 3.8) & (true < 4.3) & mid
        self.assertLess(float((Zs[:, near] == 0).mean()), 0.008)
        self.assertAlmostEqual(float((Zs[:, far] == 0).mean()), 0.10, delta=0.04)
        self.assertAlmostEqual(float((Zs[:, 80:, :10] == 0).mean()), 0.68, delta=0.05)
        step = dataclasses.replace(d, depth=np.where(np.arange(212)[None, :] < 106, 1.0, 2.0).astype(np.float32) * np.ones((120, 1), np.float32))
        s = np.array([w.depth(step) == 0 for _ in range(20)])
        self.assertGreater(float(s[:, :, 105:107].mean()), 0.3)
        self.assertLess(float(s[:, :, 20:80].mean()), 0.01)
        w = S.RealWorld(cc)
        w.patches = np.array([[4.0 / 9.0, 2.5 / 5.0, 0.2]])                                 # at (4.0, 2.5)
        p = [w.depth(d, (2.5, 2.5, 0.0)) == 0 for _ in range(5)]
        self.assertGreater(int(np.all(p, 0).sum()), 20, "always missing at the same place on the ground")
        self.assertLess(int(np.all([w.depth(d, (6.5, 2.5, 0.0)) == 0 for _ in range(5)], 0)[near].sum()), 5)

    def test_min_range(self):
        w = S.RealWorld(cfg("depth"))
        z = np.full((40, 60), 0.25, np.float32)
        self.assertEqual(int((w.depth(DepthFrame(t=0.0, depth=z, fx=50.0, fy=50.0, cx=30.0, cy=20.0)) > 0).sum()), 0)

    def _slip(self, v, w, pitch=0.0, n=3000):
        out = []
        for seed in range(6):
            io = IO(pitch)
            r = RealWrap(io, cfg("slip", seed=seed))
            moved = np.zeros(2)
            for _ in range(n // 6):
                r.apply(DriveCommand(v, w))
                f = r.read_frame()
                moved += np.array([io.cmd.v - 0.3 * io.cmd.w, io.cmd.v + 0.3 * io.cmd.w]) * DT
            out.append(1.0 - moved / (np.array(f.wheel_pos) * 0.0845))
        return float(np.mean(out))

    def test_slip_straight_turning_uphill_and_the_encoders_follow_the_wheel(self):
        c = cfg("slip")["sim_real"]["slip"]
        self.assertAlmostEqual(self._slip(0.2, 0.0), c["base"], delta=0.03)
        self.assertAlmostEqual(self._slip(0.0, 0.5), c["base"] + c["turn"], delta=0.03)
        self.assertAlmostEqual(self._slip(0.2, 0.0, math.radians(10.0)), c["base"] + 10 * c["uphill_per_deg"], delta=0.03)
        self.assertAlmostEqual(self._slip(0.2, 0.0, math.radians(-10.0)), c["base"], delta=0.03)
        r = RealWrap(IO(), cfg("slip"))
        for _ in range(100):
            r.apply(DriveCommand(0.2, 0.0))
            f = r.read_frame()
        self.assertAlmostEqual(f.wheel_pos[0] * 0.0845, 0.2 * 100 * DT, delta=0.01)       # the wheel does what it was told
        for _ in range(50):
            r.apply(DriveCommand(0.0, 0.0))
            r.read_frame()
        a = r.read_frame().wheels
        r.apply(DriveCommand(0.0, 0.0))
        self.assertEqual(a, r.read_frame().wheels)

    def test_times(self):
        c = cfg("time")["sim_real"]["time"]
        io = RealWrap(IO(), cfg("time"))
        io.apply(DriveCommand(0.2, 0.0))
        lag_enc, late, last, sent, got = [], [], -1.0, {}, []
        for k in range(400):
            f = io.read_frame()
            sent[(k + 1) % 250] = f.t                                       # (the picture shows its own number)
            if k > 60:
                lag_enc.append(f.t - f.wheel_pos[0] * 0.0845 / 0.2 + DT)
                self.assertEqual(f.imu.t, f.t)
            if f.image is not None:
                self.assertLessEqual(f.image_t, f.t)
                self.assertGreater(f.image_t, last)
                last = f.image_t
                took = sent[int(f.image[0, 0, 0])]
                got.append(f.t - took)
                late.append(f.image_t - took)
        self.assertAlmostEqual(float(np.median(lag_enc)), c["encoder_s"][0], delta=0.01)
        self.assertGreater(len(late), 150)
        self.assertTrue(c["colour_s"][0] - 0.01 <= np.median(got) <= c["colour_s"][0] + 2.0 * DT, np.median(got))
        self.assertTrue(c["stamp_colour_s"][0] - 1e-6 <= np.median(late) <= c["stamp_colour_s"][1] + 1e-6, np.median(late))


class CourseTests(unittest.TestCase):
    def make(self, text, seed=1):
        return Z.make_run(Z.parse_case(text), seed, tempfile.mkdtemp())

    def test_the_plain_case_is_unchanged_and_the_real_one_is_the_same_course(self):
        a, b = self.make("easy3:9x5"), self.make("easy3:9x5:real")
        self.assertEqual(a["host"], {})
        self.assertEqual([(o["x"], o["y"]) for o in a["T"].rocks], [(o["x"], o["y"]) for o in b["T"].rocks])
        self.assertEqual((a["start"], a["dig"], a["dump"]), (b["start"], b["dig"], b["dump"]))
        self.assertEqual(a["cfg"]["camera"]["pitch_deg"], 20.0)                  # as the rover: true mount (world file) = configured mount
        self.assertIn("translation 0.2 0.16 0.6000\n      rotation 0 1 0 0.349066", a["text"])
        self.assertEqual(a["text"].count("maxTorque 100"), 4)
        c = self.make("easy3:9x5:real-imu")                                       # sensors only: the world file is the plain one
        self.assertEqual(re.sub(r"v7 terrain world \S+", "", a["text"]), re.sub(r"v7 terrain world \S+", "", c["text"]))
        self.assertEqual(c["rover"]["mission"]["zones"].pop("limits"), {"run_s": 600.0})      # (it knows how long an attempt lasts)
        self.assertEqual({k: v for k, v in a["rover"].items() if k != "world"}, {k: v for k, v in c["rover"].items() if k != "world"})

    def test_the_rover_is_told_the_field_settings_and_none_of_the_errors(self):
        r = self.make("easy3:9x5:real")
        told = json.dumps(r["rover"])
        self.assertNotIn("sim_real", told)
        self.assertEqual(r["rover"]["arena_edge"]["walls"], "acrylic")
        self.assertEqual(r["rover"]["vision"]["tag_size_m"], 0.18)
        self.assertEqual((r["rover"]["robot"]["v_max_mps"], r["rover"]["approach"]["v_max_mps"]), (0.15, 0.15))
        self.assertEqual(r["rover"]["safety"], {"margin_m": 0.08, "cmd_delay_s": 0.25})
        self.assertNotIn("pitch_deg", told)
        self.assertEqual(set(r["host"]["sim_real"]["switches"]), set(Z.REAL_SWITCHES))
        self.assertEqual(r["text"].count("transparency 0.95"), 4)
        self.assertEqual(r["text"].count("maxTorque 4\n") + r["text"].count("maxTorque 4 "), 4)
        self.assertEqual(r["text"].count("{"), r["text"].count("}"))

    def test_mounts_and_start_are_wrong_by_the_stated_amounts(self):
        c = load_config(profile="webots")["sim_real"]
        for seed in range(1, 6):
            r = self.make("easy3:9x5:real-mount:real-start", seed)
            for k in ("front", "rear"):
                m = r["hidden"]["mount"][k]
                for q in ("pitch_deg", "roll_deg", "yaw_deg", "z_m"):
                    lo, hi = c["mount"][q]
                    self.assertTrue(lo - 0.006 <= abs(m[q]) <= hi + 0.006, m)
            s, told = r["start"], r["rover"]["start_pose"]
            self.assertTrue(c["start"]["dist_m"][0] - 1e-6 <= math.hypot(told["x"] - s[0], told["y"] - s[1]) <= c["start"]["dist_m"][1] + 1e-6)
            d = abs(math.degrees(math.atan2(math.sin(told["yaw"] - s[2]), math.cos(told["yaw"] - s[2]))))
            self.assertTrue(4.99 <= d <= 8.01, d)
            z = r["rover"]["mission"]["zones"]["excavation"]
            self.assertAlmostEqual(told["x"] + z["x_m"], r["dig"][0])
        i = r["text"].index("DEF CAMERA_SLOT")
        ax = [float(v) for v in re.search(r"rotation (\S+) (\S+) (\S+) (\S+)", r["text"][i:]).groups()]
        a, (x, y, zz) = ax[3], ax[:3]
        fwd_z = (1 - math.cos(a)) * x * zz - math.sin(a) * y                                     # z of the camera's forward axis
        self.assertAlmostEqual(math.degrees(math.asin(-fwd_z)), 20.0 + r["hidden"]["mount"]["front"]["pitch_deg"], delta=0.05)

    def test_speed_cycles_time_limit_and_arm_time(self):
        import types
        r = self.make("easy3:9x5:real:real-v0.25")
        self.assertEqual((r["rover"]["robot"]["v_max_mps"], r["rover"]["approach"]["v_max_mps"]), (0.25, 0.25))
        self.assertEqual(r["rover"]["safety"], {"margin_m": 0.08, "cmd_delay_s": 0.25})
        self.assertEqual(r["host"]["mechanism"], {"sim_arm_s": 60.0, "sim_dump_s": 11.5})
        self.assertNotIn("mechanism", r["rover"])
        self.assertEqual(r["rover"]["mission"]["zones"]["limits"]["run_s"], 600.0)
        none, own = types.SimpleNamespace(cycles=None, sim_limit=None), types.SimpleNamespace(cycles=2, sim_limit=900.0)
        self.assertEqual(Z.run_length(Z.parse_case("easy3:9x5:real-v0.2"), none), (3, 600.0))
        self.assertEqual(Z.run_length(Z.parse_case("easy3:9x5:real"), own), (2, 900.0))
        zc = Z.zone_cfg()
        self.assertEqual(Z.run_length(Z.parse_case("easy3:9x5"), none), (zc["cycles"], zc["sim_limit_s"]))
        self.assertNotIn("mechanism", self.make("easy3:9x5:real-v0.2")["host"])

    def test_the_arm_seconds(self):
        """The dig as the owner timed it (2026-12-25), the same number the rover plans with, and never quicker than our arm simulation; the dump as simulated."""
        from tests.test_arm import run_dig
        c = load_config(profile="webots")
        arm, z = c["sim_real"]["arm"], c["mission"]["zones"]
        self.assertEqual(arm["dig_s"], z["clock"]["arm_dig_s"])
        self.assertGreaterEqual(arm["dig_s"], run_dig(c, "dig")[3])
        self.assertAlmostEqual(run_dig(c, "dump")[3], arm["dump_s"], delta=1.0)
        self.assertGreaterEqual(z["dig"]["timeout_s"], 1.25 * arm["dig_s"])          # else the mission gives up a healthy dig: at 60 s of 60 s it did

    def test_a_wrong_switch_is_refused(self):
        with self.assertRaises(SystemExit):
            Z.parse_case("easy3:9x5:real-magic")

    def test_no_rover_code_reads_the_block(self):
        hits = []
        for d, _s, fs in os.walk(os.path.join(ROOT, "autonomy")):
            for f in fs:
                if f.endswith(".py"):
                    with open(os.path.join(d, f), encoding="utf-8") as fh:
                        hits += [f] if "sim_real" in fh.read() else []
        self.assertEqual(hits, ["sensor_errors.py"])


if __name__ == "__main__":
    unittest.main()

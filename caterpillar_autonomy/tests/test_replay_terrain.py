"""tools/replay_terrain.py on a small made-up recording: flat floor, one box, a camera 0.66 m high looking 5 deg down, gravity on another clock."""
import math
import os
import shutil
import tempfile
import unittest

import numpy as np

from autonomy.recorder import Recorder
from autonomy.terrain import synth
from autonomy.types import DriveCommand, ImuSample, SensorFrame
from tests import IsolatedTest
from tools import replay_terrain as rt

MOUNT = dict(x_m=0.0, y_m=0.0, z_m=0.66, pitch_deg=5.0)
INTR = (96.75, 96.75, 80.0, 60.0)
T0, CLOCK = 1.8e9, 1.7e9                       # tick time (wall clock) and what lies between it and the gravity samples (monotonic clock)
GRAV_ERR = 1.5                                 # the made-up accelerometer reads the pitch this much too far down (deg)


def record(base, n=24, lag=0.1):
    """n ticks at 10 Hz, standing; the depth picture of a tick is `lag` s old."""
    scene = synth.Scene().box(1.6, 1.9, -0.15, 0.15, 0.25)
    C, R = synth.camera_pose((0.0, 0.0, 0.0), 0.0, MOUNT)
    rec = Recorder(base, {"stage": 6}, "hardware")
    down = -rt.up_in_camera(MOUNT["pitch_deg"] + GRAV_ERR, 0.0)
    for i in range(n):
        t = T0 + 0.1 * i
        d = synth.render_depth(scene, C, R, 160, 120, noise=(0.001, 0.003), seed=i, t=t - lag, intr=INTR, dt=0.02)
        f = SensorFrame(t=t, image=np.zeros((36, 64, 3), np.uint8), image_new=True, image_t=t, depth=d, depth_new=True,
                        imu_batch=[ImuSample(t=t, q=(1.0, 0.0, 0.0, 0.0), gyro=(0.0, 0.0, 0.0))], aux={"cam_gravity": (t - CLOCK, *down)})
        rec.add(f, DriveCommand(), (1.0, 2.0, 0.0))
    rec.close()
    return rec.path


class ReplayTerrainTests(IsolatedTest):
    @classmethod
    def setUpClass(cls):
        cls.dir = tempfile.mkdtemp(prefix="cat_replay_")
        cls.path = record(cls.dir)
        cls.s = rt.Streams(cls.path)

    @classmethod
    def tearDownClass(cls):
        shutil.rmtree(cls.dir, ignore_errors=True)

    def replay(self, mount, att, **kw):
        cfg = rt.hardware_config()
        m = self.s.mount()
        r = rt.Replay(self.path, self.s, cfg, rt.mount_of(cfg, mount, m), att, "still", fitted=m, **kw)
        return r, r.run([1.0])

    def test_floor_gives_the_mount(self):
        m = self.s.mount()
        self.assertEqual(m["n"], 24)
        self.assertAlmostEqual(m["z"], 0.66, delta=0.01)
        self.assertAlmostEqual(m["pitch"], 5.0, delta=0.3)
        self.assertAlmostEqual(m["roll"], 0.0, delta=0.3)
        self.assertAlmostEqual(m["d_pitch"], -GRAV_ERR, delta=0.3)

    def test_gravity_is_moved_to_the_clock_of_the_ticks(self):
        self.assertTrue(self.s.clock_split)
        self.assertAlmostEqual(self.s.gt[0], 0.0, delta=1e-3)
        self.assertAlmostEqual(self.s.gt[-1], 2.3, delta=1e-3)

    def test_flat_floor_is_drivable_and_the_box_is_not(self):
        r, pics = self.replay("fitted", "corrected")
        out = r.result()
        self.assertGreater(out["pictures"], 10)
        self.assertGreater(out["floor_m2"], 1.0)
        self.assertLess(out["height_std_m"], 0.02)
        self.assertEqual(out["false_impassable_per_m2"], 0.0)
        self.assertEqual(out["false_stop_frames"], 0.0)
        self.assertEqual(out["things"], dict(n=1, marked=1))
        self.assertEqual(len(pics), 1)
        self.assertEqual(pics[0].shape[0], 360)

    def test_a_wrong_mount_pitch_shows_with_a_body_imu(self):
        """10 deg off in the mount: a body IMU cannot cancel it, the floor comes out as a slope."""
        r, _ = self.replay("z=0.66,pitch=15", "body")
        bad = r.result()
        r, _ = self.replay("fitted", "body")
        ok = r.result()
        self.assertGreater(bad["height_std_m"], 3 * ok["height_std_m"])
        self.assertGreater(bad["medium"]["share"] + bad["hard"]["share"], 0.5)

    def test_recording_is_not_changed_and_a_cut_file_is_read(self):
        p = os.path.join(self.path, "ticks.pkl")
        size = os.path.getsize(p)
        cut = os.path.join(self.dir, "cut")
        os.makedirs(cut, exist_ok=True)
        shutil.copy(os.path.join(self.path, "meta.json"), cut)
        with open(p, "rb") as a, open(os.path.join(cut, "ticks.pkl"), "wb") as b:
            b.write(a.read(size // 2))
        self.assertGreater(len(rt.Streams(cut).fits), 5)
        self.assertEqual(os.path.getsize(p), size)

    def test_no_floor_in_the_picture(self):
        d = synth.DepthFrame(t=0.0, depth=np.zeros((120, 160), np.float32), fx=96.75, fy=96.75, cx=80.0, cy=60.0)
        self.assertIsNone(rt.fit_floor(d))
        self.assertFalse(rt.good(None))

    def test_angles_round_trip(self):
        for p, r in ((-8.0, 3.0), (0.0, 0.0), (12.0, -5.0)):
            a = rt.angles_of_up(rt.up_in_camera(p, r))
            self.assertTrue(math.isclose(a[0], p, abs_tol=1e-6) and math.isclose(a[1], r, abs_tol=1e-6))


if __name__ == "__main__":
    unittest.main()

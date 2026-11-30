"""RealSense adapter (found on the rover, D435i): the camera-size problem was appended on EVERY frame (the de-duplication prefix did
not match the message), the depth stream was only started when depth was already on at connect time (the dashboard depth switch
rebuilds the core but keeps the camera, so depth never came), and the colour stream ran at 640x480 with the WEBCAM's field of view.
A fake pyrealsense2 module stands in for the device."""
import os
import sys
import time
import types
import unittest

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
import tests  # noqa: F401,E402
import numpy as np  # noqa: E402

from autonomy.config import load_config  # noqa: E402

COLOR_MODES = {(1280, 720), (640, 480)}


def fake_rs(color_modes=COLOR_MODES, depth_ok=True):
    rs = types.ModuleType("pyrealsense2")
    rs.stream = types.SimpleNamespace(color="color", depth="depth")
    rs.format = types.SimpleNamespace(bgr8="bgr8", z16="z16")
    started = []

    class Intr:
        def __init__(self, w, h):
            self.width, self.height = w, h
            self.fx = self.fy = 0.5 * w / np.tan(np.radians(69.4) / 2)
            self.ppx, self.ppy = w / 2 + 3.0, h / 2 - 2.0

    class Config:
        def __init__(self):
            self.streams = {}

        def enable_device(self, s):
            pass

        def enable_stream(self, kind, w, h, fmt, fps):
            self.streams[kind] = (w, h, fps)

    class Frame:
        def __init__(self, a):
            self.a = a

        def get_data(self):
            return self.a

    class Frames:
        def __init__(self, col, dep):
            self.col, self.dep = col, dep

        def get_color_frame(self):
            return Frame(self.col)

        def get_depth_frame(self):
            return Frame(self.dep)

    class Profile:
        def __init__(self, streams):
            self.streams = streams

        def get_device(self):
            return types.SimpleNamespace(first_depth_sensor=lambda: types.SimpleNamespace(get_depth_scale=lambda: 0.001))

        def get_stream(self, kind):
            w, h, _ = self.streams[kind]
            return types.SimpleNamespace(as_video_stream_profile=lambda: types.SimpleNamespace(get_intrinsics=lambda: Intr(w, h)))

    class Pipeline:
        def start(self, conf):
            w, h, _ = conf.streams["color"]
            if (w, h) not in color_modes or ("depth" in conf.streams and not depth_ok):
                raise RuntimeError("Couldn't resolve requests")
            self.s = dict(conf.streams)
            started.append(self.s)
            return Profile(self.s)

        def wait_for_frames(self, ms):
            time.sleep(0.01)
            w, h, _ = self.s["color"]
            dw, dh = (w, h)                                   # after align: depth has the colour size
            return Frames(np.zeros((h, w, 3), np.uint8), np.full((dh, dw), 1500, np.uint16))

        def stop(self):
            pass

    class Align:
        def __init__(self, to):
            pass

        def process(self, fr):
            return fr

    rs.pipeline, rs.config, rs.align = Pipeline, Config, Align
    rs.started = started
    return rs


def hw_cfg(depth=False):
    ov = {"camera": {"source": "realsense", "width": 1280, "height": 720}, "depth": {"enabled": depth}}
    return load_config(profile="hardware", stage=1, overrides=ov)


class _RS(unittest.TestCase):
    rs_kw = {}

    def setUp(self):
        self.rs = fake_rs(**self.rs_kw)
        sys.modules["pyrealsense2"] = self.rs

    def tearDown(self):
        sys.modules.pop("pyrealsense2", None)

    def io(self, depth=False):
        from adapters.hardware import HardwareIO
        cfg = hw_cfg(depth)
        io = HardwareIO(cfg)
        self.assertTrue(io.connect_camera(), io.problems)
        self.addCleanup(io.cam.close)
        return cfg, io

    def frames(self, io, n=6):
        out = []
        for _ in range(n):
            time.sleep(0.03)
            out.append(io.read_frame())
        return out


class RealSenseTests(_RS):
    def test_colour_runs_at_the_vision_size_and_reports_its_factory_intrinsics(self):
        cfg, io = self.io()
        fr = [f for f in self.frames(io) if f.image is not None]
        self.assertTrue(fr)
        self.assertEqual(fr[-1].image.shape[:2], (720, 1280))
        w, h, fx, fy, cx, cy = fr[-1].aux["cam_intr"]
        self.assertEqual((w, h), (1280, 720))
        self.assertAlmostEqual(cx, 643.0)
        self.assertFalse([p for p in io.problems if "delivers" in p], io.problems)

    def test_depth_switch_after_connect_starts_depth_without_reconnecting(self):
        cfg, io = self.io(depth=False)
        self.assertFalse(any(f.depth is not None for f in self.frames(io)))
        cfg["depth"]["enabled"] = True                        # the dashboard switch: core rebuilt, IO kept
        io.rebind(cfg)
        got = [f.depth for f in self.frames(io, 10) if f.depth is not None]
        self.assertTrue(got, "depth never arrived after the switch")
        d = got[-1]
        self.assertAlmostEqual(float(np.median(d.depth)), 1.5, places=3)
        self.assertGreater(d.depth.shape[1], 100)              # not shrunk to a few dozen columns


class SmallCameraTests(_RS):
    rs_kw = dict(color_modes={(640, 480)})

    def test_unsupported_size_falls_back_and_the_problem_is_listed_once(self):
        cfg, io = self.io()
        fr = [f for f in self.frames(io, 10) if f.image is not None]
        self.assertEqual(fr[-1].image.shape[:2], (480, 640))
        same = [p for p in io.problems if "delivers" in p]
        self.assertEqual(len(same), 1, io.problems)


class NoDepthTests(_RS):
    rs_kw = dict(depth_ok=False)

    def test_colour_only_device_still_works_and_says_why_no_depth(self):
        cfg, io = self.io(depth=True)
        self.assertTrue([f for f in self.frames(io) if f.image is not None])
        self.assertTrue([p for p in io.health()["problems"] if "depth" in p.lower()], io.health()["problems"])


class CoreIntrinsicsTests(unittest.TestCase):
    def test_core_takes_the_factory_intrinsics_unless_a_calibration_file_is_set(self):
        from autonomy.core import AutonomyCore
        from autonomy.types import SensorFrame
        cfg = load_config(profile="hardware", stage=1)
        core = AutonomyCore(cfg)
        self.addCleanup(core.close)
        core.start(0.0)
        img = np.zeros((720, 1280, 3), np.uint8)
        f = SensorFrame(t=0.05, image=img, image_new=True, link_ok=True, aux={"cam_intr": (1280, 720, 920.0, 921.0, 643.0, 358.0)})
        core.step(f)
        self.assertAlmostEqual(core.cam.fx, 920.0)
        self.assertAlmostEqual(core.cam.cx, 643.0)
        self.assertEqual((core.cam.width, core.cam.height), (1280, 720))


class ProblemListTests(unittest.TestCase):
    def test_a_repeated_problem_is_listed_once(self):
        from adapters.hardware import HardwareIO
        io = HardwareIO(load_config(profile="hardware", stage=1))
        for _ in range(50):
            io._problem("camera delivers 640x480 but ...", "camera size")
        self.assertEqual(len(io.problems), 1)


class DashboardQuietTests(unittest.TestCase):
    def test_a_browser_dropping_the_connection_prints_nothing(self):
        import io
        import contextlib
        from autonomy.dashboard import _Server
        srv = _Server.__new__(_Server)
        err = io.StringIO()
        with contextlib.redirect_stderr(err):
            try:
                raise ConnectionAbortedError(10053, "aborted by the software in your host machine")
            except ConnectionAbortedError:
                srv.handle_error(None, ("127.0.0.1", 1))
        self.assertEqual(err.getvalue(), "")


if __name__ == "__main__":
    unittest.main()

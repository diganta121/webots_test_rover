"""RealSense adapter (found on the rover, D435i): the camera-size problem was appended on EVERY frame (the de-duplication prefix did
not match the message), the depth stream was only started when depth was already on at connect time (the dashboard depth switch
rebuilds the core but keeps the camera, so depth never came), and the colour stream ran at 640x480 with the WEBCAM's field of view.
v7 (HW-02 / HW-03): native depth with its own intrinsics through the post-processing chain, the VIO gray image registered to the depth,
the D435i IMU on its own callback pipeline (bias from still periods, Mahony fusion), imu.source switching in the hardware adapter.
A fake pyrealsense2 module stands in for the device."""
import math
import os
import sys
import threading
import time
import types
import unittest

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
import tests  # noqa: F401,E402
import numpy as np  # noqa: E402

from autonomy.config import load_config  # noqa: E402

COLOR_MODES = {(1280, 720), (640, 480)}
G = 9.80665


def fake_rs(color_modes=COLOR_MODES, depth_ok=True, ir_ok=True, imu_ok=True, gravity=(0.0, -G, 0.0), gyro_bias=(0.002, -0.001, 0.0015),
            gyro_rate=(0.0, 0.0, 0.0), imu_hz=(100, 200), usb="3.2"):
    """A stand-in for pyrealsense2: video pipeline (colour / depth / IR1), a callback IMU pipeline (accel + gyro motion frames, global
    time domain), post-processing filters (decimation really shrinks the frame and its intrinsics; the others are recorded), sensor
    options. rs.unplugged = True makes every pipeline fail like a device that dropped off USB; rs.imu_dead silences the motion module."""
    rs = types.ModuleType("pyrealsense2")
    rs.unplugged = False
    rs.imu_dead = False
    rs.stream = types.SimpleNamespace(color="color", depth="depth", infrared="infrared", accel="accel", gyro="gyro")
    rs.format = types.SimpleNamespace(bgr8="bgr8", z16="z16", y8="y8", motion_xyz32f="motion_xyz32f")
    rs.timestamp_domain = types.SimpleNamespace(global_time="timestamp_domain.global_time")
    rs.option = types.SimpleNamespace(**{k: k for k in ("visual_preset", "emitter_enabled", "laser_power", "filter_magnitude", "min_distance",
                                                         "max_distance", "filter_smooth_alpha", "filter_smooth_delta", "holes_fill",
                                                         "emitter_on_off", "enable_auto_exposure", "exposure", "gain")})
    rs.frame_metadata_value = types.SimpleNamespace(frame_emitter_mode="frame_emitter_mode")
    rs.camera_info = types.SimpleNamespace(usb_type_descriptor="usb_type_descriptor")
    started, filter_calls, options, imu_pipes, color_options = [], [], {}, [], {}
    rs.started, rs.filter_calls, rs.options, rs.imu_pipes, rs.color_options = started, filter_calls, options, imu_pipes, color_options
    rs.gravity, rs.gyro_bias, rs.gyro_rate = gravity, gyro_bias, gyro_rate

    class Intr:
        def __init__(self, w, h, fx=None, cx=None, cy=None):
            self.width, self.height = w, h
            self.fx = self.fy = fx if fx is not None else 0.5 * w / np.tan(np.radians(69.4) / 2)
            self.ppx = cx if cx is not None else w / 2 + 3.0
            self.ppy = cy if cy is not None else h / 2 - 2.0

    class VProfile:
        def __init__(self, kind, intr):
            self.kind, self.intr = kind, intr

        def as_video_stream_profile(self):
            return self

        def get_intrinsics(self):
            return self.intr

        def stream_type(self):
            return self.kind

    class Config:
        def __init__(self):
            self.streams = {}

        def enable_device(self, s):
            pass

        def enable_stream(self, kind, *a):
            if kind in ("accel", "gyro"):
                self.streams[kind] = (a[1],)                      # (fmt, fps)
            elif kind == "infrared":
                self.streams[kind] = (a[1], a[2], a[4])           # (index, w, h, fmt, fps)
            else:
                self.streams[kind] = (a[0], a[1], a[3])

    class Frame:
        def __init__(self, a, kind="color", intr=None, t_ms=None, emitter=1):
            self.a, self.kind, self.intr, self.emitter = a, kind, intr, emitter
            self.t_ms = time.time() * 1000.0 - 30.0 if t_ms is None else t_ms

        def supports_frame_metadata(self, m):
            return m == "frame_emitter_mode"

        def get_frame_metadata(self, m):
            return self.emitter

        def get_data(self):
            return self.a

        def get_profile(self):
            return VProfile(self.kind, self.intr)

        def get_timestamp(self):
            return self.t_ms

        def get_frame_timestamp_domain(self):
            return rs.timestamp_domain.global_time

    class Frames:
        def __init__(self, col, dep, ir=None, dintr=None, cintr=None, emitter=1):
            self.col, self.dep, self.ir, self.dintr, self.cintr, self.emitter = col, dep, ir, dintr, cintr, emitter
            self.t_ms = time.time() * 1000.0 - 30.0

        def get_color_frame(self):
            return Frame(self.col, "color", self.cintr, self.t_ms)

        def get_depth_frame(self):
            return Frame(self.dep, "depth", self.dintr, self.t_ms, self.emitter)

        def get_infrared_frame(self, i=1):
            return Frame(self.ir, "infrared", self.dintr, self.t_ms, self.emitter)

    class Profile:
        def __init__(self, streams):
            self.streams = streams

        def get_device(self):
            def setopt(o, v):
                options[o] = v
            sensor = types.SimpleNamespace(get_depth_scale=lambda: 0.001, set_option=setopt)
            color = types.SimpleNamespace(set_option=lambda o, v: color_options.__setitem__(o, v))
            return types.SimpleNamespace(first_depth_sensor=lambda: sensor, first_color_sensor=lambda: color,
                                         supports=lambda k: usb is not None, get_info=lambda k: usb)

        def get_stream(self, kind):
            if kind in ("accel", "gyro"):
                return types.SimpleNamespace(get_extrinsics_to=lambda other: types.SimpleNamespace(rotation=[1, 0, 0, 0, 1, 0, 0, 0, 1],
                                                                                                   translation=[0, 0, 0]))
            w, h, _ = self.streams[kind]
            return VProfile(kind, Intr(w, h))

    class MotionData:
        def __init__(self, v):
            self.x, self.y, self.z = v

    class MotionFrame(Frame):
        def is_frameset(self):
            return False

        def is_motion_frame(self):
            return True

        def as_motion_frame(self):
            return self

        def get_motion_data(self):
            return MotionData(self.a)

    class Pipeline:
        def start(self, conf, callback=None):
            s = dict(conf.streams)
            if "accel" in s or "gyro" in s:
                if not imu_ok or rs.unplugged or (s["accel"][0], s["gyro"][0]) != tuple(imu_hz):
                    raise RuntimeError("Couldn't resolve requests")
                self.s, self.cb, self.run = s, callback, True
                imu_pipes.append(self)
                threading.Thread(target=self._imu, daemon=True).start()
                return Profile(s)
            w, h, _ = s["color"]
            if (w, h) not in color_modes or ("depth" in s and not depth_ok) or ("infrared" in s and not ir_ok) or rs.unplugged:
                raise RuntimeError("Couldn't resolve requests")
            self.s = s
            started.append(self.s)
            self.prof = Profile(s)
            return self.prof

        def get_active_profile(self):
            return self.prof

        def _imu(self):
            ah, gh = self.s["accel"][0], self.s["gyro"][0]
            t0 = time.time()
            na = ng = 0
            while self.run:
                time.sleep(0.004)
                if rs.unplugged or rs.imu_dead:
                    continue
                el = time.time() - t0
                while na < el * ah:
                    na += 1
                    self.cb(MotionFrame(rs.gravity, "accel", None, (t0 + na / ah) * 1000.0))
                while ng < el * gh:
                    ng += 1
                    g = tuple(b + r for b, r in zip(rs.gyro_bias, rs.gyro_rate))
                    self.cb(MotionFrame(g, "gyro", None, (t0 + ng / gh) * 1000.0))

        def wait_for_frames(self, ms):
            time.sleep(0.01)
            if rs.unplugged or getattr(self, "dead", False):
                self.dead = True                              # librealsense: a pipeline never recovers once its device dropped
                raise RuntimeError("Frame didn't arrive within 2000")
            w, h, _ = self.s["color"]
            dw, dh = (self.s["depth"][:2]) if "depth" in self.s else (w, h)
            self.n = getattr(self, "n", 0) + 1
            em = 1 if not options.get("emitter_on_off") else self.n % 2       # interleave: on / off frames alternate
            if options.get("emitter_enabled") == 0.0:
                em = 0
            ir = None
            if "infrared" in self.s:
                ir = np.full((dh, dw), 40 if em else 20, np.uint8)
                if em:
                    ir[::6, ::6] = 250                        # the dot pattern
            return Frames(np.zeros((h, w, 3), np.uint8), np.full((dh, dw), 1500 if em else 1600, np.uint16), ir, Intr(dw, dh), Intr(w, h), em)

        def stop(self):
            self.run = False

    class Align:
        def __init__(self, to):
            self.to = to

        def process(self, fr):
            if self.to == "color":                            # depth resampled to the colour size
                h, w = fr.col.shape[:2]
                return Frames(fr.col, np.full((h, w), 1500, np.uint16), None, Intr(w, h), fr.cintr)
            h, w = fr.dep.shape                               # colour resampled to the depth size
            return Frames(np.zeros((h, w, 3), np.uint8), fr.dep, None, fr.dintr, fr.dintr)

    class Filter:
        name = "filter"

        def __init__(self, *a):
            self.opts = {}

        def set_option(self, o, v):
            self.opts[o] = v

        def process(self, f):
            filter_calls.append(self.name)
            return f

    class Decimation(Filter):
        name = "decimation"

        def process(self, f):
            filter_calls.append(self.name)
            k = int(self.opts.get("filter_magnitude", 2))
            a = f.a[::k, ::k]
            i = f.intr
            return Frame(a, f.kind, Intr(a.shape[1], a.shape[0], i.fx / k, i.ppx / k, i.ppy / k), f.t_ms)

    def named(n):
        return type(n, (Filter,), {"name": n})

    rs.decimation_filter = Decimation
    rs.threshold_filter, rs.spatial_filter = named("threshold"), named("spatial")
    rs.temporal_filter, rs.hole_filling_filter = named("temporal"), named("hole_filling")
    rs.disparity_transform = lambda to_disp: named("to_disparity" if to_disp else "to_depth")()
    rs.pipeline, rs.config, rs.align = Pipeline, Config, Align
    return rs


def hw_cfg(depth=False, rs=None, imu_source=None, **depth_kw):
    ov = {"camera": {"source": "realsense", "width": 1280, "height": 720}, "depth": dict(enabled=depth, **depth_kw)}
    if rs:
        ov["depth"]["realsense"] = rs
    if imu_source:
        ov["imu"] = {"source": imu_source}
    return load_config(profile="hardware", stage=1, overrides=ov)


def wait_for(cond, secs=3.0):
    t = time.time()
    while time.time() - t < secs:
        if cond():
            return True
        time.sleep(0.02)
    return cond()


class _RS(unittest.TestCase):
    rs_kw = {}

    def setUp(self):
        self.rs = fake_rs(**self.rs_kw)
        sys.modules["pyrealsense2"] = self.rs

    def tearDown(self):
        sys.modules.pop("pyrealsense2", None)

    def io(self, depth=False, **kw):
        from adapters.hardware import HardwareIO
        cfg = hw_cfg(depth, **kw)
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
        self.assertAlmostEqual(float(np.nanmedian(d.depth)), 1.5, places=3)
        self.assertGreater(d.depth.shape[1], 100)              # not shrunk to a few dozen columns

    def test_image_time_is_the_capture_time_not_the_read_time(self):
        cfg, io = self.io()
        f = [f for f in self.frames(io) if f.image is not None][-1]
        self.assertLess(f.image_t, f.t - 0.02)                 # the fake stamps frames 30 ms before they are handed over
        self.assertGreater(f.image_t, f.t - 1.0)


class AbsentTests(unittest.TestCase):
    """pipeline.start() waits 15 s for a missing camera, times 9 modes: the web page of main_real.py stayed away for two minutes."""

    def rs(self, *serials):
        rs = types.ModuleType("pyrealsense2")
        rs.camera_info = types.SimpleNamespace(serial_number="serial_number")
        devs = [types.SimpleNamespace(get_info=lambda k, s=s: s) for s in serials]
        rs.context = lambda: types.SimpleNamespace(query_devices=lambda: devs)
        return rs

    def test_a_missing_camera_is_reported_before_any_pipeline_starts(self):
        from adapters.realsense import absent
        self.assertIn("no RealSense", absent(self.rs(), wait_s=0.0))
        self.assertIn("not connected", absent(self.rs("111"), "222", wait_s=0.0))
        self.assertIsNone(absent(self.rs("111"), wait_s=0.0))
        self.assertIsNone(absent(self.rs("111", "222"), "222", wait_s=0.0))


class NativeDepthTests(_RS):
    """Depth for mapping = the native depth stream through the filter chain, with ITS OWN intrinsics (not the colour ones)."""

    def test_native_depth_is_decimated_and_carries_its_own_intrinsics(self):
        cfg, io = self.io(depth=True, rs={"width": 848, "height": 480})
        fr = [f for f in self.frames(io, 10) if f.depth is not None]
        self.assertTrue(fr)
        d = fr[-1].depth
        self.assertEqual(d.depth.shape, (240, 424))
        fx_raw = 0.5 * 848 / np.tan(np.radians(69.4) / 2)
        self.assertAlmostEqual(d.fx, fx_raw / 2, places=3)
        self.assertAlmostEqual(d.cx, (848 / 2 + 3.0) / 2, places=3)
        self.assertLess(d.t, fr[-1].t)                         # capture time
        self.assertEqual(self.rs.started[-1]["depth"][:2], (848, 480))

    def test_default_is_the_numpy_fast_path(self):
        cfg, io = self.io(depth=True, rs={"width": 848, "height": 480, "filters": {"threshold": [0.2, 1.55]}})
        f = [f for f in self.frames(io, 8) if f.depth is not None][-1]
        self.assertEqual(self.rs.filter_calls, [])             # no librealsense filter call at all
        self.assertEqual(io.cam.status()["filters"], ["stride2_numpy", "threshold_numpy"])
        self.assertEqual(f.depth.depth.shape, (240, 424))
        fx_raw = 0.5 * 848 / np.tan(np.radians(69.4) / 2)
        self.assertAlmostEqual(f.depth.fx, fx_raw / 2, places=4)
        self.assertAlmostEqual(f.depth.cx, (848 / 2 + 3.0) / 2, places=4)   # stride: exact scaling of the raw intrinsics
        self.assertTrue(np.isfinite(f.depth.depth).all())       # 1.5 m inside [0.2, 1.55]
        cfg["depth"]["realsense"]["filters"]["threshold"] = [0.2, 1.4]
        io.rebind(cfg)
        f = [f for f in self.frames(io, 8) if f.depth is not None][-1]
        self.assertTrue(np.isnan(f.depth.depth).all())          # 1.5 m now beyond the threshold

    def test_librealsense_chain_order_and_hole_filling_off(self):
        cfg, io = self.io(depth=True, rs={"filters": {"decimation_mode": "median", "spatial": {"alpha": 0.5}}})
        self.frames(io, 6)
        names = [n for n, _ in io.cam.chain]
        self.assertEqual(names, ["decimation", "threshold", "to_disparity", "spatial", "to_depth"])
        self.assertNotIn("hole_filling", self.rs.filter_calls)
        self.assertNotIn("temporal", self.rs.filter_calls)
        self.assertIn("spatial", io.cam.status()["filter_ms"])

    def test_filters_presets_and_emitter_come_from_config(self):
        rs = {"visual_preset": "high_accuracy", "emitter": 0, "laser_power": 240,
              "filters": {"decimation": 0, "spatial": None, "temporal": {"alpha": 0.3, "delta": 20, "persistence": 0}, "hole_filling": 2}}
        cfg, io = self.io(depth=True, rs=rs)
        self.frames(io, 6)
        self.assertEqual([n for n, _ in io.cam.chain], ["threshold", "to_disparity", "temporal", "to_depth", "hole_filling"])
        self.assertEqual(self.rs.options, {"emitter_on_off": 0.0, "visual_preset": 3.0, "emitter_enabled": 0.0, "laser_power": 240.0})
        tmp = dict(io.cam.chain)["temporal"]
        self.assertEqual(tmp.opts["filter_smooth_alpha"], 0.3)
        f = [f for f in self.frames(io, 6) if f.depth is not None][-1]
        self.assertEqual(f.depth.depth.shape, (480, 640))     # no decimation: the yaml's 640x480 depth stream as it is

    def test_vio_gray_is_ir1_registered_to_the_depth(self):
        cfg, io = self.io(depth=True, rs={"width": 848, "height": 480})
        fr = [f for f in self.frames(io, 10) if f.depth is not None]
        self.assertTrue(fr)
        for f in fr:
            t, g, intr, kind = f.aux["rs_gray"]
            self.assertEqual(kind, "ir1_dots")                 # emitter on (default without the VIO): the gray carries the dots
            self.assertEqual(g.dtype, np.uint8)
            self.assertEqual(g.shape, (480, 848))
            self.assertEqual(intr[:2], (848, 480))
            k = g.shape[1] // f.depth.depth.shape[1]            # integer stride: depth pixel (u, v) = gray pixel (k u, k v)
            self.assertEqual(g.shape[0] // f.depth.depth.shape[0], k)
            self.assertAlmostEqual(intr[2] / k, f.depth.fx, places=3)
            self.assertAlmostEqual(t, f.depth.t, places=6)

    def test_interleave_gives_dot_free_gray_and_depth_from_emitter_on_frames(self):
        cfg, io = self.io(depth=True, rs={"width": 848, "height": 480, "emitter": "interleave"})
        self.assertEqual(self.rs.options.get("emitter_on_off"), 1.0)
        fr = [f for f in self.frames(io, 16) if f.depth is not None and "rs_gray" in f.aux]
        self.assertTrue(fr)
        for f in fr:
            self.assertAlmostEqual(float(np.nanmedian(f.depth.depth)), 1.5, places=3)   # only emitter-ON depth (the fake: OFF = 1.6 m)
            t, g, intr, kind = f.aux["rs_gray"]
            self.assertEqual(kind, "ir1")
            self.assertEqual(int(g.max()), 20)                 # no dots
            self.assertLessEqual(t, f.depth.t)

    def test_emitter_auto_follows_the_vio_switch_and_changes_live(self):
        cfg, io = self.io(depth=True)
        self.assertEqual(self.rs.options.get("emitter_on_off"), 0.0)
        cfg["vio"] = {"enabled": True}
        cfg["depth"]["realsense"]["filters"] = {"decimation": 4}
        io.rebind(cfg)
        self.assertEqual(self.rs.options.get("emitter_on_off"), 1.0)
        self.assertTrue(io.cam.interleave)
        self.assertEqual([n for n, _ in io.cam.chain][0], "decimation")
        self.assertEqual(dict(io.cam.chain)["decimation"].opts["filter_magnitude"], 4)
        f = [f for f in self.frames(io, 16) if f.depth is not None and "rs_gray" in f.aux][-1]
        self.assertEqual(f.aux["rs_gray"][3], "ir1")

    def test_colour_vio_image_is_resampled_to_the_depth_grid(self):
        cfg, io = self.io(depth=True, rs={"width": 848, "height": 480, "vio_image": "color"})
        self.assertNotIn("infrared", self.rs.started[-1])     # no IR stream needed
        f = [f for f in self.frames(io, 10) if f.depth is not None][-1]
        t, g, intr, kind = f.aux["rs_gray"]
        self.assertEqual((kind, g.shape), ("color", (480, 848)))

    def test_align_to_colour_keeps_the_old_path(self):
        cfg, io = self.io(depth=True, rs={"align_to_color": True})
        f = [f for f in self.frames(io, 10) if f.depth is not None][-1]
        self.assertEqual(f.depth.depth.shape, (360, 640))     # colour 1280x720, stride 2
        self.assertAlmostEqual(f.depth.cx, 643.0 / 2)
        self.assertEqual(f.aux["rs_gray"][3], "color")
        self.assertEqual(self.rs.filter_calls, [])            # no filters on the aligned path

    def test_no_ir_stream_still_gives_depth(self):
        self.rs = fake_rs(ir_ok=False)
        sys.modules["pyrealsense2"] = self.rs
        cfg, io = self.io(depth=True)
        f = [f for f in self.frames(io, 10) if f.depth is not None][-1]
        self.assertNotIn("rs_gray", f.aux)
        self.assertNotIn("infrared", self.rs.started[-1])


class ImuTests(_RS):
    def _ready(self, io):
        return wait_for(lambda: io.cam.imu_alive() and io.cam.fusion.bias_src == "still", 4.0)

    def test_realsense_imu_feeds_the_frame_with_bias_removed(self):
        cfg, io = self.io(imu_source="realsense")
        self.assertTrue(self._ready(io), io.cam.imu_status())
        io.read_frame()
        time.sleep(0.25)
        f = io.read_frame()
        self.assertEqual(f.aux["imu_src"], "realsense")
        self.assertGreater(len(f.imu_batch), 25)               # ~200 Hz gyro: every sample, oldest first
        ts = [s.t for s in f.imu_batch]
        self.assertEqual(ts, sorted(ts))
        s = f.imu
        self.assertEqual(s.cal, (3, 3, 3, 0))
        self.assertTrue(f.imu_ok)
        self.assertLess(max(abs(x) for x in s.gyro), 1e-4)     # the fake's bias is gone
        self.assertAlmostEqual(np.linalg.norm(s.acc), G, places=3)
        t, gx, gy, gz = f.aux["cam_gravity"]
        self.assertAlmostEqual(gy, 1.0, places=2)              # level camera: gravity points down = +y optical
        self.assertLess(abs(t - f.t), 1.0)
        bias = io.cam.imu_status()["bias_dps"]
        self.assertAlmostEqual(bias[0], math.degrees(0.002), places=3)

    def test_auto_prefers_the_realsense_imu_and_falls_back_to_the_bno055(self):
        cfg, io = self.io(imu_source="auto")
        self.assertTrue(self._ready(io))
        self.assertEqual(io.read_frame().aux["imu_src"], "realsense")
        self.rs.imu_dead = True
        time.sleep(0.7)
        f = io.read_frame()
        self.assertEqual(f.aux["imu_src"], "bno055")
        self.assertIsNone(f.imu)                                # no BNO055 here: nothing, and never a held RealSense sample

    def test_missing_key_uses_realsense_when_no_bno_source_is_connected(self):
        cfg, io = self.io()
        io.cfg["imu"].pop("source", None)
        self.assertTrue(self._ready(io))
        f = io.read_frame()
        self.assertEqual(f.aux["imu_src"], "realsense")
        self.assertEqual(io.raw_imu()["src"], "realsense")
        self.assertIn("cam_gravity", f.aux)                     # the camera gravity is delivered whatever drives the heading

    def test_bno_source_stays_selected_when_a_bno_capable_board_is_connected(self):
        cfg, io = self.io()
        io.cfg["imu"]["source"] = "bno055"
        io.sensor_link = object()
        self.assertTrue(self._ready(io))
        self.assertEqual(io.imu_source(), "bno055")

    def test_bno_source_falls_back_when_board_reports_no_imu(self):
        cfg, io = self.io()
        io.cfg["imu"]["source"] = "bno055"
        io.sensor_link = object()
        io.stream.caps["imu"] = "0"
        self.assertTrue(self._ready(io))
        self.assertEqual(io.imu_source(), "realsense")

    def test_realsense_imu_wanted_but_silent_is_a_problem(self):
        self.rs = fake_rs(imu_ok=False)
        sys.modules["pyrealsense2"] = self.rs
        cfg, io = self.io(imu_source="realsense")
        io.cfg["imu"]["source"] = "realsense"
        io.cfg["features"]["imu"] = True
        self.frames(io, 3)
        health = io.health()
        self.assertTrue([p for p in health["problems"] if "RealSense IMU" in p],
                        dict(problems=health["problems"], cfg_source=io.cfg["imu"]["source"],
                             feature=io.cfg["features"].get("imu"), imu_note=io.cam.imu_note,
                             imu_alive=io.cam.imu_alive(), direct=io._imu_problems()))
        self.assertTrue(io.cam.ok)                              # the camera still works

    def test_imu_restarts_when_it_goes_silent(self):
        cfg, io = self.io(imu_source="realsense")
        self.assertTrue(self._ready(io))
        n0 = len(self.rs.imu_pipes)
        self.rs.imu_dead = True                                 # silent > 2 s while the video runs: a new IMU pipeline
        self.assertTrue(wait_for(lambda: len(self.rs.imu_pipes) > n0, 5.0))
        self.assertFalse(io.cam.imu_alive())
        self.rs.imu_dead = False
        self.assertTrue(wait_for(io.cam.imu_alive, 2.0))

    def test_tilted_camera_gives_a_level_robot_through_the_derived_mount(self):
        from adapters.realsense import rs_imu_mount
        from autonomy.imu import ImuMount
        p = math.radians(20.0)                                 # camera looks 20 deg down; robot level
        up_cam = np.array([0.0, -math.cos(p), -math.sin(p)])   # world up in the optical frame (y down, z forward: z points 20 deg down)
        self.rs.gravity = tuple(G * up_cam)
        cfg, io = self.io(imu_source="realsense", pitch_deg=20.0, roll_deg=0.0)
        self.assertTrue(self._ready(io))
        time.sleep(0.3)
        f = io.read_frame()
        m = ImuMount()
        m.set(rs_imu_mount(cfg, io.cam.R_cam_imu))
        roll, pitch, _ = m.attitude(f.imu.q)
        self.assertLess(abs(math.degrees(roll)), 0.5)
        self.assertLess(abs(math.degrees(pitch)), 0.5)


class HealthTests(_RS):
    def test_rate_heartbeat_and_kind_are_reported(self):
        cfg, io = self.io()
        self.frames(io, 15)
        cam = io.health()["camera"]
        self.assertGreater(cam["fps"], 10.0, cam)
        self.assertEqual(cam["actual"]["width"], 1280)
        self.assertIn("camera", io.heartbeats())
        h = io.health()
        self.assertIn("imu", h)
        self.assertIn("rates_hz", h["imu"]["realsense"])

    def test_a_usb_drop_restarts_the_pipeline(self):
        cfg, io = self.io()
        self.frames(io, 4)
        self.rs.unplugged = True
        time.sleep(0.6)
        self.assertFalse(io.cam.ok)
        self.assertIn("RealSense", " ".join(io.health()["problems"]))
        n0 = len(self.rs.started)
        self.rs.unplugged = False                             # plugged back in: a NEW pipeline must be started
        t = time.time()
        while time.time() - t < 8 and not io.cam.ok:
            time.sleep(0.1)
        self.assertTrue(io.cam.ok, io.cam.error)
        self.assertGreater(len(self.rs.started), n0)
        self.assertTrue(wait_for(io.cam.imu_alive, 3.0))       # the IMU pipeline came back with it


class SmallCameraTests(_RS):
    rs_kw = dict(color_modes={(640, 480)})

    def test_unsupported_size_falls_back_and_the_problem_is_listed_once(self):
        cfg, io = self.io()
        fr = [f for f in self.frames(io, 10) if f.image is not None]
        self.assertEqual(fr[-1].image.shape[:2], (480, 640))
        same = [p for p in io.problems if "delivers" in p]
        self.assertEqual(len(same), 1, io.problems)


class Usb2Tests(_RS):
    """Found in the rover log of 2026-12-14: colour came at 640x480 (USB 2: no 1280x720 at 30 fps with depth) and the problem told the
    owner to lower camera.width / height. The problems list must name the real fix: a USB 3 port and cable."""
    rs_kw = dict(color_modes={(640, 480)}, usb="2.1")

    def test_usb2_fallback_says_plug_into_usb3(self):
        cfg, io = self.io()
        self.frames(io, 6)
        probs = io.health()["problems"]
        self.assertTrue([p for p in probs if "USB 2.1" in p and "USB 3" in p], probs)
        self.assertEqual(io.cam.status()["usb"], "2.1")


class Usb3Tests(_RS):
    def test_usb3_full_size_lists_no_usb_problem(self):
        cfg, io = self.io()
        self.frames(io, 6)
        self.assertFalse([p for p in io.health()["problems"] if "USB" in p], io.health()["problems"])
        self.assertEqual(io.cam.status()["color_size"], [1280, 720])

    def test_colour_exposure_is_left_automatic_by_default(self):
        cfg, io = self.io()
        self.assertEqual(self.rs.color_options, {})

    def test_manual_colour_exposure_turns_auto_exposure_off(self):
        cfg, io = self.io(rs={"color_exposure": 80, "color_gain": 64})
        self.assertEqual(self.rs.color_options, {"enable_auto_exposure": 0.0, "exposure": 80.0, "gain": 64.0})


class NoDepthTests(_RS):
    rs_kw = dict(depth_ok=False)

    def test_colour_only_device_still_works_and_says_why_no_depth(self):
        cfg, io = self.io(depth=True)
        self.assertTrue([f for f in self.frames(io) if f.image is not None])
        self.assertTrue([p for p in io.health()["problems"] if "depth" in p.lower()], io.health()["problems"])


class FusionTests(unittest.TestCase):
    """ImuFusion on synthetic samples (no device, no threads)."""

    def feed(self, fus, secs, acc, gyro, t0=0.0, ah=100, gh=200):
        na = ng = 0
        n = int(secs * gh)
        for k in range(n):
            t = t0 + (k + 1) / gh
            while na < (k + 1) * ah / gh:
                na += 1
                fus.add_accel(t0 + na / ah, acc(t0 + na / ah) if callable(acc) else acc)
            fus.add_gyro(t, gyro(t) if callable(gyro) else gyro)
        return t0 + secs

    def test_still_start_gives_the_bias_and_a_converged_attitude(self):
        from adapters.realsense import ImuFusion, up_in_sensor
        rng = np.random.default_rng(1)
        f = ImuFusion()
        up = np.array([0.1, -0.95, 0.3])
        up /= np.linalg.norm(up)
        bias = np.radians([0.12, -0.02, 0.05])
        self.feed(f, 8.0, lambda t: G * up + rng.normal(0, 0.012, 3), lambda t: bias + rng.normal(0, np.radians(0.12), 3))
        self.assertEqual(f.bias_src, "still")
        self.assertLess(np.degrees(np.linalg.norm(f.bias - bias)), 0.05)
        ang = np.degrees(np.arccos(np.clip(up_in_sensor(f.q) @ up, -1, 1)))
        self.assertLess(ang, 0.3)
        self.assertEqual(f.last.cal, (3, 3, 3, 0))

    def test_not_ready_until_still_then_timeout(self):
        from adapters.realsense import ImuFusion
        f = ImuFusion({"bias_init_timeout_s": 2.0})
        turn = np.radians([0.0, -20.0, 0.0])                   # turning: never still
        self.feed(f, 1.0, (0.0, -G, 0.0), turn)
        self.assertEqual(f.last.cal[1], 1)
        self.assertEqual(f.bias_src, "none")
        self.feed(f, 1.5, (0.0, -G, 0.0), turn, t0=1.0)
        self.assertEqual(f.bias_src, "timeout")
        self.assertEqual(f.last.cal, (3, 3, 3, 0))
        self.assertLess(np.linalg.norm(f.bias), 1e-9)          # a steady turn is never taken as bias

    def test_a_gyro_turn_integrates_with_the_right_sign(self):
        from adapters.realsense import ImuFusion
        from autonomy.imu import ImuMount
        from adapters.realsense import camera_to_robot
        f = ImuFusion()
        t = self.feed(f, 2.0, (0.0, -G, 0.0), (0.0, 0.0, 0.0))
        m = ImuMount()
        m.set(camera_to_robot())
        y0 = m.attitude(f.q)[2]
        # CCW turn of the robot (about robot +z) = about optical -y: gyro y = -rate
        rate = math.radians(30.0)
        self.feed(f, 3.0, (0.0, -G, 0.0), (0.0, -rate, 0.0), t0=t)
        dy = math.degrees(m.attitude(f.q)[2] - y0)
        self.assertAlmostEqual(dy, 90.0, delta=0.5)

    def test_acceleration_does_not_tilt_the_attitude(self):
        from adapters.realsense import ImuFusion, up_in_sensor
        f = ImuFusion()
        t = self.feed(f, 2.0, (0.0, -G, 0.0), (0.0, 0.0, 0.0))
        self.feed(f, 1.0, (0.0, -G, 3.0), (0.0, 0.0, 0.0), t0=t)   # 3 m/s^2 forward: |a| far from g -> no gravity correction
        ang = np.degrees(np.arccos(np.clip(up_in_sensor(f.q) @ np.array([0, -1.0, 0]), -1, 1)))
        self.assertLess(ang, 0.5)


class MountTests(unittest.TestCase):
    def test_camera_to_robot_matches_the_depth_processor_geometry(self):
        from adapters.realsense import camera_to_robot
        from autonomy.depth import DepthProcessor
        from autonomy.types import DepthFrame
        cfg = load_config(profile="hardware", stage=1, overrides={"depth": {"pitch_deg": 17.0, "roll_deg": 0.0, "x_m": 0.0, "y_m": 0.0, "z_m": 0.0, "stride": 1,
                                                                            "min_range_m": 0.1}})
        d = np.full((6, 8), 2.0, np.float32)
        fr = DepthFrame(t=0, depth=d, fx=5.0, fy=5.0, cx=3.5, cy=2.5)
        x, y, z, rng, _ = DepthProcessor(cfg).points_robot(fr)
        v, u = np.mgrid[0:6, 0:8]
        P = np.stack([(u.ravel() - 3.5) / 5.0 * 2.0, (v.ravel() - 2.5) / 5.0 * 2.0, np.full(48, 2.0)], 1)
        Q = P @ camera_to_robot(17.0).T
        np.testing.assert_allclose(Q, np.stack([x, y, z], 1), atol=1e-5)

    def test_explicit_matrix_wins_and_roll_yaw_are_used(self):
        from adapters.realsense import rs_imu_mount
        cfg = {"imu": {"rs_mount_matrix": [[1, 0, 0], [0, 1, 0], [0, 0, 1]]}, "depth": {"pitch_deg": 10}}
        np.testing.assert_allclose(rs_imu_mount(cfg), np.eye(3))
        R = rs_imu_mount({"imu": {}, "depth": {"pitch_deg": 0, "roll_deg": 0, "yaw_deg": 90}})
        np.testing.assert_allclose(R @ np.array([0, 0, 1.0]), [0, 1, 0], atol=1e-9)   # optical forward -> robot left
        R = rs_imu_mount({"imu": {}, "depth": {"roll_deg": 90}})
        np.testing.assert_allclose(R @ np.array([1.0, 0, 0]), [0, 0, -1], atol=1e-9)  # left side up: optical right -> down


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


class DepthStaleTests(unittest.TestCase):
    """LiDAR off + depth for safety = the RealSense is the ONLY obstacle sensor: when its depth stops (USB drop) the rover must hold,
    like a stale LiDAR, instead of driving blind (the stale depth points were simply ignored)."""

    def _core(self, lidar, depth_t):
        from autonomy.core import AutonomyCore
        from autonomy.types import DepthFrame, SensorFrame
        cfg = load_config(profile="hardware", stage=6, overrides={"depth": {"enabled": True}, "features": {"lidar": lidar}})
        core = AutonomyCore(cfg)
        self.addCleanup(core.close)
        core.start(0.0)
        rng = np.random.default_rng(0)
        for k in range(1, 61):
            t = k * 0.05
            f = SensorFrame(t=t, link_ok=True)
            if t <= depth_t:
                # a D435 never sends the same picture twice; one repeated picture is what sensor_guard rightly calls frozen once the rover moves
                d = (3.0 + rng.normal(0.0, 0.01, (60, 80))).astype(np.float32)
                f.depth, f.depth_new = DepthFrame(t=t, depth=d, fx=60.0, fy=60.0, cx=40.0, cy=30.0), True
            core.step(f)
        return core

    def test_depth_only_rover_holds_when_depth_stops(self):
        self.assertEqual(self._core(False, 99.0).safety.hold, "")
        held = self._core(False, 1.0).safety.hold
        self.assertIn("depth camera stale", held)

    def test_with_a_lidar_depth_is_an_extra_and_does_not_hold(self):
        self.assertNotIn("depth", self._core(True, 1.0).safety.hold)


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

"""ROS 2 bridge: pure conversion functions with known inputs, the router, and an end-to-end run against a live TelemetryServer
(headless sim App). No rclpy needed. python -m unittest tests.test_ros_bridge -v"""
import array
import math
import os
import sys
import time
import unittest
import zlib

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
import tests  # noqa: F401,E402
from tests import IsolatedTest
from autonomy.telemetry import pack_bin
from ros_bridge import convert as cv
from ros_bridge.bridge import Bridge
from ros_bridge.client import TelemetryClient
from ros_bridge.defaults import RC_DEFAULTS
from tests.apprun import SimApp

TEL = {"telemetry": {"enabled": True, "host": "127.0.0.1", "port": 0}}
STAMP = dict(sec=10, nanosec=500)
HELLO = dict(ch="hello", t=1.0, camera=dict(w=640, h=480, fx=500.0, fy=510.0, cx=320.0, cy=240.0, dist=[0.1, 0.0, 0.0, 0.0, 0.0]),
             cfg=dict(lidar=dict(x_m=0.1, y_m=0.05, yaw_deg=90.0, min_range_m=0.15, max_range_m=4.0, occ_thresh=1.6),
                      camera=dict(x_m=0.2, y_m=0.0, z_m=0.3, pitch_deg=10.0, yaw_deg=0.0),
                      depth=dict(x_m=0.2, y_m=0.0, z_m=0.3, pitch_deg=0.0)))


def wait_for(fn, timeout=20.0):
    end = time.time() + timeout
    while time.time() < end:
        if fn():
            return True
        time.sleep(0.05)
    return bool(fn())


def yaw_of(q):
    return math.atan2(2 * (q["w"] * q["z"] + q["x"] * q["y"]), 1 - 2 * (q["y"] ** 2 + q["z"] ** 2))


class FrameMappingTests(unittest.TestCase):
    """Internal world = ROS ENU (x right / y up / yaw CCW), robot frame = base_link: the mapping is the identity."""

    def test_pose_facing_plus_x_is_the_identity_rotation_and_position_passes_through(self):
        st = dict(pose=dict(x=2.0, y=3.0, yaw=0.0, std=0.05))
        o = cv.state_to_odometry(st, STAMP)
        p = o["pose"]["pose"]
        self.assertEqual((p["position"]["x"], p["position"]["y"], p["position"]["z"]), (2.0, 3.0, 0.0))
        self.assertEqual(p["orientation"], dict(x=0.0, y=0.0, z=0.0, w=1.0))
        self.assertEqual((o["header"]["frame_id"], o["child_frame_id"]), ("odom", "base_link"))
        self.assertAlmostEqual(o["pose"]["covariance"][0], 0.05 ** 2)

    def test_yaw_is_counter_clockwise_and_facing_plus_y_is_90_degrees(self):
        o = cv.state_to_odometry(dict(pose=dict(x=0, y=0, yaw=math.pi / 2, std=0.0)), STAMP)
        q = o["pose"]["pose"]["orientation"]
        self.assertAlmostEqual(yaw_of(q), math.pi / 2)
        fwd = cv.quat_rotate((q["x"], q["y"], q["z"], q["w"]), (1, 0, 0))                    # body x axis in the world = +y (up on the arena)
        np.testing.assert_allclose(fwd, (0, 1, 0), atol=1e-9)

    def test_tf_matches_odometry_and_no_pose_gives_nothing(self):
        o = cv.state_to_odometry(dict(pose=dict(x=1.0, y=-2.0, yaw=0.3, std=0.1)), STAMP)
        tf = cv.odometry_to_tf(o)
        self.assertEqual((tf["header"]["frame_id"], tf["child_frame_id"]), ("odom", "base_link"))
        self.assertEqual(tf["transform"]["translation"], dict(x=1.0, y=-2.0, z=0.0))
        self.assertAlmostEqual(yaw_of(tf["transform"]["rotation"]), 0.3)
        self.assertIsNone(cv.state_to_odometry(dict(pose=None), STAMP))
        self.assertIsNone(cv.state_to_odometry({}, STAMP))

    def test_twist_prefers_the_imu_speed_and_falls_back_to_the_command(self):
        a = cv.state_to_odometry(dict(pose=dict(x=0, y=0, yaw=0, std=0), imu=dict(v=0.4, wz=0.2), cmd=dict(v=1.0, w=1.0)), STAMP)
        self.assertEqual((a["twist"]["twist"]["linear"]["x"], a["twist"]["twist"]["angular"]["z"]), (0.4, 0.2))
        b = cv.state_to_odometry(dict(pose=dict(x=0, y=0, yaw=0, std=0), imu=None, cmd=dict(v=1.0, w=-0.5)), STAMP)
        self.assertEqual((b["twist"]["twist"]["linear"]["x"], b["twist"]["twist"]["angular"]["z"]), (1.0, -0.5))


class ScanTests(unittest.TestCase):
    def scan(self, pts, rc=None):
        xy = np.array(pts, np.float32)
        return cv.scan_to_laserscan(dict(ch="scan", n=len(pts)), xy.tobytes(), STAMP, HELLO, rc)

    def bin_of(self, s, angle):
        return int(round((angle - s["angle_min"]) / s["angle_increment"])) % len(s["ranges"])

    def test_a_point_straight_ahead_is_angle_zero_and_a_point_on_the_left_is_plus_90(self):
        s = self.scan([(2.0, 0.0), (0.0, 1.5), (-1.0, 0.0)])
        self.assertEqual(s["header"]["frame_id"], "base_link")
        self.assertEqual(len(s["ranges"]), 360)
        self.assertAlmostEqual(s["ranges"][self.bin_of(s, 0.0)], 2.0)                    # ahead (+x)
        self.assertAlmostEqual(s["ranges"][self.bin_of(s, math.pi / 2)], 1.5)             # left (+y), CCW positive
        self.assertAlmostEqual(s["ranges"][self.bin_of(s, -math.pi)], 1.0)                # behind
        self.assertEqual(sum(1 for r in s["ranges"] if math.isfinite(r)), 3)
        self.assertEqual((s["range_min"], s["range_max"]), (0.15, 4.0))

    def test_the_nearest_return_per_bin_wins_and_an_empty_scan_is_all_inf(self):
        s = self.scan([(3.0, 0.0), (1.0, 0.0)])
        self.assertAlmostEqual(min(s["ranges"]), 1.0)
        e = cv.scan_to_laserscan(dict(), b"", STAMP, HELLO, None)
        self.assertTrue(all(math.isinf(r) for r in e["ranges"]))

    def test_laser_frame_re_expresses_the_points_at_the_lidar_mount(self):
        # mount: x 0.1, y 0.05, yaw 90 deg (CCW). Robot-frame point (0.1, 1.05) is 1.0 m along the sensor's +x axis.
        s = self.scan([(0.1, 1.05)], dict(RC_DEFAULTS, scan_frame="laser"))
        self.assertEqual(s["header"]["frame_id"], "laser")
        self.assertAlmostEqual(s["ranges"][self.bin_of(s, 0.0)], 1.0, places=5)
        tf = {t["child_frame_id"]: t for t in cv.static_transforms(HELLO, STAMP)}["laser"]
        self.assertEqual(tf["transform"]["translation"], dict(x=0.1, y=0.05, z=0.2))
        self.assertAlmostEqual(yaw_of(tf["transform"]["rotation"]), math.pi / 2)


class StaticTfTests(unittest.TestCase):
    def setUp(self):
        self.tf = {t["child_frame_id"]: t for t in cv.static_transforms(HELLO, STAMP)}

    def q(self, name):
        r = self.tf[name]["transform"]["rotation"]
        return (r["x"], r["y"], r["z"], r["w"])

    def test_all_frames_are_there(self):
        self.assertEqual(sorted(self.tf), ["camera_link", "camera_optical", "depth_link", "depth_optical", "laser", "odom"])
        self.assertEqual(self.tf["odom"]["header"]["frame_id"], "map")
        self.assertEqual(self.tf["camera_link"]["transform"]["translation"], dict(x=0.2, y=0.0, z=0.3))

    def test_positive_camera_pitch_looks_down(self):
        axis = cv.quat_rotate(self.q("camera_link"), (1, 0, 0))                           # camera forward axis in base_link
        self.assertLess(axis[2], 0)
        self.assertAlmostEqual(math.degrees(math.asin(-axis[2])), 10.0)
        self.assertGreater(axis[0], 0.98)

    def test_optical_frame_has_z_forward_x_right_y_down(self):
        q = self.q("depth_optical")                                                      # depth pitch is 0, so camera_link == base axes
        np.testing.assert_allclose(cv.quat_rotate(q, (0, 0, 1)), (1, 0, 0), atol=1e-9)   # optical z -> forward
        np.testing.assert_allclose(cv.quat_rotate(q, (1, 0, 0)), (0, -1, 0), atol=1e-9)  # optical x -> right (-y)
        np.testing.assert_allclose(cv.quat_rotate(q, (0, 1, 0)), (0, 0, -1), atol=1e-9)  # optical y -> down

    def test_map_to_odom_can_be_switched_off(self):
        names = [t["child_frame_id"] for t in cv.static_transforms(HELLO, STAMP, dict(RC_DEFAULTS, publish_map_to_odom=False))]
        self.assertNotIn("odom", names)


class GridTests(unittest.TestCase):
    def payload(self, nx, ny, L, fixed=None):
        n = nx * ny
        bits = [np.packbits((fixed if fixed is not None else np.zeros((ny, nx), bool)).ravel()).tobytes()]
        zero = np.packbits(np.zeros(n, bool)).tobytes()
        return zlib.compress(np.asarray(L, np.float16).tobytes() + bits[0] + zero + zero)

    def test_cells_keep_their_position_and_log_odds_become_100_0_minus1(self):
        nx, ny = 4, 3
        L = np.zeros((ny, nx), np.float32)
        L[0, 1] = 3.0                                    # occupied, row 0 = lowest y
        L[2, 3] = -1.0                                   # free, top row
        fixed = np.zeros((ny, nx), bool)
        fixed[1, 0] = True                               # prior wall
        h = dict(ch="grid", nx=nx, ny=ny, res=0.05, ox=-0.5, oy=-0.25, t=1.0)
        g = cv.grid_to_occupancy(h, self.payload(nx, ny, L, fixed), STAMP, HELLO)
        d = np.array(g["data"]).reshape(ny, nx)
        self.assertEqual(d[0, 1], 100)
        self.assertEqual(d[1, 0], 100)
        self.assertEqual(d[2, 3], 0)
        self.assertEqual(d[0, 0], -1)
        self.assertEqual((g["info"]["width"], g["info"]["height"], g["info"]["resolution"]), (nx, ny, 0.05))
        self.assertEqual(g["info"]["origin"]["position"], dict(x=-0.5, y=-0.25, z=0.0))
        self.assertEqual(g["header"]["frame_id"], "odom")

    def test_a_weak_hit_below_the_threshold_is_not_occupied(self):
        L = np.full((2, 2), 1.0, np.float32)             # occ_thresh in HELLO is 1.6
        g = cv.grid_to_occupancy(dict(nx=2, ny=2, res=1.0, ox=0, oy=0), self.payload(2, 2, L), STAMP, HELLO)
        self.assertEqual(set(g["data"]), {-1})


class ImageTests(unittest.TestCase):
    def test_jpeg_size_reads_the_real_size_and_camera_info_is_scaled_to_it(self):
        import cv2
        ok, buf = cv2.imencode(".jpg", np.zeros((234, 312, 3), np.uint8))
        self.assertEqual(cv.jpeg_size(buf.tobytes()), (312, 234))
        self.assertIsNone(cv.jpeg_size(b"not a jpeg"))
        img, info = cv.camera_to_compressed(dict(w=640, h=480), buf.tobytes(), STAMP, HELLO)
        self.assertEqual((img["format"], img["header"]["frame_id"]), ("jpeg", "camera_optical"))
        self.assertEqual((info["width"], info["height"]), (312, 234))
        self.assertAlmostEqual(info["k"][0], 500.0 * 312 / 640)
        self.assertAlmostEqual(info["k"][5], 240.0 * 234 / 480)
        self.assertEqual(info["d"], [0.1, 0.0, 0.0, 0.0, 0.0])
        self.assertIsNone(cv.camera_to_compressed(dict(w=640, h=480), buf.tobytes(), STAMP, None))

    def test_depth_is_16UC1_millimetres_and_a_wrong_size_is_refused(self):
        mm = (np.arange(6, dtype=np.uint16) * 100).reshape(2, 3)
        raw = zlib.compress(mm.tobytes())
        img, info = cv.depth_to_image(dict(w=3, h=2, scale=0.001), raw, STAMP, HELLO)
        self.assertEqual((img["encoding"], img["width"], img["height"], img["step"]), ("16UC1", 3, 2, 6))
        np.testing.assert_array_equal(np.frombuffer(img["data"], np.uint16).reshape(2, 3), mm)
        self.assertEqual((info["width"], info["height"]), (3, 2))
        with self.assertRaises(ValueError):
            cv.depth_to_image(dict(w=4, h=2, scale=0.001), raw, STAMP, HELLO)


class ImuAndStampTests(unittest.TestCase):
    def test_imu_carries_gyro_z_and_forward_left_acceleration_with_unknown_axes_marked(self):
        st = dict(imu=dict(world=math.pi / 2, roll=0.0, pitch=0.0, wz=0.25, a_f=1.0, a_l=-0.5))
        m = cv.state_to_imu(st, STAMP)
        self.assertEqual((m["angular_velocity"]["z"], m["linear_acceleration"]["x"], m["linear_acceleration"]["y"]), (0.25, 1.0, -0.5))
        self.assertAlmostEqual(yaw_of(m["orientation"]), math.pi / 2)
        self.assertGreater(m["angular_velocity_covariance"][0], 1e3)
        self.assertLess(m["angular_velocity_covariance"][8], 1.0)
        self.assertIsNone(cv.state_to_imu(dict(imu=None), STAMP))

    def test_nose_up_pitch_and_left_up_roll_of_the_rover_tilt_the_ros_body_the_same_way(self):
        """Rover: pitch > 0 = nose up, roll > 0 = left side up (autonomy/imu.py). ROS: rotation about +y is nose DOWN, so the pitch must be
        negated; a wrong sign here tilts a robot model the wrong way in RViz. Checked on the body axes in the world frame."""
        def axes(roll, pitch):
            m = cv.state_to_imu(dict(imu=dict(world=0.0, roll=roll, pitch=pitch)), STAMP)
            q = m["orientation"]
            qq = (q["x"], q["y"], q["z"], q["w"])
            return cv.quat_rotate(qq, (1, 0, 0)), cv.quat_rotate(qq, (0, 1, 0))
        fwd, _ = axes(0.0, 10.0)
        self.assertGreater(fwd[2], 0.15)                                 # nose up: the forward axis points above the horizon (sin 10 deg = 0.17)
        _, left = axes(10.0, 0.0)
        self.assertGreater(left[2], 0.15)                                # left side up: the left axis points above the horizon
        fwd, _ = axes(0.0, -10.0)
        self.assertLess(fwd[2], -0.15)

    def test_stamper_keeps_the_rover_spacing_and_never_goes_negative(self):
        st = cv.Stamper(clock=lambda: 1000.0)
        a, b = st(50.0), st(50.25)
        self.assertEqual((a["sec"], a["nanosec"]), (1000, 0))
        self.assertEqual((b["sec"], b["nanosec"]), (1000, 250000000))
        self.assertEqual(st(0.0)["sec"], 950)
        self.assertGreaterEqual(cv.Stamper(clock=lambda: 1.0)(-5.0)["sec"], 0)


class BridgeRouterTests(unittest.TestCase):
    def test_hello_gives_static_tfs_and_each_channel_gives_its_topics(self):
        b = Bridge()
        out = b.handle(HELLO, None)
        self.assertEqual([(o.topic, o.kind) for o in out], [("/tf_static", "static_tf")])
        out = b.handle(dict(ch="state", t=2.0, st=dict(pose=dict(x=1, y=2, yaw=0, std=0.1), imu=dict(world=0.0, roll=0, pitch=0, wz=0, a_f=0, a_l=0))), None)
        self.assertEqual([o.topic for o in out], ["/caterpillar/odom", "/tf", "/caterpillar/imu"])
        xy = np.array([(1, 0)], np.float32)
        out = b.handle(dict(ch="scan", ts=2.0), xy.tobytes())
        self.assertEqual(out[0].topic, "/caterpillar/scan")
        self.assertEqual(b.handle(dict(ch="viz"), None), [])

    def test_a_bad_message_is_counted_and_does_not_raise(self):
        b = Bridge()
        self.assertEqual(b.handle(dict(ch="grid", nx=2, ny=2, res=1, ox=0, oy=0), b"garbage"), [])
        self.assertEqual(b.errors, 1)
        self.assertIn("grid", b.last_error)

    def test_cfg_message_refreshes_the_mounts(self):
        b = Bridge()
        b.handle(HELLO, None)
        cfg = dict(HELLO["cfg"], lidar=dict(HELLO["cfg"]["lidar"], x_m=0.5))
        out = b.handle(dict(ch="cfg", cfg=cfg, camera=HELLO["camera"]), None)
        laser = [t for t in out[0].msg if t["child_frame_id"] == "laser"][0]
        self.assertEqual(laser["transform"]["translation"]["x"], 0.5)

    def test_topic_prefix_and_the_config_section_exist_in_robot_yaml(self):
        import yaml
        with open(os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), "config", "robot.yaml"), encoding="utf-8") as f:
            sec = yaml.safe_load(f)["ros_bridge"]
        self.assertEqual(sorted(set(RC_DEFAULTS) - set(sec)), [])
        self.assertEqual(Bridge(dict(topic_prefix="x")).topic("scan"), "/x/scan")


class NodeFillTests(unittest.TestCase):
    """node.fill / node.coerce run without rclpy: they only need objects that look like message fields. rclpy rejects an int for a
    float field, which broke the very first IMU message on a real ROS install (orientation_covariance=[k, 0, 0, ...])."""

    class Inner:
        def __init__(self):
            self.v = 0.0

    class Msg:
        def __init__(self):
            self.x = 0.0
            self.count = 0
            self.name = ""
            self.cov = np.zeros(9)
            self.ranges = array.array("f")
            self.data = array.array("B")
            self.inner = NodeFillTests.Inner()

    def test_ints_become_floats_in_a_float_array_and_a_float_field(self):
        from ros_bridge.node import fill
        m = self.Msg()
        fill(m, dict(x=3, cov=[1e-2, 0, 0, 0, 1e-2, 0, 0, 0, 1e6], ranges=[1, 2.5, float("inf")]))
        self.assertIsInstance(m.x, float)
        self.assertEqual(m.x, 3.0)
        self.assertTrue(all(type(v) is float for v in m.cov))
        self.assertTrue(all(type(v) is float for v in m.ranges))

    def test_integer_fields_strings_and_byte_arrays_stay_as_they_are(self):
        from ros_bridge.node import fill
        m = self.Msg()
        fill(m, dict(count=7, name="odom", data=b""))
        self.assertIs(type(m.count), int)
        self.assertEqual((m.count, m.name, bytes(m.data)), (7, "odom", b""))

    def test_nested_dicts_are_filled_recursively_with_the_same_coercion(self):
        from ros_bridge.node import fill
        m = self.Msg()
        fill(m, dict(inner=dict(v=2)))
        self.assertIs(type(m.inner.v), float)

    def test_the_imu_message_from_the_converter_survives_a_float_only_message(self):
        """Every list the converter makes for the IMU goes through coerce into float arrays."""
        from ros_bridge.node import coerce
        imu = cv.state_to_imu(dict(imu=dict(world=0.5, roll=1.0, pitch=2.0, wz=0.1, a_f=0.2, a_l=0.3)), STAMP)
        self.assertIsNotNone(imu)
        for key in ("orientation_covariance", "angular_velocity_covariance", "linear_acceleration_covariance"):
            out = coerce(np.zeros(9), imu[key])
            self.assertTrue(all(type(v) is float for v in out), key)


class EndToEndTests(IsolatedTest):
    def setUp(self):
        super().setUp()
        self.sa = SimApp(stage=5, overrides=TEL).start()
        self.app = self.sa.app
        self.app.start_telemetry()
        self.port = self.app.telemetry.port
        self.bridge = Bridge()
        self.topics = {}
        self.client = TelemetryClient("127.0.0.1", self.port, self.on_msg, ["hello", "cfg", "state", "scan", "grid", "camera"], 0.2)

    def on_msg(self, h, payload):
        for o in self.bridge.handle(h, payload, self.client.hello):
            self.topics.setdefault(o.topic, o)

    def tearDown(self):
        self.client.stop()
        self.app.telemetry.stop()
        self.sa.stop()
        super().tearDown()

    def test_live_stream_becomes_odom_scan_grid_tf_and_camera(self):
        self.client.start()
        want = {"/tf_static", "/tf", "/caterpillar/odom", "/caterpillar/scan", "/caterpillar/map", "/caterpillar/camera/image/compressed",
                "/caterpillar/camera/camera_info"}
        self.assertTrue(wait_for(lambda: want <= set(self.topics)), sorted(set(self.topics)))
        self.assertEqual(self.bridge.errors, 0, self.bridge.last_error)
        odom = self.topics["/caterpillar/odom"].msg
        truth = self.app.core.ekf.x
        self.assertLess(math.hypot(odom["pose"]["pose"]["position"]["x"] - truth[0], odom["pose"]["pose"]["position"]["y"] - truth[1]), 1.0)
        scan = self.topics["/caterpillar/scan"].msg
        self.assertEqual(len(scan["ranges"]), 360)
        self.assertTrue(any(math.isfinite(r) for r in scan["ranges"]))
        g = self.topics["/caterpillar/map"].msg
        self.assertEqual(len(g["data"]), g["info"]["width"] * g["info"]["height"])
        self.assertIn(100, set(g["data"]))                                              # the arena walls come from the prior layer
        cam = self.topics["/caterpillar/camera/image/compressed"].msg
        self.assertEqual(cam["data"][:2], b"\xff\xd8")
        self.assertEqual(self.topics["/tf_static"].msg[0]["header"]["frame_id"], "map")

    def test_estop_goes_through_the_client(self):
        self.client.start()
        self.assertTrue(wait_for(lambda: self.client.connected and self.client.hello))
        self.app.command("start")
        self.client.estop()
        self.assertTrue(wait_for(lambda: self.app.core.estop))
        self.client.stop()
        with self.assertRaises(ConnectionError):
            self.client.estop()


if __name__ == "__main__":
    unittest.main()

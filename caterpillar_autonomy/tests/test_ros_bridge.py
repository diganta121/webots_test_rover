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
        self.assertEqual([o.topic for o in out], ["/caterpillar/odom", "/tf", "/caterpillar/imu", "/diagnostics", "/caterpillar/status_text"])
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

    def test_an_int_becomes_a_length_one_bytes_for_a_ros_byte_field_only(self):
        from ros_bridge.node import coerce
        self.assertEqual(coerce(b"\x00", 2), b"\x02")                 # DiagnosticStatus.level
        self.assertEqual(coerce(b"\x00", True), True)
        self.assertEqual(coerce(array.array("B"), b"ab"), b"ab")       # uint8[] data is not a byte scalar

    def test_lists_of_dicts_are_built_with_the_item_class_of_their_field(self):
        from ros_bridge.node import fill

        class Item:
            def __init__(self):
                self.x = 0.0
                self.sub = NodeFillTests.Inner()

        class Holder:
            def __init__(self):
                self.items = []
        h = Holder()
        fill(h, dict(items=[dict(x=1, sub=dict(v=2)), dict(x=3.5)]), {"items": Item})
        self.assertEqual([type(i) for i in h.items], [Item, Item])
        self.assertEqual((h.items[0].x, h.items[1].x, h.items[0].sub.v), (1.0, 3.5, 2.0))
        self.assertIs(type(h.items[0].x), float)
        fill(h, dict(items=[]), {"items": Item})                       # an empty list needs no class
        self.assertEqual(h.items, [])

    def test_the_imu_message_from_the_converter_survives_a_float_only_message(self):
        """Every list the converter makes for the IMU goes through coerce into float arrays."""
        from ros_bridge.node import coerce
        imu = cv.state_to_imu(dict(imu=dict(world=0.5, roll=1.0, pitch=2.0, wz=0.1, a_f=0.2, a_l=0.3)), STAMP)
        self.assertIsNotNone(imu)
        for key in ("orientation_covariance", "angular_velocity_covariance", "linear_acceleration_covariance"):
            out = coerce(np.zeros(9), imu[key])
            self.assertTrue(all(type(v) is float for v in out), key)


class MapLayerTests(unittest.TestCase):
    """v9 VIZ: stvl PointCloud2, terrain Marker TRIANGLE_LIST, obstacle MarkerArray, nav_msgs/Path, diagnostics, status text (hand-built messages)."""

    @staticmethod
    def stvl_msg(rows):
        a = np.array(rows, np.float32).reshape(-1, 4)
        return dict(ch="stvl", t=5.0, n=len(a), total=len(a)), zlib.compress(a.tobytes())

    def test_stvl_cloud_has_xyz_and_the_age_as_intensity_in_the_world_frame(self):
        h, p = self.stvl_msg([(1.0, 2.0, 0.1, 3.5), (-0.5, 0.25, 0.9, 0.0)])
        pc = cv.stvl_to_pointcloud2(h, p, STAMP)
        self.assertEqual((pc["header"]["frame_id"], pc["height"], pc["width"], pc["point_step"], pc["row_step"]), ("odom", 1, 2, 16, 32))
        self.assertEqual([(f["name"], f["offset"], f["datatype"]) for f in pc["fields"]], [("x", 0, 7), ("y", 4, 7), ("z", 8, 7), ("intensity", 12, 7)])
        pts = np.frombuffer(pc["data"], np.float32).reshape(-1, 4)
        self.assertEqual(pts.tolist(), [[1.0, 2.0, 0.10000000149011612, 3.5], [-0.5, 0.25, 0.8999999761581421, 0.0]])
        self.assertTrue(pc["is_dense"])
        self.assertFalse(pc["is_bigendian"])

    def test_an_empty_stvl_message_is_an_empty_cloud_and_a_wrong_payload_size_is_refused(self):
        h, p = self.stvl_msg([])
        pc = cv.stvl_to_pointcloud2(h, p, STAMP)
        self.assertEqual((pc["width"], pc["row_step"], pc["data"]), (0, 0, b""))
        with self.assertRaises(ValueError):
            cv.stvl_to_pointcloud2(dict(n=3), zlib.compress(np.zeros(8, np.float32).tobytes()), STAMP)

    @staticmethod
    def terrain_msg(z, lethal=None, res=0.5, ox=1.0, oy=2.0):
        z = np.asarray(z, np.float32)
        bits = np.packbits(np.asarray(lethal, bool).ravel()).tobytes() if lethal is not None else b""
        return dict(ch="terrain", t=5.0, nx=z.shape[1], ny=z.shape[0], res=res, ox=ox, oy=oy), zlib.compress(z.astype(np.float16).tobytes() + bits)

    RC1 = dict(terrain_stride=1)

    def test_terrain_mesh_is_two_counter_clockwise_triangles_per_block_at_the_cell_positions(self):
        z = [[0.0, 0.1, 0.2], [0.0, 0.1, 0.2], [0.0, 0.1, 0.2]]
        m = cv.terrain_to_marker(*self.terrain_msg(z), STAMP, self.RC1)
        self.assertEqual((m["type"], m["header"]["frame_id"], m["ns"], m["action"]), (11, "odom", "terrain", 0))
        pts = m["points"]
        self.assertEqual((len(pts), len(m["colors"])), (4 * 2 * 3, 24))                    # 2 x 2 blocks, 2 triangles, 3 vertices
        xs, ys = sorted({p["x"] for p in pts}), sorted({p["y"] for p in pts})
        self.assertEqual((xs, ys), ([1.25, 1.75, 2.25], [2.25, 2.75, 3.25]))                # origin + (i + 0.5) res
        for k in range(0, len(pts), 3):                                                    # signed area > 0 = counter clockwise seen from +z
            a, b, c = pts[k], pts[k + 1], pts[k + 2]
            self.assertGreater((b["x"] - a["x"]) * (c["y"] - a["y"]) - (b["y"] - a["y"]) * (c["x"] - a["x"]), 0.0)
        self.assertAlmostEqual(max(p["z"] for p in pts), 0.2, places=3)

    def test_unmeasured_cells_make_no_triangles_and_lethal_cells_are_red(self):
        nan = float("nan")
        z = [[0.0, 0.0, 0.0], [0.0, nan, 0.0], [0.0, 0.0, 0.0]]                            # the centre cell was never measured: every block touches it
        self.assertEqual(cv.terrain_to_marker(*self.terrain_msg(z), STAMP, self.RC1)["points"], [])
        z = np.zeros((2, 3))
        lethal = [[False, False, True], [False, False, True]]
        m = cv.terrain_to_marker(*self.terrain_msg(z, lethal), STAMP, self.RC1)
        self.assertEqual(len(m["points"]), 12)
        red = [c for c, p in zip(m["colors"], m["points"]) if abs(p["x"] - 2.25) < 1e-6]
        other = [c for c, p in zip(m["colors"], m["points"]) if abs(p["x"] - 1.25) < 1e-6]
        self.assertTrue(red and all((c["r"], c["g"], c["b"]) == cv.LETHAL_RGB for c in red))
        self.assertTrue(other and all((c["r"], c["g"], c["b"]) != cv.LETHAL_RGB for c in other))

    def test_the_triangle_cap_thins_the_grid_and_stride_keeps_the_cell_positions(self):
        z = np.zeros((40, 40))
        m = cv.terrain_to_marker(*self.terrain_msg(z, res=0.1, ox=0.0, oy=0.0), STAMP, dict(terrain_stride=1, terrain_max_triangles=200))
        self.assertLessEqual(len(m["points"]) // 3, 200)
        self.assertGreater(len(m["points"]), 0)
        self.assertTrue(all(abs(p["x"] / 0.1 - 0.5 - round(p["x"] / 0.1 - 0.5)) < 1e-6 for p in m["points"]))     # still on cell centres

    def test_height_colours_run_blue_green_yellow_and_clip(self):
        c = cv.height_colours([-9.0, 0.15, 9.0], -0.15, 0.45)
        self.assertEqual(c[0].tolist(), [0.10, 0.30, 0.90])
        self.assertEqual(c[2].tolist(), [0.95, 0.80, 0.20])
        self.assertAlmostEqual(c[1][1], 0.8, places=6)                                     # the middle stop is green

    def test_obstacles_clear_the_old_ones_first_and_size_each_by_its_radius_and_kind(self):
        h = dict(obstacles=[dict(kind="rock", x=1.0, y=2.0, r=0.15), dict(kind="crater", x=3.0, y=1.0, r=0.4), dict(kind="person", x=0.0, y=0.0, r=0.3, dyn=True)])
        ms = cv.obstacles_to_markers(h, STAMP)["markers"]
        self.assertEqual([m["action"] for m in ms], [3, 0, 0, 0])
        rock, crater, person = ms[1:]
        self.assertEqual((rock["scale"]["x"], rock["scale"]["y"]), (0.3, 0.3))
        self.assertAlmostEqual(rock["pose"]["position"]["z"], RC_DEFAULTS["obstacle_height_m"] / 2)
        self.assertEqual(crater["scale"]["z"], RC_DEFAULTS["crater_height_m"])
        self.assertGreater(person["scale"]["z"], rock["scale"]["z"])
        self.assertEqual(len({m["id"] for m in ms}), 4)
        self.assertEqual(len(cv.obstacles_to_markers(dict(obstacles=[]), STAMP)["markers"]), 1)    # nothing left: only the DELETEALL

    def test_path_poses_face_the_next_point_and_the_last_keeps_the_heading(self):
        p = cv.path_to_nav_path(dict(path=[[0.0, 0.0], [1.0, 0.0], [1.0, 1.0]]), STAMP)
        self.assertEqual(p["header"]["frame_id"], "odom")
        yaws = [yaw_of(q["pose"]["orientation"]) for q in p["poses"]]
        self.assertAlmostEqual(yaws[0], 0.0)
        self.assertAlmostEqual(yaws[1], math.pi / 2)
        self.assertAlmostEqual(yaws[2], math.pi / 2)
        self.assertEqual([(q["pose"]["position"]["x"], q["pose"]["position"]["y"]) for q in p["poses"]], [(0.0, 0.0), (1.0, 0.0), (1.0, 1.0)])
        self.assertEqual(cv.path_to_nav_path(dict(path=[]), STAMP)["poses"], [])

    def test_diagnostics_levels_follow_estop_fault_manual_link_and_the_safety_limit(self):
        def lv(st):
            return [s["level"] for s in cv.state_to_diagnostics(st, STAMP)["status"]]
        self.assertEqual(lv(dict(mission="GOTO", safety=dict(limit="", clearance=1.2))), [0, 0])
        self.assertEqual(lv(dict(mission="GOTO", safety=dict(limit="obstacle 0.4 m"))), [0, 1])
        self.assertEqual(lv(dict(mission="FAULT", reason="no tag")), [2, 0])
        self.assertEqual(lv(dict(mission="GOTO", estop=True)), [2, 0])
        self.assertEqual(lv(dict(mission="GOTO", manual=True)), [1, 0])
        self.assertEqual(lv(dict(mission="GOTO", link=False)), [1, 0])
        d = cv.state_to_diagnostics(dict(mission="DONE", stvl=dict(voxels=1234, decay_s=20.0), terrain=dict(cells=99)), STAMP)
        self.assertEqual([s["name"] for s in d["status"]], ["caterpillar/mission", "caterpillar/safety", "caterpillar/map_layers"])
        self.assertIn(dict(key="stvl_voxels", value="1234"), d["status"][2]["values"])
        self.assertEqual(d["header"]["frame_id"], "odom")

    def test_status_text_floats_over_the_rover_and_needs_a_pose(self):
        self.assertIsNone(cv.state_to_status_text(dict(mission="IDLE"), STAMP))
        m = cv.state_to_status_text(dict(mission="GOTO", nav="APPROACH", reason="far", pose=dict(x=2.0, y=3.0, yaw=0.0)), STAMP)
        self.assertEqual((m["type"], m["pose"]["position"]["x"], m["pose"]["position"]["y"]), (9, 2.0, 3.0))
        self.assertEqual(m["pose"]["position"]["z"], RC_DEFAULTS["status_text_z_m"])
        self.assertEqual(m["text"], "GOTO | APPROACH\nfar")

    def test_router_sends_each_layer_to_its_topic_and_limits_the_diagnostics_rate(self):
        b = Bridge(dict(terrain_stride=1))
        b.hello = HELLO
        h, p = self.stvl_msg([(0.0, 0.0, 0.1, 1.0)])
        self.assertEqual([(o.topic, o.type) for o in b.handle(h, p)], [("/caterpillar/stvl", "sensor_msgs/PointCloud2")])
        h, p = self.terrain_msg(np.zeros((2, 2)))
        self.assertEqual([(o.topic, o.type) for o in b.handle(h, p)], [("/caterpillar/terrain_mesh", "visualization_msgs/Marker")])
        o = b.handle(dict(ch="obstacles", t=1.0, obstacles=[]), None)
        self.assertEqual([(x.topic, x.type) for x in o], [("/caterpillar/obstacles", "visualization_msgs/MarkerArray")])
        o = b.handle(dict(ch="path", t=1.0, path=[[0, 0], [1, 1]]), None)
        self.assertEqual([(x.topic, x.type) for x in o], [("/caterpillar/path", "nav_msgs/Path")])
        topics = lambda t: [x.topic for x in b.handle(dict(ch="state", t=t, st=dict(mission="GOTO", pose=dict(x=0.0, y=0.0, yaw=0.0))), None)]     # noqa: E731
        self.assertIn("/diagnostics", topics(10.0))
        self.assertNotIn("/diagnostics", topics(10.1))                                      # 2 Hz default: 0.5 s apart
        self.assertIn("/caterpillar/status_text", topics(10.6))
        self.assertEqual(b.errors, 0, b.last_error)

    def test_a_bad_layer_message_is_counted_not_raised(self):
        b = Bridge()
        self.assertEqual(b.handle(dict(ch="stvl", t=1.0, n=5), zlib.compress(b"\x00" * 4)), [])
        self.assertEqual(b.errors, 1)

    def test_defaults_and_robot_yaml_agree_on_the_layer_keys(self):
        import yaml
        with open(os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), "config", "robot.yaml"), encoding="utf-8") as f:
            cfg = yaml.safe_load(f)
        rc = cfg["ros_bridge"]
        for k in ("diagnostics_hz", "status_text_z_m", "status_text_h_m", "terrain_stride", "terrain_max_triangles", "terrain_h_min_m", "terrain_h_max_m",
                  "obstacle_height_m", "crater_height_m"):
            self.assertEqual(rc[k], RC_DEFAULTS[k], k)
        self.assertEqual(rc["channels"], RC_DEFAULTS["channels"])
        for k in ("path_hz", "obstacles_hz", "stvl_hz", "stvl_max_points", "terrain_hz"):
            self.assertIn(k, cfg["telemetry"], k)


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

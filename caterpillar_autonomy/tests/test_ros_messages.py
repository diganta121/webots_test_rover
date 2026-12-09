"""ros/messages.py: the wire format. Runs without ROS (the module has no ROS import)."""
import json
import math
import unittest

import numpy as np

from ros import messages as M


class TopicTests(unittest.TestCase):
    def test_topic_joins_namespace_and_name(self):
        self.assertEqual(M.topic("/caterpillar", "telemetry"), "/caterpillar/telemetry")
        self.assertEqual(M.topic("caterpillar/", "/camera/compressed"), "/caterpillar/camera/compressed")
        self.assertEqual(M.topic("", "x"), "/x")


class JsonSafeTests(unittest.TestCase):
    def test_nan_inf_become_none(self):
        self.assertEqual(M.json_safe({"a": float("nan"), "b": float("inf"), "c": 1.5}), {"a": None, "b": None, "c": 1.5})

    def test_numpy_values_are_plain(self):
        out = M.json_safe({"x": np.float64(1.25), "n": np.int32(3), "arr": np.array([1.0, np.nan])})
        self.assertEqual(out, {"x": 1.25, "n": 3, "arr": [1.0, None]})
        json.dumps(out, allow_nan=False)

    def test_unknown_objects_do_not_raise(self):
        class Odd:
            pass
        self.assertIsInstance(M.json_safe({"o": Odd()})["o"], str)

    def test_self_reference_is_cut_off(self):
        a = []
        a.append(a)
        M.json_safe(a)                                   # must return, not recurse forever

    def test_encode_is_valid_strict_json(self):
        text = M.encode({"v": float("nan"), "t": (1, 2)})
        self.assertEqual(json.loads(text), {"v": None, "t": [1, 2]})


class ParseCommandTests(unittest.TestCase):
    def parse(self, d, **kw):
        return M.parse_command(json.dumps(d), **kw)

    def test_simple_commands(self):
        for name in (M.CMD_START, M.CMD_STOP, M.CMD_ESTOP, M.CMD_RETRY, M.CMD_ATTEMPT_START, M.CMD_ATTEMPT_END):
            ok, c = self.parse({"cmd": name, "seq": 4})
            self.assertTrue(ok, name)
            self.assertEqual((c["cmd"], c["seq"]), (name, 4))

    def test_bad_json_and_non_object(self):
        self.assertFalse(M.parse_command("{nope")[0])
        self.assertFalse(M.parse_command("[1,2]")[0])
        self.assertFalse(M.parse_command(None)[0])

    def test_unknown_command_refused(self):
        ok, why = self.parse({"cmd": "format_disk"})
        self.assertFalse(ok)
        self.assertIn("unknown", why)

    def test_pose_commands_do_not_exist(self):
        """No orientation / pose may be sent during an autonomous period: the commands are simply not accepted."""
        for name in ("reset_pose", "teleport", "set_param", "set_pose"):
            self.assertFalse(self.parse({"cmd": name, "x": 1, "y": 2, "yaw": 0})[0], name)

    def test_drive_is_clamped(self):
        ok, c = self.parse({"cmd": "drive", "v": 5, "w": -9, "sec": 99}, drive_max_v=0.3, drive_max_w=1.0)
        self.assertTrue(ok)
        self.assertEqual((c["v"], c["w"], c["sec"]), (0.3, -1.0, 3.0))

    def test_drive_default_and_minimum_pulse(self):
        ok, c = self.parse({"cmd": "drive", "v": 0.1, "w": 0}, drive_pulse_s=0.4)
        self.assertEqual(c["sec"], 0.4)
        ok, c = self.parse({"cmd": "drive", "v": 0.1, "w": 0, "sec": 0.0})
        self.assertEqual(c["sec"], 0.05)

    def test_drive_with_nan_or_missing_is_refused(self):
        self.assertFalse(M.parse_command('{"cmd":"drive","v":NaN,"w":0}')[0])     # Python's json accepts NaN: we must not
        self.assertFalse(self.parse({"cmd": "drive", "v": 0.1})[0])
        self.assertFalse(self.parse({"cmd": "drive", "v": "fast", "w": 0})[0])
        self.assertFalse(self.parse({"cmd": "drive", "v": None, "w": 0})[0])

    def test_clear_estop_needs_literal_true(self):
        self.assertTrue(self.parse({"cmd": "clear_estop", "confirm": True})[1]["confirm"])
        self.assertFalse(self.parse({"cmd": "clear_estop", "confirm": "yes"})[1]["confirm"])
        self.assertFalse(self.parse({"cmd": "clear_estop"})[1]["confirm"])

    def test_non_integer_seq_is_dropped(self):
        self.assertIsNone(self.parse({"cmd": "stop", "seq": "x"})[1]["seq"])


class TelemetryTests(unittest.TestCase):
    STATUS = dict(t=12.3, stage=6, profile="webots", mission="GOTO", step=1, steps=5, nav="APPROACH", target=2, reason="",
                  narrative="driving to tag 2", pose=dict(x=1.0, y=2.0, yaw=0.5, std=0.05, trusted=True, n_tag=3),
                  cmd=dict(v=0.2, w=0.0), tags=[dict(id=2, range=3.1, bearing=-4.0, px=[1, 2], corners=[[1, 1]])],
                  safety=dict(limit=1.0, clearance=2.0, blocked=False, scale=1.0), lidar=dict(age=0.1, front=2.5, pts=300),
                  imu=dict(ok=True, roll=0.1, pitch=0.2, slip=False, stalled=False, tilt=False, cal=[3, 3, 3, 3]),
                  mech=dict(state="IDLE"), manual=False, link=True, estop=False, fps=20.0, events=["a", "b", "c", "d"])

    def test_full_status(self):
        tel = M.build_telemetry(self.STATUS, {"problems": ["x"]}, {"estop_latched": False}, 100.0, 7, trail=[(0, 0), (1, 1)])
        self.assertEqual(tel["pose"]["x"], 1.0)
        self.assertNotIn("n_tag", tel["pose"])
        self.assertEqual(tel["tags"], [dict(id=2, range=3.1, bearing=-4.0)])
        self.assertEqual(tel["events"], ["b", "c", "d"])
        self.assertEqual(tel["problems"], ["x"])
        self.assertEqual(tel["trail"], [[0, 0], [1, 1]])
        json.dumps(tel, allow_nan=False)

    def test_empty_status_does_not_raise_and_stays_unknown(self):
        """Stage 1: no pose, no LiDAR, no IMU. Missing parts are None, never zero."""
        tel = M.build_telemetry({}, None, {}, 1.0, 0)
        self.assertIsNone(tel["pose"])
        self.assertIsNone(tel["lidar"]["front"])
        self.assertIsNone(tel["imu"]["ok"])
        self.assertEqual(tel["tags"], [])
        self.assertIsNone(M.build_telemetry(None, None, None, 1.0, 0)["mission"])

    def test_nan_pose_is_none_in_json(self):
        st = dict(self.STATUS, pose=dict(x=float("nan"), y=1.0, yaw=0.0, std=float("inf"), trusted=False))
        tel = M.build_telemetry(st, {}, {}, 1.0, 1)
        self.assertIsNone(tel["pose"]["x"])
        self.assertIsNone(tel["pose"]["std"])
        json.dumps(tel, allow_nan=False)

    def test_trail_is_thinned_and_keeps_the_newest_point(self):
        trail = [(float(i), 0.0) for i in range(1000)]
        tel = M.build_telemetry({}, {}, {}, 1.0, 1, trail=trail, trail_points=100)
        self.assertEqual(len(tel["trail"]), 100)
        self.assertEqual(tel["trail"][-1], [999.0, 0.0])
        self.assertEqual(tel["trail"][0], [0.0, 0.0])

    def test_short_trail_is_untouched(self):
        tel = M.build_telemetry({}, {}, {}, 1.0, 1, trail=[(0, 0), (1, 0)], trail_points=100)
        self.assertEqual(len(tel["trail"]), 2)

    def test_telemetry_is_small_enough_for_the_link(self):
        """5 Hz must stay far below the 4,000 Kbps rule even with a long trail and problem list."""
        st = dict(self.STATUS)
        tel = M.build_telemetry(st, {"problems": ["p" * 80] * 20}, {"estop_latched": False}, 1.0, 1,
                                trail=[(i * 0.01, i * 0.01) for i in range(600)], trail_points=150)
        kbps = M.estimate_kbps(len(M.encode(tel)), 1.0 / 5.0)
        self.assertLess(kbps, 400)


class WorldTests(unittest.TestCase):
    def test_point_lists_are_capped_and_unknown_keys_dropped(self):
        world = dict(W=9, H=5, scan=[[i, 0] for i in range(3000)], grid=[[0, 0]] * 100, secret="x", robot=dict(x=1, y=2, heading_deg=90))
        out = M.build_world(world, max_points=300)
        self.assertLessEqual(len(out["scan"]), 300)
        self.assertEqual(out["grid"], [[0, 0]] * 100)
        self.assertNotIn("secret", out)
        self.assertEqual(out["robot"]["x"], 1)

    def test_missing_or_empty_world(self):
        self.assertEqual(M.build_world({}), {})
        self.assertEqual(M.build_world(None), {})


class RateGateTests(unittest.TestCase):
    def test_passes_at_most_hz(self):
        g = M.RateGate(5.0)
        passed = [t / 100.0 for t in range(0, 101) if g.allow(t / 100.0)]       # one second at 100 Hz input
        self.assertEqual(len(passed), 5)
        self.assertEqual(passed[0], 0.0)

    def test_bad_rate_is_refused(self):
        for hz in (0, -1):
            with self.assertRaises(ValueError):
                M.RateGate(hz)


class ConfigTests(unittest.TestCase):
    def test_robot_yaml_has_every_key_the_ros_code_reads(self):
        cfg = M.load_ros_config()
        for key in ("namespace", "domain_id", "telemetry_hz", "world_hz", "camera_hz", "camera_jpeg_quality", "heartbeat_hz", "link_timeout_s",
                    "drive_max_v", "drive_max_w", "drive_pulse_s", "stop_mission_on_link_loss", "trail_points", "declaration_log",
                    "max_link_kbps", "report_log_s"):
            self.assertIn(key, cfg)

    def test_missing_section_is_a_clear_error(self):
        import os
        import tempfile
        p = os.path.join(tempfile.mkdtemp(), "robot.yaml")
        with open(p, "w", encoding="utf-8") as f:
            f.write("stage: 1\n")
        with self.assertRaises(ValueError):
            M.load_ros_config(p)

    def test_default_rates_fit_the_bandwidth_rule(self):
        """camera + telemetry + world at the configured rates must leave room under max_link_kbps (payload estimate)."""
        cfg = M.load_ros_config()
        cam = 45_000 * 8 / 1000.0 * cfg["camera_hz"]                 # a 45 kB frame is generous for a 520 px JPEG at quality 55
        tel = 3_000 * 8 / 1000.0 * cfg["telemetry_hz"]
        world = 30_000 * 8 / 1000.0 * cfg["world_hz"]
        self.assertLess(cam + tel + world, 0.5 * cfg["max_link_kbps"])


class HeartbeatTests(unittest.TestCase):
    def test_valid_and_invalid(self):
        self.assertTrue(M.heartbeat_valid(M.build_heartbeat(3, 1.0, False)))
        self.assertFalse(M.heartbeat_valid({"seq": "3"}))
        self.assertFalse(M.heartbeat_valid([]))
        self.assertFalse(M.heartbeat_valid(None))

    def test_estimate_kbps(self):
        self.assertAlmostEqual(M.estimate_kbps(1000, 1.0), 8.0)
        self.assertEqual(M.estimate_kbps(1000, 0), 0.0)
        self.assertFalse(math.isnan(M.estimate_kbps(0, 5)))


if __name__ == "__main__":
    unittest.main()

"""ros/gui_model.py: the GUI's decisions without Tk or ROS."""
import json
import math
import unittest

from ros import gui_model as GM


def tel(**kw):
    return json.dumps(dict(guard=dict(link_ok=True, estop_latched=False, attempt_active=False), **kw))


class StateTests(unittest.TestCase):
    def test_not_connected_until_telemetry_and_goes_stale(self):
        s = GM.GuiState(stale_s=2.0)
        self.assertFalse(s.connected(0.0))
        self.assertTrue(s.on_telemetry(tel(), 1.0))
        self.assertTrue(s.connected(2.5))
        self.assertFalse(s.connected(3.5))

    def test_bad_payloads_are_ignored(self):
        s = GM.GuiState()
        self.assertFalse(s.on_telemetry("{", 0.0))
        self.assertFalse(s.on_telemetry("[1]", 0.0))
        self.assertFalse(s.on_world("nope", 0.0))
        self.assertFalse(s.on_camera(b"", 0.0))
        self.assertIsNone(s.on_ack("x", 0.0))
        self.assertIsNone(s.tel)

    def test_estop_request_stops_repeating_once_latched(self):
        s = GM.GuiState()
        s.estop_requested = True
        s.on_telemetry(tel(), 0.0)
        self.assertTrue(s.estop_requested)                       # wrapper has not latched yet
        s.on_telemetry(json.dumps(dict(guard=dict(estop_latched=True))), 0.1)
        self.assertFalse(s.estop_requested)
        self.assertTrue(s.estop_latched())

    def test_attempt_and_link_flags(self):
        s = GM.GuiState()
        self.assertFalse(s.attempt_active() or s.link_ok() or s.estop_latched())
        s.on_telemetry(json.dumps(dict(guard=dict(attempt_active=True, link_ok=True))), 0.0)
        self.assertTrue(s.attempt_active() and s.link_ok())

    def test_rx_rate_window(self):
        s = GM.GuiState(rate_window_s=10.0)
        s.on_camera(b"x" * 1250, 0.0)                            # 10 kbit
        self.assertAlmostEqual(s.rx_kbps(1.0), 1.0)
        self.assertAlmostEqual(s.rx_kbps(30.0), 0.0)

    def test_acks_are_kept(self):
        s = GM.GuiState()
        s.on_ack(json.dumps(dict(seq=1, cmd="start", accepted=False, reason="x")), 3.0)
        self.assertEqual(s.last_ack()["reason"], "x")


class HandsFreeSyncTests(unittest.TestCase):
    def active(self, on):
        return json.dumps(dict(guard=dict(attempt_active=on, link_ok=True)))

    def test_lock_stays_until_the_rover_reports_the_attempt_over(self):
        s = GM.GuiState()
        s.declare(0.0)
        s.on_telemetry(self.active(False), 0.5)
        self.assertFalse(s.sync_hands_free(0.5))                 # not confirmed yet, still waiting
        self.assertTrue(s.hands_free)
        s.on_telemetry(self.active(True), 1.0)
        self.assertFalse(s.sync_hands_free(1.0))
        self.assertTrue(s.hands_free)
        s.on_telemetry(self.active(False), 9.0)                  # mission ended
        self.assertTrue(s.sync_hands_free(9.0))
        self.assertFalse(s.hands_free)

    def test_unconfirmed_declaration_times_out(self):
        s = GM.GuiState()
        s.declare(0.0)
        self.assertFalse(s.sync_hands_free(2.0))
        self.assertTrue(s.sync_hands_free(3.5))
        self.assertFalse(s.hands_free)

    def test_no_declaration_means_nothing_to_release(self):
        s = GM.GuiState()
        self.assertFalse(s.sync_hands_free(100.0))

    def test_new_acks_are_handed_out_once(self):
        s = GM.GuiState()
        s.on_ack(json.dumps(dict(seq=1, accepted=False)), 0.0)
        s.on_ack(json.dumps(dict(seq=2, accepted=True)), 0.1)
        self.assertEqual([a["seq"] for a in s.new_acks()], [1, 2])
        self.assertEqual(s.new_acks(), [])
        s.on_ack(json.dumps(dict(seq=3, accepted=False)), 0.2)
        self.assertEqual([a["seq"] for a in s.new_acks()], [3])

    def test_new_acks_when_the_buffer_overflows(self):
        s = GM.GuiState()
        for i in range(100):
            s.on_ack(json.dumps(dict(seq=i)), 0.0)
        got = s.new_acks()
        self.assertEqual(len(got), s.acks.maxlen)
        self.assertEqual(got[-1]["seq"], 99)


class InputTests(unittest.TestCase):
    def test_keys(self):
        self.assertEqual(GM.drive_from_keys({"w"}, 0.3, 1.0), (0.3, 0.0))
        self.assertEqual(GM.drive_from_keys({"S"}, 0.3, 1.0), (-0.3, 0.0))
        self.assertEqual(GM.drive_from_keys({"a", "up"}, 0.3, 1.0), (0.3, 1.0))
        self.assertEqual(GM.drive_from_keys({"d"}, 0.3, 1.0), (0.0, -1.0))

    def test_opposite_and_unknown_keys_cancel(self):
        self.assertEqual(GM.drive_from_keys({"w", "s"}, 0.3, 1.0), (0.0, 0.0))
        self.assertEqual(GM.drive_from_keys({"a", "d"}, 0.3, 1.0), (0.0, 0.0))
        self.assertEqual(GM.drive_from_keys({"q", "x", "space"}, 0.3, 1.0), (0.0, 0.0))
        self.assertEqual(GM.drive_from_keys(set(), 0.3, 1.0), (0.0, 0.0))

    def test_pad_clamps_speed_and_unknown_direction(self):
        self.assertEqual(GM.pad_drive("fwd", 5, 0.3, 1.0), (0.3, 0.0))
        self.assertEqual(GM.pad_drive("fwd", -1, 0.3, 1.0), (0.0, 0.0))
        self.assertEqual(GM.pad_drive("left", 0.5, 0.3, 1.0), (0.0, 0.5))
        self.assertEqual(GM.pad_drive("sideways", 1, 0.3, 1.0), (0.0, 0.0))


class MapTests(unittest.TestCase):
    def test_fit_keeps_aspect_and_centres(self):
        s, ox, oy = GM.fit_map(9.0, 5.0, 900, 600, margin=0)
        self.assertAlmostEqual(s, 100.0)
        self.assertAlmostEqual(ox, 0.0)
        self.assertAlmostEqual(oy, 50.0)
        self.assertEqual(GM.to_px(9.0, 5.0, s, ox, oy), (900.0, 550.0))

    def test_tiny_canvas_and_zero_world_do_not_divide_by_zero(self):
        s, _, _ = GM.fit_map(0, 0, 10, 10)
        self.assertGreater(s, 0)

    def test_heading_vector_uses_display_convention(self):
        x, y = GM.heading_vec(90)                                # 90 deg = down on screen
        self.assertAlmostEqual(x, 0.0, places=6)
        self.assertAlmostEqual(y, 1.0)
        self.assertAlmostEqual(GM.heading_vec(0)[0], 1.0)


class RosGraphTests(unittest.TestCase):
    def test_snapshot_sorts_nodes_topics_and_endpoint_names(self):
        graph = GM.ros_graph_snapshot(
            [("brain", "/"), ("lidar", "/rover"), ("brain", "/")],
            [
                ("/scan", ["sensor_msgs/msg/LaserScan"], [("lidar_node", "/rover")], [("brain", "/")]),
                ("/clock", ["rosgraph_msgs/msg/Clock"], [], [("brain", "/")]),
            ],
        )
        self.assertEqual(graph["nodes"], ["/brain", "/rover/lidar"])
        self.assertEqual([row["name"] for row in graph["topics"]], ["/clock", "/scan"])
        scan = graph["topics"][1]
        self.assertEqual(scan["publishers"], ["/rover/lidar_node"])
        self.assertEqual(scan["subscribers"], ["/brain"])

    def test_empty_namespace_and_duplicate_endpoints_are_normalised(self):
        graph = GM.ros_graph_snapshot(
            [("camera", "")],
            [("/image", ["sensor_msgs/msg/Image"], [("camera", ""), ("camera", "/")], [])],
        )
        self.assertEqual(graph["nodes"], ["/camera"])
        self.assertEqual(graph["topics"][0]["publishers"], ["/camera"])


class TextTests(unittest.TestCase):
    def test_fmt_unknowns(self):
        self.assertEqual(GM.fmt(None), "--")
        self.assertEqual(GM.fmt(float("nan")), "--")
        self.assertEqual(GM.fmt("x"), "--")
        self.assertEqual(GM.fmt(1.234, 1, " m"), "1.2 m")

    def test_status_text_without_pose_says_unknown(self):
        self.assertIn("pose: unknown", GM.status_text(dict(mission="STOPPED", pose=None)))
        self.assertEqual(GM.status_text(None), "no telemetry yet")
        t = GM.status_text(dict(mission="GOTO", step=1, steps=4, nav="APPROACH", target=2, pose=dict(x=1, y=2, yaw=math.pi / 2, std=0.1)))
        self.assertIn("yaw 90 deg", t)

    def test_link_text_colours(self):
        s = GM.GuiState(stale_s=2.0)
        self.assertEqual(GM.link_text(s, 0.0)[1], "red")
        s.on_telemetry(tel(tx_kbps=100, max_kbps=4000), 0.0)
        self.assertEqual(GM.link_text(s, 0.5)[1], "green")
        self.assertEqual(GM.link_text(s, 9.0)[1], "red")
        s.on_telemetry(json.dumps(dict(guard=dict(link_ok=False))), 10.0)
        self.assertEqual(GM.link_text(s, 10.1)[1], "amber")


if __name__ == "__main__":
    unittest.main()

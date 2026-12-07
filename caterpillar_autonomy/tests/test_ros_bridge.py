"""ros/bridge.py against a real App on the kinematic simulator (no ROS needed)."""
import json
import os
import tempfile
import unittest

from ros.bridge import Bridge
from tests import IsolatedTest
from tests.apprun import SimApp


def js(**kw):
    return json.dumps(kw)


class BridgeTests(IsolatedTest):
    def setUp(self):
        super().setUp()
        self.log = os.path.join(tempfile.mkdtemp(prefix="cat_decl_"), "decl.jsonl")
        self.sa = SimApp(stage=5, overrides={"ros": {"declaration_log": self.log}}, speed=20.0).start()
        self.b = Bridge(self.sa.app, self.sa.cfg["ros"])

    def tearDown(self):
        self.sa.stop()
        super().tearDown()

    def live(self, t):
        self.assertTrue(self.b.handle_heartbeat(js(seq=int(t * 10), t=t, hands_free=False), t))

    def decl(self):
        if not os.path.exists(self.log):
            return []
        with open(self.log, encoding="utf-8") as f:
            return [json.loads(x) for x in f if x.strip()]

    def test_telemetry_is_strict_json_with_guard_state(self):
        self.sa.wait_sim(1.0)
        tel = json.loads(self.b.telemetry(0.0))
        self.assertEqual(tel["stage"], 5)
        self.assertIn("guard", tel)
        self.assertFalse(tel["guard"]["link_ok"])
        self.assertEqual(tel["max_kbps"], self.sa.cfg["ros"]["max_link_kbps"])

    def test_start_needs_a_heartbeat(self):
        self.sa.wait_sim(0.5)
        ack = self.b.handle_command(js(cmd="start", seq=1), 0.0)
        self.assertFalse(ack["accepted"])
        self.assertEqual(self.sa.core.mission.state, "STOPPED")
        self.live(0.0)
        ack = self.b.handle_command(js(cmd="start", seq=2), 0.1)
        self.assertTrue(ack["accepted"], ack)
        self.assertTrue(self.sa.wait_sim(5.0, until=lambda: self.sa.core.mission.state != "STOPPED"))

    def test_estop_latches_in_the_core_and_blocks_start(self):
        self.live(0.0)
        self.assertTrue(self.b.handle_command(js(cmd="estop", seq=1), 0.0)["accepted"])
        self.assertTrue(self.sa.core.estop)
        self.assertFalse(self.b.handle_command(js(cmd="start", seq=2), 0.1)["accepted"])
        self.assertTrue(self.sa.core.estop)                     # a refused start must not clear the core's E-STOP
        ack = self.b.handle_command(js(cmd="clear_estop", confirm=True, seq=3), 0.2)
        self.assertTrue(ack["accepted"], ack)
        self.assertFalse(self.sa.core.estop)

    def test_drive_pulse_sets_the_override_and_link_loss_cancels_it(self):
        self.live(0.0)
        self.assertTrue(self.b.handle_command(js(cmd="drive", v=0.2, w=0.0, sec=2.0, seq=1), 0.0)["accepted"])
        self.assertIsNotNone(self.sa.core.override)
        self.b.step(0.5)
        self.assertIsNotNone(self.sa.core.override)             # link still fresh
        self.b.step(5.0)                                        # heartbeat is 5 s old
        self.assertIsNone(self.sa.core.override)
        self.assertFalse(self.b.handle_command(js(cmd="drive", v=0.2, w=0.0, seq=2), 5.1)["accepted"])

    def test_attempt_locks_controls_and_writes_the_declaration_log(self):
        self.live(0.0)
        self.assertTrue(self.b.handle_command(js(cmd="attempt_start", seq=1), 0.0)["accepted"])
        self.assertFalse(self.b.handle_command(js(cmd="drive", v=0.1, w=0.0, seq=2), 0.1)["accepted"])
        self.assertTrue(self.b.handle_command(js(cmd="stop", seq=3), 0.2)["accepted"])
        kinds = [r["kind"] for r in self.decl()]
        self.assertEqual(kinds, ["attempt_start", "attempt_end"])
        self.assertIn("wall", self.decl()[0])

    def test_garbage_never_raises(self):
        for text in ("", "{", "[]", "null", js(cmd="nope"), js(cmd="drive"), '{"cmd":"drive","v":NaN,"w":0}'):
            ack = self.b.handle_command(text, 0.0)
            self.assertFalse(ack["accepted"], text)
        self.assertFalse(self.b.handle_heartbeat("nope"))
        self.assertFalse(self.b.handle_heartbeat(js(seq="x")))

    def test_failed_action_stops_and_ends_the_attempt(self):
        self.live(0.0)
        real = self.sa.app.command

        def boom(name, arg=None):
            if name == "start":
                raise RuntimeError("boom")
            return real(name, arg)
        self.sa.app.command = boom
        ack = self.b.handle_command(js(cmd="attempt_start", seq=1), 0.0)
        self.assertFalse(ack["accepted"])
        self.assertFalse(self.b.guard.attempt_active)

    def test_camera_and_world_payloads(self):
        self.sa.wait_sim(1.0)
        jpg = self.b.camera_jpeg()
        self.assertTrue(jpg is not None and jpg[:2] == b"\xff\xd8")
        world = self.b.world()
        self.assertIsInstance(json.loads(world), dict)

    def test_link_rate_counts_a_ten_second_window(self):
        self.b.note_sent(1250, 0.0)                              # 10 kbit
        self.assertAlmostEqual(self.b.link_kbps(5.0), 1.0)       # 10 kbit over the 10 s window
        self.assertAlmostEqual(self.b.link_kbps(20.0), 0.0)      # the sample is older than the window


if __name__ == "__main__":
    unittest.main()

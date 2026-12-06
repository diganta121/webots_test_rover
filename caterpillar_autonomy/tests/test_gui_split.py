"""PLAN_v9 part 5: the second GUI-split step (rover only computes what somebody asked for; the ground station builds the rest).
python -m unittest tests.test_gui_split -v"""
import os
import socket
import sys
import time
import unittest

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
import tests  # noqa: F401,E402
from tests import IsolatedTest
from autonomy.telemetry import pack_json, read_frame
from tests.apprun import SimApp

TEL = {"telemetry": {"enabled": True, "host": "127.0.0.1", "port": 0}}


def wait_for(fn, timeout=15.0):
    end = time.time() + timeout
    while time.time() < end:
        if fn():
            return True
        time.sleep(0.05)
    return bool(fn())


class RoverTelemetryCase(IsolatedTest):
    OVERRIDES = TEL

    def setUp(self):
        super().setUp()
        self.sa = SimApp(stage=5, overrides=self.OVERRIDES).start()
        self.app = self.sa.app
        self.app.start_telemetry()
        self.srv = self.app.telemetry
        self.socks = []

    def tearDown(self):
        for s in self.socks:
            s.close()
        self.srv.stop()
        self.sa.stop()
        super().tearDown()

    def connect(self, channels=None):
        s = socket.create_connection(("127.0.0.1", self.srv.port), timeout=10)
        self.socks.append(s)
        if channels is not None:
            s.sendall(pack_json({"cmd": "subscribe", "channels": channels}))
        return s

    def subscribed(self, n_clients=1):
        """Wait until the server has applied the subscribe of the last client, then forget what was encoded before it."""
        self.assertTrue(wait_for(lambda: len(self.srv.clients) >= n_clients and self.srv.clients[n_clients - 1].authed))
        time.sleep(0.5)
        self.srv.encode_ms.clear()

    def channels_seen(self, s, seconds):
        s.settimeout(0.5)
        seen, end = set(), time.time() + seconds
        while time.time() < end:
            try:
                h, _ = read_frame(s)
            except socket.timeout:
                continue
            seen.add(h.get("ch"))
        return seen


class WantedChannelTests(RoverTelemetryCase):
    """S1: nothing is encoded for a channel no connected client subscribed to."""

    def test_a_client_subscribed_to_nothing_costs_no_encoding(self):
        self.connect(["hello"])
        self.subscribed()
        self.sa.wait_sim(4)
        self.assertEqual(self.srv.encode_ms, {}, "the streamer encoded channels nobody asked for")

    def test_only_the_subscribed_channels_are_encoded(self):
        s = self.connect(["state"])
        self.subscribed()
        self.channels_seen(s, 1)                                    # the frames queued before the subscribe was applied
        self.srv.encode_ms.clear()
        seen = self.channels_seen(s, 3)
        self.assertIn("state", seen)
        self.assertEqual(seen, {"state"})
        self.assertEqual(set(self.srv.encode_ms) - {"state"}, set(), self.srv.encode_ms)

    def test_a_late_subscribe_gets_the_channel_at_once(self):
        s = self.connect(["hello"])
        self.subscribed()
        self.channels_seen(s, 1)
        s.sendall(pack_json({"cmd": "subscribe", "channels": ["hello", "camera", "grid"]}))
        seen = self.channels_seen(s, 4)
        self.assertTrue({"camera", "grid"} <= seen, seen)

    def test_with_no_subscribe_the_client_still_gets_everything(self):
        """`subscribe []` and no subscribe both mean ALL (ros_bridge and the Mirror rely on it)."""
        s = self.connect()
        seen = self.channels_seen(s, 4)
        self.assertTrue({"hello", "state", "app", "viz", "scan", "grid", "camera"} <= seen, seen)
        s2 = self.connect([])
        self.assertIn("state", self.channels_seen(s2, 3))

    def test_one_client_wanting_a_channel_is_enough(self):
        self.connect(["hello"])
        s2 = self.connect(["camera"])
        self.subscribed(2)
        self.channels_seen(s2, 1)
        seen = self.channels_seen(s2, 3)
        self.assertIn("camera", seen)
        self.assertNotIn("state", seen)


if __name__ == "__main__":
    unittest.main()

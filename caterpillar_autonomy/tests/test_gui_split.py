"""PLAN_v9 part 5: the second GUI-split step (rover only computes what somebody asked for; the ground station builds the rest).
python -m unittest tests.test_gui_split -v"""
import os
import json
import socket
import sys
import time
import unittest

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
import tests  # noqa: F401,E402
from tests import IsolatedTest
import urllib.request

from autonomy.telemetry import pack_json, read_frame
from ground_station.mirror import Mirror
from ground_station.web import Web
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


class WorldChannelTests(RoverTelemetryCase):
    """S2: the rover sends the layout (when it changes) and a few hundred numbers; the ground station builds /api/world itself."""

    def read_world(self, s, n):
        s.settimeout(0.5)
        got, end = [], time.time() + 20
        while len(got) < n and time.time() < end:
            try:
                h, _ = read_frame(s)
            except socket.timeout:
                continue
            if h.get("ch") == "world":
                got.append(h)
        return got

    def test_world_channel_carries_the_layout_once_and_the_extras_every_time(self):
        self.app.command("start")
        s = self.connect(["world"])
        w = self.read_world(s, 3)
        self.assertEqual(len(w), 3)
        self.assertIsNotNone(w[0]["layout"])
        self.assertIn("markers", w[0]["layout"])
        self.assertIsNone(w[1]["layout"])                                        # unchanged: not sent again
        for k in ("route", "learned", "target", "crumbs", "markers_learned", "spots", "seen"):
            self.assertIn(k, w[1]["extras"])
        self.assertEqual(len(w[0]["flips"]), 2)

    def test_a_changed_layout_is_sent_again(self):
        s = self.connect(["world"])
        self.read_world(s, 2)
        self.app.cfg["_world"].set_marker(7, x=1.0, y=1.0, facing_deg=0.0)
        w = self.read_world(s, 4)
        self.assertTrue(any(m["layout"] and "7" in {str(k) for k in m["layout"]["markers"]} for m in w))

    def test_hello_says_the_world_channel_exists(self):
        s = self.connect(["hello"])
        h, _ = read_frame(s)
        self.assertEqual(h["ch"], "hello")
        self.assertIn("world_hz", h["rates"])


class GroundStationCase(RoverTelemetryCase):
    """A real ground station (Mirror + Web) on the rover's stream."""

    def setUp(self):
        super().setUp()
        self.mirror = Mirror("127.0.0.1", self.srv.port, retry_s=0.2).start()
        self.web = Web(self.mirror, "127.0.0.1", 0).start()
        self.base = f"http://127.0.0.1:{self.web.port}"
        self.assertTrue(wait_for(lambda: self.mirror.connected and self.mirror.core.last_image is not None and self.mirror.core.last_scan is not None
                                 and self.mirror.st and self.mirror.wm is not None))

    def tearDown(self):
        self.mirror.stop()
        self.web.stop()
        super().tearDown()

    def get(self, path):
        with urllib.request.urlopen(self.base + path, timeout=10) as r:
            return r.status, r.read()


class GroundStationWorldTests(GroundStationCase):
    def test_the_ground_station_answers_api_world_itself_and_identically(self):
        self.app.command("start")
        self.sa.wait_sim(20)
        self.sa._run = False                                                 # freeze the simulator, let the stream catch up
        time.sleep(3.0)                                                      # grid (2 Hz), viz (5 Hz), scan and world (2 Hz) all arrive again
        before = self.srv.encode_ms.get("world", [0])[0]
        n_rpc = self.mirror.rx_msgs["rpc"]
        code, body = self.get("/api/world")
        self.assertEqual(code, 200)
        self.assertEqual(self.mirror.rx_msgs["rpc"], n_rpc, "the ground station asked the rover for /api/world")
        with self.app.lock:
            mine = json.loads(json.dumps(self.app.world_json(), default=str))
        theirs = json.loads(body)
        self.assertEqual(sorted(mine), sorted(theirs))
        for k in mine:
            if k in ("grid", "blind"):                                       # float16 log-odds on the wire: allow a few cells at the threshold
                a = {tuple(c) for c in mine[k]}
                b = {tuple(c) for c in theirs[k]}
                self.assertLessEqual(len(a ^ b), max(3, len(a) // 50), k)
            else:
                self.assertEqual(mine[k], theirs[k], k)
        self.assertGreater(before, 0)

    def test_a_rover_without_the_world_channel_is_still_served_by_rpc(self):
        self.mirror.wm = None                                                # what an old rover looks like to the ground station
        self.mirror._on_world = lambda *a: None
        code, body = self.get("/api/world")
        self.assertEqual(code, 200)
        self.assertIn("robot", json.loads(body))


if __name__ == "__main__":
    unittest.main()

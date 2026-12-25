"""V8 GUI split: telemetry framing, the rover-side stream server, the ground station mirror and its web server.
python -m unittest tests.test_telemetry -v"""
import json
import os
import socket
import sys
import threading
import time
import unittest
import urllib.request
import zlib

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
import tests  # noqa: F401,E402
from tests import IsolatedTest
from autonomy.dashboard import Dashboard
from autonomy.telemetry import _Client, pack_bin, pack_json, parse_body, read_frame
from ground_station.mirror import Mirror
from ground_station.web import Web
from tests.apprun import SimApp

TEL = {"telemetry": {"enabled": True, "host": "127.0.0.1", "port": 0}}


def get(url, timeout=10):
    with urllib.request.urlopen(url, timeout=timeout) as r:
        return r.status, r.read(), r.headers.get("Content-Type")


def post(url, body):
    rq = urllib.request.Request(url, json.dumps(body).encode(), {"Content-Type": "application/json"})
    with urllib.request.urlopen(rq, timeout=10) as r:
        return json.loads(r.read())


def wait_for(fn, timeout=15.0):
    end = time.time() + timeout
    while time.time() < end:
        if fn():
            return True
        time.sleep(0.05)
    return bool(fn())


class FramingTests(unittest.TestCase):
    def test_json_and_binary_frames_round_trip_over_a_socket(self):
        a, b = socket.socketpair()
        a.sendall(pack_json({"ch": "state", "t": 1.5, "seq": 3, "st": {"x": [1, 2]}}))
        payload = bytes(range(256)) * 40
        a.sendall(pack_bin({"ch": "scan", "n": 3}, payload))
        h, p = read_frame(b)
        self.assertEqual((h["ch"], h["st"], p), ("state", {"x": [1, 2]}, None))
        h, p = read_frame(b)
        self.assertEqual((h["ch"], h["n"], p), ("scan", 3, payload))
        a.close()
        with self.assertRaises(ConnectionError):
            read_frame(b)
        b.close()

    def test_bad_frames_are_refused(self):
        with self.assertRaises(ValueError):
            parse_body(b"X123")
        a, b = socket.socketpair()
        a.sendall(b"\xff\xff\xff\xff")
        with self.assertRaises(ValueError):
            read_frame(b)
        a.close()
        b.close()


class _StuckSock:
    """A client that accepts nothing: sendall blocks until released."""

    def __init__(self):
        self.release = threading.Event()
        self.sent = 0

    def settimeout(self, t):
        pass

    def setsockopt(self, *a):
        pass

    def sendall(self, data):
        self.release.wait(5)
        raise OSError("gone")

    def shutdown(self, how):
        pass

    def close(self):
        pass


class _FakeServer:
    tc = {"event_queue_len": 50, "queue_len": 4, "send_timeout_s": 1.0}

    def _forget(self, c):
        pass

    def on_command(self, c, m):
        pass


class SlowClientTests(unittest.TestCase):
    def test_a_client_that_reads_nothing_never_blocks_push_and_its_queue_is_bounded(self):
        s = _StuckSock()
        c = _Client.__new__(_Client)                       # no reader thread (a stuck socket has nothing to read)
        c.server, c.sock, c.addr = _FakeServer(), s, ("x", 0)
        c.cond = threading.Condition()
        from autonomy.telemetry import ALL_CHANNELS
        from collections import deque
        c.q = {ch: deque(maxlen=4) for ch in ALL_CHANNELS}
        c.subs, c.alive = set(ALL_CHANNELS), True
        c.greeted = True       # STALE (2026-12-24): push() ignores data channels until the hello frame is queued (_Client.greeted, added later)
        c.dropped = {ch: 0 for ch in ALL_CHANNELS}
        c.sent_bytes, c.sent_msgs = dict(c.dropped), dict(c.dropped)
        threading.Thread(target=c._writer, daemon=True).start()
        t0 = time.perf_counter()
        for i in range(2000):
            c.push("camera", pack_bin({"ch": "camera", "i": i}, b"x" * 20000))
        dt = time.perf_counter() - t0
        self.assertLess(dt, 1.0, dt)
        self.assertLessEqual(len(c.q["camera"]), 4)
        self.assertGreaterEqual(c.dropped["camera"], 1990)
        newest = parse_body(c.q["camera"][-1][4:])[0]["i"]
        self.assertEqual(newest, 1999)                      # drop-OLDEST: the newest picture is the one that stays
        s.release.set()
        c.alive = False


class RoverSideTests(IsolatedTest):
    def setUp(self):
        super().setUp()
        self.sa = SimApp(stage=5, overrides=TEL).start()
        self.app = self.sa.app
        self.app.start_telemetry()
        self.srv = self.app.telemetry
        self.port = self.srv.port

    def tearDown(self):
        self.srv.stop()
        self.sa.stop()
        super().tearDown()

    def test_no_client_means_no_work(self):
        self.sa.wait_sim(5)
        self.assertEqual(self.srv.encode_ms, {})
        self.assertTrue(all(v == 0 for v in self.srv.seq.values()), self.srv.seq)
        self.assertEqual(self.srv.errors, 0)

    def test_a_client_gets_hello_state_scan_grid_camera_and_the_work_stops_when_it_leaves(self):
        s = socket.create_connection(("127.0.0.1", self.port), timeout=10)
        got = {}
        end = time.time() + 20
        while time.time() < end and not {"hello", "state", "app", "scan", "grid", "camera"} <= set(got):
            h, p = read_frame(s)
            if h["ch"] != "state" or h["st"].get("pose"):           # the first state can come before the core has stepped once
                got.setdefault(h["ch"], (h, p))
        self.assertEqual(got["hello"][0]["protocol"], 1)
        self.assertIn("markers", got["hello"][0]["cfg"])
        self.assertIn("pose", got["state"][0]["st"])
        self.assertEqual(len(got["scan"][1]), got["scan"][0]["n"] * 8)
        self.assertEqual(got["camera"][0]["enc"], "jpeg")
        self.assertEqual(got["camera"][1][:2], b"\xff\xd8")
        s.close()
        self.assertTrue(wait_for(lambda: not self.srv.clients))
        self.sa.wait_sim(1)
        n = sum(e[0] for e in self.srv.encode_ms.values())
        self.sa.wait_sim(3)
        self.assertEqual(n, sum(e[0] for e in self.srv.encode_ms.values()))      # nothing encoded after the client left

    def test_estop_from_a_client_stops_the_rover(self):
        self.app.command("start")
        s = socket.create_connection(("127.0.0.1", self.port), timeout=10)
        from autonomy.telemetry import pack_json as pj
        s.sendall(pj({"cmd": "estop"}))
        self.assertTrue(wait_for(lambda: self.app.core.estop))
        s.sendall(pj({"cmd": "param", "path": "camera.z_m", "value": [1, 2]}))   # a bad command must not hurt
        self.sa.wait_sim(1)
        self.assertTrue(self.app.core.estop)
        self.assertEqual(self.srv.errors, 1)
        s.close()


class _LayerBase(IsolatedTest):
    """A simulated App with the telemetry server, and `collect` = one client that subscribes to some channels and reads."""
    OV = {}
    STAGE = 5

    def setUp(self):
        super().setUp()
        self.sa = SimApp(stage=self.STAGE, overrides=self.OV).start()
        self.app = self.sa.app
        self.app.start_telemetry()
        self.srv = self.app.telemetry

    def tearDown(self):
        self.srv.stop()
        self.sa.stop()
        super().tearDown()

    def collect(self, channels, want, secs=20.0, skip=lambda h: False):
        """Connect, subscribe to `channels` (None = no subscribe frame), read until every channel in `want` has come or `secs` passed.
        skip(header): True = not the message the test waits for, read on."""
        s = socket.create_connection(("127.0.0.1", self.srv.port), timeout=5)
        if channels is not None:
            s.sendall(pack_json(dict(cmd="subscribe", channels=channels)))
        s.settimeout(1.0)
        got = {}
        end = time.time() + secs
        try:
            while time.time() < end and not set(want) <= set(got):
                try:
                    h, p = read_frame(s)
                except socket.timeout:
                    continue
                if not skip(h):
                    got.setdefault(h["ch"], (h, p))
        finally:
            s.close()
        return got


class LayerChannelTests(_LayerBase):
    """v9 VIZ: path / obstacles / stvl / terrain are OPT-IN channels: built only while a client subscribed, sent only when their source changed."""
    OV = dict(TEL, stvl={"enabled": True, "decay_s": 20.0}, telemetry={"enabled": True, "host": "127.0.0.1", "port": 0, "stvl_max_points": 40})

    def test_a_client_that_never_subscribed_gets_no_layer_and_nothing_is_built_for_it(self):
        self.app.command("start")
        got = self.collect(None, {"nothing"}, secs=4.0)
        self.assertIn("state", got)
        self.assertEqual({"path", "obstacles", "stvl", "terrain"} & set(got), set())
        self.assertEqual({"path", "obstacles", "stvl", "terrain"} & set(self.srv.encode_ms), set())

    def test_a_subscribed_client_gets_stvl_voxels_with_their_age_capped_to_the_configured_count(self):
        self.app.command("start")
        got = self.collect(["state", "stvl", "path", "obstacles"], {"stvl", "path", "obstacles"},
                           skip=lambda h: h["ch"] == "stvl" and not h["n"])   # Start empties the map: the first message may rightly hold no voxel
        self.assertTrue({"stvl", "path", "obstacles"} <= set(got), sorted(got))
        h, p = got["stvl"]
        a = np.frombuffer(zlib.decompress(p), np.float32).reshape(-1, 4)
        self.assertEqual(len(a), h["n"])
        self.assertLessEqual(h["n"], 40)                                    # telemetry.stvl_max_points
        self.assertGreater(h["total"], 0)
        self.assertEqual(h["decay_s"], 20.0)
        self.assertTrue((a[:, 3] >= 0).all() and (a[:, 3] <= 20.0 + 1e-3).all())
        self.assertEqual(got["path"][0]["target"], self.app.core.nav.target)
        self.assertIsInstance(got["obstacles"][0]["obstacles"], list)
        self.assertEqual(self.srv.errors, 0, self.srv.last_error)

    def test_stvl_and_terrain_off_in_the_core_send_nothing_even_when_subscribed(self):
        cfg_has = (self.app.core.terrain is not None)
        self.assertFalse(cfg_has)                                           # stage 5 test config: terrain.enabled false
        got = self.collect(["terrain"], {"terrain"}, secs=3.0)
        self.assertNotIn("terrain", got)
        self.assertEqual(self.srv.errors, 0, self.srv.last_error)


class TerrainChannelTests(_LayerBase):
    STAGE = 6
    OV = dict(TEL, depth={"enabled": True}, terrain={"enabled": True})

    def test_terrain_arrives_as_float16_heights_with_nan_where_nothing_was_measured_and_a_lethal_mask(self):
        self.app.command("start")
        got = self.collect(["state", "terrain"], {"terrain"})
        self.assertIn("terrain", got)
        h, p = got["terrain"]
        raw = zlib.decompress(p)
        n = h["nx"] * h["ny"]
        z = np.frombuffer(raw[:n * 2], np.float16).reshape(h["ny"], h["nx"])
        self.assertEqual((h["nx"], h["ny"], h["res"]), (self.app.core.terrain.emap.nx, self.app.core.terrain.emap.ny, self.app.core.terrain.emap.res))
        self.assertTrue(np.isnan(z).any(), "most of the arena was never measured")
        self.assertEqual(len(raw), n * 2 + ((n + 7) // 8 if h["lethal"] else 0))
        self.assertEqual(self.srv.errors, 0, self.srv.last_error)


class GroundStationTests(IsolatedTest):
    def setUp(self):
        super().setUp()
        self.sa = SimApp(stage=5, overrides=TEL).start()
        self.app = self.sa.app
        self.app.start_telemetry()
        self.mirror = Mirror("127.0.0.1", self.app.telemetry.port, retry_s=0.2).start()
        self.web = Web(self.mirror, "127.0.0.1", 0).start()
        self.base = f"http://127.0.0.1:{self.web.port}"
        self.assertTrue(wait_for(lambda: self.mirror.connected and self.mirror.core.last_image is not None
                                 and self.mirror.core.last_scan is not None and self.mirror.st))

    def tearDown(self):
        self.mirror.stop()
        self.web.stop()
        self.app.telemetry.stop()
        self.sa.stop()
        super().tearDown()

    def test_state_has_every_key_of_the_old_dashboard(self):
        old = Dashboard(self.app, "127.0.0.1", 0)
        old.start()
        try:
            self.sa.wait_sim(2)
            old_state = json.loads(get(f"http://127.0.0.1:{old.httpd.server_address[1]}/api/state")[1])
            new_state = json.loads(get(self.base + "/api/state")[1])
        finally:
            old.stop()
        self.assertEqual(sorted(set(old_state) - set(new_state)), [])
        self.assertIn("gs", new_state)
        self.assertTrue(new_state["gs"]["connected"])
        for k in ("params", "toggles", "selftest", "stage_names", "health", "pose", "mission"):
            self.assertIn(k, new_state)

    def test_pictures_are_drawn_here_and_data_endpoints_are_forwarded(self):
        for path, ctype in (("/map.png", "image/png"), ("/lidar.png", "image/png"), ("/frame.jpg", "image/jpeg"), ("/", "text/html")):
            code, body, ct = get(self.base + path)
            self.assertEqual(code, 200, path)
            self.assertTrue(ct.startswith(ctype), (path, ct))
            self.assertGreater(len(body), 500, path)
        world = json.loads(get(self.base + "/api/world")[1])
        self.assertIn("robot", world)
        self.assertEqual(get(self.base + "/api/series/names")[0], 200)
        self.assertIn("events", json.loads(get(self.base + "/api/log")[1]))
        self.assertEqual(get(self.base + "/api/fsm")[0], 200)

    def test_commands_and_settings_are_forwarded_through_the_same_app_methods(self):
        ans = post(self.base + "/api/param", {"path": "mission.mode", "value": self.app.cfg["mission"]["mode"], "persist": False})
        self.assertTrue(ans["ok"])
        self.assertTrue(post(self.base + "/api/cmd", {"name": "estop"})["ok"])
        self.assertTrue(wait_for(lambda: self.app.core.estop))
        self.assertTrue(post(self.base + "/api/cmd", {"name": "clear_estop"})["ok"])
        self.assertTrue(wait_for(lambda: not self.app.core.estop))

    def test_state_is_pushed_by_server_sent_events(self):
        with urllib.request.urlopen(self.base + "/api/stream", timeout=10) as r:
            self.assertTrue(r.headers["Content-Type"].startswith("text/event-stream"))
            seen = []
            while len(seen) < 3:
                line = r.readline()
                if line.startswith(b"data: "):
                    seen.append(json.loads(line[6:]))
        self.assertIn("pose", seen[-1])
        self.assertIn("gs", seen[-1])

    def test_the_ground_station_reconnects_by_itself(self):
        self.app.telemetry.stop()
        self.assertTrue(wait_for(lambda: not self.mirror.connected))
        code, body, _ = get(self.base + "/api/state")                      # the last state stays readable, marked as not connected
        self.assertFalse(json.loads(body)["gs"]["connected"])
        from autonomy.telemetry import TelemetryServer
        self.app.cfg["telemetry"]["port"] = self.mirror.port
        self.app.telemetry = TelemetryServer(self.app).start()
        self.assertTrue(wait_for(lambda: self.mirror.connected, 20))
        self.assertTrue(wait_for(lambda: self.mirror.reconnects >= 1))


if __name__ == "__main__":
    unittest.main()

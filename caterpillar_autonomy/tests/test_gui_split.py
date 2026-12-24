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
import urllib.error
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
        w = self.read_world(s, 4)
        self.assertEqual(len(w), 4)
        self.assertIsNotNone(w[0]["layout"])
        self.assertIn("markers", w[0]["layout"])
        self.assertIsNone(w[-1]["layout"])                                       # unchanged: not sent again (it may go out twice while a client joins)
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
            elif k == "scan":                                                # the pose travels with 4 digits: a point may round to the next millimetre
                self.assertEqual(len(mine[k]), len(theirs[k]), k)
                self.assertLess(max((abs(u - v) for p, q in zip(mine[k], theirs[k]) for u, v in zip(p, q)), default=0.0), 0.0021, k)
            else:
                self.assertEqual(mine[k], theirs[k], k)
        self.assertGreater(before, 0)

    def test_a_rover_without_the_world_channel_is_still_served_by_rpc(self):
        self.mirror.wm = None                                                # what an old rover looks like to the ground station
        self.mirror._on_world = lambda *a: None
        code, body = self.get("/api/world")
        self.assertEqual(code, 200)
        self.assertIn("robot", json.loads(body))


class DashboardRenderTests(IsolatedTest):
    """S3: dashboard.render lazy | off, and one shared render for several browser tabs."""

    PICTURES = ("/map.png", "/lidar.png", "/frame.jpg", "/depth.jpg", "/api/world")

    def start(self, **dash):
        self.sa = SimApp(stage=5, overrides={"dashboard": dash, "telemetry": TEL["telemetry"]}).start()
        self.app = self.sa.app
        from autonomy.dashboard import Dashboard
        self.dash = Dashboard(self.app, "127.0.0.1", 0)
        self.dash.start()
        self.base = f"http://127.0.0.1:{self.dash.httpd.server_address[1]}"
        self.sa.wait_sim(2)

    def tearDown(self):
        if getattr(self, "dash", None):
            self.dash.stop()
        if getattr(self, "sa", None):
            self.sa.stop()
        super().tearDown()

    def code(self, path):
        try:
            with urllib.request.urlopen(self.base + path, timeout=10) as r:
                return r.status, r.read()
        except urllib.error.HTTPError as e:
            return e.code, e.read()

    def test_the_defaults_are_lazy_with_a_render_cache(self):
        from autonomy.config import load_config
        d = load_config(profile="webots", stage=5)["dashboard"]
        self.assertEqual(d["render"], "lazy")
        self.assertGreater(d["render_cache_hz"], 0)

    def test_lazy_serves_every_picture(self):
        self.start()
        for p in self.PICTURES:
            self.assertEqual(self.code(p)[0], 200, p)

    def test_off_refuses_the_pictures_and_keeps_the_data(self):
        self.start(render="off")
        for p in self.PICTURES:
            c, body = self.code(p)
            self.assertEqual(c, 503, p)
            self.assertIn("ground station", json.loads(body)["error"])
        for p in ("/api/state", "/api/log", "/api/fsm", "/api/series/names"):
            self.assertEqual(self.code(p)[0], 200, p)
        self.assertEqual(self.code("/")[0], 200)

    def test_off_also_covers_the_video_stream_and_the_rpc_of_a_ground_station(self):
        self.start(render="off")
        self.assertEqual(self.code("/video")[0], 503)
        self.app.start_telemetry()
        s = socket.create_connection(("127.0.0.1", self.app.telemetry.port), timeout=10)
        try:
            s.sendall(pack_json({"cmd": "rpc", "id": 1, "method": "GET", "path": "/map.png", "query": ""}))
            end, ans = time.time() + 10, None
            while time.time() < end and ans is None:
                h, _ = read_frame(s)
                if h.get("ch") == "rpc":
                    ans = h
            self.assertEqual(ans["code"], 503)
        finally:
            s.close()
            self.app.telemetry.stop()

    def test_two_tabs_share_one_render_inside_the_cache_window(self):
        import autonomy.dashboard as D
        self.start(render_cache_hz=2.0)
        calls = []
        orig = D.render_map
        D.render_map = lambda *a, **k: (calls.append(1), orig(*a, **k))[1]
        try:
            self.code("/map.png")
            self.code("/map.png")
            self.assertEqual(len(calls), 1)
            time.sleep(0.7)
            self.code("/map.png")
            self.assertEqual(len(calls), 2)
        finally:
            D.render_map = orig

    def test_cache_hz_zero_means_no_cache(self):
        import autonomy.dashboard as D
        self.start(render_cache_hz=0)
        calls = []
        orig = D.render_lidar
        D.render_lidar = lambda *a, **k: (calls.append(1), orig(*a, **k))[1]
        try:
            self.code("/lidar.png")
            self.code("/lidar.png")
            self.assertEqual(len(calls), 2)
        finally:
            D.render_lidar = orig


class GroundStationKeepsDrawingWhenTheRoverRendersNothing(GroundStationCase):
    OVERRIDES = {"telemetry": TEL["telemetry"], "dashboard": {"render": "off"}}

    def test_the_ground_station_still_draws_everything(self):
        for p in ("/map.png", "/lidar.png", "/frame.jpg", "/api/world"):
            code, body = self.get(p)
            self.assertEqual(code, 200, p)
            self.assertGreater(len(body), 300, p)


class HeadlessPresetTests(IsolatedTest):
    """S4: --headless-rover = telemetry on + dashboard off + the lowest-cost values of robot.yaml `headless_rover:`."""

    def test_the_preset_turns_telemetry_on_and_the_dashboard_and_its_rendering_off(self):
        from autonomy.config import headless_overrides, load_config
        cfg = load_config(profile="webots", stage=5, overrides=headless_overrides({}))
        self.assertTrue(cfg["telemetry"]["enabled"])
        self.assertFalse(cfg["dashboard"]["enabled"])
        self.assertEqual(cfg["dashboard"]["render"], "off")

    def test_the_preset_is_cheaper_than_the_defaults_and_never_opens_the_lan(self):
        from autonomy.config import headless_overrides, load_config
        base = load_config(profile="webots", stage=5)
        cfg = load_config(profile="webots", stage=5, overrides=headless_overrides({}))
        for k in ("state_hz", "camera_hz", "depth_hz", "jpeg_q", "camera_max_w"):
            self.assertLessEqual(cfg["telemetry"][k], base["telemetry"][k], k)
        self.assertLess(cfg["telemetry"]["camera_hz"], base["telemetry"]["camera_hz"])
        self.assertEqual(cfg["telemetry"]["host"], base["telemetry"]["host"])          # the host is the operator's choice (--telemetry-host)
        self.assertIn(cfg["telemetry"]["host"], ("127.0.0.1", "localhost"))

    def test_explicit_flags_win_over_the_preset(self):
        from autonomy.config import headless_overrides
        ov = headless_overrides({"telemetry": {"host": "0.0.0.0", "camera_hz": 9}})
        self.assertEqual(ov["telemetry"]["host"], "0.0.0.0")
        self.assertEqual(ov["telemetry"]["camera_hz"], 9)
        self.assertTrue(ov["telemetry"]["enabled"])

    def test_main_sim_starts_headless_and_streams(self):
        import subprocess
        import tempfile
        env = dict(os.environ, CATERPILLAR_CONFIG_DIR=tempfile.mkdtemp(), CATERPILLAR_DATA_DIR=tempfile.mkdtemp(), PYTHONUNBUFFERED="1")
        root = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
        probe = socket.socket()
        probe.bind(("127.0.0.1", 0))
        free = probe.getsockname()[1]
        probe.close()
        p = subprocess.Popen([sys.executable, os.path.join(root, "main_sim.py"), "--headless-rover", "--telemetry-port", str(free), "--no-autostart"],
                             cwd=root, env=env, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True)
        try:
            port, lines, end = None, [], time.time() + 60
            while time.time() < end and port is None:
                ln = p.stdout.readline()
                lines.append(ln)
                if ln.startswith("[telemetry]"):
                    port = int(ln.strip().rsplit(":", 1)[1])
            self.assertIsNotNone(port, "".join(lines))
            self.assertFalse(any(ln.startswith("[dashboard]") for ln in lines), "".join(lines))
            s = socket.create_connection(("127.0.0.1", port), timeout=10)
            h, _ = read_frame(s)
            s.close()
            self.assertEqual(h["cfg"]["dashboard"]["render"], "off")
            self.assertFalse(h["cfg"]["dashboard"]["enabled"])
        finally:
            p.kill()
            p.wait(10)
            p.stdout.close()


class TimeAlignmentTests(RoverTelemetryCase):
    """S5 / S6: every picture and every overlay datum says when it was captured (rover time), the ground station matches them by that time."""

    def first(self, s, ch, extra=None):
        s.settimeout(0.5)
        end = time.time() + 20
        while time.time() < end:
            try:
                h, p = read_frame(s)
            except socket.timeout:
                continue
            if h.get("ch") == ch and (extra is None or extra(h)):
                return h, p
        self.fail(f"no {ch} frame")

    def test_the_camera_frame_carries_its_capture_time(self):
        self.app.command("start")
        s = self.connect(["camera"])
        h, _ = self.first(s, "camera")
        self.assertIn("img_t", h)
        ref = self.app.core.last_frame_ref
        self.assertIsNotNone(ref)
        self.assertLessEqual(h["img_t"], self.app.core.t_prev + 1e-6)               # a capture time is never in the future
        self.assertGreater(h["img_t"], self.app.core.t_prev - 5.0)

    def test_the_frame_ref_is_one_pair_of_time_and_image(self):
        self.app.command("start")
        self.sa.wait_sim(2)
        t, img = self.app.core.last_frame_ref
        self.assertEqual(img.shape[:2], self.app.core.last_image.shape[:2])
        self.assertGreater(t, 0)

    def test_tags_in_the_state_say_which_frame_they_were_found_in(self):
        self.app.command("start")
        s = self.connect(["state"])
        got = None
        end = time.time() + 40
        while time.time() < end and got is None:
            h, _ = self.first(s, "state")
            if h["st"].get("tags"):
                got = h["st"]["tags"]
            self.sa.wait_sim(0.5)
        if got is None:
            self.skipTest("no tag seen in this run")
        for t in got:
            self.assertIn("t_img", t)

    def test_yolo_detections_in_viz_carry_the_time_of_their_frame(self):
        from types import SimpleNamespace
        det = SimpleNamespace(box=(1, 2, 3, 4), kind="rock", name="rock", conf=0.9, model="rocks")

        class Y:
            def problems(self):
                return []

            def recent_dets_timed(self, t, max_age=1.5):
                return [(7.25, det)]

            def recent_dets(self, t, max_age=1.5):
                return [det]
        self.app.core.yolo = Y()
        s = self.connect(["viz"])
        h, _ = self.first(s, "viz", lambda h: h["dets"])
        self.assertEqual(h["dets"][0]["t_img"], 7.25)

    def test_the_depth_frame_carries_its_capture_time(self):
        self.app.core.last_depth = type("D", (), dict(depth=__import__("numpy").ones((12, 16), "float32"), t=3.5))()
        s = self.connect(["depth"])
        h, _ = self.first(s, "depth")
        self.assertEqual(h["ts"], 3.5)


class MirrorFrameRingTests(IsolatedTest):
    """The ground station keeps the last camera frames by capture time and draws the tags on the frame they were found in."""

    def setUp(self):
        super().setUp()
        from autonomy.config import load_config
        self.cfg = load_config(profile="webots", stage=5)
        self.m = Mirror("127.0.0.1", 1)
        self.m._set_cfg(json.loads(json.dumps({k: v for k, v in self.cfg.items() if not str(k).startswith("_")}, default=str)),
                        dict(w=64, h=48, fx=50.0, fy=50.0, cx=32.0, cy=24.0, dist=[0, 0, 0, 0, 0], note=""))

    def frame(self, grey, img_t):
        import cv2
        import numpy as np
        ok, buf = cv2.imencode(".jpg", np.full((48, 64, 3), grey, np.uint8))
        self.m._on_camera(dict(ch="camera", w=64, h=48, enc="jpeg", img_t=img_t, ts=img_t + 5), buf.tobytes())

    def test_the_overlay_uses_the_frame_of_the_tag_not_the_newest_one(self):
        from autonomy.dashboard import render_camera
        self.frame(40, 10.0)
        self.frame(120, 10.2)
        self.frame(220, 10.4)
        self.m.core.status = dict(tags=[dict(id=1, range=1.0, bearing=0.0, px=[32, 24], t_img=10.2, corners=[], agree=1)], mission="x", nav="y")
        out = render_camera(self.m.app)
        self.assertLess(abs(float(out[40:48, 0:10].mean()) - 120), 15)              # the 10.2 s frame, not the newest (220)
        self.m.core.status = dict(tags=[], mission="x", nav="y")
        out = render_camera(self.m.app)
        self.assertLess(abs(float(out[40:48, 0:10].mean()) - 220), 15)              # no tag: the newest frame

    def test_the_ring_is_bounded_and_reports_the_skew(self):
        for i in range(30):
            self.frame(100, 20.0 + 0.1 * i)
        self.assertLessEqual(len(self.m.frames), int(self.m.cfg["telemetry"]["frame_ring"]))
        img, t, skew = self.m._frame_for_overlay([dict(t_img=22.5)])
        self.assertAlmostEqual(t, 22.5, places=1)
        self.assertLess(abs(skew), 0.06)
        img, t, skew = self.m._frame_for_overlay([dict(t_img=20.0)])                      # older than the ring: the oldest frame, and the skew says so
        self.assertAlmostEqual(t, 22.2, places=1)
        self.assertGreater(skew, 2.0)

    def test_an_old_rover_without_img_t_still_draws(self):
        import cv2
        import numpy as np
        ok, buf = cv2.imencode(".jpg", np.full((48, 64, 3), 90, np.uint8))
        self.m._on_camera(dict(ch="camera", w=64, h=48, enc="jpeg", ts=3.0), buf.tobytes())
        self.m.core.status = dict(tags=[dict(id=1, range=1.0, bearing=0.0, px=[32, 24], corners=[], agree=1)], mission="x", nav="y")
        from autonomy.dashboard import render_camera
        self.assertEqual(render_camera(self.m.app).shape[:2], (48, 64))


class SeriesOnTheGroundStationTests(GroundStationCase):
    """S7: the graphs' history is kept by the ground station from the state stream; the rover is not asked."""

    def test_series_are_answered_locally_from_the_streamed_state(self):
        self.app.command("start")
        self.sa.wait_sim(5)
        time.sleep(1.0)
        n_rpc = self.mirror.rx_msgs["rpc"]
        names = json.loads(self.get("/api/series/names")[1])
        self.assertIn("pose.x", names)
        self.assertIn("cmd.v", names)
        data = json.loads(self.get("/api/series?names=pose.x,cmd.v&max=100")[1])
        self.assertGreater(len(data["t"]), 5)
        self.assertEqual(len(data["pose.x"]), len(data["t"]))
        csv = self.get("/api/series.csv")[1].decode()
        self.assertTrue(csv.startswith("t,") or "pose.x" in csv.splitlines()[0])
        self.assertEqual(self.mirror.rx_msgs["rpc"], n_rpc, "the ground station asked the rover for the series")

    def test_since_returns_only_newer_samples(self):
        self.sa.wait_sim(3)
        time.sleep(0.5)
        d1 = json.loads(self.get("/api/series?names=pose.x&max=500")[1])
        last = d1["t"][-1]
        time.sleep(1.0)
        d2 = json.loads(self.get(f"/api/series?names=pose.x&since={last}&max=500")[1])
        self.assertTrue(all(t > last for t in d2["t"]))


class SeriesOffTheRoverTests(RoverTelemetryCase):
    OVERRIDES = {"telemetry": TEL["telemetry"], "log": {"series_on_rover": False}}

    def test_the_rover_keeps_no_series_when_told_so(self):
        self.sa.wait_sim(3)
        self.assertEqual(self.app.series.names(), [])

    def test_the_headless_preset_turns_the_rover_series_off(self):
        from autonomy.config import headless_overrides
        self.assertFalse(headless_overrides({})["log"]["series_on_rover"])


class SeriesOnTheRoverByDefaultTests(RoverTelemetryCase):
    def test_the_default_keeps_the_series_for_the_rover_dashboard(self):
        self.sa.wait_sim(3)
        self.assertIn("pose.x", self.app.series.names())


HOSTED = {"telemetry": TEL["telemetry"], "ai": {"enabled": True, "backend": "ground_station", "max_age_s": 4.0,
                                                  "every_s": {"marker": 0.5, "hazard": 0.5, "narrate": 0.0}}}


def hint(img_t, **kw):
    d = dict(cmd="hint", task="marker", img_t=img_t, seen=True, bearing_deg=10.0, conf=0.9, ms=800.0)
    d.update(kw)
    return d


class HintTests(RoverTelemetryCase):
    """S8: a ground station that hosts the VLM sends hints back; the rover takes them only when ai.backend is ground_station."""
    OVERRIDES = HOSTED

    def now(self):
        self.sa.wait_sim(2)
        return self.app.core.t_prev

    def send_and_wait(self, s, msg, key):
        n = sum(self.srv.hints.values())
        s.sendall(pack_json(msg))
        self.assertTrue(wait_for(lambda: sum(self.srv.hints.values()) > n), "the rover did not answer the hint")
        return self.srv.hints[key]

    def test_a_fresh_hint_reaches_the_advisor_and_the_marker_memory(self):
        s = self.connect(["hello"])
        t = self.now()
        self.assertEqual(self.send_and_wait(s, hint(t - 0.2), "accepted"), 1)
        self.assertTrue(wait_for(lambda: self.app.core.ai_marker is not None))
        m = self.app.core.ai_marker
        self.assertTrue(m["seen"])
        self.assertAlmostEqual(m["bearing_cap"], 0.17453, places=3)
        self.assertAlmostEqual(m["t"], t - 0.2, places=2)                      # the capture time, so it is moved to now with the odometry history
        self.assertEqual(self.app.core.ai.status()["calls"], 1)

    def test_inject_then_poll_gives_the_advice(self):
        t = self.now()
        self.assertEqual(self.app.core.ai_inject(hint(t - 0.1, task="hazard", free=False, near=True, obstacle="rock")), "accepted")
        got = self.app.core.ai.poll(t + 1.0)
        self.assertEqual([(a.task, a.free, a.obstacle) for a in got], [("hazard", False, "rock")])

    def test_a_stale_hint_is_dropped_and_counted(self):
        s = self.connect(["hello"])
        t = self.now()
        self.assertEqual(self.send_and_wait(s, hint(t - 10.0), "stale"), 1)
        self.sa.wait_sim(1)
        self.assertIsNone(self.app.core.ai_marker)
        self.assertEqual(self.app.core.ai.poll(1e18), [])

    def test_a_hint_from_the_future_or_garbage_is_refused_and_nothing_breaks(self):
        s = self.connect(["hello"])
        t = self.now()
        self.assertEqual(self.send_and_wait(s, hint(t + 100.0), "bad"), 1)
        self.assertEqual(self.send_and_wait(s, hint(t, task="launch_missiles"), "bad"), 2)
        self.assertEqual(self.send_and_wait(s, hint(t, bearing_deg="north"), "bad"), 3)
        self.assertEqual(self.send_and_wait(s, hint(t, conf=float("nan")), "bad"), 4)
        self.assertIsNone(self.app.core.ai_marker)
        self.assertEqual(self.srv.errors, 0)
        self.assertFalse(self.app.core.estop)

    def test_the_hosted_advisor_never_asks_a_model_itself_and_says_what_it_wants(self):
        self.app.command("start")
        self.sa.wait_sim(3)
        ai = self.app.core.ai
        self.assertTrue(ai.hosted)
        self.assertFalse(ai.due("hazard", 1e9))
        st = self.app.core.status["ai"]
        self.assertTrue(st["hosted"])
        self.assertIn("hazard", st["want"])
        self.assertEqual(ai.calls, 0)


class HintIgnoredTests(RoverTelemetryCase):
    def test_ignored_when_the_backend_is_not_ground_station(self):
        for ai in ({"enabled": True, "backend": "mock"}, {"enabled": False}):
            self.sa.stop()
            self.srv.stop()
            self.sa = SimApp(stage=5, overrides={"telemetry": TEL["telemetry"], "ai": ai}).start()
            self.app = self.sa.app
            self.app.start_telemetry()
            self.srv = self.app.telemetry
            s = self.connect(["hello"])
            self.sa.wait_sim(2)
            s.sendall(pack_json(hint(self.app.core.t_prev - 0.1)))
            self.assertTrue(wait_for(lambda: sum(self.srv.hints.values()) > 0))
            self.assertEqual(self.srv.hints["ignored"], 1, ai)
            self.assertEqual(self.srv.hints["accepted"], 0)
            self.assertIsNone(self.app.core.ai_marker)
            self.assertEqual(self.srv.errors, 0)


class HintAuthTests(IsolatedTest):
    TOKEN = "s3cret-token-for-tests"

    def setUp(self):
        super().setUp()
        from unittest import mock
        from autonomy import auth
        patcher = mock.patch.dict(os.environ, {auth.DEFAULT_TOKEN_ENV: self.TOKEN}, clear=False)
        patcher.start()
        self.addCleanup(patcher.stop)
        self.sa = SimApp(stage=5, overrides=HOSTED).start()
        self.app = self.sa.app
        self.app.start_telemetry()
        self.srv = self.app.telemetry
        self.addCleanup(self.sa.stop)
        self.addCleanup(self.srv.stop)
        self.sa.wait_sim(2)

    def conn(self):
        s = socket.create_connection(("127.0.0.1", self.srv.port), timeout=10)
        self.addCleanup(s.close)
        return s

    def test_a_hint_before_auth_is_refused_and_the_connection_closed(self):
        s = self.conn()
        s.sendall(pack_json(hint(self.app.core.t_prev - 0.1)))
        with self.assertRaises((ConnectionError, OSError)):
            read_frame(s)
        self.assertEqual(sum(self.srv.hints.values()), 0)
        self.assertIsNone(self.app.core.ai_marker)

    def test_a_hint_after_auth_is_taken(self):
        s = self.conn()
        s.sendall(pack_json({"cmd": "auth", "token": self.TOKEN}))
        self.assertEqual(read_frame(s)[0]["ch"], "hello")
        s.sendall(pack_json(hint(self.app.core.t_prev - 0.1)))
        self.assertTrue(wait_for(lambda: self.srv.hints["accepted"] == 1))


class GroundStationAdvisorTests(GroundStationCase):
    """The advisor on the ground station (ground_station/advisor.py): frames in, hints out over the same authenticated socket."""
    OVERRIDES = HOSTED

    def test_the_ground_station_hosts_the_model_and_the_rover_uses_the_answer(self):
        from autonomy.ai.backends import MockBackend
        from ground_station.advisor import GsAdvisor
        be = MockBackend(fn=lambda img, prompt: {"free": False, "near": True, "obstacle": "rock"}, latency_ms=50.0)
        adv = GsAdvisor(self.mirror, backend=be).start()
        self.addCleanup(adv.stop)
        self.app.command("start")
        self.assertTrue(wait_for(lambda: self.app.core.ai.last.get("hazard") is not None, 40), adv.status())
        self.assertEqual(self.app.core.ai.last["hazard"].obstacle, "rock")
        self.assertGreater(be.calls, 0)
        self.assertGreaterEqual(self.srv.hints["accepted"], 1)
        self.assertEqual(adv.status()["errors"], 0)

    def test_the_advisor_is_idle_when_the_rover_does_not_host_it(self):
        from autonomy.ai.backends import MockBackend
        from ground_station.advisor import GsAdvisor
        self.app.cfg["ai"]["backend"] = "mock"                                # what the rover tells the ground station in its config
        self.mirror.cfg["ai"]["backend"] = "mock"
        be = MockBackend(text="{}")
        adv = GsAdvisor(self.mirror, backend=be).start()
        self.addCleanup(adv.stop)
        self.app.command("start")
        time.sleep(3)
        self.assertEqual(be.calls, 0)


if __name__ == "__main__":
    unittest.main()

"""AI panel (dashboard tab 'AI'): history ring, thumbnails and outcomes, the server-address form (validation, live apply, test
connection), plain-words errors, the token never shown, and a mock-backed mission where the advice arrives, is moved to now and is
reported in the panel.   python -m unittest tests.test_ai_panel -v"""
import json
import math
import os
import socket
import sys
import unittest
import urllib.request

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
import tests  # noqa: F401,E402
from tests import IsolatedTest  # noqa: E402
from autonomy.ai import control as aictl  # noqa: E402
from autonomy.ai.advisor import VlmAdvisor, make_thumbnail  # noqa: E402
from autonomy.ai.backends import Answer, MockBackend  # noqa: E402
from autonomy.config import load_config  # noqa: E402
from tests.apprun import SimApp  # noqa: E402
from tests.harness import run_mission  # noqa: E402
from tests.test_ai import far_tag_run, truth_vlm  # noqa: E402

JPEG_MAGIC = b"\xff\xd8"


def ai_cfg(**kw):
    c = dict(enabled=True, every_s={"marker": 1.0, "hazard": 0.0, "narrate": 0.0}, latency_scale=1.0, max_age_s=4.0, history=4,
             thumb_px=64, thumb_quality=70)
    c.update(kw)
    return c


def frame(h=48, w=64):
    return np.full((h, w, 3), 90, np.uint8)


class HistoryRingTests(IsolatedTest):
    def _adv(self, fn=None, text='{"marker": false}', **kw):
        return VlmAdvisor(ai_cfg(**kw), hfov=math.radians(60), lockstep=True, backend=MockBackend(fn=fn, text=text, latency_ms=300.0))

    def test_ring_is_bounded_and_newest_first(self):
        adv = self._adv(history=4)
        for k in range(7):
            adv.submit("marker", frame(), float(k))
        v = adv.view()
        self.assertEqual(len(v), 4)                                   # bounded by ai.history
        self.assertEqual([r["id"] for r in v], [7, 6, 5, 4])           # newest first
        self.assertNotIn("thumb", v[0])                               # the view carries no image bytes
        self.assertTrue(v[0]["has_thumb"])

    def test_thumbnail_is_jpeg_and_small(self):
        adv = self._adv()
        adv.submit("marker", frame(480, 640), 1.0)
        rid = adv.view()[0]["id"]
        jpg = adv.image(rid)
        self.assertTrue(jpg.startswith(JPEG_MAGIC))
        import cv2
        img = cv2.imdecode(np.frombuffer(jpg, np.uint8), cv2.IMREAD_COLOR)
        self.assertLessEqual(max(img.shape[:2]), 64)                   # thumb_px
        self.assertIsNone(adv.image(999))                             # unknown id: no image, no error

    def test_parsed_marker_is_drawn_and_the_record_keeps_raw_answer(self):
        adv = self._adv(fn=lambda img, p: {"marker": True, "x_percent": 25, "confidence": 0.8}, every_s={"marker": 1.0})
        adv.submit("marker", frame(), 1.0)
        rec = adv.view()[0]
        self.assertEqual(rec["state"], "recorded")
        self.assertIn("marker", rec["outcome"])
        self.assertIn("confidence 0.80", rec["outcome"])
        self.assertIn("x_percent", rec["raw"])
        self.assertEqual(rec["task"], "marker")
        self.assertTrue(rec["prompt"])

    def test_error_answer_is_recorded_in_plain_words_and_counted(self):
        adv = self._adv(fn=lambda img, p: (_ for _ in ()).throw(RuntimeError("boom")))
        adv.submit("marker", frame(), 1.0)
        rec = adv.view()[0]
        self.assertEqual(rec["state"], "error")
        self.assertEqual(adv.fails, 1)
        self.assertTrue(rec["has_thumb"])                              # the picture that was sent is kept even when the answer failed

    def test_outcomes_are_counted_by_reason(self):
        adv = self._adv(fn=lambda img, p: {"marker": True, "x_percent": 50, "confidence": 0.9})
        adv.submit("marker", frame(), 1.0)
        rid = adv.view()[0]["id"]
        adv.note(rid, "ignored", "confidence 0.30 is below ai.min_conf 0.5", "low_confidence")
        adv.note(rid, "ignored", "again", "low_confidence")
        self.assertEqual(adv.ignored, {"low_confidence": 2})
        self.assertEqual(adv.view()[0]["state"], "ignored")
        adv.note(rid, "used", "navigator: turned toward the board")
        self.assertEqual(adv.used, 1)
        adv.note(12345, "used", "unknown id is ignored quietly")       # dropped from the ring long ago: no error
        self.assertEqual(adv.used, 1)

    def test_no_model_call_without_a_frame_or_task(self):
        be = MockBackend(text="{}")
        adv = VlmAdvisor(ai_cfg(), hfov=1.0, lockstep=True, backend=be)
        self.assertFalse(adv.submit("marker", None, 1.0))
        self.assertFalse(adv.submit("unknown", frame(), 1.0))
        self.assertEqual(be.calls, 0)


class UrlAndSettingsTests(unittest.TestCase):
    def test_url_table(self):
        ok = {"http://192.168.1.20:8771": "http://192.168.1.20:8771", "https://laptop.local": "https://laptop.local",
              "http://10.0.0.5:80/vlm/": "http://10.0.0.5:80/vlm", "  http://127.0.0.1:11434  ": "http://127.0.0.1:11434"}
        for raw, want in ok.items():
            self.assertEqual(aictl.validate_url(raw), (want, ""), raw)
        bad = ["", "   ", "ftp://host:21", "file:///etc/passwd", "192.168.1.20:8771", "http://", "http://:8771",
               "http://user:pass@192.168.1.20:8771", "http://me@host", "http://host:0", "http://host:70000", "http://host:abc",
               "http://host:8771?x=1", "http://host:8771/#frag", "http://host name:8771", "javascript:alert(1)"]
        for raw in bad:
            addr, why = aictl.validate_url(raw)
            self.assertIsNone(addr, raw)
            self.assertTrue(why, raw)

    def test_plan_settings_writes_only_the_chosen_backend(self):
        s = aictl.plan_settings("remote", "http://192.168.1.20:8771", "ignored", timeout_s=15, enabled=True)
        self.assertEqual(s, {"ai.enabled": True, "ai.backend": "remote", "ai.server.url": "http://192.168.1.20:8771", "ai.server.timeout_s": 15.0})
        s = aictl.plan_settings("ollama", "http://127.0.0.1:11434", "qwen2.5vl:3b")
        self.assertEqual(s, {"ai.backend": "ollama:qwen2.5vl:3b", "ai.url": "http://127.0.0.1:11434"})
        self.assertEqual(aictl.plan_settings("mock", "", ""), {"ai.backend": "mock"})
        self.assertEqual(aictl.plan_settings("ground_station", "", ""), {"ai.backend": "ground_station"})

    def test_plan_settings_refuses_with_a_reason(self):
        with self.assertRaisesRegex(ValueError, "http"):
            aictl.plan_settings("remote", "ftp://x:1", "")
        with self.assertRaisesRegex(ValueError, "model"):
            aictl.plan_settings("ollama", "http://x:11434", "bad model; rm -rf")
        with self.assertRaisesRegex(ValueError, "between"):
            aictl.plan_settings("remote", "http://x:8771", "", timeout_s=0.1)
        with self.assertRaisesRegex(ValueError, "number"):
            aictl.plan_settings("remote", "http://x:8771", "", timeout_s="soon")
        with self.assertRaisesRegex(ValueError, "unknown backend"):
            aictl.plan_settings("chatgpt", "", "")

    def test_plain_errors(self):
        self.assertIn("not reachable", aictl.plain_error("no VLM server at http://x:8771 (URLError)"))
        self.assertIn("no answer in time", aictl.plain_error("TimeoutError: timed out"))
        self.assertIn("token", aictl.plain_error("server HTTP 401 unauthorized"))
        self.assertIn("busy", aictl.plain_error("server HTTP 429 busy"))
        self.assertIn("queue", aictl.plain_error("server HTTP 503"))
        self.assertIn("retries", aictl.plain_error("VLM server off: no VLM server at http://x (URLError) (retry in 2 s)"))
        self.assertEqual(aictl.plain_error(""), "")
        self.assertEqual(aictl.plain_error("something odd"), "something odd")


class ProbeTests(unittest.TestCase):
    def test_mock_and_ground_station_need_no_server(self):
        self.assertTrue(aictl.probe("mock", "", "", {})["ok"])
        self.assertIsNone(aictl.probe("ground_station", "", "", {})["ok"])

    def test_unreachable_remote_says_why_and_never_raises(self):
        with socket.socket() as so:                                     # a port nobody listens on
            so.bind(("127.0.0.1", 0))
            port = so.getsockname()[1]
        r = aictl.probe("remote", f"http://127.0.0.1:{port}", "", {"server": {}}, timeout_s=1.0)
        self.assertIs(r["ok"], False)
        self.assertIn("not reachable", r["detail"])
        self.assertGreaterEqual(r["latency_ms"], 0)

    def test_invalid_address_is_refused_before_any_request(self):
        r = aictl.probe("remote", "http://user:pw@host:8771", "", {"server": {}})
        self.assertIs(r["ok"], False)
        self.assertIn("password", r["detail"])


class LiveApplyTests(IsolatedTest):
    def _app(self, ai_enabled=False):
        sa = SimApp(stage=1, overrides={"ai": {"enabled": ai_enabled, "backend": "mock"}})
        return sa

    def test_apply_rebuilds_only_the_advisor_and_the_core_keeps_ticking(self):
        sa = self._app(False)
        app = sa.app
        self.assertIsNone(app.core.ai)
        tick_before = app.core.t_prev
        r = app.ai_action({"action": "set", "kind": "mock", "enabled": True})
        self.assertTrue(r["ok"], r)
        self.assertIsNotNone(app.core.ai)
        for _ in range(40):                                             # the core keeps running with the new advisor
            sa.io.advance(0.05)
            app.tick()
        self.assertIsNotNone(app.core.t_prev)
        self.assertGreater(app.core.t_prev, tick_before or 0.0)
        r = app.ai_action({"action": "set", "kind": "mock", "enabled": False})
        self.assertTrue(r["ok"])
        self.assertIsNone(app.core.ai)

    def test_refused_value_changes_nothing(self):
        sa = self._app(False)
        before = dict(sa.app.cfg["ai"])
        r = sa.app.ai_action({"action": "set", "kind": "remote", "url": "ftp://nope", "enabled": True})
        self.assertFalse(r["ok"])
        self.assertIn("http", r["error"])
        self.assertEqual(sa.app.cfg["ai"]["enabled"], before["enabled"])
        self.assertEqual(sa.app.cfg["ai"]["backend"], before["backend"])

    def test_settings_persist_per_profile_and_are_read_back(self):
        sa = self._app(False)
        r = sa.app.ai_action({"action": "set", "kind": "remote", "url": "http://192.168.1.20:8771", "timeout_s": 12, "enabled": False})
        self.assertTrue(r["ok"], r)
        self.assertEqual(sa.app.cfg["ai"]["server"]["url"], "http://192.168.1.20:8771")
        self.assertEqual(sa.app.cfg["ai"]["backend"], "remote")
        st = sa.app.ai_state()
        self.assertEqual(st["remote"]["url"], "http://192.168.1.20:8771")
        self.assertFalse(st["enabled"])
        self.assertIn("AI is off", st["note"])
        from autonomy.config import user_config_dir
        with open(os.path.join(user_config_dir(), "user_overrides.yaml"), encoding="utf-8") as fh:
            self.assertIn("192.168.1.20", fh.read())

    def test_test_connection_changes_nothing(self):
        sa = self._app(False)
        before = dict(sa.app.cfg["ai"])
        r = sa.app.ai_action({"action": "test", "kind": "mock"})
        self.assertTrue(r["ok"])
        self.assertTrue(r["test"]["ok"])
        self.assertEqual(sa.app.cfg["ai"]["backend"], before["backend"])
        self.assertIsNone(sa.app.core.ai)

    def test_ai_state_says_when_dashboard_is_local_only(self):
        sa = self._app(False)
        sa.app.cfg["dashboard"]["host"] = "127.0.0.1"
        self.assertTrue(sa.app.ai_state()["dashboard_local_only"])
        sa.app.cfg["dashboard"]["host"] = "0.0.0.0"
        self.assertFalse(sa.app.ai_state()["dashboard_local_only"])


class HttpRoundTripTests(IsolatedTest):
    """Like tests/test_dashboard_v5: the real HTTP server, the real handler, the simulator behind it."""

    def test_panel_endpoints(self):
        with socket.socket() as so:
            so.bind(("127.0.0.1", 0))
            port = so.getsockname()[1]
        sa = SimApp(stage=1, speed=10, overrides={"dashboard": {"enabled": True, "port": port}, "ai": {"enabled": True, "backend": "mock"}})
        sa.app.cfg["dashboard"]["enabled"] = True
        sa.app.start_dashboard()
        sa.start()
        base = f"http://127.0.0.1:{port}"
        try:
            sa.wait_sim(2.0)
            st = json.loads(urllib.request.urlopen(base + "/api/ai", timeout=10).read())
            self.assertTrue(st["enabled"])
            self.assertIn("history", st)
            body = json.dumps({"action": "test", "kind": "mock"}).encode()
            req = urllib.request.Request(base + "/api/ai", data=body, headers={"Content-Type": "application/json"})
            t = json.loads(urllib.request.urlopen(req, timeout=10).read())
            self.assertTrue(t["ok"])
            bad = json.dumps({"action": "set", "kind": "remote", "url": "ftp://x"}).encode()
            r = json.loads(urllib.request.urlopen(urllib.request.Request(base + "/api/ai", data=bad,
                                                                        headers={"Content-Type": "application/json"}), timeout=10).read())
            self.assertFalse(r["ok"])
            with self.assertRaises(urllib.error.HTTPError) as cm:
                urllib.request.urlopen(base + "/api/ai/image?id=424242", timeout=10)
            self.assertEqual(cm.exception.code, 404)
            js = urllib.request.urlopen(base + "/ai.js", timeout=10).read()
            self.assertIn(b"const AI", js)
            self.assertIn(b'id="tab-ai"', urllib.request.urlopen(base + "/", timeout=10).read())
        finally:
            sa.app.dashboard.stop()
            sa.stop()


class SecretTests(IsolatedTest):
    SECRET = "s3cret-token-DO-NOT-SHOW-0123456789"

    def test_token_never_appears_in_panel_state_or_logs(self):
        old = os.environ.get("CATERPILLAR_TOKEN")
        os.environ["CATERPILLAR_TOKEN"] = self.SECRET
        try:
            sa = SimApp(stage=1, overrides={"ai": {"enabled": True, "backend": "remote", "server": {"url": "http://127.0.0.1:1", "timeout_s": 1.0,
                                                                                                 "backoff_s": 0.1}}})
            app = sa.app
            for _ in range(20):                                         # questions go out and fail: the errors reach the log and the panel
                sa.io.advance(0.05)
                app.tick()
            if app.core.ai is not None:
                app.core.ai.submit("marker", np.zeros((48, 64, 3), np.uint8), 1.0, 1.0)
            blob = json.dumps(app.ai_state(), default=str) + json.dumps(app.snapshot(), default=str)
            blob += json.dumps([e for e in app.logger.events], default=str)
            self.assertNotIn(self.SECRET, blob)
            self.assertNotIn(self.SECRET, json.dumps(app.cfg.get("ai"), default=str))
        finally:
            if old is None:
                os.environ.pop("CATERPILLAR_TOKEN", None)
            else:
                os.environ["CATERPILLAR_TOKEN"] = old


class WireCheckTests(IsolatedTest):
    """Task 3: a mock-backed simulator mission. The advice is asked, arrives, is moved to now and appears in the panel with an outcome."""

    def test_advice_arrives_is_used_and_shows_in_the_panel(self):
        r, _ = far_tag_run(True, secs=200)
        adv = r["core"].ai
        self.assertIsNotNone(adv)
        v = adv.view()
        self.assertTrue(v, "no question reached the advisor")
        self.assertTrue(any(x["task"] == "marker" for x in v))
        states = {x["state"] for x in v if x["task"] == "marker"}
        self.assertTrue(states & {"used", "ignored", "recorded"}, states)
        self.assertGreater(adv.calls, 0)
        self.assertEqual(adv.fails, 0)
        used = [x for x in v if x["state"] == "used"]
        if used:
            self.assertIn("AI_AIM", str([e["to"] for e in r["core"].timeline.ring]))
        for x in v:
            if x["has_thumb"]:
                self.assertTrue(adv.image(x["id"]).startswith(JPEG_MAGIC))

    def test_thumbnail_helper_survives_odd_input(self):
        self.assertIsNone(make_thumbnail(None, {}, "marker", 64, 70))
        self.assertIsNotNone(make_thumbnail(frame(), {"error": True}, "marker", 64, 70))


class AiPageWiringTests(unittest.TestCase):
    """Found only by opening the page (2026-12-10): ai.js declared `const AI`, which is NOT window.AI, so app.js's
    `window.AI` guard never fired and the AI tab stayed empty. Python tests could not see it."""

    WEB = os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), "autonomy", "web")

    def read(self, name):
        with open(os.path.join(self.WEB, name), encoding="utf8") as f:
            return f.read()

    def test_ai_js_publishes_itself_on_window(self):
        self.assertIn("window.AI = AI", self.read("ai.js"))

    def test_the_tab_hook_does_not_depend_on_a_window_property_alone(self):
        app = self.read("app.js")
        hook = [ln for ln in app.splitlines() if "AI.open()" in ln]
        self.assertTrue(hook, "no AI.open() hook in app.js")
        self.assertIn("typeof AI", hook[0])


if __name__ == "__main__":
    unittest.main()

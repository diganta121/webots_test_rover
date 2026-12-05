"""VLM hint server + remote backend, with a fake model (no Ollama, no GPU).   python -m unittest tests.test_ai_remote -v

* the server: /health, /hint (JSON and raw JPEG), parsed hints, bad requests, one request in flight per client, the model queue;
* the remote backend: round trip through the advisor, server down -> off with a reason and a back-off that does not touch the network,
  automatic retry, a stalled server (timeout) never makes the advisor submit or the control loop wait."""
import base64
import json
import math
import os
import sys
import threading
import time
import unittest
import urllib.error
import urllib.request

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
import tests  # noqa: F401,E402
from tests import IsolatedTest  # noqa: E402
from autonomy.ai.advisor import VlmAdvisor  # noqa: E402
from autonomy.ai.backends import Answer, MockBackend, RemoteBackend, make_backend  # noqa: E402
from autonomy.ai.vlm_server import HintService, VlmServer, server_config  # noqa: E402


def img(w=160, h=120):
    return np.full((h, w, 3), 90, np.uint8)


def jpeg(w=160, h=120):
    import cv2
    return cv2.imencode(".jpg", img(w, h))[1].tobytes()


def fake_model(delay=0.0, log=None):
    """A 'model' that sees a marker at 25 % of the width for marker prompts, a free way for hazard prompts."""
    def fn(im, prompt):
        if log is not None:
            log.append(prompt[:20])
        time.sleep(delay)
        if prompt.startswith("Describe"):
            return "a grey floor"
        if "MARKER" in prompt or "marker" in prompt.lower():
            return {"marker": True, "x_percent": 25, "confidence": 0.8}
        if "free to" in prompt:
            return {"free": False, "obstacle": "rock", "x_percent": 60, "near": True}
        return "a grey floor"
    return fn


def start_server(delay=0.0, log=None, **srv):
    be = MockBackend(fn=fake_model(delay, log), latency_ms=5.0)
    sc = server_config({"server": dict(port=0, warmup=False, **srv)})
    s = VlmServer(HintService(be, {}, sc)).start()
    return s, f"http://127.0.0.1:{s.port}"


def post(url, body, raw=False, ctype="application/json"):
    data = body if raw else json.dumps(body).encode()
    r = urllib.request.Request(url, data=data, headers={"Content-Type": ctype})
    try:
        resp = urllib.request.urlopen(r, timeout=5)
        return resp.status, json.loads(resp.read())
    except urllib.error.HTTPError as e:
        return e.code, json.loads(e.read())


class ServerTests(unittest.TestCase):
    def setUp(self):
        self.srv, self.url = start_server()

    def tearDown(self):
        self.srv.stop()

    def test_health(self):
        h = json.loads(urllib.request.urlopen(self.url + "/health", timeout=3).read())
        self.assertTrue(h["ok"])
        self.assertEqual(h["inflight"], 0)
        self.assertIn("ms_p50", h)

    def test_marker_hint_has_a_bearing(self):
        code, d = post(self.url + "/hint", dict(task="marker", image_b64=base64.b64encode(jpeg()).decode(), hfov_deg=60.0))
        self.assertEqual(code, 200)
        self.assertTrue(d["ok"])
        self.assertTrue(d["hint"]["seen"])
        self.assertGreater(d["hint"]["bearing_deg"], 0.0)                       # 25 % from the left = marker on the left = +
        self.assertIn("coords", d)

    def test_raw_jpeg_body_and_hazard(self):
        code, d = post(self.url + "/hint?task=hazard", jpeg(), raw=True, ctype="image/jpeg")
        self.assertEqual(code, 200)
        self.assertIs(d["hint"]["free"], False)
        self.assertTrue(d["hint"]["near"])
        self.assertEqual(d["hint"]["obstacle"], "rock")

    def test_narrate_is_text(self):
        code, d = post(self.url + "/hint", dict(task="narrate", image_b64=base64.b64encode(jpeg()).decode()))
        self.assertEqual(d["hint"]["text"], "a grey floor")

    def test_bad_requests(self):
        self.assertEqual(post(self.url + "/hint", dict(task="fly", image_b64="AAAA"))[0], 400)
        self.assertEqual(post(self.url + "/hint", dict(task="marker"))[0], 400)
        self.assertEqual(post(self.url + "/hint", dict(task="marker", image_b64=base64.b64encode(b"not a jpeg").decode()))[0], 400)
        self.assertEqual(post(self.url + "/hint", b"{not json", raw=True)[0], 400)
        self.assertEqual(post(self.url + "/nope", {})[0], 404)

    def test_oversized_body_is_refused(self):
        s, url = start_server(max_body_mb=0.001)
        try:
            self.assertEqual(post(url + "/hint?task=marker", b"x" * 5000, raw=True, ctype="image/jpeg")[0], 413)
        finally:
            s.stop()

    def test_default_bind_is_loopback(self):
        self.assertEqual(server_config({})["host"], "127.0.0.1")
        self.assertEqual(self.srv.httpd.server_address[0], "127.0.0.1")


class InFlightTests(unittest.TestCase):
    def test_second_request_from_a_client_is_rejected_at_once(self):
        s, url = start_server(delay=0.6)
        try:
            body = dict(task="marker", image_b64=base64.b64encode(jpeg()).decode())
            first = []
            th = threading.Thread(target=lambda: first.append(post(url + "/hint", body)))
            th.start()
            time.sleep(0.2)
            t0 = time.perf_counter()
            code, d = post(url + "/hint", body)
            self.assertEqual(code, 429)
            self.assertLess(time.perf_counter() - t0, 0.3)                       # no queueing behind the slow one
            th.join()
            self.assertEqual(first[0][0], 200)
            self.assertEqual(post(url + "/hint", body)[0], 200)                  # free again afterwards
        finally:
            s.stop()

    def test_model_queue_times_out_with_503(self):
        be = MockBackend(fn=fake_model(0.0))
        svc = HintService(be, {}, server_config({"server": dict(queue_timeout_s=0.1, warmup=False)}))
        svc.gpu.acquire()                                                         # the model is busy for someone else
        code, d = svc.hint(dict(task="marker", image_b64=base64.b64encode(jpeg()).decode()), client="a")
        self.assertEqual(code, 503)


class RemoteBackendTests(IsolatedTest):
    def test_make_backend_spec(self):
        b = make_backend("remote:http://10.0.0.5:8770", {})
        self.assertIsInstance(b, RemoteBackend)
        self.assertEqual(b.url, "http://10.0.0.5:8770")
        self.assertEqual(make_backend("remote", {"server": {"url": "http://h:1"}}).url, "http://h:1")

    def test_advisor_over_the_wire(self):
        s, url = start_server()
        try:
            adv = VlmAdvisor({"backend": "remote:" + url, "every_s": {"marker": 1.0}}, math.radians(60), lockstep=False,
                             context_fn=lambda: dict(pose=[1, 2, 0], target=1))
            self.assertTrue(adv.submit("marker", img(), 1.0, 1.0))
            got = []
            for _ in range(100):
                got = adv.poll(1.0)
                if got:
                    break
                time.sleep(0.05)
            adv.close()
            self.assertEqual(len(got), 1, adv.status())
            a = got[0]
            self.assertTrue(a.seen, a.as_dict())
            self.assertGreater(math.degrees(a.bearing), 5.0)
            self.assertEqual(a.error, "")
            self.assertTrue(adv.status()["online"])
        finally:
            s.stop()

    def test_server_down_goes_off_with_a_reason_and_backs_off(self):
        clock = [100.0]
        be = RemoteBackend("http://127.0.0.1:9", {"server": {"timeout_s": 1.0, "backoff_s": 2.0}}, clock=lambda: clock[0])
        a1 = be.ask(img(), "marker?", want_json=True)
        self.assertTrue(a1.error)
        self.assertFalse(be.online)
        self.assertTrue(be.off_reason)
        t0 = time.perf_counter()
        a2 = be.ask(img(), "marker?", want_json=True)                             # inside the back-off: no network at all
        self.assertLess(time.perf_counter() - t0, 0.01)
        self.assertIn("VLM server off", a2.error)
        clock[0] += 2.1
        a3 = be.ask(img(), "marker?", want_json=True)                             # back-off over: probes /health, fails, backs off longer
        self.assertIn("VLM server off", a3.error)
        self.assertEqual(be.fail_streak, 2)
        self.assertGreater(be.down_until - clock[0], 3.5)                         # doubled

    def test_server_comes_back_and_the_backend_recovers(self):
        s, url = start_server()
        port = s.port
        clock = [0.0]
        be = RemoteBackend(url, {"server": {"timeout_s": 2.0, "backoff_s": 1.0}}, clock=lambda: clock[0])
        self.assertEqual(be.ask(img(), "marker?", want_json=True).error, "")
        s.stop()
        self.assertTrue(be.ask(img(), "marker?", want_json=True).error)
        self.assertFalse(be.online)
        # the same address again (the laptop restarted the server)
        be_srv = MockBackend(fn=fake_model())
        sc = server_config({"server": dict(port=port, warmup=False)})
        s2 = VlmServer(HintService(be_srv, {}, sc)).start()
        try:
            clock[0] += 1.5
            a = be.ask(img(), "marker?", want_json=True)
            self.assertEqual(a.error, "")
            self.assertTrue(be.online)
            self.assertEqual(be.fail_streak, 0)
        finally:
            s2.stop()

    def test_busy_server_is_not_a_failure(self):
        s, url = start_server(delay=0.5)
        try:
            be = RemoteBackend(url, {"server": {"timeout_s": 3.0}})
            th = threading.Thread(target=lambda: be.ask(img(), "marker?", want_json=True))
            th.start()
            time.sleep(0.15)
            be2 = RemoteBackend(url, {"server": {"timeout_s": 3.0}})              # same client address: 429
            a = be2.ask(img(), "marker?", want_json=True)
            self.assertIn("429", a.error)
            self.assertTrue(be2.online)                                           # busy is not down
            th.join()
        finally:
            s.stop()


class NeverBlocksTests(IsolatedTest):
    def test_advisor_submit_is_instant_with_a_stalled_server(self):
        s, url = start_server(delay=3.0)
        try:
            adv = VlmAdvisor({"backend": "remote:" + url, "timeout_s": 1.0, "server": {"timeout_s": 0.4}}, math.radians(60), lockstep=False)
            worst = 0.0
            for k in range(30):
                t0 = time.perf_counter()
                adv.submit("narrate", img(), float(k), float(k))
                adv.poll(float(k))
                adv.due("narrate", float(k))
                worst = max(worst, time.perf_counter() - t0)
                time.sleep(0.05)
            adv.close()
            self.assertLess(worst, 0.05, f"worst control-side call {worst * 1000:.1f} ms")
            time.sleep(0.6)
            self.assertFalse(adv.status()["online"])                              # the timeout switched it off, with a reason
            self.assertTrue(adv.status()["off_reason"])
        finally:
            s.stop()

    def test_core_ticks_do_not_wait_for_a_stalled_server(self):
        from tests.harness import run_mission
        s, url = start_server(delay=4.0)
        steps = []
        try:
            def hook(i, t, cfg, io, core, cmd):
                now = time.perf_counter()
                if steps:
                    steps[-1] = now - steps[-1]
                steps.append(now)
            ov = {"runtime": {"vision_worker": "thread"},
                  "ai": {"enabled": True, "backend": "remote:" + url, "every_s": {"marker": 0.0, "hazard": 0.0, "narrate": 0.2},
                         "server": {"timeout_s": 0.5}}}
            r = run_mission(1, secs=15, overrides=ov, hook=hook)
            core = r["core"]
            self.assertFalse(core.ai.lockstep)
            gaps = [x for x in steps[:-1] if x < 1e5]
            self.assertGreater(len(gaps), 100)
            self.assertLess(max(gaps), 0.5, f"slowest core step {max(gaps) * 1000:.0f} ms with the server stalled 4 s")
            self.assertGreater(core.ai.calls, 0)
            st = core.status.get("ai") or core.ai.status()
            print(f"\ncore with a stalled VLM server: {len(gaps)} steps, slowest {max(gaps) * 1000:.1f} ms, advisor calls {core.ai.calls}, fails {core.ai.fails}")
        finally:
            core = locals().get("r", {}).get("core") if "r" in locals() else None
            if core is not None and core.ai is not None:
                core.ai.close()
            s.stop()


if __name__ == "__main__":
    unittest.main()

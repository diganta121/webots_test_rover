"""Optional shared token (autonomy/auth.py): dashboard, telemetry stream, VLM server, and their clients. No hardware, no model.
python -m unittest tests.test_auth -v"""
import io
import json
import os
import socket
import sys
import time
import unittest
import urllib.error
import urllib.request
from contextlib import redirect_stderr
from unittest import mock

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
import tests  # noqa: F401,E402
from tests import IsolatedTest  # noqa: E402
from autonomy import auth  # noqa: E402
from autonomy.ai.backends import MockBackend, RemoteBackend  # noqa: E402
from autonomy.ai.vlm_server import HintService, VlmServer, server_config  # noqa: E402
from autonomy.dashboard import Dashboard  # noqa: E402
from autonomy.telemetry import pack_json, read_frame  # noqa: E402
from tests.apprun import SimApp  # noqa: E402

TOKEN = "s3cret-token-for-tests"
ENV = {auth.DEFAULT_TOKEN_ENV: TOKEN}
REMOTE = "192.168.1.50"                                  # a LAN address: the loopback exemption does not apply


def http(url, headers=None, body=None):
    """-> (status, parsed JSON or raw bytes)."""
    data = None if body is None else json.dumps(body).encode()
    rq = urllib.request.Request(url, data=data, headers=dict(headers or {}, **({"Content-Type": "application/json"} if data else {})))
    try:
        with urllib.request.urlopen(rq, timeout=10) as r:
            raw, code = r.read(), r.status
    except urllib.error.HTTPError as e:
        raw, code = e.read(), e.code
    try:
        return code, json.loads(raw)
    except ValueError:
        return code, raw


def wait_for(fn, timeout=15.0):
    end = time.time() + timeout
    while time.time() < end:
        if fn():
            return True
        time.sleep(0.05)
    return bool(fn())


def as_remote(handler):
    """The same handler class, but the peer looks like a LAN client (tests run on loopback)."""
    return type("Remote", (handler,), {"_peer": lambda self: REMOTE})


class HelperTests(unittest.TestCase):
    def test_token_comes_from_the_named_variable_only(self):
        self.assertEqual(auth.get_token(None, environ={}), "")
        self.assertEqual(auth.get_token(None, environ=ENV), TOKEN)
        self.assertEqual(auth.get_token(dict(token_env="MY_TOK"), environ={"MY_TOK": " x "}), "x")
        self.assertEqual(auth.get_token(dict(token_env="MY_TOK"), environ=ENV), "")

    def test_loopback_forms(self):
        for a in ("127.0.0.1", "127.1.2.3", "::1", "::ffff:127.0.0.1"):
            self.assertTrue(auth.is_loopback(a), a)
        for a in (REMOTE, "0.0.0.0", "::ffff:10.0.0.2", "", None):
            self.assertFalse(auth.is_loopback(a), a)

    def test_bearer_beats_query_and_compare_is_exact(self):
        self.assertEqual(auth.http_token({"Authorization": "Bearer abc"}, "token=zzz"), "abc")
        self.assertEqual(auth.http_token({}, "a=1&token=q%20r"), "q r")
        self.assertTrue(auth.tokens_match("abc", "abc"))
        self.assertFalse(auth.tokens_match("abd", "abc"))
        self.assertFalse(auth.tokens_match("", "abc"))
        self.assertFalse(auth.tokens_match("anything", ""))

    def test_warning_only_for_an_open_listener_beyond_this_computer_and_only_once(self):
        auth._warned.clear()
        out = []
        self.assertFalse(auth.warn_if_open("x", "127.0.0.1", "", out.append))
        self.assertFalse(auth.warn_if_open("x", "0.0.0.0", TOKEN, out.append))
        self.assertTrue(auth.warn_if_open("x", "0.0.0.0", "", out.append))
        self.assertFalse(auth.warn_if_open("x", "0.0.0.0", "", out.append))
        self.assertEqual(len(out), 1)
        self.assertIn("WARN", out[0])
        self.assertNotIn(TOKEN, out[0])
        auth._warned.clear()


class DashboardAuthTests(IsolatedTest):
    def setUp(self):
        super().setUp()
        self.sa = SimApp(stage=5).start()
        self.app = self.sa.app

    def tearDown(self):
        self.sa.stop()
        super().tearDown()

    def serve(self, token, remote):
        d = Dashboard(self.app, "127.0.0.1", 0, token=token)
        if remote:
            d.handler = as_remote(d.handler)
        d.start()
        self.addCleanup(d.stop)
        return f"http://127.0.0.1:{d.httpd.server_address[1]}"

    def test_no_token_means_no_authentication(self):
        base = self.serve("", remote=True)
        self.assertEqual(http(base + "/api/state")[0], 200)

    def test_token_set_a_lan_client_needs_it(self):
        base = self.serve(TOKEN, remote=True)
        self.assertEqual(http(base + "/api/state")[0], 401)
        self.assertEqual(http(base + "/api/state", {"Authorization": "Bearer wrong"})[0], 401)
        self.assertEqual(http(base + "/api/state?token=wrong")[0], 401)
        self.assertEqual(http(base + "/api/state", {"Authorization": "Bearer " + TOKEN})[0], 200)
        self.assertEqual(http(base + "/api/state?token=" + TOKEN)[0], 200)
        self.assertEqual(http(base + "/frame.jpg")[0], 401)
        self.assertEqual(http(base + "/api/cmd", body={"name": "estop"})[0], 401)
        self.assertFalse(self.app.core.estop)                     # the refused request changed nothing

    def test_pages_load_without_a_token_but_carry_no_data(self):
        base = self.serve(TOKEN, remote=True)
        for p in ("/", "/app.js", "/auth.js", "/mesh"):
            self.assertEqual(http(base + p)[0], 200, p)

    def test_loopback_client_is_always_allowed(self):
        base = self.serve(TOKEN, remote=False)
        self.assertEqual(http(base + "/api/state")[0], 200)

    def test_estop_works_for_an_authenticated_client(self):
        base = self.serve(TOKEN, remote=True)
        code, ans = http(base + "/api/cmd", {"Authorization": "Bearer " + TOKEN}, {"name": "estop"})
        self.assertEqual((code, ans.get("ok")), (200, True))
        self.assertTrue(wait_for(lambda: self.app.core.estop))

    def test_start_warns_once_when_open_beyond_this_computer(self):
        auth._warned.clear()
        err = io.StringIO()
        with redirect_stderr(err):
            d = Dashboard(self.app, "0.0.0.0", 0, token="")
            d.start()
            d.stop()
        self.assertIn("WARN [dashboard]", err.getvalue())
        auth._warned.clear()


class TelemetryAuthTests(IsolatedTest):
    def start(self, token):
        env = dict(ENV) if token else {}
        with mock.patch.dict(os.environ, env, clear=False):
            if not token:
                os.environ.pop(auth.DEFAULT_TOKEN_ENV, None)
            self.sa = SimApp(stage=5, overrides={"telemetry": {"enabled": True, "host": "127.0.0.1", "port": 0}}).start()
            self.app = self.sa.app
            self.app.start_telemetry()
        self.srv = self.app.telemetry
        self.addCleanup(self.sa.stop)
        self.addCleanup(self.srv.stop)

    def conn(self):
        s = socket.create_connection(("127.0.0.1", self.srv.port), timeout=10)
        self.addCleanup(s.close)
        return s

    def test_no_token_the_first_frame_is_hello_as_before(self):
        self.start("")
        self.assertEqual(read_frame(self.conn())[0]["ch"], "hello")

    def test_right_token_gets_hello_then_data_and_estop_works(self):
        self.start(TOKEN)
        s = self.conn()
        s.sendall(pack_json({"cmd": "auth", "token": TOKEN}))
        self.assertEqual(read_frame(s)[0]["ch"], "hello")
        self.assertEqual(read_frame(s)[0]["ch"] in ("state", "app", "cfg", "viz", "scan", "grid", "camera", "event", "depth"), True)
        s.sendall(pack_json({"cmd": "estop"}))
        self.assertTrue(wait_for(lambda: self.app.core.estop))

    def test_wrong_token_is_closed_without_a_byte_of_data(self):
        self.start(TOKEN)
        s = self.conn()
        s.sendall(pack_json({"cmd": "auth", "token": "nope"}))
        with self.assertRaises((ConnectionError, OSError)):
            read_frame(s)
        self.assertTrue(wait_for(lambda: self.srv.auth_failures == 1))
        self.assertTrue(wait_for(lambda: not self.srv.clients))

    def test_a_command_instead_of_auth_is_closed_and_does_nothing(self):
        self.start(TOKEN)
        s = self.conn()
        s.sendall(pack_json({"cmd": "estop"}))
        with self.assertRaises((ConnectionError, OSError)):
            read_frame(s)
        self.assertFalse(self.app.core.estop)

    def test_a_silent_connection_is_dropped_after_the_timeout(self):
        self.start(TOKEN)
        self.srv.auth_timeout_s = 0.3
        s = self.conn()
        t0 = time.time()
        with self.assertRaises((ConnectionError, OSError)):
            read_frame(s)
        self.assertLess(time.time() - t0, 5.0)

    def test_ground_station_mirror_and_ros_client_send_the_token(self):
        from ground_station.mirror import Mirror
        from ros_bridge.client import TelemetryClient
        self.start(TOKEN)
        m = Mirror("127.0.0.1", self.srv.port, token=TOKEN).start()
        self.addCleanup(m.stop)
        self.assertTrue(wait_for(lambda: m.hello is not None))
        got = []
        c = TelemetryClient("127.0.0.1", self.srv.port, lambda h, p: got.append(h["ch"]), token=TOKEN).start()
        self.addCleanup(c.stop)
        self.assertTrue(wait_for(lambda: c.hello is not None))
        bad = Mirror("127.0.0.1", self.srv.port, token="wrong").start()
        self.addCleanup(bad.stop)
        time.sleep(1.0)
        self.assertIsNone(bad.hello)


class VlmAuthTests(unittest.TestCase):
    def serve(self, token, remote):
        be = MockBackend(fn=lambda im, prompt: {"marker": True, "x_percent": 25, "confidence": 0.8}, latency_ms=5.0)
        with mock.patch.dict(os.environ, {auth.DEFAULT_TOKEN_ENV: token} if token else {}, clear=False):
            if not token:
                os.environ.pop(auth.DEFAULT_TOKEN_ENV, None)
            svc = HintService(be, {}, server_config({"server": dict(port=0, warmup=False)}))
            s = VlmServer(svc)
        if remote:
            s.httpd.RequestHandlerClass = as_remote(s.httpd.RequestHandlerClass)
        s.start(warmup=False)
        self.addCleanup(s.stop)
        return f"http://127.0.0.1:{s.port}"

    def test_unset_open_as_before(self):
        self.assertEqual(http(self.serve("", True) + "/health")[0], 200)

    def test_token_set_lan_client(self):
        base = self.serve(TOKEN, True)
        self.assertEqual(http(base + "/health")[0], 401)
        self.assertEqual(http(base + "/health", {"Authorization": "Bearer wrong"})[0], 401)
        self.assertEqual(http(base + "/health", {"Authorization": "Bearer " + TOKEN})[0], 200)
        self.assertEqual(http(base + "/hint", body={"task": "marker"})[0], 401)

    def test_loopback_exempt(self):
        self.assertEqual(http(self.serve(TOKEN, False) + "/health")[0], 200)

    def test_remote_backend_sends_the_token(self):
        base = self.serve(TOKEN, True)
        with mock.patch.dict(os.environ, ENV, clear=False):
            ok = RemoteBackend(base, {}).available()
        self.assertTrue(ok[0], ok)
        with mock.patch.dict(os.environ, {}, clear=False):
            os.environ.pop(auth.DEFAULT_TOKEN_ENV, None)
            ok = RemoteBackend(base, {}).available()
        self.assertFalse(ok[0])


if __name__ == "__main__":
    unittest.main()

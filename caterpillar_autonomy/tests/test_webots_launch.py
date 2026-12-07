"""Headless Webots runs (PLAN_v9 part 2): the controller's environment switches, the launcher helper (tools/webots_launch.py) and, when Webots
is installed, a real 60 s run of worlds/lunar_arena.wbt whose telemetry stream is read with ros_bridge.client (class WebotsStreamTest).
Everything that needs Webots skips cleanly without it. Nothing touches your config/user_overrides.yaml, data/ or logs/ (temp folders)."""
import json
import os
import subprocess
import sys
import time
import unittest

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, ROOT)
sys.path.insert(0, os.path.join(ROOT, "tools"))
import tests  # noqa: F401,E402  (keeps your real settings and data/ out of the tests)
import webots_launch as L  # noqa: E402
import webots_run as R  # noqa: E402
from adapters import webots_env as E  # noqa: E402

PYTHON = sys.executable


def read(path):
    with open(path, encoding="utf-8") as fh:
        return fh.read()


class EnvMappingTest(unittest.TestCase):
    def test_defaults_match_the_old_controller(self):
        self.assertEqual(E.overrides_from_env({}), {"dashboard": {"enabled": True}})
        self.assertEqual(E.max_sim_seconds({}), 0.0)

    def test_dashboard_switch_and_port(self):
        ov = E.overrides_from_env({"CATERPILLAR_DASHBOARD": "0", "CATERPILLAR_PORT": "8791"})
        self.assertEqual(ov, {"dashboard": {"enabled": False, "port": 8791}})

    def test_telemetry_switch_host_port(self):
        ov = E.overrides_from_env({"CATERPILLAR_TELEMETRY": "1", "CATERPILLAR_TELEMETRY_HOST": "127.0.0.1", "CATERPILLAR_TELEMETRY_PORT": "9001"})
        self.assertEqual(ov["telemetry"], {"enabled": True, "host": "127.0.0.1", "port": 9001})
        self.assertEqual(E.overrides_from_env({"CATERPILLAR_TELEMETRY": "1"})["telemetry"], {"enabled": True})   # host / port stay the config's

    def test_host_or_port_alone_turn_telemetry_on_like_main_sim_but_an_explicit_zero_wins(self):
        self.assertTrue(E.overrides_from_env({"CATERPILLAR_TELEMETRY_PORT": "9001"})["telemetry"]["enabled"])
        self.assertNotIn("telemetry", E.overrides_from_env({"CATERPILLAR_TELEMETRY": "0", "CATERPILLAR_TELEMETRY_PORT": "9001"}))
        self.assertNotIn("telemetry", E.overrides_from_env({}))

    def test_json_overrides_are_merged_last_and_deep(self):
        env = {"CATERPILLAR_TELEMETRY": "1", "CATERPILLAR_OVERRIDES": json.dumps({"telemetry": {"camera_hz": 4}, "vision": {"min_decision_margin": 8.0}})}
        ov = E.overrides_from_env(env)
        self.assertEqual(ov["telemetry"], {"enabled": True, "camera_hz": 4})
        self.assertEqual(ov["vision"], {"min_decision_margin": 8.0})
        wins = E.overrides_from_env({"CATERPILLAR_TELEMETRY": "1", "CATERPILLAR_OVERRIDES": '{"telemetry": {"enabled": false}}'})
        self.assertFalse(wins["telemetry"]["enabled"])

    def test_bad_values_name_the_variable(self):
        for env, name in (({"CATERPILLAR_TELEMETRY": "maybe"}, "CATERPILLAR_TELEMETRY"), ({"CATERPILLAR_TELEMETRY_PORT": "x"}, "CATERPILLAR_TELEMETRY_PORT"),
                          ({"CATERPILLAR_OVERRIDES": "{oops"}, "CATERPILLAR_OVERRIDES"), ({"CATERPILLAR_OVERRIDES": "[1]"}, "CATERPILLAR_OVERRIDES")):
            with self.assertRaises(ValueError) as cm:
                E.overrides_from_env(env)
            self.assertIn(name, str(cm.exception))
        with self.assertRaises(ValueError):
            E.max_sim_seconds({"CATERPILLAR_MAX_SIM_S": "-1"})
        self.assertEqual(E.max_sim_seconds({"CATERPILLAR_MAX_SIM_S": "60"}), 60.0)


class ProcessTreeTest(unittest.TestCase):
    """stop_process_tree kills the process it was given and its children, and nothing else."""

    PARENT = ("import subprocess, sys, time\n"
              "c = subprocess.Popen([sys.executable, '-c', 'import time; time.sleep(120)'])\n"
              "print(c.pid, flush=True)\n"
              "time.sleep(120)\n")

    def test_kills_only_its_own_tree(self):
        bystander = subprocess.Popen([PYTHON, "-c", "import time; time.sleep(120)"])
        parent = subprocess.Popen([PYTHON, "-c", self.PARENT], stdout=subprocess.PIPE, text=True,
                                  **({} if os.name == "nt" else {"start_new_session": True}))
        try:
            child = int(parent.stdout.readline())
            self.assertTrue(L.pid_alive(parent.pid) and L.pid_alive(child) and L.pid_alive(bystander.pid))
            self.assertTrue(L.stop_process_tree(parent, timeout=10))
            time.sleep(0.5)
            self.assertFalse(L.pid_alive(parent.pid))
            self.assertFalse(L.pid_alive(child), "the child of the stopped process must be stopped too")
            self.assertTrue(L.pid_alive(bystander.pid), "a process we did not start must be left alone")
        finally:
            bystander.kill()
            bystander.wait(10)
            if parent.poll() is None:
                parent.kill()
            parent.stdout.close()

    def test_stopping_a_finished_or_missing_process_is_fine(self):
        done = subprocess.Popen([PYTHON, "-c", "pass"])
        done.wait(30)
        self.assertTrue(L.stop_process_tree(done))
        self.assertTrue(L.stop_process_tree(None))


class HelperTest(unittest.TestCase):
    def test_free_port_is_free(self):
        p = L.pick_free_port()
        self.assertTrue(1024 <= p <= 65535)
        self.assertFalse(L.tcp_ready("127.0.0.1", p))

    def test_available_memory_reads_or_says_unknown(self):
        mb = L.available_mb()
        self.assertTrue(mb is None or mb > 0)
        L.wait_for_memory(0, 0)                                     # 0 = no check
        L.wait_for_memory(1, 0)                                     # 1 MB is always free

    def test_world_path(self):
        self.assertTrue(L.world_path("lunar_arena").endswith(os.path.join("worlds", "lunar_arena.wbt")))

    def test_run_config_has_every_documented_key(self):
        rc = L.run_config()
        for k in ("exe", "flags", "flags_render", "world", "protos_search", "host", "telemetry_port", "dashboard", "dashboard_port", "stage",
                  "ready_timeout_s", "stop_timeout_s", "poll_s", "wall_per_sim_s", "min_available_mb", "memory_wait_s"):
            self.assertIn(k, rc)
        self.assertIn("--no-rendering", rc["flags"])
        self.assertEqual(rc["host"], "127.0.0.1")


class StreamStatsTest(unittest.TestCase):
    """The measuring half of tools/webots_run.py on synthetic messages (no Webots)."""

    def feed(self, st, ch, n, dt_wall, dt_sim, payload=None, state=None):
        import time as _t
        for i in range(n):
            st.on_message(dict(ch=ch, t=i * dt_sim, seq=i, **(state(i) if state else {})), payload)
            _t.sleep(dt_wall)

    def test_rates_per_wall_and_sim_second_against_the_configured_rate(self):
        st = R.StreamStats()
        st.on_message(dict(ch="hello", t=0.0, rates={"scan_hz": 10, "state_hz": 20}, cfg={"sim": {"arena": {"w": 9, "h": 5, "cx": 4.5, "cy": 2.5}}}), None)
        self.feed(st, "scan", 11, 0.02, 0.1, payload=b"x" * 100)
        c = st.summary()["channels"]["scan"]
        self.assertEqual(c["n"], 11)
        self.assertEqual(c["bytes"], 1100)
        self.assertAlmostEqual(c["per_sim_s"], 10.0, places=1)          # 10 intervals over 1.0 simulated second
        self.assertGreater(c["per_wall_s"], 5)                         # sleeps only make it slower than 50/s
        self.assertEqual(c["cfg_hz"], 10)
        self.assertAlmostEqual(c["ratio"], c["per_wall_s"] / 10, places=1)

    def test_pose_track_arena_and_truth_error(self):
        st = R.StreamStats()
        st.on_message(dict(ch="hello", t=0.0, rates={}, cfg={"sim": {"arena": {"w": 9, "h": 5, "cx": 4.5, "cy": 2.5}}}), None)
        st_ = lambda i: dict(st=dict(pose=dict(x=0.8 + 0.1 * i, y=4.2, yaw=0.0), truth=[0.8 + 0.1 * i + 0.03, 4.2, 0.0]))    # noqa: E731
        self.feed(st, "state", 10, 0.0, 0.1, state=st_)
        p = st.summary()["pose"]
        self.assertTrue(p["inside_arena"])
        self.assertAlmostEqual(p["path_m"], 0.9, places=2)
        self.assertAlmostEqual(p["max_from_start_m"], 0.9, places=2)
        self.assertAlmostEqual(p["truth_err_max_m"], 0.03, places=3)
        out = []
        R.print_table(st.summary(), out.append)
        self.assertTrue(any("truth: mean error" in line for line in out))

    def test_pose_outside_the_arena_is_flagged_and_no_pose_is_none(self):
        st = R.StreamStats()
        self.assertIsNone(st.summary()["pose"])
        st.on_message(dict(ch="state", t=0.0, st=dict(pose=dict(x=9.5, y=1.0, yaw=0.0))), None)
        self.assertFalse(st.summary()["pose"]["inside_arena"])

    def test_cli_rejects_a_bad_env_pair(self):
        a = R.argparse.Namespace(overrides=None, env=["NOEQUALS"], world=None, secs=1, telemetry=False, dashboard=False, stage=None, protos=None, render=False,
                                 keep_open=False, timeout=None, json=None, keep_files=False, telemetry_port=None)
        with self.assertRaises(SystemExit):
            R.run(a, out=lambda *_: None)


def _protos_found():
    try:
        L.find_protos()
        return True
    except FileNotFoundError:
        return False


WEBOTS_OK = L.webots_exe() is not None and os.path.isfile(L.world_path("lunar_arena")) and _protos_found()


@unittest.skipUnless(os.path.isfile(L.world_path("lunar_arena")) and _protos_found(), "world or Rosbot.proto missing")
class RunSetupTest(unittest.TestCase):
    """Builds the temp folder and the controller environment of a run without starting Webots (WEBOTS_EXE points at any existing file)."""

    def setUp(self):
        self._old = os.environ.get("WEBOTS_EXE")
        os.environ["WEBOTS_EXE"] = PYTHON
        self.runs = []

    def tearDown(self):
        for r in self.runs:
            r.cleanup()
        if self._old is None:
            os.environ.pop("WEBOTS_EXE", None)
        else:
            os.environ["WEBOTS_EXE"] = self._old

    def make(self, **kw):
        r = L.WebotsRun("unit", **kw)
        self.runs.append(r)
        return r

    def test_telemetry_run_environment(self):
        r = self.make(secs=60, telemetry=True, overrides={"faults": []}, env={"MY_VAR": "7"})
        e = r.env
        self.assertEqual(e["CATERPILLAR_TELEMETRY"], "1")
        self.assertEqual(e["CATERPILLAR_TELEMETRY_HOST"], "127.0.0.1")
        self.assertEqual(int(e["CATERPILLAR_TELEMETRY_PORT"]), r.telemetry_port)
        self.assertEqual(e["CATERPILLAR_MAX_SIM_S"], "60")
        self.assertEqual(e["CATERPILLAR_DASHBOARD"], "0")
        self.assertEqual(json.loads(e["CATERPILLAR_OVERRIDES"]), {"faults": []})
        self.assertEqual(e["MY_VAR"], "7")
        for k in ("CATERPILLAR_CONFIG_DIR", "CATERPILLAR_DATA_DIR", "CATERPILLAR_LOG_DIR"):
            self.assertTrue(e[k].startswith(r.dir), f"{k} must be a throw-away folder inside the run folder")
        self.assertTrue(os.path.isfile(r.world) and os.path.isfile(os.path.join(r.dir, "protos", "Rosbot.proto")))
        self.assertEqual(r.command()[-1], r.world)
        self.assertIn("--no-rendering", r.command())

    def test_a_fixed_telemetry_port_from_the_config_or_the_cli_is_used(self):
        r = self.make(telemetry=True, rc=dict(L.run_config(), telemetry_port=8770))
        self.assertEqual((r.telemetry_port, r.env["CATERPILLAR_TELEMETRY_PORT"]), (8770, "8770"))

    def test_a_port_that_is_already_listening_is_refused_before_webots_starts(self):
        import socket
        with socket.socket() as srv:
            srv.bind(("127.0.0.1", 0))
            srv.listen(1)
            r = self.make(telemetry=True, rc=dict(L.run_config(), telemetry_port=srv.getsockname()[1], min_available_mb=0))
            with self.assertRaises(RuntimeError) as cm:
                r.start(timeout=1)
            self.assertIn("already in use", str(cm.exception))
            self.assertIsNone(r.proc, "Webots must not have been started")

    def test_run_without_telemetry_or_end_time(self):
        r = self.make()
        self.assertEqual(r.env["CATERPILLAR_TELEMETRY"], "0")
        self.assertNotIn("CATERPILLAR_MAX_SIM_S", r.env)
        self.assertEqual(r.telemetry_port, 0)

    def test_world_edit_changes_only_the_copy(self):
        orig = read(L.world_path("lunar_arena"))
        r = self.make(edit=lambda t: t + "\n# edited\n")
        self.assertTrue(read(r.world).endswith("# edited\n"))
        self.assertEqual(read(L.world_path("lunar_arena")), orig)

    def test_the_token_is_never_added_or_logged_by_the_launcher(self):
        os.environ["CATERPILLAR_TOKEN_TEST_ONLY"] = "s3cret-value"
        try:
            r = self.make(telemetry=True)
            extra = {k: v for k, v in r.env.items() if k not in os.environ or os.environ[k] != v}
            self.assertNotIn("s3cret-value", json.dumps(extra))
            self.assertNotIn("s3cret-value", " ".join(r.command()))
        finally:
            del os.environ["CATERPILLAR_TOKEN_TEST_ONLY"]

    def test_a_missing_webots_is_reported(self):
        os.environ["WEBOTS_EXE"] = os.path.join(r"C:\no", "such", "webots.exe")
        rc = dict(L.run_config(), exe="", )
        old_which = L.shutil.which
        L.shutil.which = lambda name: None
        try:
            with self.assertRaises(FileNotFoundError):
                L.WebotsRun("unit", rc=rc)
        finally:
            L.shutil.which = old_which


SIM_SECS = 60.0                      # simulated seconds of the real run (about 1 to 2.5 minutes of wall time headless)


@unittest.skipUnless(WEBOTS_OK, "Webots, worlds/lunar_arena.wbt or Rosbot.proto not found")
@unittest.skipIf(os.environ.get("CATERPILLAR_SKIP_WEBOTS") == "1", "CATERPILLAR_SKIP_WEBOTS=1")
class WebotsStreamTest(unittest.TestCase):
    """ONE real headless run of worlds/lunar_arena.wbt (60 s of simulated time, telemetry on a free loopback port) read with ros_bridge.client.
    The numbers measured on the development laptop are written down in ROS_BRIDGE.md ("Webots")."""

    @classmethod
    def setUpClass(cls):
        a = R.argparse.Namespace(overrides=None, env=None, world="lunar_arena", secs=SIM_SECS, telemetry=True, dashboard=False, stage=None, protos=None,
                                 render=False, keep_open=False, timeout=None, json=None, keep_files=False, telemetry_port=None)
        lines = []
        cls.res = R.run(a, out=lines.append)
        cls.report = chr(10).join(lines)

    def test_run_ends_cleanly_with_no_controller_error(self):
        r = self.res
        self.assertEqual(r.get("ended_by"), "controller", self.report)
        self.assertEqual(r.get("exit_code"), 0, self.report)
        self.assertEqual(r["controller_errors"], [], self.report)
        self.assertTrue(r["stopped"])
        self.assertTrue(r["ok"], self.report)

    def test_every_channel_arrives_at_about_its_configured_rate(self):
        ch = self.res["channels"]
        for name in ("state", "viz", "scan", "camera"):
            self.assertIn(name, ch, self.report)
            self.assertGreater(ch[name]["ratio"], 0.5, f"{name} too slow: {ch[name]}")
            self.assertLessEqual(ch[name]["ratio"], 1.15, f"{name} faster than configured: {ch[name]}")
        self.assertIn("grid", ch, self.report)
        self.assertGreater(ch["grid"]["per_wall_s"], 0.2)                       # the grid is only sent when it changed: <= grid_hz
        self.assertLessEqual(ch["grid"]["ratio"], 1.15)
        self.assertGreater(ch["camera"]["kB_per_wall_s"], 5.0, "camera frames should carry JPEG bytes")
        self.assertGreater(ch["scan"]["kB_per_wall_s"], 0.5)

    def test_the_stream_covers_the_whole_simulated_time(self):
        self.assertGreater(self.res["channels"]["state"]["sim_s"], 0.9 * SIM_SECS, self.report)

    def test_pose_is_inside_the_arena_moves_and_follows_the_truth(self):
        p = self.res["pose"]
        self.assertIsNotNone(p, self.report)
        self.assertTrue(p["inside_arena"], p)
        self.assertGreater(p["path_m"], 1.0, f"the rover should drive in 60 s: {p}")
        self.assertGreater(p["max_from_start_m"], 0.5, p)
        self.assertLess(p["truth_err_max_m"], 0.6, p)                           # EKF pose vs the Webots supervisor position
        self.assertLess(p["truth_err_mean_m"], 0.3, p)


if __name__ == "__main__":
    unittest.main()

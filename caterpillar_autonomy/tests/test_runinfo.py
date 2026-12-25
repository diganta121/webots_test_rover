"""autonomy/runinfo.py: which code and settings made a run. python -m unittest tests.test_runinfo"""
import json
import os
import subprocess
import sys
import tempfile
import time
import unittest
from unittest import mock

import tests
from autonomy import runinfo as R
from autonomy.config import load_config, user_config_dir

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))


class GitTests(unittest.TestCase):
    def test_commit_and_dirty_flag(self):
        with tempfile.TemporaryDirectory() as d:
            def git(*a):
                return subprocess.run(["git", "-C", d, "-c", "user.name=t", "-c", "user.email=t@t", *a], capture_output=True, text=True, check=True).stdout.strip()
            git("init", "-q")
            open(os.path.join(d, "a"), "w").close()
            git("add", "a")
            git("commit", "-qm", "x")
            i = R.git_info(d, wait_s=20)
            self.assertTrue(git("rev-parse", "HEAD").startswith(i["commit"]))
            self.assertIs(i["dirty"], False)
            open(os.path.join(d, "new.py"), "w").close()                      # a new file can be running code too
            self.assertIs(R.git_info(d, wait_s=20)["dirty"], True)

    def test_no_repository_or_no_git_is_unknown(self):
        with tempfile.TemporaryDirectory() as d:
            self.assertEqual(R.git_info(d, wait_s=20), dict(commit="unknown", dirty="unknown"))
            with mock.patch.object(R.subprocess, "run", side_effect=FileNotFoundError("git")):
                self.assertEqual(R.git_info(d, wait_s=20), dict(commit="unknown", dirty="unknown"))

    def test_a_slow_git_does_not_hold_the_start(self):
        with tempfile.TemporaryDirectory() as d, mock.patch.object(R.subprocess, "run", side_effect=lambda *a, **k: time.sleep(3)):
            t = time.monotonic()
            self.assertEqual(R.git_info(d, wait_s=0.1)["commit"], "unknown")
            self.assertLess(time.monotonic() - t, 1.5)


class SettingsTests(tests.IsolatedTest):
    def user(self, text):
        with open(os.path.join(user_config_dir(), "user_overrides.yaml"), "w", encoding="utf-8") as fh:
            fh.write(text)

    def test_changed_keys_are_named_with_old_and_new_value(self):
        plain = load_config(profile="hardware")
        old = plain["approach"]["v_max_mps"]
        self.user(f"hardware:\n  approach: {{v_max_mps: 0.07, k_w: {plain['approach']['k_w']}}}\nwebots:\n  approach: {{v_max_mps: 0.33}}\n")
        cfg = load_config(profile="hardware", overrides={"robot": {"v_max_mps": 0.11}})
        i = R.collect(cfg)
        self.assertEqual(i["user_overrides"], [["approach.v_max_mps", str(old), "0.07"]])        # not k_w (same value), not the other profile
        self.assertEqual([c[0] for c in i["overrides"]], ["robot.v_max_mps"])
        text = "\n".join(R.start_lines(cfg))
        self.assertIn(f"approach.v_max_mps: {old} -> 0.07", text)
        self.assertIn(i["config"], text)
        json.dumps(i)

    def test_the_hash_follows_the_settings_and_not_the_place(self):
        a = load_config(profile="webots")
        self.assertEqual(R.config_hash(a), R.config_hash(load_config(profile="webots")))
        self.assertNotEqual(R.config_hash(a), R.config_hash(load_config(profile="webots", overrides={"approach": {"v_max_mps": 0.123}})))
        moved = load_config(profile="webots", overrides={"memory": {"dir": "/somewhere/else"}, "dashboard": {"port": 9999}})
        self.assertEqual(R.config_hash(a), R.config_hash(moved))
        self.assertRegex(R.config_hash(a), "^[0-9a-f]{12}$")

    def test_secrets_are_hidden(self):
        ch = R.changes({"security": {"token_env": "A"}}, {"security": {"token_env": "B", "token": "s3cret"}, "wifi": {"password": "s3cret"}, "url": "tcp://me:s3cret@host:1"})
        self.assertNotIn("s3cret", str(ch))
        self.assertIn(["security.token_env", "A", "B"], ch)                    # the NAME of the variable is no secret

    def test_nothing_makes_it_raise(self):
        for bad in ({}, None, {"world": 3}, {"_changes": 5}, {"a": float("nan"), 1: {2: object()}}):
            R.collect(bad)
            R.config_hash(bad)
            self.assertTrue(R.start_lines(bad))
        R.changes(3, {"a": {"b": 1}})
        R.changes({}, 7)


class RunLogTests(tests.IsolatedTest):
    def test_the_run_log_begins_with_it(self):
        from autonomy.app import App
        from autonomy.runlog import Run
        from autonomy.sim.kinsim import SimIO
        with tempfile.TemporaryDirectory() as d, mock.patch.dict(os.environ, {R.ENV_CASE: "easy3_9x5|2"}):
            cfg = load_config(profile="webots", stage=3, overrides={"dashboard": {"enabled": False}})
            app = App(cfg, SimIO(cfg), profile="webots", stage=3, overrides={"dashboard": {"enabled": False}}, log_dir=d)
            path = app.logger.path
            app.shutdown()
            run = Run(path).world["run"]
            sys.path.insert(0, os.path.join(ROOT, "tools"))
            import zone_eval as Z
            os.makedirs(os.path.join(d, "z"))
            os.rename(path, os.path.join(d, "z", "a.jsonl"))
            os.rename(os.path.join(d, "z"), os.path.join(d, "logs"))
            self.assertEqual(Z.brain_run_info(d), run)
        self.assertEqual(run["case"], "easy3_9x5|2")
        self.assertRegex(run["config"], "^[0-9a-f]{12}$")
        self.assertIn(["dashboard.enabled", "True", "False"], run["overrides"])
        for k in ("commit", "dirty", "user_overrides", "seed", "world"):
            self.assertIn(k, run)


if __name__ == "__main__":
    unittest.main()

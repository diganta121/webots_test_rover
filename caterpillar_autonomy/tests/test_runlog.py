"""Run trace in the log, the run-log reader, the path drawing and the dashboard Runs tab.   python -m unittest tests.test_runlog -v"""
import json
import os
import socket
import sys
import tempfile
import unittest
import urllib.error
import urllib.request

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
import tests  # noqa: F401,E402
from tests import IsolatedTest  # noqa: E402
from autonomy.runlog import Run, activity, list_runs  # noqa: E402
from tests.apprun import SimApp  # noqa: E402


def _free_port():
    with socket.socket() as so:
        so.bind(("127.0.0.1", 0))
        return so.getsockname()[1]


class ActivityTests(unittest.TestCase):
    def test_mapping(self):
        self.assertEqual(activity("GOTO", "VISUAL"), "approach")
        self.assertEqual(activity("GOTO", "SEARCH_SWEEP"), "search")
        self.assertEqual(activity("GOTO", "AVOID"), "avoid")
        self.assertEqual(activity("FAULT", "VISUAL"), "fault")
        self.assertEqual(activity("GOTO", "VISUAL", manual=True), "manual")
        self.assertEqual(activity("PAUSE", "ARRIVED"), "arrived")


class SimRunLogTests(IsolatedTest):
    def test_a_sim_run_logs_world_trace_and_reads_back(self):
        port = _free_port()
        sa = SimApp(stage=4, speed=20, overrides={"dashboard": {"enabled": True, "port": port}})
        sa.app.cfg["dashboard"]["enabled"] = True
        sa.app.start_dashboard()
        sa.app.command("start")
        sa.start()
        base = f"http://127.0.0.1:{port}"
        try:
            sa.wait_sim(25.0)
            path = sa.app.logger.path
            with open(path, encoding="utf-8") as f:
                lines = [json.loads(x) for x in f if x.strip()]
            self.assertTrue(any("world" in d for d in lines), "the log starts with the world")
            smp = [d["sample"] for d in lines if "sample" in d]
            self.assertTrue(smp)
            self.assertIn("trace", smp[-1])
            self.assertIn("node", smp[-1]["trace"])
            self.assertTrue(any("goal" in s.get("trace", {}) for s in smp), "a goal point is logged while driving to a tag")
            run = Run(path)
            self.assertFalse(run.world.get("from_config"))
            self.assertIn("0", run.world["markers"])
            self.assertGreater(len(run.rows), 20)
            self.assertGreater(run.distance(), 0.3)
            pe = run.pose_errors()
            self.assertTrue(pe, "the simulator logs the truth")
            self.assertLess(sorted(p[1] for p in pe)[len(pe) // 2], 0.3)
            s = run.summary()
            self.assertIn("timeline", s)
            self.assertIn("pose error vs truth", s)
            # dashboard
            runs = json.loads(urllib.request.urlopen(base + "/api/runs", timeout=10).read())
            name = os.path.basename(path)
            self.assertEqual(runs["current"], name)
            self.assertIn(name, [r["name"] for r in runs["runs"]])
            d = json.loads(urllib.request.urlopen(base + "/api/run?name=" + name, timeout=30).read())
            self.assertTrue(d["rows"])
            self.assertIn("summary", d)
            png = urllib.request.urlopen(base + "/api/run.png?name=" + name, timeout=60).read()
            self.assertEqual(png[:4], b"\x89PNG")
            for bad in ("../config/robot.yaml", "..%2F..%2Fsecret.jsonl", "nope.jsonl"):
                with self.assertRaises(urllib.error.HTTPError):
                    urllib.request.urlopen(base + "/api/run?name=" + bad, timeout=10)
        finally:
            sa.stop()


class OldLogTests(unittest.TestCase):
    def test_an_old_log_without_world_or_trace_still_reads(self):
        d = tempfile.mkdtemp()
        p = os.path.join(d, "20261126_185623_stage1_hardware.jsonl")
        with open(p, "w") as f:
            f.write(json.dumps({"id": 1, "t": 100.0, "level": "INFO", "cat": "core", "msg": "hi"}) + "\n")
            for i in range(10):
                f.write(json.dumps({"t": 100.0 + i, "sample": {"t": 100.0 + i, "mission": "GOTO", "nav": "SEARCH_SWEEP", "target": 0,
                                                                "pose": {"x": 1.0 + 0.1 * i, "y": 2.0, "yaw": 0.0, "std": 0.2},
                                                                "cmd": {"v": 0.1, "w": 0.0}, "tags": [{"id": 0, "range": 3.0}]}}) + "\n")
            f.write('{"t": 120, "sample": {"t": 1')                       # half-written last line
        run = Run(p)
        self.assertEqual(len(run.rows), 10)
        self.assertEqual(run.rows[0]["t"], 0.0)                          # seconds since the run start
        self.assertEqual(run.rows[0]["act"], "search")
        self.assertTrue(run.world)                                       # from the current config
        self.assertEqual(list_runs(d)[0]["stage"], 1)
        from tools.plot_run import draw
        out = os.path.join(d, "x.png")
        draw(run, out)
        self.assertGreater(os.path.getsize(out), 10000)


if __name__ == "__main__":
    unittest.main()

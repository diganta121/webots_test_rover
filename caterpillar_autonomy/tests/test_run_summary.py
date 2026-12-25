"""tools/run_analysis/summary.py on a made-up run folder."""
import json
import os
import sys
import tempfile
import unittest

sys.path.insert(0, os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), "tools", "run_analysis"))
import summary  # noqa: E402

# (seconds, mission state, true x): a 20 s standstill against an obstacle, one dig, one dump
PLAN = [(5, "GOTO", None), (20, "GOTO", 2.0), (5, "GOTO", None), (10, "EXC_ARM_DOWN", None), (10, "GOTO", None), (5, "DUMP", None), (1, "DONE", None)]


class RunSummaryTests(unittest.TestCase):
    def setUp(self):
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.run_dir = tmp.name
        z = os.path.join(self.run_dir, "zeval_x")
        os.makedirs(os.path.join(z, "logs"))
        lines, rows, t, x = [], [], 0, 0.0
        for seconds, mission, stuck_at in PLAN:
            for _ in range(seconds):
                if stuck_at is None and mission == "GOTO":
                    x += 0.3
                held = dict(limit="obstacle ahead (0.4 m)", source="depth", blocked=True) if stuck_at else dict(limit="", blocked=False)
                pose = dict(x=x + (0.5 if t == 30 else 0.0), y=1.0, yaw=0.2 if t == 3 else 0.0, n_tag=min(t, 4))
                lines.append(dict(sample=dict(t=float(t), mission=mission, nav="MAP", truth=[x, 1.0, 0.0], pose=pose, safety=held)))
                rows.append(dict(t=t - 0.0, truth=[x, 1.0, 0.0], pose=[pose["x"], 1.0, pose["yaw"]]))
                t += 1
        lines.insert(10, dict(t=8.0, cat="nav", level="INFO", msg="blocked (Nav2 aborted): another way"))
        for path, data in ((os.path.join(z, "logs", "a.jsonl"), lines), (os.path.join(z, "rows.jsonl"), rows),
                           (os.path.join(self.run_dir, "runs.jsonl"), [dict(dir="/elsewhere/zeval_x", fails=["dig 1 is 2 m off"], state="DONE", digs=[dict(err=2.0)])])):
            with open(path, "w") as fh:
                fh.write("".join(json.dumps(d) + "\n" for d in data))
        head = "[controller_server-9] [%s] [1.5] [controller_server]: %s\n"
        with open(os.path.join(z, "ros.log"), "w") as fh:
            fh.write(head % ("WARN", "Pursuit detected collision ahead!") + head % ("ERROR", "Controller patience exceeded")
                     + head % ("WARN", "[follow_path] [ActionServer] Aborting handle."))

    def test_summary(self):
        out = summary.summary(self.run_dir)
        text = "\n".join(out)
        self.assertLessEqual(len(out), summary.MAX_LINES)
        for want in (": FAIL  state DONE", "fails: dig 1 is 2 m off", "digs off [2.0] m",
                     "cycle 1: trip 0-30 (30 s) | dig 30-40 (10 s) | carry 40-50 (10 s) | dump 50-55 (5 s)",
                     "11.5 at t=3 ", "0.50 at t=30 ", "dig 1 (t=30) at t=4 x=1.50", "standstills over 10 s (arm work not counted): 1", "at (1.5, 1.0) GOTO/MAP",
                     "safety 'obstacle ahead (0.4 m)', log 'blocked (Nav2 aborted)", "1 x controller_server: Controller patience exceeded",
                     "'collision ahead' warnings: 1", "1 x obstacle ahead (depth), 20 s"):
            self.assertIn(want, text)

    def test_killed_run_has_no_result(self):
        os.remove(os.path.join(self.run_dir, "runs.jsonl"))
        self.assertIn("NO RESULT", summary.summary(self.run_dir)[0])


if __name__ == "__main__":
    unittest.main()

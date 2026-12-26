"""tools/sim_queue.py: 1 to 4 simulators at a time, more than one only when the computer has room."""
import os
import sys
import json
import tempfile
import unittest

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, ROOT)
sys.path.insert(0, os.path.join(ROOT, "tools"))
import tests  # noqa: F401,E402
import sim_queue as Q  # noqa: E402


class MayStartTests(unittest.TestCase):
    def ask(self, running, free=9000.0, cpu=20.0, since=999.0, limit=3):
        return Q.may_start(running, limit, free, cpu, 3000.0, 75.0, since, 150.0)[0]

    def test_the_first_always_starts(self):
        self.assertTrue(self.ask(0, free=100.0, cpu=100.0, since=0.0))

    def test_second_and_third_need_room(self):
        self.assertTrue(self.ask(1) and self.ask(2))
        self.assertFalse(self.ask(1, free=2000.0))
        self.assertFalse(self.ask(1, cpu=90.0))
        self.assertFalse(self.ask(1, since=20.0))

    def test_never_more_than_the_limit(self):
        self.assertFalse(self.ask(3))
        self.assertFalse(self.ask(1, limit=1))

    def test_unknown_load_does_not_block(self):
        self.assertTrue(self.ask(1, free=None, cpu=None))

    def test_worthless_runs_are_marked(self):
        self.assertEqual(Q.marks("PASS easy3:9x5 ... speed=0.95 berm=[]", 0, 0.9), "")
        self.assertIn("SLOW", Q.marks("FAIL easy3:9x5 ... speed=0.58 berm=[]", 0, 0.9))
        self.assertIn("OVERLOADED", Q.marks("FAIL ... speed=0.95", 11, 0.9))
        self.assertEqual(Q.marks("no result line", 0, 0.9), "")                      # a run that broke off has no speed

    def test_a_stop_from_outside_is_marked_and_the_stop_at_the_end_is_not(self):
        for stop_t, want in ((39.3, 39.3), (598.0, None), (None, None)):
            with tempfile.TemporaryDirectory() as d:
                os.makedirs(os.path.join(d, "zeval_x", "logs"))
                rows = [(1.0, "mission start"), (600.0, "end")] + ([] if stop_t is None else [(stop_t, "mission stop")])
                with open(os.path.join(d, "zeval_x", "logs", "a.jsonl"), "w") as fh:
                    for t, msg in sorted(rows):
                        fh.write(json.dumps(dict(id=1, t=t, wall="04:55:24", msg=msg)) + "\n")
                self.assertEqual(Q.stopped_from_outside(d), want)

    def test_the_probes_answer(self):
        self.assertGreater(Q.free_mb(), 10.0)
        self.assertTrue(0.0 <= Q.cpu_pct(0.2) <= 100.0)


if __name__ == "__main__":
    unittest.main()

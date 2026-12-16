"""Self-test QoL: skipping ONE step (running or not) must not stop the rest of the run; cancel still stops all; resume repeats nothing
that passed; a refused request says why. Every step body is replaced by a stub, so this only tests the run framework.
python -m unittest tests.test_selftest_skip -v"""
import os
import sys
import time
import unittest

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
import tests  # noqa: F401,E402
from tests.apprun import SimApp
from tests.harness import front_of_cfg
from autonomy.selftest import PASS, SKIPPED, RUNNING, META


class SkipTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.sa = SimApp(stage=5, speed=30, start=front_of_cfg(1, 2.0), overrides={}).start()
        cls.sa.wait_sim(0.5)

    @classmethod
    def tearDownClass(cls):
        cls.sa.stop()

    def setUp(self):
        self.stt = self.sa.app.selftest
        self.calls = []
        self.ids = [s["id"] for s in self.stt.steps if not s["needs_you"] and not META.get(s["id"], {}).get("passive")][:4]
        self.assertGreaterEqual(len(self.ids), 3)
        for s in self.stt.steps:
            s["status"], s["msg"] = "pending", ""
        for sid in self.ids:
            setattr(self.stt, "t_" + sid, self._stub(sid))
        self._only = set(self.ids)

    def _stub(self, sid):
        def run(s):
            self.calls.append(sid)
            if sid == self.ids[0] and not getattr(self, "fast_first", False):
                t_end = time.time() + 20
                while not self.stt._cancel and time.time() < t_end:    # a long step that honours cancel / skip like the real ones
                    time.sleep(0.02)
                if self.stt._cancel:
                    from autonomy.selftest import Cancelled
                    raise Cancelled()
            return PASS, "ok"
        return run

    def _start(self, **kw):
        self.assertTrue(self.stt.run("all", **kw))

    def _wait_end(self):
        self.sa.wait_thread(lambda: self.stt.worker, 60)

    def _only_stubs(self):
        for s in self.stt.steps:
            if s["id"] not in self._only:
                s["status"] = SKIPPED                        # steps outside the test are not part of the run ("all" ignores SKIPPED)

    def test_skipping_the_running_step_lets_the_rest_run(self):
        self._only_stubs()
        self._start()
        t_end = time.time() + 20
        while self.stt.step(self.ids[0])["status"] != RUNNING and time.time() < t_end:
            time.sleep(0.02)
        self.stt.skip(self.ids[0])
        self._wait_end()
        self.assertEqual(self.stt.step(self.ids[0])["status"], SKIPPED)
        for sid in self.ids[1:]:
            self.assertEqual(self.stt.step(sid)["status"], PASS, f"{sid} must still run after the skip")

    def test_cancel_still_stops_everything(self):
        self._only_stubs()
        self._start()
        t_end = time.time() + 20
        while self.stt.step(self.ids[0])["status"] != RUNNING and time.time() < t_end:
            time.sleep(0.02)
        self.stt.cancel()
        self._wait_end()
        for sid in self.ids[1:]:
            self.assertNotEqual(self.stt.step(sid)["status"], PASS, f"{sid} must not run after cancel")

    def test_resume_does_not_repeat_passed_steps(self):
        self.fast_first = True
        self._only_stubs()
        self._start()
        self._wait_end()
        first = list(self.calls)
        self.assertEqual(set(first), set(self.ids))
        self.calls.clear()
        self.stt.step(self.ids[1])["status"] = "fail"
        self._start(resume=True)
        self._wait_end()
        self.assertEqual(self.calls, [self.ids[1]], "resume repeats only what did not pass")

    def test_a_second_start_is_refused_with_a_reason(self):
        self._only_stubs()
        self._start()
        self.assertFalse(self.stt.run("all"))
        self.assertIn("already running", self.stt.last_refusal)
        self.stt.cancel()
        self._wait_end()


if __name__ == "__main__":
    unittest.main()

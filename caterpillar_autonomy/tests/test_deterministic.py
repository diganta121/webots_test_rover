"""REGR-E: runtime.deterministic makes a simulated run independent of the CPU load (V8_REGR_NOTES.md). The remaining wall-clock dependencies in
the control tick were the loop-closure search budget (slam.loop_budget_ms) and the map-rebuild thread (slam.rebuild_async) whose result is swapped
in whenever it finishes. python -m unittest tests.test_deterministic -v"""
import os
import sys
import threading
import time
import unittest

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
import tests  # noqa: F401,E402

import numpy as np  # noqa: E402

from autonomy.config import load_config  # noqa: E402
from autonomy.core import AutonomyCore  # noqa: E402
from autonomy.lidar_proc import OccupancyGrid  # noqa: E402
from autonomy.slam import Slam  # noqa: E402
from tests.harness import run_mission, test_overrides  # noqa: E402


def _cfg(det, **rt):
    ov = test_overrides()
    ov["runtime"] = dict(deterministic=det, **rt)
    return load_config(profile="webots", stage=5, overrides=ov)


class UnitTests(unittest.TestCase):
    def test_rebuild_is_synchronous_only_in_deterministic_mode(self):
        for det in (True, False):
            cfg = _cfg(det)
            s = Slam(cfg)
            s.nodes = [dict(pose=np.zeros(3), pts=np.array([[1.0, 0.0], [1.0, 0.1]]))]
            s.rebuild_async(lambda: OccupancyGrid(cfg))
            if det:
                self.assertIsNotNone(s.take_rebuilt(), "deterministic: the rebuilt grid is there when rebuild_async returns")
            else:
                for _ in range(200):                         # the background thread finishes on its own time
                    if s.take_rebuilt() is not None:
                        break
                    threading.Event().wait(0.05)

    def test_loop_search_has_no_wall_clock_deadline_in_deterministic_mode(self):
        self.assertEqual(Slam(_cfg(True))._loop_deadline(), float("inf"))
        self.assertLess(Slam(_cfg(False))._loop_deadline(), float("inf"))

    def test_vision_worker_is_inline_when_deterministic(self):
        c = AutonomyCore(_cfg(True, vision_worker="thread"))
        self.addCleanup(c.close)
        self.assertEqual(c.vworker.mode, "inline")
        d = AutonomyCore(_cfg(False, vision_worker="thread"))
        self.addCleanup(d.close)
        self.assertEqual(d.vworker.mode, "thread")


class RepeatTests(unittest.TestCase):
    def test_a_loaded_run_equals_an_idle_run(self):
        """The same stage-5 mission twice in one process: idle, and with busy threads fighting for the interpreter. The end pose must be identical."""
        def run():
            ov = {"runtime": {"deterministic": True}, "mission": {"tour": [0, 1, 2, 0], "mode": "tour"}}
            r = run_mission(5, seed=3, secs=45.0, start=dict(x=5.0, y=2.5, yaw=0.0), overrides=ov)
            st = r["core"].slam.stats
            return r["state"], tuple(np.round(r["core"].ekf.x[:3], 9)), st["accepted"], st["loops"], st["optimisations"]
        idle = run()
        stop = threading.Event()

        def hog():                                      # bursts of work with gaps: slows the tick unevenly without starving it of the GIL
            while not stop.is_set():
                t_end = time.perf_counter() + 0.003
                while time.perf_counter() < t_end:
                    pass
                time.sleep(0.001)
        hogs = [threading.Thread(target=hog, daemon=True) for _ in range(2)]
        for h in hogs:
            h.start()
        try:
            loaded = run()
        finally:
            stop.set()
        self.assertGreater(idle[3], 0, f"the scenario must contain loop closures (that is what the load disturbed): {idle}")
        self.assertEqual(idle, loaded)


if __name__ == "__main__":
    unittest.main()

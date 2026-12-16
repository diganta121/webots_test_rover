"""Terminal recovery ladder: a spent budget is renewed (bounded) and a twice-failed target is given up instead of a FAULT.
python -m unittest tests.test_recovery_budget -v"""
import os
import sys
import unittest

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
import tests  # noqa: F401,E402
from tests import IsolatedTest  # noqa: E402
from autonomy.core import AutonomyCore  # noqa: E402
from autonomy.config import load_config  # noqa: E402
from tests.harness import test_overrides  # noqa: E402


class BudgetTests(IsolatedTest):
    def _core(self, **auto):
        ov = test_overrides(dict(x=4.0, y=2.5, yaw=0.0))
        ov["autonomy"] = dict(mode="competition", **auto)
        ov["mission"] = {"mode": "tour", "tour": [1, 2]}
        cfg = load_config(profile="webots", stage=5, overrides=ov)
        core = AutonomyCore(cfg)
        core.start(0.0)
        core.mission.running = True
        core.mission.state = core.mission.GOTO
        return core

    def test_spent_budget_is_renewed_then_finally_refused(self):
        core = self._core(max_recoveries=2, max_renewals=2)
        rec = core.mission.recovery
        rec.total = 2
        self.assertTrue(rec.engage("stall", "x", 1.0))
        self.assertEqual(rec.renewals, 1)
        self.assertEqual(rec.total, 1)
        rec.cancel()
        core.mission.state = core.mission.GOTO
        rec.total = 2
        self.assertTrue(rec.engage("stall", "x", 2.0))
        rec.cancel()
        core.mission.state = core.mission.GOTO
        rec.total = 2
        self.assertFalse(rec.engage("stall", "x", 3.0), "renewals are bounded")

    def test_zero_renewals_keeps_the_old_fault(self):
        core = self._core(max_recoveries=1, max_renewals=0)
        rec = core.mission.recovery
        rec.total = 1
        self.assertFalse(rec.engage("stall", "x", 1.0))

    def test_renewal_clears_tilt_keepouts(self):
        core = self._core(max_recoveries=1, max_renewals=1)
        core.obstacles.observe("crater", 1.0, 1.0, 0.5, 1.0, 0.0, "tilt")
        self.assertTrue(any(i["src"] == "tilt" for i in core.obstacles.items))
        core.mission.recovery.total = 1
        core.mission.recovery.engage("stall", "x", 1.0)
        self.assertFalse(any(i["src"] == "tilt" for i in core.obstacles.items))

    def test_twice_failed_target_is_requeued_never_dropped(self):
        core = self._core()
        ms = core.mission
        ms._retried.add(id(ms.plan[ms.idx]))
        ms.deferred.clear()
        ms.skip_target(1.0, "boom")
        self.assertNotEqual(ms.state, "FAULT")
        self.assertTrue(ms.deferred, "the failing target must come back, not be dropped")

    def test_last_step_is_requeued_not_faulted(self):
        core = self._core()
        ms = core.mission
        ms.idx = len(ms.plan) - 1
        ms._retried.add(id(ms.plan[ms.idx]))
        ms.skip_target(1.0, "boom")
        self.assertNotEqual(ms.state, "FAULT")


if __name__ == "__main__":
    unittest.main()

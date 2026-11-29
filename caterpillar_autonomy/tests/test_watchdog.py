"""B1: worker heartbeat watchdog, pivot stall abort, total search time budget.  python -m unittest tests.test_watchdog -v"""
import math
import os
import sys
import unittest

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
import tests  # noqa: F401,E402
from tests import IsolatedTest
from autonomy.config import load_config
from autonomy.watchdog import Watchdog
from tests.harness import front_of_cfg, run_mission, test_overrides


class WatchdogUnit(unittest.TestCase):
    def _wd(self, stage=5):
        return Watchdog(load_config(profile="webots", stage=stage, overrides=test_overrides()))

    def test_critical_and_soft(self):
        wd = self._wd()
        self.assertEqual(wd.check({"motor": 0.1, "imu": 0.1, "lidar": 0.1, "sensor": 0.1, "camera": 0.1, "vision": 0.1}), ([], []))
        crit, soft = wd.check({"motor": 0.1, "imu": 1.5, "lidar": 0.1, "camera": 3.0, "vision": 0.1})
        self.assertEqual((crit, soft), (["imu"], ["camera"]))
        self.assertIn("IMU stream", wd.text())
        self.assertIn("1.5 s", wd.text())
        self.assertTrue(wd.status()["vision_stalled"])

    def test_features_that_are_off_are_not_watched(self):
        wd = self._wd(stage=1)                                      # no IMU, no LiDAR
        self.assertEqual(wd.check({"imu": 9.0, "lidar": 9.0, "sensor": 9.0}), ([], []))
        self.assertEqual(wd.check({"motor": 9.0})[0], ["motor"])

    def test_missing_names_are_ignored_and_disable_works(self):
        wd = self._wd()
        self.assertEqual(wd.check({}), ([], []))
        wd.enabled = False
        self.assertEqual(wd.check({"imu": 99.0}), ([], []))


def _loop(secs, start, beats=None, drop_image=None, overrides=None, stage=5, dt=0.05):
    """Like harness.run_mission but it keeps running after a FAULT (to see what the output does), with fake adapter heartbeats."""
    from autonomy.core import AutonomyCore
    from autonomy.sim.kinsim import SimIO
    ov = test_overrides(start)
    for k, v in (overrides or {}).items():
        ov.setdefault(k, {}).update(v)
    cfg = load_config(profile="webots", stage=stage, overrides=ov)
    io = SimIO(cfg, seed=0, start=start)
    core = AutonomyCore(cfg)
    core.start(0.0)
    log = []
    for i in range(int(secs / dt)):
        io.advance(dt)
        f = io.read_frame()
        if beats:
            f.aux["beats"] = beats(f.t)
        if drop_image and drop_image(f.t):
            f.image, f.image_new = None, False
        cmd = core.step(f)
        io.apply(cmd)
        log.append((f.t, cmd.v, cmd.w, core.mission.state, len(core.obs_all), core.status.get("watchdog", {}).get("vision_stalled"), core.safety.hold))
    return core, log


class WatchdogMission(IsolatedTest):
    def test_critical_stall_zeroes_and_faults_with_the_worker_name(self):
        core, log = _loop(14, front_of_cfg(1, 6.0), beats=lambda t: {"imu": 0.05 if t < 3 else 2.5, "lidar": 0.1, "motor": 0.01},
                          overrides={"mission": {"mode": "tour", "tour": [1]}})
        self.assertEqual(core.mission.state, "FAULT")
        self.assertIn("IMU stream", core.mission.reason)
        late = [x for x in log if x[0] > 4.5]
        self.assertTrue(late)
        self.assertTrue(all(abs(v) < 0.02 and abs(w) < 0.02 for _, v, w, *_ in late), "the output must be zero while a critical worker is silent")
        self.assertTrue(any("watchdog" in e for e in core.events))

    def test_recovery_lifts_the_hold_but_not_the_fault(self):
        core, log = _loop(12, front_of_cfg(1, 6.0), beats=lambda t: {"imu": 2.5 if 3 < t < 5 else 0.05},
                          overrides={"mission": {"mode": "tour", "tour": [1]}})
        self.assertEqual(core.mission.state, "FAULT")                                # stays faulted until Retry / Start
        self.assertTrue(any(x[6] for x in log if 3.5 < x[0] < 5))                    # held while silent
        self.assertEqual(log[-1][6], "")                                             # hold lifted when the worker answers again
        self.assertTrue(all(abs(v) < 0.02 for _, v, *_ in log[-40:]), "no automatic restart")

    def test_vision_stall_is_not_a_fault_but_hides_the_tags(self):
        core, log = _loop(9, front_of_cfg(1, 3.0), beats=lambda t: {"vision": 0.1 if t < 3 else 3.0, "camera": 0.1 if t < 3 else 3.0},
                          drop_image=lambda t: t >= 3, overrides={"mission": {"mode": "tour", "tour": [1]}}, stage=4)
        self.assertNotEqual(core.mission.state, "FAULT", core.mission.reason)
        late = [x for x in log if x[0] > 4]
        self.assertTrue(all(n == 0 for _, _, _, _, n, _, _ in late), "tags must read as missing while vision is stalled")
        self.assertTrue(all(x[5] for x in late))


class PivotStallAndTimeBudget(IsolatedTest):
    def test_stalled_pivot_uses_up_the_spin_budget_and_says_so(self):
        def setup(cfg, io, core):
            io.sim.hidden = {0, 1, 2}                                  # nothing to find: the search sweeps
            io.sim.stall_left = io.sim.stall_right = True            # the wheels spin, the rover does not rotate
        r = run_mission(stage=4, secs=14, start=front_of_cfg(1, 3.0, yaw_err=math.pi), setup=setup,
                        overrides={"mission": {"mode": "tour", "tour": [1]}, "search": {"pivot_stall_s": 2.0}})
        self.assertTrue(any("pivot stalled" in e for e in r["core"].events), r["core"].events[-10:])
        self.assertTrue(r["core"].nav.guard.exceeded)

    def test_search_time_budget_ends_in_not_found(self):
        def setup(cfg, io, core):
            io.sim.hidden = {0, 1, 2}
        start = dict(front_of_cfg(1, 3.0, yaw_err=math.pi), sigma_m=0.8)          # pose not trusted: the hidden tag really has to be searched for
        r = run_mission(stage=4, secs=80, start=start, setup=setup,
                        overrides={"mission": {"mode": "tour", "tour": [1]}, "search": {"max_time_s": 9, "max_recoveries": 0}},
                        stop_when=lambda core, io: core.mission.state == "FAULT")
        self.assertEqual(r["state"], "FAULT")
        self.assertIn("not found", r["reason"])
        self.assertLess(r["t"], 20.0)
        self.assertTrue(any("search budget" in e for e in r["core"].events))


if __name__ == "__main__":
    unittest.main()

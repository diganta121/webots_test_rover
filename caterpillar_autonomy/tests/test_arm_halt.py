"""A host-played arm motion (MechanismEsp32.halt_motion) is stopped by a mission fault, a rebuild and a failed tick, not by normal driving."""
import unittest

from tests import IsolatedTest
from tests.apprun import SimApp


class Mech:
    """Stands in for the arm adapter: like the real one, halt_motion does something only while a motion plays."""
    def __init__(self, sim):
        self.sim, self.playing, self.halted = sim, True, []

    def __getattr__(self, name):                      # the rest is the simulator's own mechanism
        return getattr(self.sim, name)

    def halt_motion(self, why):
        if self.playing:
            self.playing = False
            self.halted.append(why)


class ArmHaltTests(IsolatedTest):
    def setUp(self):
        super().setUp()
        self.s = SimApp(stage=1)                      # the loop thread is not started: the test ticks
        self.addCleanup(self.s.stop)
        self.app = self.s.app

    def tick(self, n=1):
        for _ in range(n):
            self.s.io.advance(self.s.dt)
            self.app.tick()

    def running(self):
        self.app.command("start")
        self.tick(3)
        self.assertTrue(self.app.core.mission.running, self.app.core.mission.reason)
        self.s.io.mech = m = Mech(self.s.io.mech)
        self.tick(3)
        self.assertEqual(m.halted, [], "no halt while the mission runs")
        return m

    def test_mission_fault(self):
        m = self.running()
        self.app.core.mission.fault("mechanism EXCAVATE: timeout", self.app.core.t_prev)
        self.tick()
        self.assertEqual(m.halted, ["mechanism EXCAVATE: timeout"])

    def test_rebuild_during_a_run(self):
        m = self.running()
        self.app.rebuild()
        self.assertEqual(len(m.halted), 1)

    def test_failed_tick(self):
        m = self.running()
        self.app._tick_fail(RuntimeError("boom"))
        self.assertEqual(m.halted, ["control tick failed"])

    def test_io_without_an_arm(self):
        for mech in (None, object()):                 # replay / ROS link, and the simulators' mechanism
            self.s.io.mech = mech
            self.app.halt_arm("test")
        del self.s.io.mech
        self.app.halt_arm("test")


if __name__ == "__main__":
    unittest.main()

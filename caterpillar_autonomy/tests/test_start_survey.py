"""The test bot's start after the floor tests of 2026-12-28: off the wall, a full survey turn, turn drive matched to the measured rate. Simulator only.
python -m unittest tests.test_start_survey"""
import math
import unittest

from tests import IsolatedTest
from autonomy.config import load_config
from autonomy.core import AutonomyCore
from autonomy.sim.kinsim import SimIO
from autonomy.turntune import TurnTune
from tests.test_testbot_course import config, run


class TurnTuneTests(unittest.TestCase):
    def tune(self):
        h = dict(config()["hardware"])
        h["turn_tune"] = dict(h["turn_tune"])
        return TurnTune({"hardware": h}), h

    def drive(self, t, h, rate, secs=1.0, w=0.48):
        for _ in range(round(secs / 0.05) + 1):
            out = t.update(0.05, w, rate * 0.05 * (1 if w > 0 else -1), 190, h)
        return out

    def test_too_slow_lengthens_the_pulses_then_raises_the_pwm(self):
        t, h = self.tune()
        self.assertEqual(self.drive(t, h, 0.05)[0], 190)
        self.assertGreater(t.duty, 0.4)
        pwm, duty = self.drive(t, h, 0.05, 12.0)
        self.assertEqual(duty, 1.0)
        self.assertGreater(pwm, 190)
        self.assertLessEqual(pwm, h["pwm_max"])

    def test_too_fast_shortens_them(self):
        t, h = self.tune()
        _, duty = self.drive(t, h, 1.5, 3.0, w=-0.48)
        self.assertLess(duty, 0.4)
        self.assertGreaterEqual(duty, 0.25)

    def test_nothing_without_a_pivot_a_heading_or_when_off(self):
        t, h = self.tune()
        self.assertIsNone(t.update(0.05, 0.0, 0.0, 190, h))
        self.assertIsNone(t.update(0.05, 0.48, None, 190, h))
        h["turn_tune"].clear()
        t.c = h["turn_tune"]
        self.assertIsNone(t.update(0.05, 0.48, 0.0, 190, h))


class StartSurveyTests(IsolatedTest):
    def start(self, x, y, yaw_deg):
        c = config()
        io = SimIO(c, start=dict(x=x, y=y, yaw=math.radians(yaw_deg)))
        core = AutonomyCore(c)
        core.mission.start(0.0)
        states = []

        def done():
            states.append(core.mission.state)
            return core.mission.state == "FAULT" or (core.pose_found and core.mission.state == "GOTO")
        run(core, io, 240, done)
        return core, io

    def check(self, core, io):
        notes = "\n".join(core.mission.recovery.history)
        self.assertTrue(core.pose_found, f"{core.mission.state}\n{notes}")
        self.assertNotEqual(core.mission.state, "FAULT", notes)
        self.assertLess(math.hypot(core.ekf.x[0] - io.sim.x, core.ekf.x[1] - io.sim.y), 0.2, notes)

    def test_from_the_middle_of_the_start_zone(self):
        self.check(*self.start(0.6, 0.6, 0.0))

    def test_from_against_a_wall(self):
        self.check(*self.start(0.6, 2.86, 90.0))


if __name__ == "__main__":
    unittest.main()

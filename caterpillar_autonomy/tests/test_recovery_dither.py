"""Dither detector and its ladder (autonomy/recovery.py). Pure: fake mission and core, no simulator.
python -m unittest tests.test_recovery_dither -v"""
import math
import os
import sys
import unittest
from types import SimpleNamespace

import yaml

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
from autonomy.recovery import Recovery  # noqa: E402

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))


def _defaults():
    with open(os.path.join(ROOT, "config", "robot.yaml"), encoding="utf-8") as fh:
        auto = dict(yaml.safe_load(fh)["autonomy"])
    auto["mode"] = "competition"
    return {"autonomy": auto}


class FakeMission:
    GOTO, RECOVER = "GOTO", "RECOVER"

    def __init__(self, kind="goto"):
        self.running, self.state = True, self.GOTO
        self.plan, self.idx = [{"kind": kind}], 0
        self.nav = None
        self.entered, self.skipped = [], []

    def enter_recover(self, t, why):
        self.state = self.RECOVER
        self.entered.append((t, why))

    def skip_target(self, t, why):
        self.skipped.append(why)


class FakeCore:
    def __init__(self):
        self.ekf = SimpleNamespace(x=[0.0, 0.0, 0.0])


def _rig(kind="goto"):
    ms = FakeMission(kind)
    core = FakeCore()
    rec = Recovery(_defaults(), ms)
    rec.core = core
    return rec, ms, core


def _feed(rec, ms, core, secs, v_of, x_of, y_of=lambda t: 0.0, dt=0.1, t0=0.0, restore=True):
    """Feed one sample per control cycle. With restore, a trigger's maneuver is treated as finished at once (the mission back in GOTO,
    the recovery cancelled), so the detector keeps watching. restore=False leaves the mission wherever the test put it."""
    t = t0
    n = int(round(secs / dt))
    for _ in range(n):
        core.ekf.x = [x_of(t), y_of(t), 0.0]
        if restore and ms.state != ms.GOTO and ms.running:
            ms.state = ms.GOTO                          # the test stands in for the recovery finishing
            rec.cancel()
        rec.dither_sample(t, v_of(t))
        t += dt
    return t


def _dither_v(t):
    """Forward 0.5 s, back 0.5 s: a sign flip every 0.5 s."""
    return 0.2 if int(round(t / 0.5)) % 2 == 0 else -0.2


class DetectorTests(unittest.TestCase):
    def test_dithering_on_one_spot_triggers(self):
        rec, ms, core = _rig()
        _feed(rec, ms, core, 10.0, _dither_v, x_of=lambda t: 1.0)
        self.assertEqual(rec.by_kind.get("dither"), 1, rec.history)
        self.assertEqual(len(ms.entered), 1)
        self.assertIn("dither", ms.entered[0][1])

    def test_steady_forward_driving_does_not_trigger(self):
        rec, ms, core = _rig()
        _feed(rec, ms, core, 60.0, lambda t: 0.3, x_of=lambda t: 0.3 * t)
        self.assertEqual(rec.by_kind.get("dither", 0), 0)
        self.assertEqual(ms.entered, [])

    def test_flips_with_large_net_displacement_do_not_trigger(self):
        # flips every 0.5 s, but the rover drifts 0.2 m/s forward: net over the window stays above dither_radius_m
        rec, ms, core = _rig()
        _feed(rec, ms, core, 20.0, _dither_v, x_of=lambda t: 0.2 * t)
        self.assertEqual(rec.by_kind.get("dither", 0), 0)

    def test_small_flips_during_excavate_step_do_not_trigger(self):
        rec, ms, core = _rig(kind="excavate")
        ms.state = ms.GOTO                              # even with GOTO set, an excavate step is a task, not dithering
        _feed(rec, ms, core, 10.0, _dither_v, x_of=lambda t: 1.0)
        self.assertEqual(rec.by_kind.get("dither", 0), 0)

    def test_small_flips_outside_goto_do_not_trigger(self):
        rec, ms, core = _rig()
        ms.state = "RECOVER"
        _feed(rec, ms, core, 10.0, _dither_v, x_of=lambda t: 1.0, restore=False)
        self.assertEqual(rec.by_kind.get("dither", 0), 0)

    def test_creep_below_min_speed_is_not_counted_as_flips(self):
        rec, ms, core = _rig()
        _feed(rec, ms, core, 10.0, lambda t: 0.01 if int(round(t / 0.5)) % 2 == 0 else -0.01, x_of=lambda t: 1.0)
        self.assertEqual(rec.by_kind.get("dither", 0), 0)

    def test_cooldown_stops_a_second_trigger_until_it_passes(self):
        rec, ms, core = _rig()
        t = _feed(rec, ms, core, 5.0, _dither_v, x_of=lambda t: 1.0)
        self.assertEqual(rec.by_kind.get("dither"), 1)
        t = _feed(rec, ms, core, 5.0, _dither_v, x_of=lambda t: 1.0, t0=t)       # inside dither_cooldown_s (10 s)
        self.assertEqual(rec.by_kind.get("dither"), 1)
        _feed(rec, ms, core, 12.0, _dither_v, x_of=lambda t: 1.0, t0=t)          # cooldown over, flips still in the window
        self.assertEqual(rec.by_kind.get("dither"), 2)


class LadderTests(unittest.TestCase):
    def _run(self, gen, rec, max_steps=2000):
        """Drive a recovery generator with a fake clock; returns (commands, return value)."""
        rec.t = 0.0
        rec.c = SimpleNamespace(ds=0.0, dth=0.0, measured=False, obs=[], dt=0.05)
        cmds = []
        for _ in range(max_steps):
            try:
                cmd = next(gen)
            except StopIteration as e:
                return cmds, e.value
            cmds.append(cmd)
            rec.t += 0.05
            rec.c.ds = cmd[0] * 0.05                    # forward motion advances the odometry
        raise AssertionError("generator did not finish")

    def _patch(self, rec):
        turns, looks = [], []

        def fake_turns(total, arcs=False):
            turns.append(total)
            return True
            yield  # noqa: unreachable, makes this a generator

        def fake_look():
            looks.append(True)
            return True
            yield  # noqa: unreachable

        rec._turn_chunks = fake_turns
        rec._m_look_around = fake_look
        return turns, looks

    def test_rung_1_turns_plus_and_drives_clear(self):
        rec, _, _ = _rig()
        turns, looks = self._patch(rec)
        cmds, res = self._run(rec._plan("dither", 1, "test"), rec)
        self.assertEqual(res, "resume")
        self.assertAlmostEqual(turns[0], math.radians(120.0))
        self.assertEqual(looks, [])
        forward = [c for c in cmds if c[0] > 0]
        self.assertTrue(forward, "no clear drive")
        self.assertTrue(all(abs(c[0] - 0.1) < 1e-9 for c in forward))

    def test_rung_2_turns_minus(self):
        rec, _, _ = _rig()
        turns, _ = self._patch(rec)
        _, res = self._run(rec._plan("dither", 2, "test"), rec)
        self.assertEqual(res, "resume")
        self.assertAlmostEqual(turns[0], -math.radians(120.0))

    def test_rung_3_looks_around_and_rung_4_gives_up(self):
        rec, _, _ = _rig()
        turns, looks = self._patch(rec)
        _, res = self._run(rec._plan("dither", 3, "test"), rec)
        self.assertEqual(res, "resume")
        self.assertEqual(turns, [])
        self.assertEqual(looks, [True])
        self.assertIsNone(rec._plan("dither", 4, "test"))

    def test_repeated_triggers_escalate_then_skip_the_target(self):
        rec, ms, core = _rig()
        self._patch(rec)
        for _ in range(4):
            ms.state = ms.GOTO
            ok = rec.engage("dither", "dithering", 1.0)
            self.assertTrue(ok)
            rec.cancel()
        self.assertEqual(rec.counts["dither"], 4)
        self.assertEqual(len(ms.skipped), 1, "the fourth trigger should skip the target")
        self.assertEqual(len(ms.entered), 3, "the first three rungs run as recovery maneuvers")


if __name__ == "__main__":
    unittest.main()

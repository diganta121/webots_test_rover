"""Navigation robustness phase 2 (docs/NAV_ROBUSTNESS_PLAN.md): rescan explores toward the markers between laps, pivot see-saw counts as
dither, tilt keep-outs expire by age. Pure: fake mission and core, no simulator. python -m unittest tests.test_recovery_phase2 -v"""
import math
import os
import sys
import unittest
from types import SimpleNamespace

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
from autonomy.recovery import Recovery  # noqa: E402
from autonomy.yolo import ObstacleMap  # noqa: E402
from tests.test_recovery_dither import FakeMission, _defaults  # noqa: E402

MARKER = {1: {"x": 3.0, "y": 0.0, "normal_yaw": math.pi}}      # faces -x: stand-off 1 m out = (2, 0)


def _rig(yaw=0.0, markers=MARKER):
    cfg = _defaults()
    cfg["markers"] = markers
    cfg["mission"] = {"offsets": {}}
    cfg["yolo"] = {"merge_gate_m": 0.3}
    ms = FakeMission()
    rec = Recovery(cfg, ms)
    rec.core = SimpleNamespace(ekf=SimpleNamespace(x=[0.0, 0.0, yaw]), safety=SimpleNamespace(info={}), grid=None,
                               obstacles=ObstacleMap(cfg))
    return rec, ms


def _run(gen, rec, max_steps=5000, moved=lambda cmd: cmd[0]):
    """Step a recovery generator at 20 Hz. moved(cmd) = the speed the rover really made (0 = the safety supervisor held it)."""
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
        rec.c.ds = moved(cmd) * 0.05
    raise AssertionError("generator did not finish")


def _fake_laps(rec, results):
    """_rescan_lap stand-in: returns the given results in order; 'tag' also puts a tag in view."""
    seq = list(results)

    def lap():
        yield (0.0, 0.0, None, False, "fake lap")
        r = seq.pop(0)
        if r == "tag":
            rec.c.obs = [SimpleNamespace(id=1)]
        return r
    rec._rescan_lap = lap


def _fake_turns(rec):
    turns = []

    def turn(total, arcs=False):
        turns.append(total)
        return True
        yield  # noqa: unreachable, makes this a generator
    rec._turn_chunks = turn
    return turns


class RescanExploreTests(unittest.TestCase):
    def test_tag_in_the_first_lap_resumes_without_driving(self):
        rec, _ = _rig()
        _fake_laps(rec, ["tag"])
        turns = _fake_turns(rec)
        cmds, res = _run(rec._m_rescan(), rec)
        self.assertEqual(res, "resume")
        self.assertEqual(turns, [])
        self.assertFalse([c for c in cmds if c[0] != 0.0])

    def test_no_tag_turns_toward_the_markers_and_drives_forward_never_back(self):
        rec, _ = _rig(yaw=math.pi / 2)                          # facing +y; the stand-off (2, 0) is to the right
        _fake_laps(rec, ["none", "tag"])
        turns = _fake_turns(rec)
        cmds, res = _run(rec._m_rescan(), rec)
        self.assertEqual(res, "resume")
        self.assertEqual(len(turns), 1)
        self.assertAlmostEqual(turns[0], -math.pi / 2, places=6)
        fwd = sum(c[0] * 0.05 for c in cmds if c[0] > 0)
        self.assertAlmostEqual(fwd, rec.cfg["autonomy"]["rescan_explore_m"], delta=0.06)
        self.assertFalse([c for c in cmds if c[0] < 0], "the rescan must never reverse")

    def test_gives_up_the_rescan_after_the_configured_laps_but_resumes(self):
        rec, _ = _rig()
        n = rec.cfg["autonomy"]["rescan_rounds"]
        _fake_laps(rec, ["none"] * n)
        _fake_turns(rec)
        cmds, res = _run(rec._m_rescan(), rec)
        self.assertEqual(res, "resume")                         # never a fault from a rescan
        self.assertTrue(any("no marker after" in h for h in rec.history))

    def test_explore_stops_at_an_obstacle_ahead(self):
        rec, _ = _rig()
        rec.core.safety.info["limit"] = "obstacle ahead"
        _fake_laps(rec, ["none", "none"])
        _fake_turns(rec)
        rec.cfg["autonomy"]["rescan_rounds"] = 2
        cmds, res = _run(rec._m_rescan(), rec)
        self.assertEqual(res, "resume")
        self.assertLessEqual(len([c for c in cmds if c[0] > 0]), 1)

    def test_no_markers_explores_straight_ahead(self):
        rec, _ = _rig(markers={})
        self.assertIsNone(rec._marker_bearing())
        _fake_laps(rec, ["none", "tag"])
        turns = _fake_turns(rec)
        _, res = _run(rec._m_rescan(), rec)
        self.assertEqual((res, turns), ("resume", []))


class PivotDitherTests(unittest.TestCase):
    def _feed(self, rec, ms, secs, w_of, v=0.0, dt=0.1):
        t = 0.0
        for _ in range(int(round(secs / dt))):
            if ms.state != ms.GOTO:
                ms.state = ms.GOTO
                rec.cancel()
            rec.dither_sample(t, v, w_of(t))
            t += dt

    def test_pivot_see_saw_on_one_spot_triggers(self):
        rec, ms = _rig()
        self._feed(rec, ms, 10.0, lambda t: 0.4 if int(round(t / 0.5)) % 2 == 0 else -0.4)
        self.assertEqual(rec.by_kind.get("dither"), 1, rec.history)

    def test_steady_pivot_does_not_trigger(self):
        rec, ms = _rig()
        self._feed(rec, ms, 20.0, lambda t: 0.4)
        self.assertEqual(rec.by_kind.get("dither", 0), 0)

    def test_steering_while_driving_is_not_a_pivot_flip(self):
        rec, ms = _rig()
        self._feed(rec, ms, 10.0, lambda t: 0.4 if int(round(t / 0.5)) % 2 == 0 else -0.4, v=0.2)
        self.assertEqual(rec.by_kind.get("dither", 0), 0)

    def test_tiny_turn_rate_noise_is_ignored(self):
        rec, ms = _rig()
        self._feed(rec, ms, 10.0, lambda t: 0.05 if int(round(t / 0.5)) % 2 == 0 else -0.05)
        self.assertEqual(rec.by_kind.get("dither", 0), 0)


class ReverseLimitTests(unittest.TestCase):
    """Profiling 2026-12-16 (easy, RX4): a back-off whose reverse the safety supervisor held at 'reverse limit' (the 0.5 m run already
    used) waited out its whole time-out: 22-34 s stalls, 90 s in one run. It must give up at once and go forward instead."""

    def _rig(self):
        rec, _ = _rig()
        rec.cfg["mission"]["excavate"] = {}
        rec._rear_known_free = lambda dist: True                # our own trail says the floor behind is free
        return rec

    def test_back_off_held_by_the_reverse_limit_gives_up_at_once_and_drives_forward(self):
        rec = self._rig()
        rec.core.safety.info["limit"] = "reverse limit"
        cmds, _ = _run(rec._back(0.5), rec, moved=lambda c: 0.0 if c[0] < 0 else c[0])
        held = len([c for c in cmds if c[0] < 0]) * 0.05
        self.assertLessEqual(held, rec.cfg["autonomy"]["reverse_veto_s"] + 0.15, "it waited for a reverse the safety will not allow")
        self.assertGreater(sum(c[0] * 0.05 for c in cmds if c[0] > 0), 0.4)
        self.assertTrue(any("reverse limit" in h for h in rec.history), rec.history)

    def test_back_off_without_a_veto_still_reverses_the_whole_way(self):
        rec = self._rig()
        cmds, ok = _run(rec._back(0.5), rec)
        self.assertTrue(ok)
        self.assertAlmostEqual(-sum(c[0] * 0.05 for c in cmds), 0.5, delta=0.06)
        self.assertFalse([c for c in cmds if c[0] > 0])


class TiltKeepoutTtlTests(unittest.TestCase):
    def test_keepout_is_stamped_with_the_engage_time_and_expires_after_the_ttl(self):
        rec, ms = _rig()
        ttl = rec.cfg["autonomy"]["tilt_keepout_ttl_s"]
        self.assertGreater(ttl, 0)
        rec.t = 0.0                                             # a stale clock from an older maneuver must not age the new disc
        self.assertTrue(rec.engage("tilt", "35 deg", 500.0))
        items = [it for it in rec.core.obstacles.items if it["src"] == "tilt"]
        self.assertEqual(len(items), 1)
        self.assertEqual(items[0]["tilt_t"], 500.0)
        rec.expire_keepouts(500.0 + ttl - 1.0)
        self.assertEqual(len(rec.core.obstacles.items), 1)
        rec.expire_keepouts(500.0 + ttl + 1.0)
        self.assertEqual(rec.core.obstacles.items, [])

    def test_ttl_zero_keeps_it_forever_and_other_obstacles_are_never_touched(self):
        rec, _ = _rig()
        rec.core.obstacles.items.append(dict(kind="rock", x=1.0, y=1.0, r=0.2, hits=3, miss=0, last_t=0.0, src="yolo"))
        rec.core.obstacles.items.append(dict(kind="crater", x=2.0, y=1.0, r=0.4, hits=1000, miss=0, last_t=0.0, src="tilt", tilt_t=0.0))
        rec.expire_keepouts(1e6)
        self.assertEqual([it["src"] for it in rec.core.obstacles.items], ["yolo"])
        rec.core.obstacles.items.append(dict(kind="crater", x=2.0, y=1.0, r=0.4, hits=1000, miss=0, last_t=0.0, src="tilt", tilt_t=0.0))
        rec.cfg["autonomy"]["tilt_keepout_ttl_s"] = 0
        rec.expire_keepouts(1e6)
        self.assertEqual(len(rec.core.obstacles.items), 2)


if __name__ == "__main__":
    unittest.main()

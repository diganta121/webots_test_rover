"""Zone mission time bank and lanes (docs/PLAN_STRATEGY.md S1 / S2): a blocked leg gives up the LANE, never the target; an empty dump only when the
time left is needed for the remaining dumps; `bank: false` is the old per-cycle behaviour; a jam never skips the target.
python -m unittest tests.test_zone_bank -v"""
import copy
import math
import os
import sys
import types
import unittest

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
import tests  # noqa: F401,E402
from tests import IsolatedTest
from autonomy.config import load_config
from autonomy.core import AutonomyCore
from tests.harness import test_overrides

ZONES = dict(enabled=True, excavation=dict(x_m=6.0, y_m=1.0, tol_m=0.5), dump=dict(x_m=1.0, y_m=2.0, tol_m=0.3), dig=dict(method="advance", scoops=1, seed=1))
START = dict(x=1.0, y=1.0, yaw=0.0)
CTX = types.SimpleNamespace(dt=0.05, grid=None, blocked=False)


def make(bank=True, lanes=True, limits=None):
    """(core, mission, zone run) of a 4-cycle zone mission at the start of its first dig leg, competition mode, pose known."""
    ov = test_overrides(START)
    z = copy.deepcopy(ZONES)
    z["limits"] = dict(bank=bank, **(limits or {}))
    z["lanes"] = dict(enabled=lanes)
    ov["mission"] = {"mode": "cycle", "cycles_total": 4, "zones": z}
    ov["autonomy"] = {"mode": "competition"}
    core = AutonomyCore(load_config(profile="webots", stage=6, overrides=ov))
    core.start(0.0)
    core.pose_found = True
    zr = core.mission.zone
    zr.looked = True
    return core, core.mission, zr


def put(core, x, y, yaw=0.0):
    core.ekf.x[:3] = [x, y, yaw]
    core.ekf.initialised = True


def wp_xy(m, name):
    w = m.cfg["waypoints"][name]
    return w["x"], w["y"]


class BankTests(IsolatedTest):
    def test_reserve_counts_every_dump_still_ahead(self):
        core, m, zr = make()
        self.assertEqual(zr.reserve_s(), 4 * (90.0 + 15.0))
        m.idx = 8                                                   # cycle 3 (index 2) starts: two dumps are ahead of this step... plus none behind
        self.assertEqual(zr.reserve_s(), 2 * 105.0)
        self.assertAlmostEqual(zr.time_left(100.0), 1700.0)

    def test_blocked_far_from_the_point_changes_the_lane_not_the_point(self):
        core, m, zr = make()
        put(core, 2.0, 1.0)
        before = wp_xy(m, "z_dig_0")
        self.assertTrue(zr.on_skip(10.0, "no_path failed 2 times (no path)"))
        self.assertEqual(wp_xy(m, "z_dig_0"), before)
        self.assertFalse(zr.shifted)
        self.assertTrue(m.plan[m.idx].get("via"))
        self.assertEqual(m.plan[m.idx]["phase"], "dig")
        self.assertEqual(m.plan[m.idx + 1]["target"], "w:z_dig_0")
        self.assertEqual(zr.summary[-1]["cycle"], 1)
        self.assertEqual(len(zr.summary), 1)                        # a via step is part of its leg: no new cycle

    def test_blocked_near_the_point_tries_its_sides_before_anything_else(self):
        core, m, zr = make(limits=dict(retry_sides_deg=[0.0, 90.0, -90.0]))
        put(core, 6.2, 1.5)
        seen = [wp_xy(m, "z_dig_0")]
        for i in range(3):
            self.assertTrue(zr.on_skip(10.0 + i, "ladder used up"))
            self.assertFalse(m.plan[m.idx].get("via"))
            seen.append(wp_xy(m, "z_dig_0"))
        self.assertTrue(all(math.dist(a, b) > 0.1 for k, a in enumerate(seen) for b in seen[:k]), seen)
        self.assertTrue(all(math.dist(seen[0], b) < 0.26 for b in seen))

    def test_blocked_near_the_point_shifts_it_once(self):
        core, m, zr = make(limits=dict(retry_sides_deg=[0.0]))
        put(core, 6.2, 1.5)                                          # 1 m from the dig point (7, 2): near
        before = wp_xy(m, "z_dig_0")
        self.assertTrue(zr.on_skip(10.0, "no_path failed 2 times (no path)"))
        self.assertTrue(zr.shifted)
        self.assertGreater(math.dist(before, wp_xy(m, "z_dig_0")), 0.2)
        self.assertFalse(m.plan[m.idx].get("via"))
        self.assertEqual(m.plan[m.idx]["target"], "w:z_dig_0")
        zr.on_skip(20.0, "no_path failed 2 times (no path)")        # shifted already: now the lane changes, the target stays
        self.assertTrue(m.plan[m.idx].get("via"))

    def test_no_empty_dump_while_the_bank_has_time(self):
        core, m, zr = make()
        put(core, 2.0, 1.0)
        for i in range(8):                                           # eight failures far away: lanes go round, the leg is never ended
            zr.on_skip(10.0 + i, "no_path failed 2 times (no path)")
            self.assertEqual(m.plan[m.idx]["phase"], "dig")
            self.assertEqual(m.plan[m.idx]["cycle"], 0)
        self.assertEqual(zr.summary[-1]["why"], "")

    def test_stall_far_away_changes_the_lane_instead_of_dumping(self):
        core, m, zr = make()
        put(core, 2.0, 1.0)
        zr.near_best, zr.stall_s = 5.0, 1000.0
        zr.tick(CTX, 30.0)
        self.assertTrue(m.plan[m.idx].get("via"))
        self.assertEqual(m.plan[m.idx]["phase"], "dig")
        self.assertEqual(zr.stall_s, 0.0)

    def test_empty_dump_when_the_time_is_needed(self):
        core, m, zr = make()
        put(core, 2.0, 1.0)
        t = 1800.0 - 419.0                                           # 419 s left, 4 dumps need 420 s
        zr.tick(CTX, t)
        self.assertEqual(m.plan[m.idx]["phase"], "dump")
        self.assertIn("time bank", zr.summary[-1]["why"])
        self.assertFalse(zr.summary[-1]["dug"])

    def test_empty_dump_not_yet_with_one_second_more(self):
        core, m, zr = make()
        put(core, 2.0, 1.0)
        zr.tick(CTX, 1800.0 - 421.0)
        self.assertEqual(m.plan[m.idx]["phase"], "dig")

    def test_lanes_start_again_and_never_give_up(self):
        core, m, zr = make()
        put(core, 2.0, 1.0)
        seen = []
        for i in range(7):
            zr.on_skip(10.0 + i, "no_path failed 2 times (no path)")
            seen.append(zr.lane)
        self.assertEqual(seen[:3], [1, 2, 0])
        self.assertEqual(seen[3:6], [1, 2, 0])
        self.assertEqual(len([s for s in m.plan if s.get("via")]), 1)   # a failed via is replaced, not stacked
        self.assertEqual(m.plan[m.idx + (1 if m.plan[m.idx].get("via") else 0)]["target"], "w:z_dig_0")

    def test_failed_lane_point_is_dropped_and_the_next_lane_tried(self):
        core, m, zr = make()
        put(core, 2.0, 1.0)
        zr.on_skip(10.0, "no_path")
        first = m.plan[m.idx]["target"]
        self.assertTrue(zr.on_skip(20.0, "no_path failed 2 times (no path)"))   # the via step itself failed
        self.assertNotEqual(m.plan[m.idx]["target"], first)
        self.assertEqual(sum(1 for s in m.plan if s.get("via")), 1)

    def test_lane_points_stay_inside_the_arena(self):
        core, m, zr = make()
        put(core, 2.0, 1.0)
        zr.m.cfg["mission"]["zones"]["lanes"]["offsets_m"] = [0.0, -1.2, 1.2, 4.0, -9.0]
        rect, wall = core.edge.rect(), zr.lanes["wall_m"]
        for i in range(5):
            p = zr.lane_point(i)
            if p is not None:
                self.assertTrue(rect[0] + wall - 1e-9 <= p[0] <= rect[1] - wall + 1e-9 and rect[2] + wall - 1e-9 <= p[1] <= rect[3] - wall + 1e-9, (i, p))
        self.assertIsNotNone(zr.lane_point(1))
        self.assertIsNone(zr.lane_point(4))                          # clipped onto the wall margin: the same as no lane

    def test_via_step_is_part_of_its_leg(self):
        core, m, zr = make()
        put(core, 2.0, 1.0)
        zr.on_skip(10.0, "no_path")
        cyc, cs = zr.cyc, zr.cyc_s
        zr.near_best = 3.0
        zr.tick(CTX, 12.0)
        self.assertEqual((zr.cyc, len(zr.summary)), (cyc, 1))
        self.assertEqual(zr.near_best, 3.0)                          # no progress bookkeeping against the lane point
        self.assertGreater(zr.cyc_s, cs)

    def test_dump_leg_far_failure_changes_the_lane(self):
        core, m, zr = make()
        m.idx = 2                                                    # cycle 1, way to the dump
        m._enter_step(0.0, "test")
        put(core, 6.0, 1.0)
        zr.on_skip(10.0, "no_path failed 2 times (no path)")
        self.assertTrue(m.plan[m.idx].get("via"))
        self.assertEqual(m.plan[m.idx]["phase"], "dump")
        self.assertEqual(zr.summary[-1]["dumped"], False)

    def test_dump_leg_near_failure_retries_then_changes_lane_never_ends_the_cycle(self):
        core, m, zr = make(limits=dict(dump_tries=2))
        m.idx = 2
        m._enter_step(0.0, "test")
        put(core, 1.5, 2.0)                                          # near the dump point
        zr.on_skip(10.0, "no_path")
        self.assertFalse(m.plan[m.idx].get("via"))
        zr.on_skip(20.0, "no_path")
        self.assertTrue(m.plan[m.idx].get("via"))
        self.assertEqual(m.plan[m.idx]["cycle"], 0)

    def test_without_lanes_a_blocked_dig_leg_is_driven_again_never_dumped_empty(self):
        core, m, zr = make(lanes=False)
        put(core, 2.0, 1.0)
        n = len(m.plan)
        for i in range(6):
            if i % 2:
                self.assertTrue(zr.on_skip(10.0 + i, "no_path failed 2 times (no path)"))
            else:
                zr.near_best, zr.stall_s = 5.0, 1000.0               # "not getting closer": floor2 dumped empty here three times
                zr.tick(CTX, 10.0 + i)
            self.assertEqual((m.plan[m.idx]["target"], m.plan[m.idx]["phase"], len(m.plan)), ("w:z_dig_0", "dig", n))
            self.assertEqual(zr.stall_s, 0.0)
        self.assertFalse(any(s.get("via") for s in m.plan))
        zr.tick(CTX, 1800.0 - 419.0)                                 # only now: the time is needed for the four dumps
        self.assertEqual(m.plan[m.idx]["phase"], "dump")

    def test_the_shipped_settings_are_bank_on_and_lanes_off_everywhere(self):
        for profile, bank in (("webots", True), ("hardware", True)):          # hardware: on since 2026-12-25 (owner), UNVERIFIED there
            z = load_config(profile=profile, stage=6, overrides=test_overrides(START))["mission"]["zones"]
            self.assertEqual((z["limits"]["bank"], z["lanes"]["enabled"]), (bank, False), profile)

    def test_bank_off_is_the_old_behaviour(self):
        core, m, zr = make(bank=False)
        put(core, 2.0, 1.0)
        zr.on_skip(10.0, "no_path")                                  # the first block: one try nearer the start
        self.assertTrue(zr.shifted)
        self.assertFalse(any(s.get("via") for s in m.plan))
        zr.on_skip(20.0, "no_path")                                  # the second: dump without digging
        self.assertEqual(m.plan[m.idx]["phase"], "dump")
        core, m, zr = make(bank=False)
        put(core, 2.0, 1.0)
        zr.near_best, zr.stall_s = 5.0, 1000.0
        zr.tick(CTX, 30.0)
        self.assertEqual(m.plan[m.idx]["phase"], "dump")
        core, m, zr = make(bank=False)
        put(core, 2.0, 1.0)
        zr.tick(CTX, 1800.0 - 100.0)                                 # no bank: the cycle clock decides, not the run clock
        self.assertEqual(m.plan[m.idx]["phase"], "dig")

    def test_no_more_tries_includes_the_dump_leg_only_with_lanes(self):
        core, m, zr = make()
        m.idx = 2
        self.assertTrue(zr.no_more_tries("no_path", 2))
        self.assertFalse(zr.no_more_tries("no_path", 1))
        self.assertFalse(zr.no_more_tries("jam", 5))
        core, m, zr = make(lanes=False)
        m.idx = 2
        self.assertFalse(zr.no_more_tries("no_path", 2))


class JamTests(IsolatedTest):
    def test_fault_passes_the_jam_kind_to_the_recovery(self):
        core, m, zr = make()
        seen = []
        m.recovery.engage = lambda kind, why, t: seen.append(kind) or True
        m.fault("wheels jammed", 5.0, kind="jam")
        self.assertEqual(seen, ["jam"])
        self.assertTrue(m.running)

    def test_a_jam_never_skips_the_target(self):
        core, m, zr = make()
        put(core, 2.0, 1.0)
        idx, plan_len = m.idx, len(m.plan)
        m.skip_target(10.0, "jam failed 3 times (wheels jammed)")
        self.assertEqual((m.idx, len(m.plan), m.deferred), (idx, plan_len, []))
        self.assertEqual(m.state, "GOTO")
        self.assertFalse(zr.shifted)


if __name__ == "__main__":
    unittest.main()

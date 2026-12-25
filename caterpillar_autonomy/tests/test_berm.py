"""The dump as a pose at the berm, the 10-minute clock and the scorer of both (mission.zones.berm / clock, mission.profiles, tools/berm_score.py).
python -m unittest tests.test_berm -v"""
import json
import math
import os
import sys
import types
import unittest

sys.path.insert(0, os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), "tools"))
import tests  # noqa: F401,E402
import berm_score as B  # noqa: E402
from autonomy import zone_run as Z  # noqa: E402
from autonomy.config import load_config  # noqa: E402
from autonomy.mission import DONE, DUMP, FAULT, GOTO, SETTLE, Mission  # noqa: E402
from autonomy.types import MechStatus  # noqa: E402
from tests import IsolatedTest  # noqa: E402
from tests.harness import test_overrides  # noqa: E402

DOWN = -math.pi / 2                                        # facing the berm from the start zone
CTX = types.SimpleNamespace(dt=0.1, ds=0.0, blocked=False, grid=None)


def cfg_of(use="cac10", start=(0.8, 4.2), world=None, **mission):
    ov = test_overrides(dict(x=start[0], y=start[1], yaw=0.0))
    ov["autonomy"] = {"mode": "competition"}
    ov["world"] = dict(arena_file="config/arena_2026_zones.yaml", **(world or {}))
    ov["mission"] = dict(mode="cycle", zones=dict(enabled=True, dig=dict(seed=3)), profiles=dict(use=use), **mission)
    return load_config(profile="webots", stage=6, overrides=ov)


class Nav:                                                 # arrives as soon as the test says so
    mode, target, kind, point, point_tol, pwm_override, fault_reason, arrived_by, scan_override = GOTO, None, "point", None, None, None, "", "test", False

    def begin(self, target, off, point=None, point_tol=None, **k):
        self.target, self.point, self.point_tol, self.mode = target, point, point_tol, "MAP"

    def step(self, c):
        return 0.0, 0.0

    def __getattr__(self, k):
        return None


class Rover:
    """A Mission whose drives take `leg` seconds and end exactly at the waypoint (or where `miss` puts it)."""

    def __init__(self, cfg, leg=50.0, std=0.03, miss=None):
        self.cfg, self.leg, self.std, self.miss, self.t, self.rows, self.log = cfg, leg, std, miss, 0.0, [], []
        self.m = m = Mission(cfg, Nav())
        m.log = lambda msg, *a, **k: self.log.append(msg)
        self.pose = (0.8, 4.2, 0.0)
        m.zone._pose = lambda: self.pose
        m.zone.pose_std = lambda: self.std
        self.st, self.leg_t = MechStatus("idle"), None
        m.start(0.0)

    def tick(self, dt=0.1):
        m = self.m
        self.t += dt
        if m.state == GOTO:
            key = (m.nav.target, m.idx, len(m.plan))
            if self.leg_t is None or self.leg_t[0] != key:
                w = self.cfg["waypoints"][m.nav.target[2:]]
                self.leg_t = (key, self.t + self.leg * math.hypot(w["x"] - self.pose[0], w["y"] - self.pose[1]) / 7.0)
            if self.t >= self.leg_t[1] - 0.5 and self.leg > 0:
                x, y, _ = m.nav.point
                d = max(math.hypot(x - self.pose[0], y - self.pose[1]), 1e-6)
                f = min(1.0, 0.6 / d)                                     # the last half second: 0.6 m short of the point
                self.pose = (x + f * (self.pose[0] - x), y + f * (self.pose[1] - y), self.pose[2])
            if self.t >= self.leg_t[1]:
                x, y, yaw = m.nav.point
                self.pose = (x, y, self.pose[2] if yaw is None else yaw)
                if self.miss is not None:
                    self.pose = self.miss(m, self.pose)
                m.nav.mode = "ARRIVED"
        out = m.step(CTX, self.st, False, self.t)
        if out.mech_action:
            self.st = MechStatus("idle", out.mech_seq, out.mech_action, "DONE")
        self.rows.append(dict(t=self.t, state=m.state, truth=self.pose))
        return out

    def run(self, t_end=1000.0):
        while self.m.running and self.t < t_end:
            self.tick()
        return self


class ScorerTests(unittest.TestCase):
    def setUp(self):
        self.p = B.params(cfg_of(), 9.0, 5.0)
        self.p.update(arm_dig_s=24.0, arm_dump_s=12.0)         # the made-up runs below are written for these times

    def rows(self, cycles, pose=(1.0, 1.85, DOWN), t_cycle=100.0, arm=(24.0, 12.0)):
        out, t = [dict(t=0.0, state="STOPPED", truth=(1, 4, 0)), dict(t=5.0, state="GOTO", truth=(1, 4, 0))], 5.0
        for _ in range(cycles):
            for st, dt, q in (("EXC_ARM_DOWN", t_cycle, (8.25, 3.0, DOWN)), ("GOTO", arm[0], (5.0, 3.0, 0.0)), ("DUMP", t_cycle / 2, pose), ("GOTO", arm[1], pose)):
                t += dt
                out.append(dict(t=t, state=st, truth=q))
                if st in ("EXC_ARM_DOWN", "DUMP"):
                    out.append(dict(t=t + arm[st == "DUMP"] - 0.01, state=st, truth=q))
        return out

    def test_the_place_alone_is_not_enough(self):
        good = B.score(self.rows(3), self.p)
        self.assertTrue(good["ok"], good["fails"])
        self.assertEqual([d["share"] for d in good["dumps"]], [1.0] * 3)
        for yaw in (0.0, math.pi, math.pi / 2):                          # the same place, the back or the side to the berm
            bad = B.score(self.rows(3, pose=(1.0, 1.85, yaw)), self.p)
            self.assertFalse(bad["ok"])
            self.assertEqual((bad["cycles"], [d["share"] for d in bad["dumps"]]), (0, [0.0] * 3))

    def test_spread_gives_a_part(self):
        s = B.score(self.rows(1, pose=(1.0, 1.85 + 0.45, DOWN)), self.p)["dumps"][0]["share"]      # the bucket opens above the edge of the berm
        self.assertAlmostEqual(s, 0.5, delta=0.03)

    def test_third_dump_after_600_s_fails_and_counts_two(self):
        r = B.score(self.rows(3, t_cycle=130.0), self.p)                  # 231 s per cycle
        self.assertEqual((r["ok"], r["cycles"], r["cycles_any"]), (False, 2, 3))
        self.assertIn("2 full cycles inside 600 s, wanted 3", r["fails"][0])

    def test_a_quick_simulated_arm_is_stretched(self):
        slow, quick = B.score(self.rows(3), self.p), B.score(self.rows(3, arm=(2.0, 3.0)), self.p)
        self.assertAlmostEqual(quick["dumps"][-1]["t"], slow["dumps"][-1]["t"], delta=1.0)

    def test_empty_dump_manual_and_dig_beyond_the_wall(self):
        rows = [r for r in self.rows(1) if r["state"] != "EXC_ARM_DOWN"]
        self.assertEqual(B.score(rows, self.p)["cycles"], 0)
        rows = self.rows(2)
        rows.insert(6, dict(t=rows[5]["t"] + 1, state="MANUAL", truth=(5, 3, 0)))
        r = B.score(rows, self.p)
        self.assertTrue(any("hands-free" in f for f in r["fails"]))
        rows = [dict(r, truth=(8.25, 3.0, 0.0)) if r["state"] == "EXC_ARM_DOWN" else r for r in self.rows(1)]
        self.assertTrue(B.score(rows, self.p)["digs"][0]["beyond_wall"])

    def test_reach_comes_from_the_config(self):
        c = cfg_of()
        c["arm"]["dump"]["x_m"] = 0.4
        self.assertLess(B.score(self.rows(1), B.params(c, 9.0, 5.0))["dumps"][0]["share"], 0.3)

    def test_budget_adds_up(self):
        rows = self.rows(2)
        parts = B.budget(rows, self.p)
        self.assertAlmostEqual(sum(sum(b.values()) for b in parts), rows[-1]["t"] - 5.0, delta=1.0)

    def test_no_start(self):
        self.assertFalse(B.score([dict(t=0, state="STOPPED", truth=(0, 0, 0))], self.p)["ok"])


class SideTests(IsolatedTest):
    def test_bucket_over_the_berm_and_body_clear_of_every_wall(self):
        for world in ({}, dict(flip_h=True), dict(flip_v=True), dict(flip_h=True, flip_v=True)):
            c = cfg_of(world=world)
            Mission(c, Nav())
            sides, rect = Z.berm_sides(c), Z.berm_rect(c)
            self.assertGreaterEqual(len(sides), 2)
            r = math.hypot(c["robot"]["length_m"], c["robot"]["width_m"]) / 2 + c["safety"]["margin_m"]
            for s in sides:
                self.assertGreater(Z.share_on(rect, Z.bucket_xy((s["x"], s["y"], s["yaw"]), c["arm"]["dump"]["x_m"]), 0.2), 0.99)
                for x, y in ((s["x"], s["y"]), (s["in_x"], s["in_y"])):
                    self.assertTrue(r < x < 9.0 - r and r < y < 5.0 - r, (world, x, y))

    def test_every_reach_keeps_the_share(self):
        for reach in (0.45, 0.6, 0.8, 1.1, 1.4):
            c = cfg_of()
            c["arm"]["dump"].update(x_m=reach, y_m=0.05)
            for s in Z.berm_sides(c):
                self.assertGreaterEqual(Z.share_on(Z.berm_rect(c), Z.bucket_xy((s["x"], s["y"], s["yaw"]), reach, 0.05), 0.2), 0.8, (reach, s))

    def test_worst_corner_of_the_tolerance_still_counts(self):
        c = cfg_of()
        s = Z.berm_sides(c)[0]
        for k in range(8):
            for q in (-1, 1):
                p = (s["x"] + s["tol_m"] * math.cos(k * math.pi / 4), s["y"] + s["tol_m"] * math.sin(k * math.pi / 4), s["yaw"] + q * math.radians(6.0))
                self.assertGreaterEqual(Z.share_on(Z.berm_rect(c), Z.bucket_xy(p, 1.1), 0.2), 0.8)

    def test_editing_the_start_pose_moves_nothing(self):
        def points(c):
            Mission(c, Nav())
            return {k: (w["x"], w["y"], w["yaw"]) for k, w in c["waypoints"].items() if k in ("z_dump", "z_dump_in", "z_dig_0")}
        self.assertEqual(points(cfg_of()), points(cfg_of(start=(1.6, 3.4))))

    def test_old_offsets_without_a_profile(self):
        c = cfg_of(use=None)
        c["mission"]["zones"]["dump"].update(x_m=0.5, y_m=-2.0)
        m = Mission(c, Nav())
        w = c["waypoints"]["z_dump"]
        self.assertAlmostEqual(w["x"], 1.3)
        self.assertAlmostEqual(w["y"], 2.2)
        self.assertIsNone(w["yaw"])
        self.assertFalse(any(s.get("runup") for s in m.plan))


class CycleTests(IsolatedTest):
    def test_three_cycles_on_the_berm_in_time(self):
        r = Rover(cfg_of(), leg=50.0).run()
        self.assertEqual(r.m.state, DONE)
        s = B.score(r.rows, B.params(r.cfg, 9.0, 5.0))
        self.assertTrue(s["ok"], s)
        self.assertEqual((s["cycles"], len(s["digs"])), (3, 3))           # one scoop per cycle
        self.assertIn("3 full cycle(s)", r.m.reason)
        prev = [a["state"] for a, b in zip(r.rows, r.rows[1:]) if a["state"] == SETTLE and b["state"] == GOTO]
        self.assertEqual(len(prev), 2 + 3)                                # after a dig or a dump only: the run-up is no stop

    def test_slow_drives_no_third_trip(self):
        r = Rover(cfg_of(), leg=80.0).run()                               # 0.15 m/s with a few turns
        self.assertEqual((r.m.state, len([1 for q in r.m.zone.summary if q["dumped"]])), (DONE, 2))
        self.assertLess(r.t, 600.0)
        self.assertIn("no time for cycle 3", r.m.reason)
        self.assertIn("2 full cycle(s)", r.m.reason)

    def test_the_third_trip_is_tried_while_there_is_hope(self):
        """Webots 2026-12-25: with 178 - 184 s left the rover stopped, because its own trips took 220 s; a clean one takes 166 - 175 s."""
        r = Rover(cfg_of(), leg=65.0).run()
        self.assertNotIn("no time for cycle 3", r.m.reason)
        self.assertEqual(len([1 for q in r.m.zone.summary if q["dug"]]), 3)
        self.assertLessEqual(r.t, 600.2)

    def test_the_run_ends_at_run_s_and_says_so(self):
        c = cfg_of()
        r = Rover(c, leg=5000.0).run()
        self.assertEqual(r.m.state, DONE)
        self.assertLessEqual(r.t, 600.2)
        self.assertIn("0 full cycle(s)", r.m.reason)

    def test_a_second_scoop_only_with_time_to_spare(self):
        for leg, want in ((40.0, 2), (100.0, 1)):
            c = cfg_of()
            c["mission"]["profiles"]["cac10"]["zones"]["dig"]["scoops"] = 2
            r = Rover(c, leg=leg)
            while r.m.running and not r.m.zone.summary[0]["dumped"]:
                r.tick()
            self.assertEqual(r.m.zone.summary[0]["scoops"], want, leg)

    def test_the_simulated_arm_takes_its_time_the_real_one_is_not_held(self):
        r = Rover(cfg_of())
        self.assertEqual((r.m.zone.arm_min_s("dig"), r.m.zone.arm_min_s("dump")), (60.0, 12.0))
        r.m.hw = True
        self.assertEqual((r.m.zone.arm_min_s("dig"), r.m.zone.arm_min_s("dump")), (0.0, 0.0))

    def test_unknown_profile_does_not_start(self):
        m = Mission(cfg_of(use="cac11"), Nav())
        m.start(0.0)
        self.assertEqual(m.state, FAULT)
        self.assertIn("cac11", m.reason)

    def test_unsure_position_is_checked_at_the_tags_once_per_cycle(self):
        r = Rover(cfg_of(), std=0.4)
        seen = []
        while r.m.running and r.t < 900 and not r.m.zone.summary[0]["dumped"]:
            r.tick()
            if r.m.nav.target not in seen:
                seen.append(r.m.nav.target)
            if r.m.nav.target == "w:z_tags":
                r.std = 0.05                                              # a tag came into view
        self.assertEqual(seen, ["w:z_dig_0", "w:z_tags", "w:z_dump_in", "w:z_dump"])
        self.assertIn("position known again", " ".join(r.log))

    def test_known_position_is_not_checked(self):
        r = Rover(cfg_of(), std=0.05).run()
        self.assertFalse(any(s["phase"] == "reloc" for s in r.m.plan))

    def test_check_gives_up_in_time_when_no_tag_is_seen(self):
        r = Rover(cfg_of(), std=0.4)
        while r.m.nav.target != "w:z_tags":
            r.tick()
        t0, r.leg = r.t, 1e6                                              # it never gets there either
        while r.m.nav.target == "w:z_tags":
            r.tick()
        self.assertLess(r.t - t0, 100.0)

    def test_blocked_side_is_changed_far_away_it_is_not(self):
        r = Rover(cfg_of())
        while r.m.nav.target != "w:z_dump":
            r.tick()
        a = dict(r.cfg["waypoints"]["z_dump"])
        r.pose = (6.0, 3.0, 0.0)
        self.assertTrue(r.m.zone.on_skip(r.t, "no path"))
        self.assertEqual(r.cfg["waypoints"]["z_dump"], a)
        r.pose = (1.5, 2.5, 0.0)
        self.assertTrue(r.m.zone.on_skip(r.t, "no path"))
        self.assertNotAlmostEqual(r.cfg["waypoints"]["z_dump"]["yaw"], a["yaw"])
        r.run()
        self.assertTrue(B.score(r.rows, B.params(r.cfg, 9.0, 5.0))["ok"])

    def test_wrong_heading_on_arrival_is_driven_again_and_never_for_ever(self):
        bad = []

        def miss(m, p):
            if m.nav.target == "w:z_dump" and len(bad) < 1:
                bad.append(1)
                return p[0], p[1], math.pi
            return p
        r = Rover(cfg_of(), miss=miss).run()
        self.assertTrue(B.score(r.rows, B.params(r.cfg, 9.0, 5.0))["ok"])
        r = Rover(cfg_of(), leg=20.0, miss=lambda m, p: (p[0], p[1], 0.0) if m.nav.target == "w:z_dump" else p).run()      # it can never turn: it still ends
        self.assertEqual(r.m.state, DONE)
        self.assertIn("0 full cycle(s)", r.m.reason)


class NoWallTests(IsolatedTest):
    def make(self, no_walls):
        c = cfg_of()
        c["competition"] = dict(c.get("competition") or {}, no_walls=no_walls)
        r = Rover(c)
        r.m.recovery.core = types.SimpleNamespace(edge=types.SimpleNamespace(rect=lambda: self.fail("a wall position was read")),
                                                  ekf=types.SimpleNamespace(initialised=True), pose_found=True)
        return r.m.zone, r

    def test_dig_choices_without_walls(self):
        z, r = self.make(True)
        wp = r.cfg["waypoints"]["z_dig_0"]
        home = Z.home_xy(r.cfg)
        for _ in range(60):
            z._random_spot("z_dig_0")
            self.assertLessEqual(math.dist(home, (wp["x"], wp["y"])), math.dist(home, (wp["cx"], wp["cy"])) + 0.02)
            x, y, _why = z.next_spot(CTX, (wp["x"], wp["y"], 0.0), (wp["cx"], wp["cy"]), 0.35, 0.5)
            self.assertLessEqual(math.dist(home, (x, y)), math.dist(home, (wp["cx"], wp["cy"])) + 0.05)
        r.pose = (8.2, 3.0, 0.3)
        h = z.dig_heading(CTX)
        self.assertGreater(abs(math.sin(h)), 0.95)                        # along the strip
        z._free = lambda *a, **k: 0.1                                     # nothing free anywhere: still not towards the far end of the arena
        self.assertLess(math.cos(z.dig_heading(CTX)), 0.3)

    def test_lane_points_need_no_wall(self):
        z, r = self.make(True)
        r.cfg["mission"]["zones"]["lanes"]["enabled"] = True
        self.assertIsNotNone(z.lane_point(1))


class ReaderTests(IsolatedTest):
    def test_reads_a_log_with_a_broken_last_line(self):
        import tempfile
        f = tempfile.NamedTemporaryFile("w", suffix=".jsonl", delete=False)
        f.write(json.dumps(dict(t=0, world=dict(arena=dict(w=18.0, h=10.0)))) + "\n" + json.dumps(dict(t=1, sample=dict(t=1.0, mission=DUMP, truth=[1, 2, 3], nav="IDLE"))) + '\n{"t": 2, "sam')
        f.close()
        rows, size = B.read_run(f.name)
        os.unlink(f.name)
        self.assertEqual((size, len(rows), rows[0]["state"]), ((18.0, 10.0), 1, DUMP))


if __name__ == "__main__":
    unittest.main()

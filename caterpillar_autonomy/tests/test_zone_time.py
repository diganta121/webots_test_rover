"""Time lost in a zone mission (Webots logs of 2026-12-23): turns taken for stalls, dig spots behind a wall's margin, waiting where nothing can improve."""
import math
import unittest

from autonomy import navigator as nv
from autonomy.config import load_config
from autonomy.mission import Mission
from tests import IsolatedTest
from tests.harness import test_overrides
from tests.test_spot_dig import _Ctx, _Nav, make


class PivotWatch(IsolatedTest):
    def pivot(self, wz, rate, measured=True, secs=6.0):
        n, dt = nv.Navigator(load_config(profile="webots", overrides=test_overrides())), 0.064
        for i in range(int(secs / dt)):
            n._pivot_watch(nv.make_ctx(t=i * dt, dt=dt, dth=rate * dt, wz=wz, imu=True, measured=measured), 0.0, 0.6)
        return n.guard.exceeded

    def test_a_turn_the_heading_shows_is_no_stall_when_the_gyro_reads_zero(self):
        self.assertFalse(self.pivot(wz=0.0, rate=0.5))

    def test_no_rotation_is_still_a_stall(self):
        self.assertTrue(self.pivot(wz=0.0, rate=0.0))
        self.assertTrue(self.pivot(wz=0.02, rate=0.02))

    def test_a_heading_made_up_from_the_commands_proves_nothing(self):
        self.assertTrue(self.pivot(wz=0.0, rate=0.5, measured=False))


class DigSpots(IsolatedTest):
    def test_the_whole_width_of_the_rover_fits_on_the_way_to_the_next_spot(self):
        m = Mission(make(), _Nav())
        z, rb, rect = m.zone, m.cfg["robot"], (0.0, 9.0, 0.0, 5.0)
        z.m.recovery.core = type("K", (), dict(edge=type("E", (), dict(rect=staticmethod(lambda: rect)))))()
        hw = rb["width_m"] / 2 + m.cfg["safety"]["margin_m"]
        for _ in range(60):
            x, y, why = z.next_spot(_Ctx(), (8.30, 3.0, 0.0), (8.25, 3.0), 0.35, 0.5)
            if "little room" in why or "back to" in why:
                continue
            h = math.atan2(y - 3.0, x - 8.30)
            corner = x + rb["length_m"] / 2 * math.cos(h) + hw * abs(math.sin(h))
            self.assertLess(corner, 9.0 - m.cfg["safety"]["margin_m"], (x, y, why))


class BlockedNearTheDigPoint(IsolatedTest):
    def run_blocked(self, xy, blocked, secs):
        """Seconds until the leg to the dig point ends with the rover standing at xy, None = not within secs."""
        m = Mission(make(), _Nav())
        z = m.zone
        m.start(0.0)
        z.looked, w = True, m.cfg["waypoints"]["z_dig_0"]
        m.cfg["autonomy"]["mode"] = "competition"
        z._pose = lambda: (w["cx"] + xy, w["cy"], 0.0)
        safety = type("S", (), dict(info=dict(blocked=blocked, limit="obstacle ahead")))()
        m.recovery.core = type("K", (), dict(safety=safety, pose_found=True, tag_fixes=[], f=dict(camera=False, ekf=True), edge=type("E", (), dict(rect=staticmethod(lambda: None)))))()
        for i in range(int(secs / 0.1)):
            z.tick(_Ctx(), 0.1 * i)
            if m.state != "GOTO":
                return 0.1 * i
        return None

    def test_good_enough_and_blocked_digs_soon(self):
        self.assertLess(self.run_blocked(-0.3, True, 20.0), 3.5)

    def test_not_blocked_keeps_the_old_patience(self):
        self.assertGreater(self.run_blocked(-0.3, False, 20.0) or 99.0, 10.0)

    def test_too_far_from_the_point_is_not_accepted(self):
        self.assertIsNone(self.run_blocked(-0.9, True, 10.0))


class CycleLimit(IsolatedTest):
    def limit(self, x_dig, **limits):
        cfg = make()
        cfg["mission"]["zones"]["excavation"]["x_m"] = x_dig
        cfg["mission"]["zones"].setdefault("limits", {}).update(limits)
        m = Mission(cfg, _Nav())
        m.zone._pose = lambda: (1.0, 4.0, 0.0)
        m.start(0.0)
        m.zone.looked = True
        m.zone.tick(_Ctx(), 0.1)
        return m.zone.cyc_lim

    def test_a_small_arena_keeps_its_limit(self):
        self.assertEqual(self.limit(7.3), 400.0)

    def test_it_grows_with_the_way_and_stops_at_the_bound(self):
        a, b = self.limit(17.0), self.limit(33.0)
        self.assertGreater(a, 450.0)
        self.assertGreater(b, a + 100.0)
        self.assertLessEqual(b, 900.0)
        self.assertEqual(self.limit(200.0), 900.0)

    def test_the_bound_never_shortens_a_limit_set_by_hand(self):
        self.assertEqual(self.limit(7.3, cycle_s=1000.0), 1000.0)
        self.assertEqual(self.limit(7.3, cycle_s=60.0), 60.0)


class NoDrivingBeforeThePosition(IsolatedTest):
    def search(self, **limits):
        """Run the start search with a turn that always works; returns (generator result, places it wanted to drive to)."""
        cfg = make()
        cfg["mission"]["zones"].setdefault("limits", {}).update(limits)
        m = Mission(cfg, _Nav())
        r, drives = m.recovery, []
        fix = type("F", (), dict(seen={}, ready=staticmethod(lambda: False), good=staticmethod(lambda: [])))()
        r.core = type("K", (), dict(start_fix=fix, safety=type("S", (), dict(hold=""))(), hist=type("H", (), dict(pose_at=staticmethod(lambda t: (0.0, 0.0, 0.0))))(),
                                    take_start_fix=staticmethod(lambda t: (False, "no start tag seen"))))()

        def turn(a):
            return "ok", a
            yield

        def floor(free):
            drives.append(len(free))
            return
            yield
        r.t, r._note, r._free_ahead, r._turn_or_other_way, r._to_open_floor = 0.0, lambda *a, **k: None, lambda: 3.0, turn, floor
        g = r._m_find_start()
        try:
            while True:
                cmd = next(g)
                self.assertEqual((cmd[0], cmd[1]), (0.0, 0.0))
                r.t += 0.1
        except StopIteration as e:
            return e.value, drives

    def test_without_a_tag_it_stops_and_says_so_instead_of_driving(self):
        res, drives = self.search()
        self.assertTrue(res.startswith("fault:start position not found"))
        self.assertEqual(drives, [])

    def test_the_old_way_is_one_switch(self):
        self.assertGreater(len(self.search(search_drive=True)[1]), 0)


class SearchTurnsTheShortWay(IsolatedTest):
    M = {0: dict(x=0.18, y=4.81, normal_yaw=-math.pi / 4), 1: dict(x=0.04, y=3.39, normal_yaw=0.0), 2: dict(x=1.61, y=4.98, normal_yaw=-math.pi / 2)}

    def side(self, pose, ids):
        from autonomy.start_fix import StartFix
        sf, (x, y, th) = StartFix(self.M), pose
        for k in ids:
            m = self.M[k]
            dx, dy = m["x"] - x, m["y"] - y
            for _ in range(8):
                sf.add(k, (dx * math.cos(th) + dy * math.sin(th), dy * math.cos(th) - dx * math.sin(th)), m["normal_yaw"] - th, math.hypot(dx, dy), (0.0, 0.0, 0.0))
        r = Mission(make(), _Nav()).recovery
        r.core, r.t = type("K", (), dict(start_fix=sf, hist=type("H", (), dict(pose_at=staticmethod(lambda t: (0.0, 0.0, 0.0))))()))(), 0.0
        return r._shorter_side()

    def test_side_of_the_nearest_other_tag(self):
        self.assertEqual(self.side((1.46, 3.56, -3.07), [1]), -1.0)      # random start 18: tag 0 is 48 deg to the right, the old search went 260 deg left
        self.assertEqual(self.side((1.17, 3.35, 1.50), [2]), 1.0)

    def test_nothing_seen_says_nothing(self):
        self.assertIsNone(self.side((1.46, 3.56, -3.07), []))


if __name__ == "__main__":
    unittest.main()

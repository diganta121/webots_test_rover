"""Time-optimal routes (autonomy/terrain/fastpath.py) against EXACT solutions: Snell's law, travel times, obstacles, both modes."""
import math
import time
import unittest

import numpy as np

from autonomy.config import load_config
from autonomy.terrain import classes as K
from autonomy.terrain import fastpath as F

RES = 0.05


def cfg(**route):
    c = load_config(profile="webots")
    c["robot"]["v_max_mps"] = 0.4
    c["terrain"]["speed_factor"].update(easy=1.0, medium=0.6, hard=0.3, unknown=0.7, min_mps=0.05)
    c["terrain"]["route"].update(route)
    return c


def ground(w=6.0, h=4.0, kind=K.SMOOTH):
    return np.full((int(round(h / RES)), int(round(w / RES))), kind, np.uint8)


def exact_two_media(start, goal, xb, v1, v2):
    """Least time across a straight border at x = xb: the crossing point is the only unknown (golden section). (time, y at the border)."""
    f = lambda y: math.hypot(xb - start[0], y - start[1]) / v1 + math.hypot(goal[0] - xb, goal[1] - y) / v2      # noqa: E731
    a, b = min(start[1], goal[1]), max(start[1], goal[1])
    g = (math.sqrt(5) - 1) / 2
    for _ in range(200):
        c, d = b - g * (b - a), a + g * (b - a)
        a, b = (a, d) if f(c) < f(d) else (c, b)
    return f((a + b) / 2), (a + b) / 2


def cross_y(path, xb):
    for p, q in zip(path[:-1], path[1:]):
        if (p[0] - xb) * (q[0] - xb) <= 0 and p[0] != q[0]:
            return p[1] + (xb - p[0]) / (q[0] - p[0]) * (q[1] - p[1])


class SnellTests(unittest.TestCase):
    def test_the_route_refracts_as_snell_says(self):
        """Border at x = 3 between ground of different speed, several directions: angles and times against the exact optimum."""
        c = cfg()
        for kind, fac in ((K.ROUGH, 0.6), (K.HARSH, 0.3)):
            cls = ground()
            cls[:, int(3.0 / RES):] = kind
            for s, g in (((0.5, 0.5), (5.5, 3.5)), ((0.5, 3.0), (5.0, 1.0)), ((1.0, 0.6), (4.2, 3.4))):
                v1, v2 = 0.4, 0.4 * fac
                t_ex, y_ex = exact_two_media(s, g, 3.0, v1, v2)
                r = F.plan(cls, RES, (0.0, 0.0), s, g, c, 0.0, mode="fastest")
                self.assertTrue(r["ok"], r["why"])
                y = cross_y(r["path"], 3.0)
                a1 = math.atan2(abs(y - s[1]), 3.0 - s[0])
                a2 = math.atan2(abs(g[1] - y), g[0] - 3.0)
                ex1, ex2 = math.atan2(abs(y_ex - s[1]), 3.0 - s[0]), math.atan2(abs(g[1] - y_ex), g[0] - 3.0)
                print(f"\n  medium 1.0 | {fac}: angles {math.degrees(a1):.1f} -> {math.degrees(a2):.1f} deg, exact {math.degrees(ex1):.1f} -> {math.degrees(ex2):.1f}; "
                      f"time {r['time_s']:.2f} s, exact {t_ex:.2f}, straight line {math.dist(s, (3, s[1] + (g[1] - s[1]) * (3 - s[0]) / (g[0] - s[0]))) / v1 + math.dist(g, (3, s[1] + (g[1] - s[1]) * (3 - s[0]) / (g[0] - s[0]))) / v2:.2f}", end="")
                self.assertAlmostEqual(math.degrees(a1), math.degrees(ex1), delta=3.0)
                self.assertAlmostEqual(math.degrees(a2), math.degrees(ex2), delta=3.0)
                self.assertLess(r["time_s"], 1.01 * t_ex)
                self.assertGreater(r["time_s"], 0.985 * t_ex, "faster than physically possible = a wrong time")

    def test_a_slab_of_slow_ground_is_crossed_more_squarely(self):
        """Fast / slow / fast, like a glass plate: entry and exit directions are parallel, inside it runs steeper to the plate."""
        cls = ground()
        cls[:, int(2.5 / RES):int(3.5 / RES)] = K.HARSH
        r = F.plan(cls, RES, (0.0, 0.0), (0.5, 0.5), (5.5, 3.5), cfg(), 0.0, mode="fastest")
        y1, y2 = cross_y(r["path"], 2.5), cross_y(r["path"], 3.5)
        a_in, a_mid, a_out = math.atan2(y1 - 0.5, 2.0), math.atan2(y2 - y1, 1.0), math.atan2(3.5 - y2, 2.0)
        self.assertAlmostEqual(math.degrees(a_in), math.degrees(a_out), delta=4.0)
        self.assertAlmostEqual(math.sin(a_mid) / math.sin(a_in), 0.3, delta=0.06)

    def test_uniform_ground_gives_a_straight_line_in_any_direction(self):
        """An 8-direction grid search is up to 8 % too long here."""
        for g in ((5.5, 1.5), (5.5, 2.3), (3.0, 3.6), (5.5, 3.5)):
            r = F.plan(ground(), RES, (0.0, 0.0), (0.5, 0.5), g, cfg(), 0.0, mode="fastest")
            self.assertLess(r["length_m"], 1.005 * math.dist((0.5, 0.5), g))


class NextMoveTests(unittest.TestCase):
    """No way is no reason to stand still (owner 2026-12-25): tight gap first, then the reachable point nearest to the goal."""

    def solve(self, cls, radius=0.375, start=(0.5, 2.0), goal=(5.5, 2.0)):
        from autonomy.terrain.route import solve
        c = cfg()
        c["terrain"]["route"].setdefault("min_gain", 0.05)
        return solve(c, ["optimal"], 0.0, cls, None, RES, (0.0, 0.0), None, start, goal, radius)

    def test_a_gap_the_body_just_fits_is_taken_only_when_nothing_else_is_there(self):
        cls = ground()
        cls[:, 60:63] = K.OBSTACLE
        cls[int(1.67 / RES):int(2.33 / RES), 60:63] = K.SMOOTH           # 0.66 m wide: too narrow for 2 x 0.375, wide enough for 2 x 0.30
        r = self.solve(cls)
        self.assertEqual((r["ok"], r["level"]), (True, "tight"))
        self.assertEqual(self.solve(ground())["level"], "full")

    def test_a_closed_way_leads_to_the_nearest_reachable_point(self):
        cls = ground()
        cls[:, 60:63] = K.OBSTACLE
        r = self.solve(cls)
        self.assertEqual((r["ok"], r["level"]), (True, "partial"))
        x = r["path"][-1][0]
        self.assertGreater(x, 60 * RES - 0.75)
        self.assertLess(x, 60 * RES - 0.25)
        self.assertEqual(r["goal"], (5.5, 2.0))

    def test_already_at_the_nearest_point_is_no_route(self):
        cls = ground()
        cls[:, 60:63] = K.OBSTACLE
        self.assertFalse(self.solve(cls, start=(60 * RES - 0.45, 2.0))["ok"])


class BetterRoutingTests(unittest.TestCase):
    """What the plain travel time does not know: turning costs time, swapping between equal ways costs time, a stop is information (docs/PLAN_BT.md)."""

    def solve(self, cls, start=(3.0, 2.0), goal=(5.5, 2.0), marks=(), yaw=None, trail=None, prev=None, radius=0.3, **route):
        from autonomy.terrain.route import solve
        c = cfg()
        c["terrain"]["route"].update(dict(min_gain=0.05, turn_s_per_90deg=2.6, turn_free_deg=45.0, turn_look_m=0.6, keep_gain=0.1, keep_s=0.5, mark_cost=4.0), **route)
        return solve(c, ["optimal"], 0.0, cls, None, RES, (0.0, 0.0), None, start, goal, radius, marks, yaw, trail, prev)

    def two_ways(self):
        """A wall in front with a way round on either side, exactly equally long."""
        cls = ground()
        m = cls.shape[0] // 2
        cls[m - 16:m + 16, 80:84] = K.OBSTACLE
        return cls, m * RES

    def side(self, r, y0):
        return math.copysign(1.0, max((q[1] - y0 for q in r["path"]), key=abs))

    def test_the_side_the_rover_already_looks_to_wins(self):
        cls, y0 = self.two_ways()
        for yaw in (1.0, -1.0):
            r = self.solve(cls, (3.0, y0), (5.5, y0), yaw=yaw)
            self.assertTrue(r["ok"])
            self.assertEqual(self.side(r, y0), math.copysign(1.0, yaw))

    def test_it_stays_on_its_way_when_the_other_one_is_only_a_little_better(self):
        cls, y0 = self.two_ways()
        a = self.solve(cls, (3.0, y0), (5.5, y0), yaw=1.0)
        cls2 = cls.copy()
        cls2[y0_i(y0) + 14:y0_i(y0) + 17, 80:84] = K.OBSTACLE                   # that side became a few cm longer
        b = self.solve(cls2, (3.0, y0), (5.5, y0), prev=a["path"])
        c = self.solve(cls2, (3.0, y0), (5.5, y0))
        self.assertEqual(self.side(c, y0), -1.0)
        if b["kept"]:
            self.assertEqual(self.side(b, y0), 1.0)
        d = self.solve(cls, (3.0, y0), (5.5, y0), prev=a["path"])
        self.assertTrue(d["kept"])
        self.assertEqual(self.side(d, y0), 1.0)

    def test_a_way_that_got_closed_is_left_at_once(self):
        cls, y0 = self.two_ways()
        a = self.solve(cls, (3.0, y0), (5.5, y0), yaw=1.0)
        cls[y0_i(y0):, 80:84] = K.OBSTACLE
        b = self.solve(cls, (3.0, y0), (5.5, y0), prev=a["path"])
        self.assertTrue(b["ok"] and not b["kept"])
        self.assertEqual(self.side(b, y0), -1.0)

    def test_a_stop_makes_the_place_dearer_and_the_route_goes_round_it(self):
        r = self.solve(ground(), (1.0, 2.0), (5.5, 2.0), marks=[(3.0, 2.0, 0.35, 1.0)])
        self.assertGreater(min(math.hypot(q[0] - 3.0, q[1] - 2.0) for q in r["path"]), 0.3)
        old = self.solve(ground(), (1.0, 2.0), (5.5, 2.0), marks=[(3.0, 2.0, 0.35, 0.02)])
        self.assertLess(max(abs(q[1] - 2.0) for q in old["path"]), 0.1, "faded")

    def test_a_mark_in_the_only_gap_is_not_a_wall(self):
        cls = ground()
        cls[:, 60:63] = K.OBSTACLE
        cls[int(1.5 / RES):int(2.5 / RES), 60:63] = K.SMOOTH
        r = self.solve(cls, (1.0, 2.0), (5.5, 2.0), marks=[(61 * RES, 2.0, 0.35, 1.0)])
        self.assertEqual((r["ok"], r["level"]), (True, "full"))

    def test_the_own_track_is_never_a_stone(self):
        cls = ground()
        cls[:, 60:62] = K.OBSTACLE                                     # a false wall drawn across ground the rover has just driven
        trail = [(x / 10.0, 2.0) for x in range(5, 45)]
        r = self.solve(cls, (4.4, 2.0), (1.0, 2.0), trail=trail, radius=0.15)
        self.assertEqual((r["ok"], r["level"]), (True, "full"))
        self.assertEqual(self.solve(cls, (4.4, 2.0), (1.0, 2.0), radius=0.15)["level"], "partial")

    def test_corners_are_rounded(self):
        cls, y0 = self.two_ways()
        r = self.solve(cls, (1.0, y0), (5.5, y0))
        P = np.array(r["path"])
        a = np.unwrap(np.arctan2(*np.diff(P, axis=0).T[::-1]))
        self.assertLess(np.degrees(np.abs(np.diff(a))).max(), 40.0, "no corner Pure Pursuit stops for")


def y0_i(y0):
    return int(round(y0 / RES))


class RouteTests(unittest.TestCase):
    def patch(self, w):
        cls = ground()
        n = cls.shape[0]
        cls[n // 2 - int(w / 2 / RES):n // 2 + int(w / 2 / RES), int(2.0 / RES):int(4.0 / RES)] = K.HARSH
        return cls

    def test_round_a_hard_patch_when_that_is_quicker_through_it_when_not(self):
        c = cfg()
        small = F.plan(self.patch(1.0), RES, (0.0, 0.0), (0.5, 2.0), (5.5, 2.0), c, 0.0, mode="fastest")
        self.assertGreater(np.abs(small["path"][:, 1] - 2.0).max(), 0.45, "the way round is quicker")
        band = ground()
        band[:, int(2.0 / RES):int(4.0 / RES)] = K.HARSH               # from wall to wall: there is no way round
        wide = F.plan(band, RES, (0.0, 0.0), (0.5, 2.0), (5.5, 2.0), c, 0.0, mode="fastest")
        self.assertTrue(wide["ok"], "hard ground is slow, not forbidden")
        self.assertLess(np.abs(wide["path"][:, 1] - 2.0).max(), 0.3)

    def test_optimal_avoids_hard_ground_that_fastest_cuts_through(self):
        cls = ground()
        cls[int(0.9 / RES):, int(2.8 / RES):int(3.3 / RES)] = K.HARSH
        c = cfg(risk=dict(medium=0.25, hard=3.0, unknown=0.4))
        f = F.plan(cls, RES, (0.0, 0.0), (0.5, 2.6), (5.5, 2.6), c, 0.0, mode="fastest")
        o = F.plan(cls, RES, (0.0, 0.0), (0.5, 2.6), (5.5, 2.6), c, 0.0, mode="optimal")
        hard = lambda r: F.route_time((r["path"] / RES) - 0.5, np.where(cls == K.HARSH, 1.0, 0.0), RES)      # noqa: E731
        self.assertGreater(hard(f), 0.4)
        self.assertLess(hard(o), 0.05)
        self.assertGreaterEqual(o["time_s"], f["time_s"] - 0.05, "nothing is quicker than the fastest route")

    def test_never_through_obstacles_craters_or_steep_ground_and_keeps_the_radius(self):
        for kind in K.IMPASSABLE:
            cls = ground()
            cls[int(1.0 / RES):int(3.0 / RES), int(2.9 / RES):int(3.1 / RES)] = kind
            for mode in ("fastest", "optimal"):
                r = F.plan(cls, RES, (0.0, 0.0), (0.5, 2.0), (5.5, 2.0), cfg(), 0.4, mode=mode)
                self.assertTrue(r["ok"], r["why"])
                P = np.concatenate([p + (q - p) * np.linspace(0, 1, 60)[:, None] for p, q in zip(r["path"][:-1], r["path"][1:])])
                dx = np.maximum(np.maximum(2.9 - P[:, 0], P[:, 0] - 3.1), 0)
                dy = np.maximum(np.maximum(1.0 - P[:, 1], P[:, 1] - 3.0), 0)
                self.assertGreater(np.hypot(dx, dy).min(), 0.0 if kind == K.STEEP else 0.4 - 1.5 * RES)

    def test_the_body_keeps_off_steep_ground_where_there_is_room(self):
        """Webots medium, 2026-12-26: about half of the entries were one corner of the body over a bank the centre passed at 0.2 m."""
        cls = ground()
        cls[:int(1.95 / RES), int(2.0 / RES):int(4.0 / RES)] = K.STEEP
        gap = {}
        for gain in (0.0, 3.0):
            r = F.plan(cls, RES, (0.0, 0.0), (0.5, 2.0), (5.5, 2.0), cfg(steep_gain=gain), 0.335, mode="optimal")
            gap[gain] = min(y - 1.95 for x, y in r["path"] if 2.0 < x < 4.0) if len(r["path"]) > 2 else 2.0 - 1.95
        self.assertLess(gap[0.0], 0.15)
        self.assertGreater(gap[3.0], 0.25)
        cls[int(2.25 / RES):, int(2.0 / RES):int(4.0 / RES)] = K.STEEP                  # 0.3 m between two banks, no other way: dearer, not closed
        self.assertTrue(F.plan(cls, RES, (0.0, 0.0), (0.5, 2.0), (5.5, 2.0), cfg(steep_gain=3.0), 0.335, mode="optimal")["ok"])

    def test_a_closed_way_is_reported_and_a_start_beside_a_rock_still_works(self):
        cls = ground()
        cls[:, 60:62] = K.OBSTACLE
        r = F.plan(cls, RES, (0.0, 0.0), (0.5, 2.0), (5.5, 2.0), cfg(), 0.3)
        self.assertFalse(r["ok"])
        self.assertIn("no drivable way", r["why"])
        cls = ground()
        cls[38:42, 14:16] = K.OBSTACLE
        self.assertTrue(F.plan(cls, RES, (0.0, 0.0), (0.5, 2.0), (5.5, 2.0), cfg(), 0.35)["ok"])

    def test_a_start_in_a_closed_pocket_leaves_it_towards_the_goal(self):
        cls = ground()
        cls[30:50, 24:26] = K.OBSTACLE                                 # rock line right of the rover, another one left of it
        cls[30:50, 8:10] = K.OBSTACLE
        r = F.plan(cls, RES, (0.0, 0.0), (0.85, 2.0), (5.5, 2.0), cfg(), 0.33)      # 0.7 m between them: too narrow for the grown radius nearly everywhere
        self.assertTrue(r["ok"], r["why"])

    def test_no_worse_than_an_exhaustive_grid_search_on_random_ground(self):
        """Random patches and rocks: the route's own time must beat (or equal) a 16-direction Dijkstra on the same map."""
        import heapq
        rng = np.random.default_rng(3)
        moves = [(1, 0), (0, 1), (1, 1), (1, -1), (2, 1), (1, 2), (2, -1), (1, -2)]
        moves += [(-a, -b) for a, b in moves]
        ratios = []
        for _ in range(4):
            cls = ground(4.0, 3.0)
            for _ in range(9):
                x, y, r = rng.uniform(0.6, 3.4), rng.uniform(0.2, 2.8), rng.uniform(0.15, 0.5)
                Y, X = np.mgrid[0:cls.shape[0], 0:cls.shape[1]] * RES
                cls[np.hypot(X - x, Y - y) < r * (0.4 if _ % 3 == 0 else 1)] = (K.OBSTACLE, K.ROUGH, K.HARSH)[_ % 3]
            slow = F.slowness(cls, RES, cfg(), 0.0, mode="fastest")[0]
            s, g = (4, 30), (75, 30)
            slow[s[1], s[0]] = slow[g[1], g[0]] = 2.5
            D, q = {s: 0.0}, [(0.0, s)]
            while q:
                d, u = heapq.heappop(q)
                if u == g:
                    break
                if d > D[u]:
                    continue
                for m in moves:
                    v = (u[0] + m[0], u[1] + m[1])
                    if 0 <= v[0] < cls.shape[1] and 0 <= v[1] < cls.shape[0]:
                        t = d + F.route_time([u, v], slow, RES)
                        if t < D.get(v, 1e18):
                            D[v] = t
                            heapq.heappush(q, (t, v))
            T = F.travel_time(slow, g, RES)
            P = F.simplify(F.descend(T, s, g), slow, RES)
            ratios.append(F.route_time(P, slow, RES) / D[g])
        print("\n  time against the exhaustive 16-direction search:", [round(r, 3) for r in ratios], end="")
        self.assertLess(max(ratios), 1.02)

    def test_quick_enough_for_the_arena(self):
        rng = np.random.default_rng(0)
        cls = ground(10.0, 6.0)
        for _ in range(25):
            i, j = rng.integers(10, 190), rng.integers(10, 110)
            cls[j:j + 6, i:i + 6] = rng.choice([K.OBSTACLE, K.ROUGH, K.HARSH])
        cls[58:62, 8:12] = cls[58:62, 188:192] = K.SMOOTH
        ts = []
        for _ in range(5):
            t = time.perf_counter()
            r = F.plan(cls, RES, (0.0, 0.0), (0.5, 3.0), (9.5, 3.0), cfg(), 0.2)
            ts.append((time.perf_counter() - t) * 1e3)
        print(f"\n  10 x 6 m at 5 cm: {np.median(ts):.0f} ms, ok {r['ok']}", end="")
        self.assertLess(np.median(ts), 900.0)


if __name__ == "__main__":
    unittest.main()

"""tools/terrain_eval.py --randomize helpers: the reproducible per-run rng, the random start heading, the moved rocks (clearances to the
start, tasks, tags, stand-offs, walls and other rocks; the move radius), the rock nodes of the world text and the truth using the moved
rocks. Pure: no Webots, no ROS."""
import argparse
import math
import os
import sys
import unittest

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(ROOT, "tools"))
import terrain_eval as T  # noqa: E402  (imports tests/ first: temp config and data folders)
import make_terrain_world as MW  # noqa: E402
from autonomy.config import load_config  # noqa: E402
from autonomy.sim.terrain import Terrain, world_overrides, lookup  # noqa: E402

WORLD, SCEN = "hard", "T2"                     # three preset rocks, a 30 deg hill; the scenario's start is (2.0, 2.6)
START = (2.0, 2.6, 0.0)
ROCK_REASON = 7                                # autonomy.sim.terrain.REASONS: a rock disc


def args(**kw):
    base = dict(rand_seed=0, rand_move_m=0.5, rand_clear_m=0.5, rand_edge_m=0.3, truth_limits="")
    base.update(kw)
    return argparse.Namespace(**base)


def _world():
    cfg = load_config(profile="webots", overrides=world_overrides(WORLD))
    return cfg, Terrain.from_config(cfg)


class RngTests(unittest.TestCase):
    def test_same_inputs_give_the_same_numbers(self):
        a = T.rand_rng(3, WORLD, SCEN, 1).uniform(size=5)
        b = T.rand_rng(3, WORLD, SCEN, 1).uniform(size=5)
        self.assertEqual(list(a), list(b))

    def test_each_input_changes_the_stream(self):
        base = list(T.rand_rng(3, WORLD, SCEN, 1).uniform(size=4))
        for other in (T.rand_rng(4, WORLD, SCEN, 1), T.rand_rng(3, "medium", SCEN, 1),
                      T.rand_rng(3, WORLD, "T3", 1), T.rand_rng(3, WORLD, SCEN, 2)):
            self.assertNotEqual(base, list(other.uniform(size=4)))


class PlanTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.cfg, cls.terrain = _world()
        cls.rocks = list(cls.terrain.rocks)
        cls.bounds = (cls.terrain.x0, cls.terrain.x1, cls.terrain.y0, cls.terrain.y1)
        cls.keep = T.keep_points(cls.cfg, START, 0.5)

    def plan(self, seed, move_m=0.5, idx=0):
        return T.plan_random_run(T.rand_rng(seed, WORLD, SCEN, idx), START, self.rocks, self.bounds, self.keep, move_m, 0.5, 0.3)

    def test_reproducible_for_the_same_seed(self):
        a, b = self.plan(7), self.plan(7)
        self.assertEqual(a[2], b[2])
        self.assertEqual([(o["x"], o["y"]) for o in a[3]], [(o["x"], o["y"]) for o in b[3]])
        self.assertEqual(a[4], b[4])

    def test_different_seeds_give_different_headings_and_layouts(self):
        a, b = self.plan(0), self.plan(1)
        self.assertNotEqual(a[2], b[2])
        self.assertNotEqual([(o["x"], o["y"]) for o in a[3]], [(o["x"], o["y"]) for o in b[3]])

    def test_heading_is_uniform_in_0_2pi_and_start_xy_is_kept(self):
        for seed in range(20):
            x, y, yaw, _, _ = self.plan(seed)
            self.assertTrue(0.0 <= yaw < 2 * math.pi)
            self.assertEqual((x, y), (START[0], START[1]))

    def test_rocks_respect_move_radius_arena_keep_points_and_each_other(self):
        for seed in range(20):
            _, _, _, rocks, moved = self.plan(seed)
            self.assertEqual(len(rocks), len(self.rocks))
            self.assertEqual(moved, sum(1 for o, n in zip(self.rocks, rocks) if (o["x"], o["y"]) != (n["x"], n["y"])))
            for o, n in zip(self.rocks, rocks):
                r = n["r"]
                self.assertLessEqual(math.hypot(n["x"] - o["x"], n["y"] - o["y"]), 0.5 + 1e-9)
                self.assertGreaterEqual(n["x"], self.bounds[0] + r + 0.3 - 1e-9)
                self.assertLessEqual(n["x"], self.bounds[1] - r - 0.3 + 1e-9)
                self.assertGreaterEqual(n["y"], self.bounds[2] + r + 0.3 - 1e-9)
                self.assertLessEqual(n["y"], self.bounds[3] - r - 0.3 + 1e-9)
                for px, py, c in self.keep:
                    self.assertGreaterEqual(math.hypot(n["x"] - px, n["y"] - py), r + c - 1e-9)
            for i, a in enumerate(rocks):
                for b in rocks[i + 1:]:
                    self.assertGreaterEqual(math.hypot(a["x"] - b["x"], a["y"] - b["y"]), a["r"] + b["r"] + 0.5 - 1e-9)

    def test_zero_move_keeps_every_rock(self):
        _, _, _, rocks, moved = self.plan(5, move_m=0.0)
        self.assertEqual(moved, 0)
        self.assertEqual([(o["x"], o["y"]) for o in rocks], [(o["x"], o["y"]) for o in self.rocks])

    def test_a_rock_with_no_free_point_stays(self):
        # a 0.9 m box: a rock of radius 0.45 has no point 0.3 m inside the walls, so it cannot move
        rocks = [dict(x=0.45, y=0.45, r=0.45)]
        x, y, yaw, out, moved = T.plan_random_run(T.rand_rng(0, "t", "t", 0), (5.0, 5.0, 0.0), rocks, (0.0, 0.9, 0.0, 0.9), [], 0.5, 0.5, 0.3)
        self.assertEqual(moved, 0)
        self.assertEqual((out[0]["x"], out[0]["y"]), (0.45, 0.45))

    def test_keep_points_cover_the_start_tasks_tags_and_stand_offs(self):
        pts = T.keep_points(self.cfg, START, 0.5)
        self.assertEqual(len(pts), 1 + len(self.cfg["tasks"]) + 2 * len(self.cfg["markers"]))
        sx, sy, sc = pts[0]
        self.assertEqual((sx, sy), (START[0], START[1]))
        self.assertAlmostEqual(sc, math.hypot(self.cfg["robot"]["length_m"], self.cfg["robot"]["width_m"]) / 2 + 0.5)
        for t in self.cfg["tasks"].values():
            self.assertIn((float(t["x"]), float(t["y"]), 0.5), pts)


class WorldTextTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.cfg, cls.terrain = _world()

    def test_only_the_moved_rock_node_is_rewritten(self):
        T_ = self.terrain
        text = MW.rock_nodes(T_, T_.rocks)
        moved = [dict(o) for o in T_.rocks]
        moved[1]["x"], moved[1]["y"] = 2.5, 1.0
        out = T.move_rock_nodes(text, T_, T_.rocks, moved)
        new_line = f"translation {2.5:.3f} {1.0:.3f} {MW.rock_z(T_, moved[1]):.4f}"
        self.assertIn(new_line, out)
        self.assertNotIn(f"translation {T_.rocks[1]['x']:.3f} {T_.rocks[1]['y']:.3f}", out)
        for i in (0, 2):                                         # the other rock nodes are byte-identical
            line = f"translation {T_.rocks[i]['x']:.3f} {T_.rocks[i]['y']:.3f} {MW.rock_z(T_, T_.rocks[i]):.4f}"
            self.assertIn(line, out)
        self.assertEqual(out.count('name "rock_'), text.count('name "rock_'))

    def test_a_missing_rock_node_raises(self):
        T_ = self.terrain
        moved = [dict(o) for o in T_.rocks]
        moved[0]["x"] += 0.1
        with self.assertRaises(ValueError):
            T.move_rock_nodes("Robot {\n}\n", T_, T_.rocks, moved)

    def test_unmoved_rocks_leave_the_text_alone(self):
        text = MW.rock_nodes(self.terrain, self.terrain.rocks)
        self.assertEqual(T.move_rock_nodes(text, self.terrain, self.terrain.rocks, [dict(o) for o in self.terrain.rocks]), text)


class RandomizeRunTests(unittest.TestCase):
    def test_truth_and_world_use_the_moved_rocks(self):
        text = T.world_text(WORLD)
        rnd = T.randomize_run(WORLD, SCEN, 0, args(), START, text)
        self.assertGreaterEqual(rnd["moved"], 1)                    # deterministic for seed 0: at least one rock moves
        self.assertEqual(rnd["rand_seed"], 0)
        self.assertAlmostEqual(rnd["start_yaw"], round(rnd["start"][2], 4))
        orig = self.original_rocks()
        for o, n in zip(orig, rnd["T"].rocks):
            if (o["x"], o["y"]) == (n["x"], n["y"]):
                continue
            # the truth marks the NEW centre as a rock, and the world text places the rock there
            self.assertEqual(lookup(rnd["layers"], n["x"], n["y"], key="reason"), ROCK_REASON)
            self.assertIn(f"translation {n['x']:.3f} {n['y']:.3f}", rnd["text"])
        self.assertEqual(rnd["layers"]["lethal"].shape, (rnd["layers"]["ny"], rnd["layers"]["nx"]))

    def test_randomized_world_text_keeps_one_rock_node_per_rock(self):
        rnd = T.randomize_run(WORLD, SCEN, 0, args(), START, T.world_text(WORLD))
        self.assertEqual(rnd["text"].count('name "rock_'), len(rnd["T"].rocks))

    def test_same_run_key_gives_the_same_start_and_layout(self):
        a = T.randomize_run(WORLD, SCEN, 2, args(rand_seed=5), START, T.world_text(WORLD))
        b = T.randomize_run(WORLD, SCEN, 2, args(rand_seed=5), START, T.world_text(WORLD))
        self.assertEqual(a["start"], b["start"])
        self.assertEqual(a["text"], b["text"])

    def test_record_fields_without_and_with_randomize(self):
        self.assertEqual(T.rand_record(None, START), dict(rand_seed=None, start_yaw=0.0, moved=0))
        rnd = dict(rand_seed=4, start_yaw=1.25, moved=2)
        self.assertEqual(T.rand_record(rnd, START), dict(rand_seed=4, start_yaw=1.25, moved=2))

    @staticmethod
    def original_rocks():
        return _world()[1].rocks


if __name__ == "__main__":
    unittest.main()

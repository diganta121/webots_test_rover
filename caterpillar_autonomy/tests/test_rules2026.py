"""2026 rules: tags only in the start zone, excavation / dump by map points; the two-tag heading (ekf.pair_yaw)."""
import math
import os
import sys
import unittest
from types import SimpleNamespace

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
import tests  # noqa: F401,E402
from autonomy.ekf import pair_yaw, tag_fix_with_yaw  # noqa: E402
from autonomy.mathutil import wrap  # noqa: E402


def seen(tid, robot, marker):
    """The observation a robot at `robot` (x, y, yaw) makes of `marker` (only p_robot / id are used by pair_yaw)."""
    dx, dy = marker["x"] - robot[0], marker["y"] - robot[1]
    c, s = math.cos(robot[2]), math.sin(robot[2])
    return SimpleNamespace(id=tid, p_robot=(c * dx + s * dy, -s * dx + c * dy))


class PairYawTests(unittest.TestCase):
    M = {0: dict(x=0.1, y=4.9), 1: dict(x=0.05, y=3.4), 2: dict(x=1.6, y=4.95)}

    def test_exact_heading_and_position_from_two_tags(self):
        robot = (2.6, 3.1, math.radians(146.0))
        pairs = [(seen(k, robot, m), m) for k, m in self.M.items()]
        yaw, base, ids = pair_yaw(pairs)
        self.assertAlmostEqual(wrap(yaw - robot[2]), 0.0, places=6)
        x, y, _ = tag_fix_with_yaw(pairs[0][0], pairs[0][1], yaw)
        self.assertAlmostEqual(x, robot[0], places=6)
        self.assertAlmostEqual(y, robot[1], places=6)
        self.assertGreater(base, 1.5)                 # the widest pair is chosen

    def test_pair_that_disagrees_with_the_map_is_not_used(self):
        robot = (2.6, 3.1, 2.5)
        o0, o1 = seen(0, robot, self.M[0]), seen(1, robot, self.M[1])
        o1.p_robot = (o0.p_robot[0] + 0.7, o0.p_robot[1] + 0.2)               # a wrong id / a moved tag: 0.73 m apart, map says 1.5
        self.assertIsNone(pair_yaw([(o0, self.M[0]), (o1, self.M[1])]))

    def test_short_baseline_is_not_used(self):
        m = {0: dict(x=0.0, y=0.0), 1: dict(x=0.3, y=0.0)}
        robot = (2.0, 1.0, math.pi)
        self.assertIsNone(pair_yaw([(seen(k, robot, v), v) for k, v in m.items()], min_baseline=0.5))


class RelocalizePlanTests(unittest.TestCase):
    def test_cycle_visits_the_relocalize_spot_first_and_after_every_dump(self):
        from autonomy.config import load_config
        from autonomy import mission as ms
        cfg = load_config(profile="webots", stage=6, overrides={"world": {"arena_file": "config/arena_2026.yaml"}, "mission": {
            "cycles_total": 2, "roles": {"start": 0, "excavation": "p:excavate", "dump": "p:dump", "relocalize": "p:reloc"}}})
        plan = ms.default_plan(cfg, mode="cycle", mech_on=True)
        self.assertEqual([(s["kind"], s["target"]) for s in plan],
                         [("goto", "p:reloc"), ("goto", "p:excavate"), ("excavate", "p:excavate"), ("goto", "p:dump"), ("dump", "p:dump"),
                          ("goto", "p:reloc"), ("goto", "p:excavate"), ("excavate", "p:excavate"), ("goto", "p:dump"), ("dump", "p:dump"),
                          ("goto", "p:reloc")])
        self.assertEqual(ms.validate_plan(cfg, plan), [])

    def test_without_the_role_the_cycle_is_unchanged(self):
        from autonomy.config import load_config
        from autonomy import mission as ms
        cfg = load_config(profile="webots", stage=6)
        plan = ms.default_plan(cfg, mode="cycle", mech_on=True)
        self.assertEqual(plan[0]["kind"], "goto")
        self.assertNotIn("p:reloc", [s.get("target") for s in plan])


class PerArenaMemoryTests(unittest.TestCase):
    """A Setup layout saved for the old arena (tag 2 at the excavation wall) must not replace the 2026 file's tags."""

    def setUp(self):
        import tempfile
        self.old_env = os.environ.get("CATERPILLAR_DATA_DIR")
        self.d = tempfile.mkdtemp(prefix="perarena_")
        os.environ["CATERPILLAR_DATA_DIR"] = self.d
        import json
        with open(os.path.join(self.d, "layout.json"), "w") as f:
            json.dump({"markers": {"2": {"x": 8.9, "y": 2.5, "facing_deg": 180.0}}, "tasks": {"excavate": {"x": 8.2, "y": 2.5, "heading_deg": 0}}}, f)

    def tearDown(self):
        import shutil
        if self.old_env is None:
            os.environ.pop("CATERPILLAR_DATA_DIR", None)
        else:
            os.environ["CATERPILLAR_DATA_DIR"] = self.old_env
        shutil.rmtree(self.d, ignore_errors=True)

    def test_new_arena_file_uses_its_own_folder(self):
        from autonomy.config import load_config
        cfg = load_config(profile="hardware", overrides={"world": {"arena_file": "config/arena_2026.yaml"}})
        self.assertEqual(os.path.normpath(cfg["memory"]["dir"]), os.path.normpath(os.path.join(self.d, "arena_arena_2026")))
        self.assertLess(cfg["markers"][2]["x"], 2.0, "tag 2 must come from arena_2026.yaml (start zone), not the old saved layout")
        self.assertIn("reloc", cfg["tasks"])

    def test_default_arena_still_reads_the_old_saved_layout(self):
        from autonomy.config import load_config
        cfg = load_config(profile="hardware")
        self.assertEqual(os.path.normpath(cfg["memory"]["dir"]), os.path.normpath(self.d))
        self.assertGreater(cfg["markers"][2]["x"], 8.0)

    def test_explicit_memory_dir_wins(self):
        from autonomy.config import load_config
        d2 = os.path.join(self.d, "mine")
        cfg = load_config(profile="hardware", overrides={"world": {"arena_file": "config/arena_2026.yaml"}, "memory": {"dir": d2}})
        self.assertEqual(cfg["memory"]["dir"], d2)


class ArenaSwitchTests(tests.IsolatedTest):
    def test_setup_switch_rebuilds_with_the_2026_layout_and_its_mission(self):
        from tests.apprun import SimApp
        sa = SimApp(stage=5)
        try:
            app = sa.app
            self.assertIn("config/arena_2026.yaml", app.arena_files())
            self.assertGreater(app.cfg["markers"][2]["x"], 8.0)                       # old layout: tag 2 at the excavation wall
            app.world_edit({"op": "arena", "file": "config/arena_2026.yaml"})
            self.assertLess(app.cfg["markers"][2]["x"], 2.0)
            self.assertEqual(app.cfg["mission"]["tour"][0], "p:reloc")
            self.assertEqual(app.core.role_warnings, [])
            with self.assertRaises(ValueError):
                app.world_edit({"op": "arena", "file": "../../secret.yaml"})
        finally:
            sa.app.close() if hasattr(sa.app, "close") else None


class Layout2026Tests(unittest.TestCase):
    def setUp(self):
        from autonomy.world import WorldMap
        self.L = WorldMap.default_layout(os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), "config", "arena_2026.yaml"))

    def test_tags_only_in_the_start_zone(self):
        z = self.L["zones"]["start"]
        for k, m in self.L["markers"].items():
            self.assertTrue(z["x"] <= m["x"] <= z["x"] + z["w"] and z["y"] <= m["y"] <= z["y"] + z["h"], f"tag {k} outside the start zone")

    def test_task_points_keep_the_hardware_rover_off_the_walls(self):
        """Footprint at the task heading, before and after the dig advance, stays > the arrival tolerance (+ 0.1 m) from every wall."""
        from autonomy.config import load_config
        cfg = load_config(profile="hardware")
        L2, W2 = cfg["robot"]["length_m"] / 2, cfg["robot"]["width_m"] / 2
        adv = cfg["mission"]["excavate"]["advance_m"]
        tol = cfg["mission"]["point_arrival_tol_m"] + 0.1
        W, H = self.L["arena"]["width"], self.L["arena"]["height"]
        for name, p in self.L["tasks"].items():
            h = math.radians(p.get("heading_deg") or 0.0)                       # layout frame (y down): walls are symmetric
            c, s_ = math.cos(h), math.sin(h)
            room = 1e9
            for a in ((0.0, adv) if name == "excavate" else (0.0,)):
                cx, cy = p["x"] + c * a, p["y"] + s_ * a
                for dx, dy in ((L2, W2), (L2, -W2), (-L2, W2), (-L2, -W2)):
                    px, py = cx + c * dx - s_ * dy, cy + s_ * dx + c * dy
                    room = min(room, px, W - px, py, H - py)
            self.assertGreater(room, tol, f"task point {name}: a corner of the rover comes {room:.2f} m from a wall (needs > {tol:.2f})")

if __name__ == "__main__":
    unittest.main()

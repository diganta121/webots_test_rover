"""V7 terrain stack inside the core (INT-01 / INT-02), kinematic simulator, LiDAR OFF, depth on, terrain.enabled.
Flat floor: no phantom terrain obstacles. A rock: terrain stop points appear in front of it and the mission still goes around it.
Off: no terrain object, zero overhead. (Drops / slopes need the simulator terrain: tests/test_terrain_sim.py once merged.)"""
import os
import sys
import unittest

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
import tests  # noqa: F401,E402

import numpy as np  # noqa: E402

from autonomy.config import load_config  # noqa: E402
from autonomy.core import AutonomyCore  # noqa: E402
from autonomy.terrain.runtime import _planner_traversability_cfg  # noqa: E402
from autonomy.terrain.traversability import DEFAULTS as TRAVERSABILITY_DEFAULTS, merged  # noqa: E402
from tests.harness import run_mission, test_overrides  # noqa: E402


def _ov(rocks, goal, terrain=True):
    return {"features": {"lidar": False}, "depth": {"enabled": True}, "terrain": {"enabled": terrain},
            "tasks": {"g": dict(goal)}, "mission": {"tour": ["p:g"], "mode": "tour"}, "sim": {"obstacles": rocks, "craters": []}}


class SwitchTests(unittest.TestCase):
    def test_off_by_default_and_when_disabled(self):
        ov = test_overrides()
        ov["depth"] = {"enabled": True}
        ov["terrain"] = {"enabled": False}
        c = AutonomyCore(load_config(profile="webots", stage=6, overrides=ov))
        self.addCleanup(c.close)
        self.assertIsNone(c.terrain)

    def test_on_builds_the_stack(self):
        ov = test_overrides()
        ov["depth"] = {"enabled": True}
        ov["terrain"] = {"enabled": True}
        c = AutonomyCore(load_config(profile="webots", stage=6, overrides=ov))
        self.addCleanup(c.close)
        self.assertIsNotNone(c.terrain)


class PlannerShadowConfigTests(unittest.TestCase):
    def test_shorter_hidden_drop_span_only_applies_to_global_planner(self):
        cfg = {"terrain": {"planner_shadow_gap_m": 0.0}}
        planner_cfg = _planner_traversability_cfg(cfg)
        planner_params, _, _ = merged(planner_cfg["terrain"])
        local_params, _, _ = merged(cfg["terrain"])
        self.assertEqual(planner_params["shadow_gap_m"], 0.0)
        self.assertEqual(local_params["shadow_gap_m"], TRAVERSABILITY_DEFAULTS["shadow_gap_m"])
        self.assertEqual(cfg["terrain"]["planner_shadow_gap_m"], 0.0)


class FlatFloorTests(unittest.TestCase):
    def test_flat_floor_grows_no_terrain_obstacles(self):
        pts_max = []

        def hook(i, t, cfg, io, core, cmd):
            if core.terrain is not None:
                pts_max.append(len(core.terrain.safety_pts))
        r = run_mission(6, seed=1, secs=60, start=dict(x=1.5, y=2.5, yaw=0.0), overrides=_ov([], dict(x=6.0, y=2.5, yaw=0.0)), hook=hook)
        core = r["core"]
        self.assertEqual(r["state"], "DONE", r["reason"])
        self.assertGreater(core.terrain.emap.seen.sum(), 500)              # the map was built
        self.assertEqual(max(pts_max), 0, "phantom terrain stop points on a flat floor")
        lethal = core.terrain.lethal_world
        if lethal is not None:                                             # far from the walls, nothing lethal on the flat floor
            e = core.terrain.emap
            ix0, ix1 = int((2.0 - e.ox) / e.res), int((6.5 - e.ox) / e.res)
            iy0, iy1 = int((1.8 - e.oy) / e.res), int((3.2 - e.oy) / e.res)
            self.assertEqual(int(lethal[iy0:iy1, ix0:ix1].sum()), 0)


class RockTests(unittest.TestCase):
    def test_rock_shows_as_terrain_and_is_avoided(self):
        rock = dict(x=4.0, y=2.5, r=0.25, h=0.3)
        seen = []

        def hook(i, t, cfg, io, core, cmd):
            p = core.terrain.safety_pts
            if len(p):
                seen.append(float(np.hypot(p[:, 0], p[:, 1]).min()))
        r = run_mission(6, seed=2, secs=120, start=dict(x=2.0, y=2.5, yaw=0.0), overrides=_ov([rock], dict(x=6.0, y=2.5, yaw=0.0)), hook=hook)
        self.assertEqual(r["state"], "DONE", r["reason"])
        self.assertFalse(r["collided"])
        self.assertTrue(seen, "the rock never produced terrain stop points")
        self.assertTrue(r["core"].grid.terrain.any(), "no lethal terrain reached the planner grid")


if __name__ == "__main__":
    unittest.main()

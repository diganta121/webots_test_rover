"""Zone mission (mission.zones): excavation / dump given as offsets from the start pose, no tag search.  python -m unittest tests.test_zone_mission -v"""
import math
import os
import sys
import unittest

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
import tests  # noqa: F401,E402
from tests import IsolatedTest
from autonomy import mission
from autonomy.config import load_config
from tests.harness import test_overrides

ZONES = dict(enabled=True, excavation=dict(x_m=3.0, y_m=0.0, tol_m=0.5), dump=dict(x_m=0.5, y_m=2.0, tol_m=0.3),
             dig_shift_m=0.4, dig_shift_max_m=0.8)


def _cfg(zones=ZONES, cycles=4, start=dict(x=1.0, y=1.0, yaw=0.0)):
    ov = test_overrides(start)
    ov["mission"] = {"mode": "cycle", "cycles_total": cycles, "zones": dict(zones)}
    return load_config(profile="webots", stage=6, overrides=ov)


class ZoneMissionTests(IsolatedTest):
    def test_dig_offsets_alternate_and_clamp(self):
        zc = ZONES
        got = [mission.dig_offset(zc, n) for n in range(6)]
        self.assertEqual([round(g, 3) for g in got], [0.0, 0.4, -0.4, 0.8, -0.8, 0.8])

    def test_plan_shape_four_cycles(self):
        cfg = _cfg()
        plan = mission.default_plan(cfg, "cycle", True)
        self.assertEqual(len(plan), 16)
        self.assertEqual([s["kind"] for s in plan[:4]], ["goto_waypoint", "excavate", "goto_waypoint", "dump"])
        self.assertEqual(plan[0]["target"], "w:z_dig_0")
        self.assertEqual(plan[2]["target"], "w:z_dump")

    def test_waypoints_are_relative_to_the_start_pose(self):
        cfg = _cfg(start=dict(x=1.0, y=1.0, yaw=0.0))
        mission.default_plan(cfg, "cycle", True)
        w = cfg["waypoints"]
        self.assertAlmostEqual(w["z_dig_0"]["x"], 4.0)
        self.assertAlmostEqual(w["z_dig_0"]["y"], 1.0)
        self.assertAlmostEqual(w["z_dump"]["x"], 1.5)
        self.assertAlmostEqual(w["z_dump"]["y"], 3.0)
        # cycle 1 shifts to the left of the start -> excavation line (+y for travel along +x)
        self.assertAlmostEqual(w["z_dig_1"]["y"], 1.4)
        self.assertAlmostEqual(w["z_dig_2"]["y"], 0.6)

    def test_excavation_tolerance_and_dump_distance_only(self):
        cfg = _cfg()
        mission.default_plan(cfg, "cycle", True)
        w = cfg["waypoints"]
        self.assertGreaterEqual(w["z_dig_0"]["tol_m"], 0.5)
        self.assertEqual(w["z_dump"]["tol_m"], 0.3)
        self.assertIsNone(w["z_dump"]["yaw"])
        self.assertFalse(w["z_dump"]["pass_through"])

    def test_disabled_zones_keep_the_tag_plan(self):
        cfg = _cfg(zones=dict(ZONES, enabled=False))
        plan = mission.default_plan(cfg, "cycle", True)
        self.assertTrue(all(s["kind"] != "goto_waypoint" for s in plan))
        self.assertEqual(plan[0]["kind"], "goto")

    def test_tour_mode_ignores_zones(self):
        cfg = _cfg()
        plan = mission.default_plan(cfg, "tour", True)
        self.assertTrue(all(s["kind"] == "goto" for s in plan))


if __name__ == "__main__":
    unittest.main()

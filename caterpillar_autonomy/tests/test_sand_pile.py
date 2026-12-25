"""The sand a dump leaves behind in the simulators (autonomy/sim/pile.py, sim.pile).  python -m unittest tests.test_sand_pile -v"""
import math
import os
import sys
import types
import unittest

import numpy as np

sys.path.insert(0, os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), "tools"))
import tests  # noqa: F401,E402
import berm_score as B  # noqa: E402
import zone_eval as ZE  # noqa: E402
from autonomy.config import load_config  # noqa: E402
from autonomy.sim import pile as P  # noqa: E402
from autonomy.sim.kinsim import SimIO  # noqa: E402
from autonomy.types import DriveCommand  # noqa: E402
from tests import IsolatedTest  # noqa: E402
from tests.harness import test_overrides  # noqa: E402

DUMP_POSE = dict(x=1.0, y=1.85, yaw=-math.pi / 2)


def volume(p):
    return math.pi * p["r"] ** 2 * p["h"] / 3.0


class PileTests(IsolatedTest):
    def sim(self, enabled=True):
        ov = test_overrides(DUMP_POSE)
        ov["sim"].update(pile=dict(enabled=enabled), terrain=dict(enabled=True, preset="flat", clear_start_m=0.0))
        return SimIO(load_config(profile="webots", stage=6, overrides=ov), seed=1, start=DUMP_POSE)

    def dump(self, io, seq):
        io.apply(DriveCommand(mech_action="DUMP", mech_seq=seq))
        for _ in range(200):
            io.advance(0.05)
            io.read_frame()

    def test_volumes_add_and_far_dumps_stay_apart(self):
        one = P.add([], 1.0, 0.75, 0.15, 0.30)
        two = P.add(one, 1.1, 0.75, 0.15, 0.30)
        self.assertEqual(len(two), 1)
        self.assertAlmostEqual(volume(two[0]), 2 * volume(one[0]))
        self.assertAlmostEqual(two[0]["x"], 1.05)
        self.assertAlmostEqual(two[0]["h"] / two[0]["r"], 0.5)               # sand keeps its slope
        self.assertEqual(len(P.add(two, 3.0, 0.75, 0.15, 0.30)), 2)

    def test_the_pile_lies_under_the_bucket_and_the_depth_camera_sees_it(self):
        io = self.sim()
        T = io.sim.terrain
        before = self.depth(io)
        self.assertAlmostEqual(T.height(1.0, 0.75), 0.0, places=3)
        self.dump(io, 1)
        self.assertEqual(len(io.dumps.piles), 1)                             # one DONE = one pile, however often it is read
        reach = io.cfg["arm"]["dump"]["x_m"]
        self.assertAlmostEqual(T.height(1.0, 1.85 - reach), 0.15, delta=0.01)
        self.assertAlmostEqual(T.height(1.0, 1.85 - reach + 0.35), 0.0, places=3)
        after = self.depth(io)
        self.assertGreater(np.nanmax(np.where((before > 0) & (after > 0), before - after, 0.0)), 0.1)
        self.dump(io, 2)
        self.assertAlmostEqual(T.height(1.0, 1.85 - reach), 0.15 * 2 ** (1 / 3), delta=0.01)

    @staticmethod
    def depth(io):
        from autonomy.sim.kinsim import render_depth
        return np.nan_to_num(np.asarray(render_depth(io.sim).depth, float), posinf=0.0)

    def test_off_by_default(self):
        self.assertFalse(load_config(profile="webots")["sim"]["pile"]["enabled"])
        io = self.sim(enabled=False)
        self.dump(io, 1)
        self.assertEqual(io.dumps.piles, [])

    def test_webots_replaces_the_cone(self):
        from adapters.webots_io import WebotsIO
        placed, nodes = [], {}

        class Kids:
            def importMFNodeFromString(self, i, text):
                name = text.split()[1]
                nodes[name] = types.SimpleNamespace(remove=lambda: nodes.pop(name))
                placed.append(text)
        io = WebotsIO.__new__(WebotsIO)
        io._pile_nodes, io.log = [], lambda *a: None
        io.robot = types.SimpleNamespace(getFromDef=nodes.get, getRoot=lambda: types.SimpleNamespace(getField=lambda n: Kids()))
        for piles in (P.add([], 1.0, 0.75, 0.15, 0.3), P.add(P.add([], 1.0, 0.75, 0.15, 0.3), 1.0, 0.75, 0.15, 0.3)):
            io.dumps = types.SimpleNamespace(piles=piles)
            io._place_piles()
            self.assertEqual(list(nodes), ["SAND_PILE_0"])
        self.assertEqual(len(placed), 2)
        self.assertNotIn("boundingObject", placed[0])
        self.assertEqual(placed[0].count("{"), placed[0].count("}"))

    def test_the_case_option_keeps_the_course_and_tells_only_the_simulator(self):
        a, b = ZE.parse_case("easy3:9x5:real"), ZE.parse_case("easy3:9x5:pile:real")
        self.assertEqual(a["rng_name"], b["rng_name"])
        self.assertIn("pile", b["opts"])

    def test_score_says_how_near_the_rover_came(self):
        p = B.params(load_config(profile="webots"), 9.0, 5.0)
        pose = (1.0, 1.85, -math.pi / 2)
        rows = [dict(t=0.0, state="GOTO", truth=pose), dict(t=1.0, state="DUMP", truth=pose), dict(t=13.0, state="DUMP", truth=pose), dict(t=13.1, state="GOTO", truth=pose)]
        self.assertAlmostEqual(B.score(rows, p)["pile_clear_m"], p["dump"][0] - p["body"][0] - 0.30, places=2)
        rows.append(dict(t=20.0, state="GOTO", truth=(1.0, 0.75, 0.0)))
        self.assertLess(B.score(rows, p)["pile_clear_m"], 0.0)
        self.assertIsNone(B.score(rows[:1], p)["pile_clear_m"])


if __name__ == "__main__":
    unittest.main()

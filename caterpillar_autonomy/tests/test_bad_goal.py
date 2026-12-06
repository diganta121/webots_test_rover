"""A stand-off point from a far tag that lies outside the arena (navigator._plan_avoid / _goal_for_plan).

Found in the depth_yolo sim (seeds 3, 5): a tag seen ~5.4 m away gives a stand-off ~1.1 m off, e.g. (1.2, 5.3), beyond the north wall (arena y
0..5). A* returned None, the no-path clock ran to NO_PATH (mission FAULT 'no path around obstacle') although the map stand-off (0.8, 4.0) was
reachable. Now: map stand-off known -> plan to it; not known -> do not plan and do not start the clock (a bad goal is not 'no path')."""
import math
import os
import sys
import unittest

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
import tests  # noqa: F401,E402
from autonomy import navigator as nv  # noqa: E402
from autonomy.mathutil import Pose2D  # noqa: E402
from tests.test_potential import make_grid  # noqa: E402

OFF = {"distance_m": 1.0, "lateral_m": 0.0}
MARKER = {"x": 0.8, "y": 5.0, "normal_yaw": -math.pi / 2}         # on the north wall, facing south: the map stand-off is (0.8, 4.0)


def setup(cam_goal, map_ok=True):
    g, cfg = make_grid()
    g.set_prior(cfg, rocks=False, poles=False)
    g._dirty()
    n = nv.Navigator(cfg)
    n.begin(0, OFF)
    pose = Pose2D(1.0, 1.5, math.pi / 2)
    n.tr.S = pose.to_robot(cam_goal)
    n.tr.valid, n.tr.src = True, "vision"
    events = []
    n.log = lambda *a, **k: events.append(a[0])
    c = nv.make_ctx(t=10.0, pose=pose, grid=g, map_ok=map_ok, marker=MARKER if map_ok else None, avoid_ok=True)
    return n, c, events


class BadGoalTests(unittest.TestCase):
    def test_goal_outside_the_arena_plans_to_the_map_standoff(self):
        n, c, events = setup((1.2, 5.3))
        self.assertTrue(n._plan_avoid(c))
        end = n.follower.path[-1]
        self.assertLess(math.hypot(end[0] - 0.8, end[1] - 4.0), 0.3, end)
        self.assertIsNone(n.nopath_t0)
        self.assertEqual(len(events), 1)
        self.assertIn("map stand-off", events[0])

    def test_goal_outside_without_a_map_standoff_does_not_start_the_nopath_clock(self):
        n, c, events = setup((1.2, 5.3), map_ok=False)
        self.assertFalse(n._plan_avoid(c))
        self.assertIsNone(n.nopath_t0)
        self.assertEqual(len(events), 1)
        c.t += 1.0
        n._plan_avoid(c)
        self.assertEqual(len(events), 1, "the event is rate-limited (approach.bad_goal_log_s)")

    def test_ordinary_goal_is_planned_as_before(self):
        n, c, events = setup((1.0, 3.5))
        self.assertTrue(n._plan_avoid(c))
        end = n.follower.path[-1]
        self.assertLess(math.hypot(end[0] - 1.0, end[1] - 3.5), 0.3, end)
        self.assertEqual(events, [])


if __name__ == "__main__":
    unittest.main()

"""The back-off livelock (tools/fuzz_core.py --gen 2 --replay 28, FINDINGS_FUZZ.md): a goal point that lies inside a rock has no path. The
navigator went MAP (blocked) -> AVOID (back off into the wall behind, "obstacle behind" stops it, the back-off only ended by its 6 s
time-out) -> an EMPTY path counted as "went around the obstacle" -> MAP -> blocked ... for the rest of the run. NO_PATH was set but
overwritten in the same cycle, so the mission never heard of it.
Wanted: no endless cycle; the mission faults "no path around obstacle" after about lidar.avoid_timeout_s; the back-off stops as soon as
the rear is blocked; a reachable goal behind a rock is still reached."""
import math
import os
import sys
import unittest

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
import tests  # noqa: F401,E402

from tests.harness import run_mission  # noqa: E402


def _run(goal, rocks, start, secs=90, hook=None):
    ov = {"tasks": {"g": dict(goal)}, "mission": {"tour": ["p:g"], "mode": "tour"},
          "sim": {"obstacles": rocks, "craters": []}}
    return run_mission(5, seed=1, secs=secs, start=start, overrides=ov, hook=hook)


def _modes(core):
    return [e["to"] for e in core.timeline.ring if e["which"] == "nav"]


class LivelockTests(unittest.TestCase):
    def test_goal_inside_a_rock_faults_instead_of_cycling(self):
        rock = dict(x=5.0, y=2.5, r=0.3, h=0.3)
        r = _run(dict(x=5.0, y=2.5, yaw=0.0), [rock], dict(x=2.0, y=2.5, yaw=0.0))
        self.assertEqual(r["state"], "FAULT", r["reason"])
        self.assertIn("no path", r["reason"])
        self.assertFalse(r["collided"])
        m = _modes(r["core"])
        self.assertLessEqual(m.count("AVOID"), 4, m)                   # was one AVOID every 6-8 s for the whole run
        self.assertLess(r["t"], 60.0)

    def test_back_off_stops_when_the_rear_is_blocked(self):
        # rover facing a rock with the north wall right behind it; the goal is inside the rock
        rock = dict(x=3.0, y=4.15, r=0.25, h=0.3)
        backs = []

        def hook(i, t, cfg, io, core, cmd):
            if core.nav.mode == "AVOID" and core.safety.info.get("limit") == "obstacle behind":
                backs.append(t)
        r = _run(dict(x=3.0, y=4.15, yaw=0.0), [rock], dict(x=3.0, y=4.6, yaw=-math.pi / 2), secs=60, hook=hook)
        self.assertFalse(r["collided"])
        # blocked rear ends the back-off at once: never seconds of standing against "obstacle behind"
        runs, cur = [], 0
        for a, b in zip(backs, backs[1:]):
            cur = cur + 1 if b - a < 0.06 else 0
            runs.append(cur)
        self.assertLess(max(runs or [0]) * 0.05, 1.0, "stood > 1 s backing into the wall")
        self.assertEqual(r["state"], "FAULT", r["reason"])

    def test_reachable_goal_behind_a_rock_is_still_reached(self):
        rock = dict(x=4.0, y=2.5, r=0.3, h=0.3)
        r = _run(dict(x=5.5, y=2.5, yaw=0.0), [rock], dict(x=2.0, y=2.5, yaw=0.0))
        self.assertEqual(r["state"], "DONE", r["reason"])
        self.assertFalse(r["collided"])


if __name__ == "__main__":
    unittest.main()

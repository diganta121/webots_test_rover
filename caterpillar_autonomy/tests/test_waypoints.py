"""A10: waypoints and routes (Setup tab) used by the mission (goto_waypoint / follow_route steps, 'Drive route now').
python -m unittest tests.test_waypoints -v"""
import json
import math
import os
import sys
import tempfile
import unittest

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
import tests  # noqa: F401,E402
from tests import IsolatedTest
from autonomy.config import load_config
from autonomy.mission import validate_plan
from autonomy.world import WorldMap
from tests.apprun import SimApp
from tests.harness import run_mission, test_overrides

START = dict(x=2.0, y=1.5, yaw=0.0)
WPS = {"wp1": dict(x=3.5, y=1.5, yaw=None, tol_m=0.25, pass_through=False),
       "wp2": dict(x=3.5, y=3.0, yaw=None, tol_m=0.3, pass_through=True),
       "wp3": dict(x=2.0, y=3.0, yaw=math.pi, tol_m=0.25, pass_through=False)}


def _setup(plan):
    def fn(cfg, io, core):
        cfg["waypoints"] = {k: dict(v) for k, v in WPS.items()}
        cfg["routes"] = {"loop": ["wp1", "wp2", "wp3"]}
        cfg["mission"]["plan"] = plan
        core.mission.reload_plan()
    return fn


class ValidationTests(IsolatedTest):
    def _cfg(self, stage=4):
        cfg = load_config(profile="webots", stage=stage, overrides=test_overrides(START))
        cfg["waypoints"] = {k: dict(v) for k, v in WPS.items()}
        cfg["routes"] = {"loop": ["wp1", "wp2"], "empty": []}
        return cfg

    def test_unknown_names_are_rejected(self):
        cfg = self._cfg()
        self.assertEqual(validate_plan(cfg, [dict(kind="goto_waypoint", target="w:wp1"), dict(kind="follow_route", target="r:loop")]), [])
        e = validate_plan(cfg, [dict(kind="goto_waypoint", target="w:nope")])
        self.assertTrue(e and "unknown waypoint" in e[0]["msg"], e)
        e = validate_plan(cfg, [dict(kind="follow_route", target="r:nope")])
        self.assertTrue(e and "unknown route" in e[0]["msg"], e)
        e = validate_plan(cfg, [dict(kind="follow_route", target="r:empty")])
        self.assertTrue(e and "no waypoints" in e[0]["msg"], e)
        e = validate_plan(cfg, [dict(kind="goto_waypoint", target="wp1")])
        self.assertTrue(e, "a waypoint target must look like w:<name>")

    def test_needs_the_pose_filter(self):
        e = validate_plan(self._cfg(stage=2), [dict(kind="goto_waypoint", target="w:wp1")])
        self.assertTrue(any("pose filter" in x["msg"] for x in e), e)


class WorldTests(IsolatedTest):
    def _world(self, flip_h=False, flip_v=False):
        cfg = {"memory": {"dir": tempfile.mkdtemp(prefix="wp_data_"), "use_saved_layout": True}, "world": {"arena_file": "config/arena.yaml"}}
        w = WorldMap.load(cfg)
        w.flip_h, w.flip_v = flip_h, flip_v
        return cfg, w

    def test_round_trip_save_and_load(self):
        cfg, w = self._world()
        a = w.add_waypoint(1.0, 1.0)
        b = w.add_waypoint(3.0, 2.0)
        self.assertEqual((a, b), ("wp1", "wp2"))
        w.set_waypoint("wp1", heading_deg=90, tol_m=0.4, pass_through=True)
        w.set_waypoint("wp2", new_name="dig")
        w.set_route("to_dig", ["wp1", "dig", "ghost"])
        self.assertEqual(w.L["routes"]["to_dig"], ["wp1", "dig"])
        w.save(cfg)
        w2 = WorldMap.load(cfg)
        self.assertEqual(sorted(w2.L["waypoints"]), ["dig", "wp1"])
        self.assertEqual(w2.L["routes"]["to_dig"], ["wp1", "dig"])
        self.assertTrue(w2.L["waypoints"]["wp1"]["pass_through"])
        w2.del_waypoint("wp1")
        self.assertEqual(w2.L["routes"]["to_dig"], ["dig"])

    def test_flip_keeps_waypoints_in_the_right_place(self):
        cfg, w = self._world()
        w.add_waypoint(1.5, 1.0)                                  # display frame, no flip
        w.set_waypoint("wp1", heading_deg=0)
        w.flip_h = True                                           # the real arena is mirrored: the same layout point is now at W - x
        d = w.display_json()["waypoints"]["wp1"]
        self.assertAlmostEqual(d["x"], w.W - 1.5)
        self.assertAlmostEqual(d["y"], 1.0)
        self.assertAlmostEqual(abs(d["heading_deg"]), 180.0)
        i = w.waypoints_internal()["wp1"]
        self.assertAlmostEqual(i["x"], w.W - 1.5)
        self.assertAlmostEqual(i["y"], w.H - 1.0)                 # internal frame: y up
        w.set_waypoint("wp1", x=2.0, y=2.0)                        # an edit in the flipped display frame lands there
        d = w.display_json()["waypoints"]["wp1"]
        self.assertAlmostEqual((d["x"], d["y"]), (2.0, 2.0))

    def test_corrupt_data_is_ignored(self):
        cfg, w = self._world()
        with open(os.path.join(WorldMap.data_dir(cfg), "layout.json"), "w") as f:
            json.dump(dict(start_pose=w.L["start_pose"], tasks={}, berm=w.L["berm"], markers={}, obstacles=[],
                           waypoints={"ok": dict(x=1, y=2), "bad": "text", "bad2": dict(x="a")}, routes={"r": ["ok", "bad"], "x": 5}), f)
        w2 = WorldMap.load(cfg)
        self.assertEqual(list(w2.L["waypoints"]), ["ok"])
        self.assertEqual(w2.L["routes"], {"r": ["ok"]})


class DrivingTests(IsolatedTest):
    def _run(self, plan, secs=150):
        visits = []

        def setup(cfg, io, core):
            _setup(plan)(cfg, io, core)
            real = core.nav.begin

            def spy(target, *a, **k):                                   # the switch to the NEXT target = the previous one was reached
                n = core.nav
                if isinstance(n.target, str) and n.target.startswith("w:"):
                    w = cfg["waypoints"][n.target[2:]]
                    visits.append((n.target, math.hypot(io.sim.x - w["x"], io.sim.y - w["y"]), abs(io.sim.v_true), n.arrived_by))
                return real(target, *a, **k)
            core.nav.begin = spy

        def hook(i, t, cfg, io, core, cmd):
            if core.mission.state == "DONE" and core.nav.mode == "ARRIVED" and not any(v[0] == core.nav.target for v in visits[-1:]):
                w = cfg["waypoints"][core.nav.target[2:]]
                visits.append((core.nav.target, math.hypot(io.sim.x - w["x"], io.sim.y - w["y"]), abs(io.sim.v_true), core.nav.arrived_by))
        r = run_mission(stage=4, secs=secs, start=START, setup=setup, hook=hook, overrides={"mission": {"mode": "tour"}},
                        stop_when=lambda core, io: core.mission.state in ("DONE", "FAULT"))
        return r, visits

    def test_follow_route_visits_the_waypoints_in_order(self):
        r, visits = self._run([dict(kind="follow_route", target="r:loop")])
        self.assertEqual(r["state"], "DONE", r["reason"])
        order = [v[0] for v in visits]
        self.assertEqual(order, ["w:wp1", "w:wp2", "w:wp3"], visits)
        for target, err, speed, how in visits:
            tol = WPS[target[2:]]["tol_m"]
            self.assertLess(err, tol + 0.2, (target, err))

    def test_pass_through_does_not_stop(self):
        r, visits = self._run([dict(kind="follow_route", target="r:loop")])
        by = {v[0]: v for v in visits}
        self.assertEqual(by["w:wp2"][3], "pass-through")
        self.assertGreater(by["w:wp2"][2], 0.05, "the rover should still be moving when it switches away from a pass-through waypoint")
        self.assertIn(by["w:wp1"][3], ("point", "vision", "map"))              # a normal waypoint is not a pass-through

    def test_goto_waypoint_step_then_task_goes_on(self):
        r, visits = self._run([dict(kind="goto_waypoint", target="w:wp3"), dict(kind="goto_waypoint", target="w:wp1")])
        self.assertEqual(r["state"], "DONE", r["reason"])
        self.assertEqual([v[0] for v in visits], ["w:wp3", "w:wp1"])

    def test_narrative_names_the_route_progress(self):
        texts = []

        def hook(i, t, cfg, io, core, cmd):
            if core.mission.route and core.status.get("narrative"):
                texts.append(core.status["narrative"])
        run_mission(stage=4, secs=40, start=START, setup=_setup([dict(kind="follow_route", target="r:loop")]), hook=hook, overrides={"mission": {"mode": "tour"}})
        self.assertTrue(any(t.startswith("Route loop: waypoint 1/3 (wp1)") for t in texts), texts[:3])
        self.assertTrue(any("m to go" in t for t in texts))

    def test_drive_route_now_is_refused_in_manual_and_estop(self):
        sa = SimApp(stage=4, speed=40, start=START).start()
        try:
            sa.wait_sim(0.5)
            sa.app.cfg["waypoints"] = {k: dict(v) for k, v in WPS.items()}
            sa.app.cfg["routes"] = {"loop": ["wp1", "wp2"]}
            sa.core.estop = True
            self.assertFalse(sa.app.command("drive_route", "loop"))
            sa.core.estop = False
            self.assertFalse(sa.app.command("drive_route", "nope"))
            self.assertTrue(sa.app.command("drive_route", "loop"))
            self.assertTrue(sa.core.mission.running)
            self.assertEqual(sa.core.mission.plan[0]["kind"], "follow_route")
        finally:
            sa.stop()


if __name__ == "__main__":
    unittest.main()

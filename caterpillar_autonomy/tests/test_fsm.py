"""A3: editable mission plan, recovery order, state-machine spec and the Behaviour tab API.  python -m unittest tests.test_fsm -v"""
import json
import os
import socket
import sys
import unittest
import urllib.request

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
import tests  # noqa: F401,E402
from tests import IsolatedTest
from autonomy.config import load_config
from autonomy.mission import default_plan, plan_tuples, validate_plan
from tests.apprun import SimApp
from tests.harness import front_of_cfg, run_mission, test_overrides


def _old_plan(cfg, mode, mech_on):
    """The implicit plan of v4 (mission._build_plan before A3), reproduced here so the comparison does not depend on the new code."""
    mc = cfg["mission"]
    if mode == "tour":
        return [("goto", i) for i in mc["tour"]]
    r, out = mc["roles"], []
    for _ in range(mc["cycles_total"] if mech_on else 1):
        out += [("goto", r["excavation"]), ("excavate", r["excavation"]), ("goto", r["dump"]), ("dump", r["dump"])]
    return out


class PlanTests(IsolatedTest):
    def test_default_plan_equals_the_old_plan(self):
        for stage, mode in ((1, "tour"), (6, "cycle"), (4, "cycle")):
            cfg = load_config(profile="webots", stage=stage, overrides=test_overrides())
            mech = cfg["features"]["mechanism"]
            m = "cycle" if mech else "tour"
            self.assertEqual(plan_tuples(default_plan(cfg, "auto", mech)), _old_plan(cfg, m, mech), (stage, mode))
        cfg = load_config(profile="webots", stage=4, overrides=dict(test_overrides(), mission={"mode": "tour", "tour": [2, 0, "p:dump"]}))
        self.assertEqual(plan_tuples(default_plan(cfg)), [("goto", 2), ("goto", 0), ("goto", "p:dump")])

    def test_invalid_plans_are_rejected(self):
        cfg = load_config(profile="webots", stage=4, overrides=test_overrides())
        ok = [dict(kind="goto", target=1, distance_m=1.2), dict(kind="pause", pause_s=2), dict(kind="goto", target="p:start")]
        self.assertEqual(validate_plan(cfg, ok), [])
        bad = {
            "empty": [],
            "unknown tag": [dict(kind="goto", target=99)],
            "unknown point": [dict(kind="goto", target="p:nowhere")],
            "no target": [dict(kind="goto")],
            "bad kind": [dict(kind="fly", target=1)],
            "negative pause": [dict(kind="pause", pause_s=-1)],
            "huge advance": [dict(kind="excavate", target=2, advance_m=9)],
            "not a number": [dict(kind="goto", target=1, distance_m="far")],
        }
        for name, plan in bad.items():
            self.assertTrue(validate_plan(cfg, plan), name)
        cfg1 = load_config(profile="webots", stage=1, overrides=test_overrides())
        e = validate_plan(cfg1, [dict(kind="goto", target="p:start")])
        self.assertTrue(any("pose filter" in x["msg"] for x in e), e)

    def test_an_edited_plan_runs(self):
        start = front_of_cfg(1, 3.0)
        plan = [dict(kind="goto", target=1, distance_m=1.5), dict(kind="pause", pause_s=1.0), dict(kind="goto", target=1, distance_m=0.8)]
        r = run_mission(stage=4, secs=90, start=start, overrides={"mission": {"mode": "tour", "plan": plan}})
        self.assertEqual(r["state"], "DONE", r["reason"])
        self.assertEqual(len(r["arrivals"]), 2)
        import math
        m = r["io"].sim.truth_markers[1]
        n = (math.cos(m["normal_yaw"]), math.sin(m["normal_yaw"]))
        s = r["io"].sim
        d_end = math.hypot(s.x - m["x"], s.y - m["y"])
        self.assertAlmostEqual(d_end, 0.8, delta=0.25)                                 # the last step's own distance_m was used

    def test_invalid_saved_plan_falls_back_to_the_generated_one(self):
        r = run_mission(stage=4, secs=60, start=front_of_cfg(1, 2.5), overrides={"mission": {"mode": "tour", "tour": [1], "plan": [dict(kind="goto", target=77)]}})
        self.assertEqual(r["state"], "DONE", r["reason"])
        self.assertTrue(r["core"].mission.plan_error)


class RecoveryOrderTests(IsolatedTest):
    def _spots(self, order):
        """Which kind of spot does the search pick first for a given recovery order?"""
        from autonomy import navigator as nv
        cfg = load_config(profile="webots", stage=4, overrides=dict(test_overrides(front_of_cfg(1, 2.5)), search={"recovery_order": order}))
        n = nv.Navigator(cfg)
        return n

    def test_order_is_followed_and_bad_lists_fall_back(self):
        n = self._spots(["explore", "vantage"])
        self.assertEqual(n.recovery_order(), ["explore", "vantage"])
        self.assertEqual(self._spots(["nonsense"]).recovery_order(), ["vantage", "open_space", "explore", "step_move"])

    def test_step_move_off_and_no_spot_ends_not_found(self):
        from autonomy import navigator as nv
        cfg = load_config(profile="webots", stage=4, overrides=dict(test_overrides(front_of_cfg(1, 2.5)), search={"recovery_order": ["vantage"]}))
        n = nv.Navigator(cfg)
        c = nv.make_ctx(t=0.0, dt=0.05, planner=None)
        n.begin(1, {"distance_m": 1.0})
        n._new_search(c)
        n._recover(c)
        self.assertEqual(n.mode, nv.NOT_FOUND)


class BehaviourApiTests(IsolatedTest):
    def test_fsm_state_and_actions(self):
        sa = SimApp(stage=4, speed=20, start=front_of_cfg(1, 3.0)).start()
        try:
            sa.wait_sim(0.5)
            app = sa.app
            f = app.fsm_state()
            ids = {n["id"] for n in f["nav"]["nodes"]}
            for needed in ("VISUAL", "MAP", "BLIND", "ALIGN", "AVOID", "ARRIVED", "NO_PATH", "RETRACE", "SEARCH_AIM", "SEARCH_DWELL", "SEARCH_SWEEP", "RECOVER_MOVE", "NOT_FOUND"):
                self.assertIn(needed, ids)
            for e in f["nav"]["edges"]:
                self.assertIn(e["frm"], ids)
                self.assertIn(e["to"], ids)
                for p in e["params"]:
                    self.assertIn(p, f["values"], p)
            self.assertEqual(f["live"]["mission_state"], "STOPPED")
            self.assertEqual(f["recovery"]["order"], ["vantage", "open_space", "explore", "step_move"])
            self.assertEqual(len(f["plan"]["steps"]), len(f["mission"]["nodes"]) - 5)
            # thresholds: range checked, spin cap can never exceed 720
            self.assertTrue(app.fsm_action(dict(action="param", path="approach.turn_only_deg", value=50))["ok"])
            self.assertEqual(app.cfg["approach"]["turn_only_deg"], 50)
            self.assertFalse(app.fsm_action(dict(action="param", path="approach.turn_only_deg", value=500))["ok"])
            self.assertFalse(app.fsm_action(dict(action="param", path="search.spin_cap_deg", value=1000))["ok"])
            app.fsm_action(dict(action="param", path="search.spin_cap_deg", value=720))
            self.assertLessEqual(app.cfg["search"]["spin_cap_deg"], 720)
            app.set_param("search.spin_cap_deg", 5000, persist=False)
            self.assertLessEqual(app.cfg["search"]["spin_cap_deg"], 720)                 # the set_param path is clamped too
            sa.wait_sim(0.3)
            self.assertLessEqual(app.core.nav.guard.cap, 720 * 3.1416 / 180 + 1e-9)
            self.assertFalse(app.fsm_action(dict(action="recovery_order", order=[]))["ok"])
            self.assertTrue(app.fsm_action(dict(action="recovery_order", order=["explore", "step_move"]))["ok"])
            self.assertEqual(app.cfg["search"]["recovery_order"], ["explore", "step_move"])
            # plan: validate / apply / save / revert
            good = [dict(kind="goto", target=1), dict(kind="pause", pause_s=1)]
            self.assertFalse(app.fsm_action(dict(action="plan_apply", plan=[dict(kind="goto", target=42)]))["ok"])
            r = app.fsm_action(dict(action="plan_apply", plan=good))
            self.assertTrue(r["ok"], r)
            self.assertEqual(len(app.core.mission.plan), 2)
            r = app.fsm_action(dict(action="plan_save", plan=good))
            self.assertTrue(r["ok"])
            import yaml
            from autonomy.config import user_config_dir
            with open(os.path.join(user_config_dir(), "user_overrides.yaml"), encoding="utf-8") as fh:
                saved = yaml.safe_load(fh)
            self.assertEqual(saved["webots"]["mission"]["plan"], good)
            self.assertTrue(app.fsm_action(dict(action="plan_revert"))["ok"])
            self.assertIsNone(app.cfg["mission"]["plan"])
            self.assertEqual(len(app.core.mission.plan), 3)
            # apply is refused while the mission runs
            app.command("start")
            r = app.fsm_action(dict(action="plan_apply", plan=good))
            self.assertFalse(r["ok"])
        finally:
            sa.stop()

    def test_http(self):
        with socket.socket() as so:
            so.bind(("127.0.0.1", 0))
            port = so.getsockname()[1]
        sa = SimApp(stage=4, speed=10, overrides={"dashboard": {"enabled": True, "port": port}})
        sa.app.cfg["dashboard"]["enabled"] = True
        sa.app.start_dashboard()
        sa.start()
        base = f"http://127.0.0.1:{port}"
        try:
            sa.wait_sim(1.0)
            f = json.loads(urllib.request.urlopen(base + "/api/fsm", timeout=10).read())
            self.assertIn("nav", f)
            req = urllib.request.Request(base + "/api/fsm", data=json.dumps(dict(action="plan_validate", plan=[])).encode(), headers={"Content-Type": "application/json"})
            r = json.loads(urllib.request.urlopen(req, timeout=10).read())
            self.assertFalse(r["ok"])
        finally:
            sa.app.dashboard.stop()
            sa.stop()


if __name__ == "__main__":
    unittest.main()

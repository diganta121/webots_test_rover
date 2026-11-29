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
            from autonomy.fsm_spec import expand
            for e in f["nav"]["edges"]:
                for a, b in expand(e):
                    self.assertIn(a, ids)
                    self.assertIn(b, ids)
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


# ------------------------------------------------------------------------------------------------------------------------------
# The Behaviour tab can not drift from the code: the spec is checked against the source of navigator.py / mission.py.
ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
# upper-case string literals of navigator.py / mission.py that are NOT states: log levels, turn directions, mechanism commands / results
NOT_STATES = {"INFO", "WARN", "ERROR", "DEBUG", "CCW", "CW", "HELLO", "ARM_UP", "ARM_DOWN", "DUMP"}


def _parse(name):
    import ast
    with open(os.path.join(ROOT, "autonomy", name), encoding="utf-8") as fh:
        return ast.parse(fh.read())


def _module_strings(tree):
    """{NAME: 'VALUE'} for every module-level assignment of upper-case string constants (also tuple unpacking)."""
    import ast
    out = {}
    for node in tree.body:
        if not isinstance(node, ast.Assign):
            continue
        for tgt in node.targets:
            pairs = list(zip(tgt.elts, node.value.elts)) if isinstance(tgt, ast.Tuple) and isinstance(node.value, ast.Tuple) else [(tgt, node.value)]
            for a, b in pairs:
                if isinstance(a, ast.Name) and isinstance(b, ast.Constant) and isinstance(b.value, str) and a.id.isupper():
                    out[a.id] = b.value
    return out


def _assigned_states(tree, consts, setters, attrs):
    """Every state value a line of code can give: self.<attr> = X, <setter>(X, ...), .update(state=X) / dict(state=X): the names that
    resolve to a module constant and the string literals found inside the value expression."""
    import ast
    found = set()

    def values(expr):
        for n in ast.walk(expr):
            if isinstance(n, ast.Name) and n.id in consts:
                found.add(consts[n.id])
            elif isinstance(n, ast.Constant) and isinstance(n.value, str) and n.value.isupper() and n.value not in NOT_STATES:
                found.add(n.value)
    for n in ast.walk(tree):
        if isinstance(n, ast.Assign):
            for tgt in n.targets:
                for t in (tgt.elts if isinstance(tgt, ast.Tuple) else [tgt]):
                    if isinstance(t, ast.Attribute) and t.attr in attrs and isinstance(t.value, ast.Name) and t.value.id == "self":
                        values(n.value)
        elif isinstance(n, ast.Call):
            f = n.func
            if isinstance(f, ast.Attribute) and f.attr in setters and n.args:
                values(n.args[0])
            for kw in n.keywords:
                if kw.arg == "state":
                    values(kw.value)
    return found


class SpecCompletenessTests(unittest.TestCase):
    def test_every_navigator_state_is_a_node_with_an_edge_into_it(self):
        import ast
        from autonomy import fsm_spec as fs
        tree = _parse("navigator.py")
        consts = _module_strings(tree)
        state_consts = {k: v for k, v in consts.items() if v.isupper() and v not in NOT_STATES}
        ids = {n["id"] for n in fs.nav_spec()["nodes"]}
        self.assertIn("MOVE_TURN", state_consts.values())                           # the literal that used to be missing
        self.assertEqual(sorted(v for v in state_consts.values() if v not in ids), [], "navigator.py has states that fsm_spec.py does not draw")
        # every upper-case string literal of the file is a drawn state or a known non-state
        lits = {n.value for n in ast.walk(tree) if isinstance(n, ast.Constant) and isinstance(n.value, str) and n.value.isupper() and len(n.value) > 2}
        self.assertEqual(sorted(v for v in lits if v not in ids and v not in NOT_STATES), [])
        # every state a line of code can assign (mode / sub-state) has an edge into it
        assigned = _assigned_states(tree, state_consts, {"_go", "_sub"}, {"mode"})
        into = {b for (_, b) in fs.nav_pairs()}
        self.assertEqual(sorted(a for a in assigned if a not in into and a != "IDLE"), [], "a state the code can assign has no edge into it")   # IDLE: the initial state
        self.assertTrue({"MOVE_TURN", "GOTO_SPOT", "RECOVER_MOVE", "SEARCH_TURN", "TURN_FAULT", "RETRACE"} <= assigned, assigned)

    def test_every_mission_state_is_a_node_with_an_edge_into_it(self):
        from autonomy import fsm_spec as fs
        tree = _parse("mission.py")
        consts = _module_strings(tree)
        states = {v for k, v in consts.items() if k != "MAX_PLAN_STEPS" and v.isupper()}
        ids = {n["id"] for n in fs.mission_states_spec()["nodes"]}
        self.assertEqual(sorted(v for v in states if v not in ids), [])
        assigned = _assigned_states(tree, {k: v for k, v in consts.items() if v in ids}, {"_set", "_to"}, {"state"})
        into = {b for (_, b) in fs.mission_pairs()}
        self.assertEqual(sorted(a for a in assigned if a in ids and a not in into), [])
        self.assertTrue({"GOTO", "PAUSE", "EXC_ARM_DOWN", "EXC_ADVANCE", "EXC_ARM_UP", "EXC_RETREAT", "SETTLE", "DUMP", "DONE", "FAULT", "MANUAL",
                         "RECOVER_ARM", "STOPPED"} <= ids)

    def test_node_function_covers_every_mode_and_sub_state(self):
        """Navigator.node() must give a spec node for every (mode, search sub-state) the navigator can be in."""
        from autonomy import fsm_spec as fs
        from autonomy import navigator as nv
        cfg = load_config(profile="webots", stage=4, overrides=test_overrides())
        n = nv.Navigator(cfg)
        ids = {x["id"] for x in fs.nav_spec()["nodes"]}
        names = ("IDLE", "DWELL", "TURN", "RMOVE", "VISUAL", "BLIND", "MAP", "ALIGN", "AVOID", "ARRIVED", "NOT_FOUND", "NO_PATH", "TURN_FAULT", "AIM", "SWEEP", "RETRACE")
        modes = [getattr(nv, k) for k in names]
        subs = [None, nv.RETRACE, nv.AIM, nv.DWELL, nv.SWEEP, nv.TURN, nv.MOVE_TURN, nv.RMOVE, nv.GOTO_SPOT]
        for m in modes:
            for sub in subs:
                n.mode, n.search = m, (None if sub is None else dict(state=sub))
                self.assertIn(n.node(), ids, (m, sub))
        for sub in subs[1:]:                                                      # inside a search the sub-state decides
            n.mode, n.search = nv.RMOVE, dict(state=sub)
            self.assertEqual(n.node(), sub)

    def test_edges_are_consistent(self):
        import re
        from autonomy import fsm_spec as fs
        from autonomy.app import get_path
        spec = fs.nav_spec()
        ids = {n["id"] for n in spec["nodes"]}
        eids = [e["id"] for e in spec["edges"]]
        self.assertEqual(len(eids), len(set(eids)))
        for n in spec["nodes"]:
            self.assertTrue(len(n["desc"]) > 20, n["id"])                             # one plain line of what the rover does there
        touched = set()
        for e in spec["edges"]:
            self.assertTrue(e["label"], e["id"])
            for a, b in fs.expand(e):
                self.assertIn(a, ids, e["id"])
                self.assertIn(b, ids, e["id"])
                touched |= {a, b}
        self.assertEqual(sorted(ids - touched), [])                                   # no node without an edge
        known = set(fs.NAV_PARAMS) | set(fs.label_paths())
        cfg = load_config(profile="webots", stage=4, overrides=test_overrides())
        for e in spec["edges"] + fs.mission_states_spec()["edges"]:
            for p in e["params"] + re.findall(r"\{([^}]+)\}", e["label"]):
                self.assertIn(p, known, (e["id"], p))
                self.assertIsNotNone(get_path(cfg, p), p)
        m = fs.mission_states_spec()
        mids = {n["id"] for n in m["nodes"]}
        for e in m["edges"]:
            for a, b in fs._expand_m(e):
                self.assertIn(a, mids)
                self.assertIn(b, mids)


class TimelineUnitTests(unittest.TestCase):
    def test_ring_of_200_and_cursor(self):
        from autonomy.timeline import Timeline
        tl = Timeline()
        for i in range(250):
            tl.now = i * 0.1
            tl.add("nav", "A", "B", f"n{i}")
        self.assertEqual(tl.ring.maxlen, 200)
        got, lost = tl.since(0)
        self.assertEqual((len(got), lost, got[0]["seq"], got[-1]["seq"]), (200, 50, 51, 250))
        got, lost = tl.since(240)
        self.assertEqual(([e["seq"] for e in got], lost), (list(range(241, 251)), 0))
        self.assertEqual(tl.since(250), ([], 0))
        self.assertEqual(len(tl.since(9999)[0]), 200)                                 # a cursor from another timeline starts again


def _timeline_run(secs=150, reveal_at=45.0):
    """A search that has to recover: the tag is hidden for the first `reveal_at` s (the order vantage, step_move gives a spot move
    and a step move), then it is visible. Returns the run and the entries."""
    def hook(i, t, cfg, io, core, cmd):
        if io.sim.t > reveal_at:
            io.sim.hidden.discard(1)

    def setup(cfg, io, core):
        io.sim.hidden.add(1)
    r = run_mission(2, seed=3, secs=secs, start=front_of_cfg(1, 2.0), setup=setup, hook=hook,
                    overrides={"mission": {"tour": [1]}, "search": {"max_recoveries": 8, "recovery_order": ["vantage", "step_move"]}})
    return r, list(r["core"].timeline.ring)


class TimelineSimTests(IsolatedTest):
    def test_a_search_records_every_step_and_never_jumps(self):
        from autonomy import fsm_spec as fs
        r, ents = _timeline_run()
        self.assertEqual(r["state"], "DONE", r["reason"])
        nav = [e for e in ents if e["which"] == "nav"]
        mis = [e for e in ents if e["which"] == "mission"]
        tl = r["core"].timeline
        self.assertEqual(len(ents), tl.seq)                                           # nothing was dropped (fewer than 200 entries)
        self.assertEqual([e["seq"] for e in ents], list(range(1, len(ents) + 1)))
        nodes = [e["to"] for e in nav]
        for needed in ("START", "SEARCH_AIM", "SEARCH_DWELL", "SEARCH_SWEEP", "GOTO_SPOT", "MOVE_TURN", "RECOVER_MOVE", "VISUAL", "ALIGN", "ARRIVED"):
            self.assertIn(needed, nodes, (needed, nodes))
        # a chain: each entry starts where the previous one ended (nothing lost between two polls), and every pair is an edge of the spec
        for a, b in zip(nav, nav[1:]):
            self.assertEqual(a["to"], b["frm"], (a, b))
        for a, b in zip(mis, mis[1:]):
            self.assertEqual(a["to"], b["frm"], (a, b))
        for e in nav + mis:
            self.assertTrue(fs.resolve(e["which"], e["frm"], e["to"]), f"jump: {e['frm']} -> {e['to']} ({e['why']}) is not an edge of the spec")
            self.assertTrue(e["why"] and "not annotated" not in e["why"], e)
        self.assertEqual([e["t"] for e in ents], sorted(e["t"] for e in ents))
        self.assertEqual(nav[0]["frm"], "IDLE")
        self.assertEqual(mis[0]["to"], "GOTO")
        self.assertEqual(mis[-1]["to"], "DONE")
        why = " | ".join(e["why"] for e in nav)                                      # the reasons say what happened
        self.assertIn("search.max_sweep_deg", why)
        self.assertIn("recovery 1", why)

    def test_a_tag_in_view_does_not_make_the_approach_flicker(self):
        """The camera is slower than the control loop: the approach used to report VISUAL / BLIND / MAP every other cycle (140 entries)."""
        r = run_mission(4, secs=60, start=front_of_cfg(1, 3.0), overrides={"mission": {"tour": [1]}})
        self.assertEqual(r["state"], "DONE", r["reason"])
        nav = [e for e in r["core"].timeline.ring if e["which"] == "nav"]
        self.assertLessEqual(len(nav), 8, [(e["frm"], e["to"]) for e in nav])
        self.assertEqual([e["to"] for e in nav][-2:], ["ALIGN", "ARRIVED"])


class TimelineApiTests(IsolatedTest):
    def test_api_returns_entries_after_the_cursor(self):
        sa = SimApp(stage=4, speed=20, start=front_of_cfg(1, 2.0)).start()
        try:
            sa.sim.hidden.add(1)                                                      # the search goes on for a while: entries keep coming
            sa.wait_sim(0.5)
            app = sa.app
            f = app.fsm_state()
            tl = f["timeline"]
            self.assertEqual(tl["entries"], [])
            self.assertEqual(tl["max"], 200)
            gauges = {g["id"] for g in f["live"]["nav"]["gauges"]}
            for gid in ("src", "dist", "heading", "bearing", "blocked", "guard", "swept", "spin", "recov", "time"):
                self.assertIn(gid, gauges)
            self.assertEqual(f["live"]["nav_node"], "IDLE")
            app.command("start")
            sa.wait_sim(4.0)
            f1 = app.fsm_state(since=0, epoch=tl["epoch"])
            e1 = f1["timeline"]["entries"]
            self.assertGreaterEqual(len(e1), 3)
            self.assertEqual([e["to"] for e in e1 if e["which"] == "mission"][0], "GOTO")
            self.assertTrue(all(e["edges"] for e in e1), [e for e in e1 if not e["edges"]])
            seq = f1["timeline"]["seq"]
            self.assertEqual(e1[-1]["seq"], seq)
            f2 = app.fsm_state(since=seq, epoch=tl["epoch"])
            self.assertEqual(f2["timeline"]["entries"], [])                           # nothing new yet: the cursor is respected
            self.assertEqual(f2["timeline"]["lost"], 0)
            sa.wait_sim(16.0)
            f3 = app.fsm_state(since=seq, epoch=tl["epoch"])
            new = f3["timeline"]["entries"]
            self.assertTrue(new and all(e["seq"] > seq for e in new))
            self.assertEqual(new[0]["seq"], seq + 1)                                  # contiguous: no entry lost between two polls
            f4 = app.fsm_state(since=seq, epoch=tl["epoch"] + 99)                     # a cursor from another timeline (core rebuilt) starts again
            self.assertEqual(f4["timeline"]["entries"][0]["seq"], 1)
        finally:
            sa.stop()

    def test_http_cursor(self):
        with socket.socket() as so:
            so.bind(("127.0.0.1", 0))
            port = so.getsockname()[1]
        sa = SimApp(stage=4, speed=20, start=front_of_cfg(1, 3.0), overrides={"dashboard": {"enabled": True, "port": port}})
        sa.app.cfg["dashboard"]["enabled"] = True
        sa.app.start_dashboard()
        sa.start()
        base = f"http://127.0.0.1:{port}"
        try:
            sa.wait_sim(0.5)
            sa.app.command("start")
            sa.wait_sim(3.0)
            f = json.loads(urllib.request.urlopen(base + "/api/fsm", timeout=10).read())
            ep, seq = f["timeline"]["epoch"], f["timeline"]["seq"]
            self.assertGreater(seq, 0)
            g = json.loads(urllib.request.urlopen(f"{base}/api/fsm?since={seq}&epoch={ep}", timeout=10).read())
            self.assertTrue(all(e["seq"] > seq for e in g["timeline"]["entries"]))
        finally:
            sa.app.dashboard.stop()
            sa.stop()


if __name__ == "__main__":
    unittest.main()

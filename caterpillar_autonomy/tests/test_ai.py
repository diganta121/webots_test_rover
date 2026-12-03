"""ai branch: VLM advisor plumbing with a mock model (no Ollama needed).   python -m unittest tests.test_ai -v

* parsing of model answers (JSON in prose, percent / box / words),
* the navigator's AI_AIM state helps when the advice is right (tag only decodable within 2.5 m, the 'VLM' sees the board farther),
* and stays safe when the advice is wrong (a hallucinated board: legs are capped, the mission still ends, no collision)."""
import math
import os
import sys
import unittest

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
import tests  # noqa: F401,E402
from tests import IsolatedTest  # noqa: E402
from tests.harness import front_of_cfg, run_mission  # noqa: E402
from autonomy.ai.backends import Answer, MockBackend, _json_from_text  # noqa: E402
from autonomy.ai.prompts import bearing_from_xfrac, parse_drive, parse_marker  # noqa: E402
from autonomy.mathutil import wrap  # noqa: E402


class ParseTests(unittest.TestCase):
    def test_json_is_found_in_prose_and_fences(self):
        self.assertEqual(_json_from_text('Sure! {"marker": true, "x_percent": 30}'), {"marker": True, "x_percent": 30})
        self.assertEqual(_json_from_text('```json\n{"a": {"b": 1}}\n```'), {"a": {"b": 1}})
        self.assertIsNone(_json_from_text("no json here"))

    def test_marker_answers(self):
        hf = 60.0
        p = parse_marker(Answer(data={"marker": True, "x_percent": 50, "confidence": 0.8}), 640, 480, hf)
        self.assertTrue(p["seen"])
        self.assertAlmostEqual(p["bearing_deg"], 0.0, 3)
        p = parse_marker(Answer(data={"marker": "yes", "x_percent": 0}), 640, 480, hf)
        self.assertAlmostEqual(p["bearing_deg"], 30.0, 1)                       # left edge = +hfov/2
        p = parse_marker(Answer(data={"marker": True, "box": [600, 100, 700, 300]}), 640, 480, hf)     # 0..1000 box (Qwen3-VL style)
        self.assertLess(p["bearing_deg"], 0.0)
        p = parse_marker(Answer(data={"marker": False, "x_percent": None}), 640, 480, hf)
        self.assertFalse(p["seen"])
        self.assertIsNone(p["bearing_deg"])
        p = parse_marker(Answer(text="Yes, there is a marker on the left."), 640, 480, hf)
        self.assertTrue(p["seen"])
        self.assertAlmostEqual(math.degrees(bearing_from_xfrac(0.25, math.radians(60))), 16.1, 1)

    def test_drive_answers_fall_back_to_looking_around(self):
        self.assertEqual(parse_drive(Answer(data={"action": "Forward"}))["action"], "forward")
        self.assertEqual(parse_drive(Answer(text="I would go right"))["action"], "right")
        self.assertEqual(parse_drive(Answer(text="???"))["action"], "left")


def truth_vlm(holder, tid=1, max_range=8.0, hfov=None, lie=None):
    """A 'VLM' that answers from the simulator truth: the board of marker `tid` is seen when it is in the field of view, facing the
    camera and closer than max_range. lie=bearing_deg: always claims a board at that bearing (hallucination)."""
    def fn(img, prompt):
        if lie is not None:
            xf = 0.5 - math.tan(math.radians(lie)) / (2 * math.tan(holder["hfov"] / 2))
            return {"marker": True, "x_percent": 100 * xf, "confidence": 0.9}
        s, m = holder["io"].sim, holder["io"].sim.truth_markers[tid]
        b = wrap(math.atan2(m["y"] - s.y, m["x"] - s.x) - s.yaw)
        face = abs(wrap(math.atan2(s.y - m["y"], s.x - m["x"]) - m["normal_yaw"]))
        if abs(b) < holder["hfov"] / 2 and math.hypot(m["x"] - s.x, m["y"] - s.y) < max_range and face < math.radians(70):
            xf = 0.5 - math.tan(b) / (2 * math.tan(holder["hfov"] / 2))
            return {"marker": True, "x_percent": 100 * xf, "confidence": 0.8}
        return {"marker": False, "x_percent": None, "confidence": 0.7}
    return fn


def far_tag_run(ai, lie=None, secs=240, seed=2):
    """Stage 1 (camera only). Marker 1 can only be DECODED within 2.5 m (hidden beyond); start 5 m out, facing away."""
    holder = {}
    m_start = front_of_cfg(1, 5.0)
    m_start = dict(m_start, yaw=wrap(m_start["yaw"] + math.pi * 0.9))

    def setup(cfg, io, core):
        holder["io"] = io
        holder["hfov"] = core.cam.hfov

    def hook(i, t, cfg, io, core, cmd):
        s, m = io.sim, io.sim.truth_markers[1]
        if math.hypot(m["x"] - s.x, m["y"] - s.y) > 2.5:
            s.hidden.add(1)
        else:
            s.hidden.discard(1)

    ov = {"mission": {"tour": [1]}, "search": {"max_time_s": 200.0}}
    if ai:
        mock = MockBackend(fn=truth_vlm(holder, lie=lie), latency_ms=800.0)
        ov["ai"] = {"enabled": True, "every_s": {"marker": 1.0, "hazard": 0.0, "narrate": 0.0}, "latency_scale": 1.0}
        ov["_ai_backend"] = mock
    r = run_mission(1, seed=seed, secs=secs, start=m_start, setup=setup, hook=hook, overrides=ov)
    return r, holder


class SearchGuideTests(IsolatedTest):
    def test_right_advice_finds_a_far_tag_faster(self):
        base, _ = far_tag_run(False)
        r, _ = far_tag_run(True)
        nodes = [e["to"] for e in r["core"].timeline.ring if e["which"] == "nav"]
        self.assertIn("AI_AIM", nodes)
        self.assertEqual(r["state"], "DONE", r["reason"])
        self.assertFalse(r["collided"])
        print(f"\nfar tag, camera only: classic {base['state']} in {base['t']} s; with the (truth) VLM {r['state']} in {r['t']} s, "
              f"AI legs {r['core'].nav.ai_tries if hasattr(r['core'].nav, 'ai_tries') else '?'}")
        if base["state"] == "DONE":
            self.assertLess(r["t"], base["t"])

    def test_hallucinated_board_is_capped_and_safe(self):
        r, _ = far_tag_run(True, lie=20.0, secs=260)
        legs = [e for e in r["core"].timeline.ring if e["which"] == "nav" and e["to"] == "AI_AIM"]
        self.assertLessEqual(len(legs), 4 * 3)                 # ai.max_legs per target (retries / new targets may add some)
        self.assertIn(r["state"], ("DONE", "FAULT"))
        self.assertFalse(r["collided"])
        self.assertTrue(r["core"].status.get("ai"))


class GuideGateTests(IsolatedTest):
    """Navigator-level gates found in the Webots runs (AI_RESULTS.md)."""

    def _nav(self):
        from autonomy.config import load_config
        from autonomy import navigator as nv
        cfg = load_config(profile="sim", stage=1, overrides={"ai": {"enabled": True, "min_agree": 1, "min_conf": 0.5}})
        nav = nv.Navigator(cfg)
        nav.begin(1, {"distance_m": 1.0, "lateral_m": 0.0})
        return nv, nav

    def test_advice_at_a_board_the_decoder_reads_as_another_tag_is_ignored(self):
        nv, nav = self._nav()
        ai = dict(t=1.0, seen=True, bearing=math.radians(30), conf=0.9, n=1, others=[math.radians(25)])
        c = nv.make_ctx(t=2.0, ai=ai, fov=1.0)
        self.assertFalse(nav._ai_wanted(c, nv.DWELL))
        ai2 = dict(ai, t=1.5, others=[math.radians(-20)])                 # another tag elsewhere: the advice stands
        self.assertTrue(nav._ai_wanted(nv.make_ctx(t=2.0, ai=ai2, fov=1.0), nv.DWELL))

    def test_advice_far_from_the_map_bearing_is_ignored(self):
        from autonomy.mathutil import Pose2D
        nv, nav = self._nav()
        marker = dict(x=0.0, y=0.0, normal_yaw=0.0)
        pose = Pose2D(3.0, 0.0, 0.0)                                       # the target is straight behind (180 deg)
        ai = dict(t=1.0, seen=True, bearing=math.radians(-30), conf=0.9, n=1, others=[])
        self.assertFalse(nav._ai_wanted(nv.make_ctx(t=2.0, ai=ai, fov=1.0, hint_pose=pose, marker=marker), nv.AIM))
        ai2 = dict(ai, t=1.5)
        self.assertTrue(nav._ai_wanted(nv.make_ctx(t=2.0, ai=ai2, fov=1.0, marker=marker), nv.AIM))   # no map bearing: advice stands

    def test_reaim_with_the_other_sign_is_a_new_turn_not_a_sign_fault(self):
        nv, nav = self._nav()
        ai = dict(t=1.0, seen=True, bearing=math.radians(25), conf=0.9, n=1, others=[])
        c = nv.make_ctx(t=1.1, ai=ai, fov=1.0, measured=True)
        nav.search = nav.search or {}
        s = nav.search
        s.setdefault("state", nv.DWELL)
        nav._ai_enter(c, s)
        for k in range(8):                                                # turned +20 deg of the +25 deg goal
            nav._ai_aim(nv.make_ctx(t=1.2 + 0.05 * k, dt=0.05, dth=math.radians(2.5), ai=ai, fov=1.0, measured=True), s)
        newer = dict(ai, t=1.6, bearing=math.radians(-8))                 # overshoot: the board is now slightly right
        nav._ai_aim(nv.make_ctx(t=1.7, dt=0.05, dth=0.0, ai=newer, fov=1.0, measured=True), s)
        self.assertNotEqual(nav.mode, nv.TURN_FAULT)
        self.assertAlmostEqual(s["goal"], math.radians(-8), places=3)
        self.assertEqual(s["turned"], 0.0)


class BoxCoordTests(unittest.TestCase):
    def test_qwen_box_is_read_in_thousandths_of_the_width(self):
        # measured: Ollama's qwen2.5vl answers ~0..1000 of the width, not pixels of the 640 px image it got
        ans = Answer(text="", data={"marker": True, "bbox_2d": [700, 300, 800, 400], "confidence": 0.9})
        p = parse_marker(ans, 640, 480, 60.0, "norm1000")
        self.assertAlmostEqual(p["xfrac"], 0.75, places=3)
        self.assertLess(p["bearing_deg"], 0.0)                  # right of the centre = negative bearing
        q = parse_marker(ans, 1000, 750, 60.0, "pixels")
        self.assertAlmostEqual(q["xfrac"], 0.75, places=3)


class MonoDepthGeometryTests(unittest.TestCase):
    """The floor fit and the lift to metric points, on a synthetic relative depth (no model needed): floor + a wall 1.5 m ahead."""

    def _scene(self, a=3.0, b=0.4, wall=1.5, h=0.2, W=160, H=120, hfov=1.0):
        import numpy as np
        from autonomy.ai.monodepth import MonoDepth
        from autonomy.vision import CameraModel
        cam = CameraModel.from_fov(W, H, hfov)
        md = MonoDepth({"max_range_m": 4.0, "floor_rows_frac": 0.3}, cam_height_m=h, pitch_deg=0.0)
        f, l, u = md._rays(cam, H, W)
        zf = md.floor_depth(f, u)
        Z = np.where(f * zf > wall, wall / f, zf)               # optical depth: the floor, or the wall plane x = wall in front
        disp = a / Z + b                                        # relative inverse depth with an unknown scale and shift
        return md, cam, disp

    def test_floor_fit_recovers_scale_and_shift(self):
        md, cam, disp = self._scene(a=3.0, b=0.4)
        res = md.process(None, cam, disp=disp)
        self.assertEqual(res["error"], "")
        a, b, n = res["fit"]
        self.assertAlmostEqual(a, 3.0, delta=0.05)
        self.assertAlmostEqual(b, 0.4, delta=0.05)

    def test_wall_ahead_gives_a_metric_scan(self):
        md, cam, disp = self._scene(wall=1.5)
        res = md.process(None, cam, disp=disp)
        rs = [r for b, r in res["scan"] if r is not None and abs(b) < 0.2]
        self.assertGreater(len(rs), 5)
        for r in rs:
            self.assertAlmostEqual(r, 1.5, delta=0.08)
        self.assertTrue(all(abs(p[0] - 1.5) < 0.1 for p in res["points"][:50]))

    def test_flat_floor_has_no_obstacles(self):
        md, cam, disp = self._scene(wall=50.0)
        res = md.process(None, cam, disp=disp)
        self.assertEqual(len([r for _, r in res["scan"] if r is not None and r < 3.0]), 0)


if __name__ == "__main__":
    unittest.main()

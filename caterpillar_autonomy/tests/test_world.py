"""Arena layout, flips, frames and Setup edits.   python -m unittest tests.test_world -v"""
import math
import os
import sys
import tempfile
import unittest

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
import tests  # noqa: F401,E402  (keeps your real settings and data/ out of the tests)
from autonomy.config import load_config
from autonomy.world import WorldMap


def cfg_with(**world):
    return load_config(profile="webots", overrides={"world": world, "memory": {"dir": tempfile.mkdtemp(), "use_saved_layout": True}})


class FrameTests(unittest.TestCase):
    def test_layout_matches_rulebook_drawing(self):
        L = WorldMap.default_layout()
        self.assertEqual((L["arena"]["width"], L["arena"]["height"]), (9.0, 5.0))
        z = L["zones"]
        self.assertAlmostEqual(z["start"]["w"] + z["obstacle"]["w"] + z["excavation"]["w"] - z["start"]["w"] + z["start"]["w"], 9.0)
        self.assertAlmostEqual(z["construction"]["y"] + z["construction"]["h"], 5.0)      # bottom-left
        self.assertEqual((z["start"]["x"], z["start"]["y"]), (0.0, 0.0))                   # top-left
        self.assertGreaterEqual(len([o for o in L["obstacles"] if o["kind"] == "rock"]), 10)
        self.assertGreaterEqual(len([o for o in L["obstacles"] if o["kind"] == "crater"]), 5)

    def test_internal_frame_is_y_up(self):
        c = cfg_with()
        sp = c["start_pose"]                       # layout (0.8, 0.8) heading 45 deg = down-right on the drawing
        self.assertAlmostEqual(sp["x"], 0.8)
        self.assertAlmostEqual(sp["y"], 5.0 - 0.8)
        self.assertAlmostEqual(math.degrees(sp["yaw"]), -45.0, places=6)      # down-right on the drawing = clockwise = negative yaw

    def test_flips_mirror_everything_consistently(self):
        base, fh, fv = cfg_with(), cfg_with(flip_h=True), cfg_with(flip_v=True)
        for mid in base["markers"]:
            b, h, v = base["markers"][mid], fh["markers"][mid], fv["markers"][mid]
            self.assertAlmostEqual(h["x"], 9.0 - b["x"])
            self.assertAlmostEqual(h["y"], b["y"])
            self.assertAlmostEqual(math.cos(h["normal_yaw"]), -math.cos(b["normal_yaw"]), places=6)
            self.assertAlmostEqual(v["y"], 5.0 - b["y"])
            self.assertAlmostEqual(math.sin(v["normal_yaw"]), -math.sin(b["normal_yaw"]), places=6)
        self.assertAlmostEqual(len(fh["sim"]["obstacles"]), len(base["sim"]["obstacles"]))

    def test_edits_round_trip_under_flips(self):
        for fh, fv in ((False, False), (True, False), (False, True), (True, True)):
            w = WorldMap(WorldMap.default_layout(), fh, fv)
            w.set_marker(0, 2.0, 1.5, 30.0)
            d = w.display_json()["markers"][0]
            self.assertAlmostEqual(d["x"], 2.0)
            self.assertAlmostEqual(d["y"], 1.5)
            self.assertAlmostEqual(d["facing_deg"], 30.0)
            w.set_start(3.0, 4.0, -120.0)
            s = w.display_json()["start"]
            self.assertAlmostEqual((s["x"], s["y"], s["heading_deg"]), (3.0, 4.0, -120.0))
            uid = w.add_obstacle("rock", 5.0, 2.0, 0.2)
            o = [o for o in w.display_json()["obstacles"] if o["uid"] == uid][0]
            self.assertAlmostEqual((o["x"], o["y"]), (5.0, 2.0))

    def test_display_heading_and_yaw_agree(self):
        for h in (0, 45, 90, 180, -90, -135):
            yaw = WorldMap.yaw_from_display_heading(h)
            self.assertAlmostEqual(WorldMap.display_heading_from_yaw(yaw), ((h + 180) % 360) - 180, places=6)
        self.assertAlmostEqual(WorldMap.yaw_from_display_heading(90), -math.pi / 2)     # 'down' on screen = -y internal


class PersistenceTests(unittest.TestCase):
    def test_layout_saved_and_reloaded(self):
        d = tempfile.mkdtemp()
        c = load_config(profile="webots", overrides={"memory": {"dir": d}})
        w = c["_world"]
        w.set_marker(1, 0.5, 4.0, 10.0, sigma_m=0.12)
        w.set_task("dump", 1.2, 3.0, 90.0)
        w.save(c)
        c2 = load_config(profile="webots", overrides={"memory": {"dir": d, "use_saved_layout": True}})
        self.assertAlmostEqual(c2["markers"][1]["x"], 0.5)
        self.assertAlmostEqual(c2["markers"][1]["y"], 1.0)
        self.assertAlmostEqual(c2["markers"][1]["sigma_m"], 0.12)
        self.assertAlmostEqual(c2["tasks"]["dump"]["y"], 2.0)
        c3 = load_config(profile="webots", overrides={"memory": {"dir": d, "use_saved_layout": False}})
        self.assertNotAlmostEqual(c3["markers"][1]["x"], 0.5)

    def test_corrupt_layout_falls_back_to_factory(self):
        d = tempfile.mkdtemp()
        open(os.path.join(d, "layout.json"), "w").write("{not json")
        c = load_config(profile="webots", overrides={"memory": {"dir": d}})
        self.assertEqual(len(c["markers"]), 3)


if __name__ == "__main__":
    unittest.main()

"""Setting the dig / dump points from the dashboard (autonomy/zone_points.py). No core, no simulator."""
import threading
import types
import unittest

from autonomy.app import App
from autonomy.config import load_config
from autonomy.mission import apply_profile
from autonomy.zone_points import set_zone_point, zone_points
from tests import IsolatedTest


def config(flip=False, use=None):
    return load_config(profile="webots", overrides={"world": {"flip_v": flip}, "mission": {"profiles": {"use": use}, "zones": {"enabled": True}}})


def fake_app(cfg, running=False, pose=(3.0, 2.0, 0.0), found=True):
    events = []
    core = types.SimpleNamespace(mission=types.SimpleNamespace(running=running), pose_found=found,
                                 ekf=types.SimpleNamespace(initialised=True, x=list(pose), pos_std=0.05),
                                 _event=lambda *a, **k: events.append(a))
    app = types.SimpleNamespace(cfg=cfg, core=core, lock=threading.RLock(), events=events, profile="webots")
    app._persist = lambda path, value: App._persist(app, path, value)
    return app


class ZonePointTest(IsolatedTest):
    def test_click_is_saved_from_the_start_corner(self):
        for flip in (False, True):
            app = fake_app(config(flip))
            self.assertTrue(set_zone_point(app, dict(which="dig", x=6.0, y=1.5)))
            p = zone_points(app.cfg)["dig"]
            w = app.cfg["_world"]
            x, y = w.i2d(p["x"], p["y"])
            self.assertAlmostEqual(x, 6.0, places=2)
            self.assertAlmostEqual(y, 1.5, places=2)
            self.assertEqual(config(flip)["mission"]["zones"]["dig_point"], dict(x_m=p["from_x"], y_m=p["from_y"]))     # survives a restart

    def test_typed_numbers_are_metres_from_the_start_corner(self):
        for flip in (False, True):
            app = fake_app(config(flip))
            self.assertTrue(set_zone_point(app, dict(which="dump", from_x=1.2, from_y=4.0)))
            p = zone_points(app.cfg)["dump"]
            self.assertEqual((p["from_x"], p["from_y"]), (1.2, 4.0))
            self.assertFalse(set_zone_point(app, dict(which="dump", from_x=500.0, from_y=4.0)))
            self.assertFalse(set_zone_point(app, dict(which="dump", from_x="", from_y=4.0)))

    def test_where_the_bot_is(self):
        app = fake_app(config())
        self.assertTrue(set_zone_point(app, dict(which="dump", here=True)))
        p = zone_points(app.cfg)["dump"]
        self.assertAlmostEqual(p["x"], 3.0, places=2)
        self.assertAlmostEqual(p["y"], 2.0, places=2)

    def test_wins_over_a_mission_profile(self):
        app = fake_app(config(use="cac10"))
        self.assertEqual(apply_profile(app.cfg), "")                                    # as Mission does when the app starts
        self.assertTrue(set_zone_point(app, dict(which="dig", x=6.0, y=1.5)))
        self.assertTrue(set_zone_point(app, dict(which="dump", x=1.2, y=4.0)))           # berm on: the berm target
        cfg = config(use="cac10")
        self.assertEqual(apply_profile(cfg), "")
        pts = zone_points(cfg)
        for name, want in (("dig", (6.0, 1.5)), ("dump", (1.2, 4.0))):
            x, y = cfg["_world"].i2d(pts[name]["x"], pts[name]["y"])
            self.assertAlmostEqual(x, want[0], places=2)
            self.assertAlmostEqual(y, want[1], places=2)

    def test_refused(self):
        cfg = config()
        before = zone_points(cfg)
        click = dict(which="dig", x=6.0, y=1.5)
        self.assertFalse(set_zone_point(fake_app(cfg, running=True), click))
        self.assertFalse(set_zone_point(fake_app(cfg, found=False), dict(which="dig", here=True)))
        self.assertFalse(set_zone_point(fake_app(cfg), dict(click, x=-1.0)))
        self.assertFalse(set_zone_point(fake_app(cfg), dict(which="dig")))
        self.assertEqual(zone_points(cfg), before)


if __name__ == "__main__":
    unittest.main()

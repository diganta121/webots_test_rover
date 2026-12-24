"""The pure checks of tools/zone_eval.py: what the brain loaded (markers, no obstacles) and how its learned obstacles score against the truth."""
import os
import sys
import unittest

sys.path.insert(0, os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), "tools"))
import tests  # noqa: F401,E402
import zone_eval as Z  # noqa: E402

EXPECTED = dict(W=9.0, H=5.0, markers={0: dict(x=0.2, y=4.8, facing_deg=45.0), 1: dict(x=0.05, y=3.4, facing_deg=0.0)})


def world(**kw):
    w = dict(W=9.0, H=5.0, markers={"0": dict(x=0.2, y=4.8, facing_deg=45.0), "1": dict(x=0.05, y=3.4, facing_deg=0.0)}, obstacles=[])
    w.update(kw)
    return w


class BrainWorldTests(unittest.TestCase):
    def test_matching_world_has_no_mismatch(self):
        self.assertEqual(Z.check_brain_world(world(), EXPECTED), [])

    def test_markers_in_other_places_are_named(self):
        w = world(markers={"0": dict(x=4.0, y=1.0, facing_deg=45.0), "1": dict(x=0.05, y=3.4, facing_deg=90.0)})
        bad = Z.check_brain_world(w, EXPECTED)
        self.assertEqual(len(bad), 2)
        self.assertTrue(all("marker" in b for b in bad))

    def test_any_obstacle_in_the_layout_is_refused(self):
        bad = Z.check_brain_world(world(obstacles=[dict(uid=1, kind="rock", x=3.0, y=2.0, r=0.2)]), EXPECTED)
        self.assertEqual(len(bad), 1)
        self.assertIn("never be given", bad[0])

    def test_wrong_arena_and_missing_marker(self):
        w = world(W=18.0)
        w["markers"].pop("1")
        self.assertEqual(len(Z.check_brain_world(w, EXPECTED)), 2)


class DetectionTests(unittest.TestCase):
    def test_found_missed_and_false(self):
        rocks = [dict(x=3.0, y=2.0, r=0.2), dict(x=6.0, y=1.0, r=0.2)]
        craters = [dict(x=7.0, y=3.0, r=0.3)]
        learned = [dict(kind="rock", x=3.1, y=5.0 - 2.05, r=0.2, src="depth"),       # display frame: y down
                   dict(kind="obstacle", x=1.0, y=1.0, r=0.2, src="depth")]         # matches nothing
        r = Z.detection_report(learned, rocks, craters, 5.0)
        self.assertEqual((r["rock"]["found"], r["rock"]["truth"]), (1, 2))
        self.assertEqual(r["rock"]["missed"], [[6.0, 1.0, 0.2]])
        self.assertEqual(r["crater"]["found"], 0)
        self.assertEqual(len(r["false"]), 1)

    def test_nothing_learned(self):
        r = Z.detection_report([], [dict(x=1.0, y=1.0, r=0.2)], [], 5.0)
        self.assertEqual((r["rock"]["found"], r["learned"], r["false"]), (0, 0, []))


class BrainEnvTests(unittest.TestCase):
    def test_variables_reach_wsl_on_windows(self):
        env = Z.brain_env("{}", "C:\\x\\tmp") if os.name == "nt" else Z.brain_env("{}", "/tmp/x")
        if os.name == "nt":
            for k in ("CATERPILLAR_OVERRIDES", "CATERPILLAR_LOG_DIR", Z.RTAB_DB_ENV):
                self.assertIn(k, env["WSLENV"].split(":"))
            self.assertTrue(env["CATERPILLAR_LOG_DIR"].startswith("/mnt/c/"))


if __name__ == "__main__":
    unittest.main()

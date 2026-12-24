"""tools/zone_batch.py: the kinsim batch runner of the zone mission (parsing, contact counting, table, one short repeatable run).
python -m unittest tests.test_zone_batch -v"""
import json
import os
import sys
import tempfile
import unittest

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, ROOT)
sys.path.insert(0, os.path.join(ROOT, "tools"))
import tests  # noqa: F401,E402
import zone_batch as B  # noqa: E402


def row(x, y, yaw=0.0):
    return dict(truth=[x, y, yaw])


class ParseTests(unittest.TestCase):
    def test_seeds(self):
        self.assertEqual(B.parse_seeds(["1-4"]), [1, 2, 3, 4])
        self.assertEqual(B.parse_seeds(["7", "2", "5-6"]), [7, 2, 5, 6])

    def test_set_path_reads_json_values(self):
        d = {}
        B.set_path(d, "mission.zones.limits.bank", "false")
        B.set_path(d, "mission.zones.lanes.offsets_m", "[0, 1.5]")
        B.set_path(d, "mission.name", "abc")
        self.assertEqual(d, {"mission": {"zones": {"limits": {"bank": False}, "lanes": {"offsets_m": [0, 1.5]}}, "name": "abc"}})

    def test_overrides_inline_and_file(self):
        self.assertEqual(B.load_overrides('{"a": {"b": 1}}'), {"a": {"b": 1}})
        self.assertEqual(B.load_overrides(""), {})
        with tempfile.TemporaryDirectory() as d:
            p = os.path.join(d, "ab.json")
            json.dump({"off": {"x": 1}, "on": {"x": 2}}, open(p, "w"))
            self.assertEqual(list(B.load_overrides("@" + p)), ["off", "on"])
        with self.assertRaises(ValueError):
            B.load_overrides("[1]")


class ScoreHelperTests(unittest.TestCase):
    ROCKS = [dict(x=2.0, y=0.0, r=0.2), dict(x=5.0, y=0.0, r=0.2)]

    def test_a_stay_on_one_rock_counts_once_and_a_second_rock_counts_again(self):
        rows = [row(0, 0), row(1.0, 0), row(1.5, 0), row(1.6, 0), row(1.0, 0), row(0, 0), row(1.5, 0), row(4.7, 0)]
        self.assertEqual(B.rock_contacts(rows, self.ROCKS, 0.8, 0.6), 3)    # rock 1 twice (left and came back), rock 2 once

    def test_clear_run_has_no_contact(self):
        rows = [row(0, 1.5), row(3, 1.5), row(6, 1.5)]
        self.assertEqual(B.rock_contacts(rows, self.ROCKS, 0.8, 0.6), 0)

    def test_leg_times(self):
        digs = [dict(t=50.0), dict(t=58.0), dict(t=300.0)]
        dumps = [dict(t=120.0), dict(t=400.0)]
        self.assertEqual(B.leg_times(digs, dumps), dict(out=[50.0, 180.0], scoop=[8.0], back=[62.0, 100.0]))

    def test_table_has_both_arms_and_names_worse_seeds(self):
        def rec(arm, seed, digs, dumps, t, contacts):
            return dict(arm=arm, seed=seed, digs=digs, dumps=dumps, planned_digs=8, planned_dumps=4, t=t, contacts=contacts, state="DONE", lane_changes=0,
                        digs_by_run_s=digs, dumps_by_run_s=dumps, legs=dict(back=[60.0]))
        text = B.format_table([rec("off", 1, 4, 4, 900.0, 0), rec("on", 1, 8, 4, 1500.0, 0), rec("off", 2, 8, 4, 800.0, 0), rec("on", 2, 6, 4, 900.0, 1)])
        self.assertIn("MEAN off", text)
        self.assertIn("MEAN on", text)
        self.assertIn("seed   1: digs 4 -> 8", text)
        self.assertIn("is worse than off (fewer digs / dumps or more contacts): [2]", text)

    def test_free_memory_is_a_number_or_none(self):
        m = B.free_mb()
        self.assertTrue(m is None or m > 0)


class RunCaseTests(unittest.TestCase):
    def test_same_seed_twice_gives_the_same_run(self):
        a = B.run_case("easy3:9x5", 3, {}, sim_limit=8.0, out=tempfile.mkdtemp(prefix="zb_test_"))
        b = B.run_case("easy3:9x5", 3, {}, sim_limit=8.0, out=tempfile.mkdtemp(prefix="zb_test_"))
        for k in ("end", "t", "state", "digs", "dumps", "contacts", "rock_clear_m", "wall_clear_m", "lanes", "cycles_log"):
            self.assertEqual(a[k], b[k], k)
        self.assertEqual(a["planned_dumps"], 4)
        self.assertEqual(a["planned_digs"], 8)
        self.assertNotEqual(a["end"][:2], [0.0, 0.0])

    def test_overrides_reach_the_rover_not_the_world(self):
        r = B.run_case("easy3:9x5", 3, {"mission": {"zones": {"limits": {"run_s": 5.0}}}}, sim_limit=40.0, out=tempfile.mkdtemp(prefix="zb_test_"))
        self.assertIn("time bank", r["cycles_log"][0]["why"])      # run_s 5 s: the first dig leg is given up at once


if __name__ == "__main__":
    unittest.main()

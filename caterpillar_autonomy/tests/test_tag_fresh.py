"""The stop at the tags before a dump is left out only when they were just seen and the position is still good (mission.zones.tag_look.fresh_m)."""
import unittest

from autonomy.tag_look import TagLook


def look(fresh_m):
    return TagLook({"mission": {"zones": {"tag_look": {"enabled": True, "fresh_m": fresh_m}}}, "markers": {0: {}}})


class FreshLookTests(unittest.TestCase):
    def test_fresh_only_after_a_recent_good_look_with_a_good_position(self):
        L = look(2.0)
        self.assertFalse(L.fresh(0.05, 0.2), "never looked")
        L.t_good, L.way = 10.0, 1.5
        self.assertTrue(L.fresh(0.05, 0.2))
        self.assertFalse(L.fresh(0.5, 0.2), "position doubted")
        L.way = 2.5
        self.assertFalse(L.fresh(0.05, 0.2), "too long ago")

    def test_off_by_default(self):
        L = look(0.0)
        L.t_good, L.way = 10.0, 0.0
        self.assertFalse(L.fresh(0.0, 0.2))


if __name__ == "__main__":
    unittest.main()

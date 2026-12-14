"""Lost-pose trigger (autonomy/recovery.py lost_sample): pose std high with no tag for a while -> 'lost' recovery (rescan).
python -m unittest tests.test_recovery_lost -v"""
import os
import sys
import unittest

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
from tests.test_recovery_dither import _rig  # noqa: E402


def _run(rec, ms, secs, std, tag_age, dt=0.1, t0=0.0):
    t = t0
    for _ in range(int(round(secs / dt))):
        rec.lost_sample(t, std(t) if callable(std) else std, tag_age(t) if callable(tag_age) else tag_age)
        t += dt
    return t


class LostTests(unittest.TestCase):
    def test_high_std_without_tags_triggers_after_hold(self):
        rec, ms, _ = _rig()
        _run(rec, ms, 5.0, 1.0, 100.0)
        self.assertEqual(rec.by_kind.get("lost", 0), 0)          # lost_hold_s = 6
        _run(rec, ms, 3.0, 1.0, 100.0, t0=5.0)
        self.assertEqual(rec.by_kind.get("lost"), 1)
        self.assertIn("lost", ms.entered[0][1])

    def test_low_std_never_triggers(self):
        rec, ms, _ = _rig()
        _run(rec, ms, 30.0, 0.2, 100.0)
        self.assertEqual(rec.by_kind.get("lost", 0), 0)

    def test_recent_tag_suppresses(self):
        rec, ms, _ = _rig()
        _run(rec, ms, 30.0, 1.0, 1.0)
        self.assertEqual(rec.by_kind.get("lost", 0), 0)

    def test_std_dropping_resets_the_hold(self):
        rec, ms, _ = _rig()
        t = _run(rec, ms, 5.0, 1.0, 100.0)
        t = _run(rec, ms, 1.0, 0.2, 100.0, t0=t)
        _run(rec, ms, 5.0, 1.0, 100.0, t0=t)
        self.assertEqual(rec.by_kind.get("lost", 0), 0)

    def test_not_while_excavating_state(self):
        rec, ms, _ = _rig()
        ms.state = "RECOVER"
        _run(rec, ms, 20.0, 1.0, 100.0)
        self.assertEqual(rec.by_kind.get("lost", 0), 0)


if __name__ == "__main__":
    unittest.main()

"""The competition bot's settings block (bots.final) passes the preflight as it is, gets both IMUs and may send its board's DUMP."""
import os
import tempfile
import unittest
from unittest import mock

from adapters.hardware import MechanismEsp32, needs_bno085
from autonomy.config import load_config
from tools.comp_preflight import check


class Link:
    def __init__(self):
        self.sent = []

    def write_line(self, s):
        self.sent.append(s)


class FinalBotTests(unittest.TestCase):
    def setUp(self):
        d = tempfile.TemporaryDirectory()
        self.addCleanup(d.cleanup)
        p = mock.patch.dict(os.environ, {"CATERPILLAR_CONFIG_DIR": d.name, "CATERPILLAR_DATA_DIR": d.name, "CATERPILLAR_NO_WALLS": "",
                                         "CATERPILLAR_BOT": "final"})
        p.start()
        self.addCleanup(p.stop)
        self.cfg = load_config(profile="hardware")

    def test_preflight_says_go(self):
        self.assertEqual(check(self.cfg)[0], [])

    def test_missing_sensors_are_a_no_go_and_unmeasured_values_are_listed(self):
        fails, warns = check(self.cfg)
        self.assertTrue(any(w.startswith("not measured yet") and "wheel_radius" in w for w in warns), warns)
        self.cfg["camera_rear"]["enabled"] = False
        self.cfg["imu"]["source"] = "realsense"
        fails = " | ".join(check(self.cfg)[0])
        self.assertIn("rear camera is off", fails)
        self.assertIn("not fused", fails)

    def test_fused_imu_connects_the_board_imu(self):
        self.assertTrue(needs_bno085(self.cfg))

    def test_dump_is_sent_to_a_current_reporting_board(self):
        link = Link()
        m = MechanismEsp32(link, self.cfg, v2=True)
        m.guard.confirmed = True
        m.request("DUMP", 1)
        self.assertEqual([s.split(",")[2] for s in link.sent if s.startswith("ACTION")], ["DUMP"])
        m.request("ARM_DOWN", 2)
        self.assertEqual(m.st.state, "error")


if __name__ == "__main__":
    unittest.main()

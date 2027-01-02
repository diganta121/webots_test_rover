"""The competition bot's settings block (bots.final) passes the preflight as it is, gets both IMUs and may send its board's DUMP."""
import json
import os
import shutil
import tempfile
import unittest
from unittest import mock

from adapters.hardware import MechanismEsp32, needs_bno085
from autonomy.config import load_config
from tools.comp_preflight import check

ARM_GUI = os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), "movis", "Arm_GUI")
GATE = {"upper": {"deg": 150, "time_s": 2}, "normal": {"deg": 90, "time_s": 1}, "lower": {"deg": 30, "time_s": 2}}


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
        # a copy of the arm files with test gate settings, so the result does not hang on what this PC has saved
        self.arm = os.path.join(d.name, "Arm_GUI")
        shutil.copytree(ARM_GUI, self.arm, ignore=shutil.ignore_patterns("gate_config.json", "__pycache__"))
        self.gate = os.path.join(self.arm, "gate_config.json")
        self.write_gate(GATE)
        self.cfg["arm"]["playback"]["dir"] = self.arm

    def write_gate(self, data):
        with open(self.gate, "w") as f:
            json.dump(data, f)

    def board(self):
        """-> (link, mechanism): the final bot's arm board, angles reported, home confirmed by the operator."""
        link = Link()
        m = MechanismEsp32(link, self.cfg, v2=True)
        home = self.cfg["arm"]["guard"]["home_deg"]
        link.on_line("ARM,0,IDLE," + ",".join(str(int(round(a * 10))) for a in home))
        self.assertEqual(m.operator("confirm_home"), "")
        return link, m

    def test_missing_or_incomplete_arm_files_are_a_no_go(self):
        self.write_gate({"upper": GATE["upper"]})
        self.assertIn("incomplete", " | ".join(check(self.cfg)[0]))
        os.remove(self.gate)
        fails = check(self.cfg)[0]
        self.assertEqual(len(fails), 1, fails)
        self.assertIn("gate_config.json", fails[0])
        os.remove(os.path.join(self.arm, "motions", "full scoop 1.csv"))
        self.assertIn("motion file for EXCAVATE is missing", " | ".join(check(self.cfg)[0]))

    def test_no_current_sensors_is_warned(self):
        self.assertTrue(any("NO current sensors" in w for w in check(self.cfg)[1]))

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

    def test_dump_is_played_by_the_host_not_sent_as_an_action(self):
        link, m = self.board()
        m.request("DUMP", 1)
        self.assertEqual(m.st.state, "busy", m.st.result)
        self.assertEqual([s for s in link.sent if s.startswith("ACTION")], [])
        link, m = self.board()
        m.request("ARM_DOWN", 2)
        self.assertEqual(m.st.state, "error")
        self.assertEqual(link.sent, [])

    def test_dump_without_gate_settings_is_refused_and_nothing_is_sent(self):
        os.remove(self.gate)
        link, m = self.board()
        m.request("DUMP", 1)
        self.assertEqual(m.st.state, "error")
        self.assertIn("REFUSED, nothing sent", m.st.result)
        self.assertIn("gate", m.st.result)
        self.assertEqual(link.sent, [])


if __name__ == "__main__":
    unittest.main()

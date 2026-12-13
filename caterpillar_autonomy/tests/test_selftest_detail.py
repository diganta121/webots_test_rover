"""v10 GUI: every self-test step has a detail (what it does / needs / measures / proposes, the live limits from config, the numbers of its
last run, what to do on a warning or failure). Pure Python: the panel (autonomy/web/app.js) only draws what is built here.
python -m unittest tests.test_selftest_detail -v"""
import os
import sys
import unittest

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
import tests  # noqa: F401,E402
from tests import IsolatedTest
from tests.apprun import SimApp
from tests.harness import front_of_cfg
from autonomy.selftest import META, SelfTest
from autonomy.selftest_detail import INFO, SECTIONS, detail_for, live_limits

DETAIL_KEYS = set(SECTIONS) | {"limits", "numbers", "todo", "result"}


class DetailTableTests(unittest.TestCase):
    def test_every_step_has_the_four_sections_filled_in(self):
        for sid, title, _desc, _feature in SelfTest.STEPS:
            self.assertIn(sid, INFO, f"no detail text for step {sid}")
            for sec in SECTIONS:
                self.assertTrue(INFO[sid].get(sec, "").strip(), f"step {sid}: section '{sec}' is empty")

    def test_every_step_has_a_what_to_do_text(self):
        for sid, _title, _desc, _feature in SelfTest.STEPS:
            self.assertTrue(META.get(sid, {}).get("todo", "").strip(), f"step {sid} has no 'what to do' text")

    def test_no_detail_entry_for_an_unknown_step(self):
        ids = {sid for sid, *_ in SelfTest.STEPS}
        self.assertEqual(set(INFO) - ids, set())

    def test_detail_for_builds_every_key_for_every_step(self):
        for sid, *_ in SelfTest.STEPS:
            step = dict(id=sid, desc="d", msg="", data={}, status="pass")
            d = detail_for(step, {"calibration": {}}, META[sid]["todo"])
            self.assertEqual(set(d), DETAIL_KEYS, sid)
            for sec in SECTIONS:
                self.assertTrue(d[sec].strip(), f"{sid}.{sec}")


class DetailContentTests(unittest.TestCase):
    def test_shared_depth_floor_calibration_mentions_ros_camera_mount(self):
        self.assertIn("camera.z_m", INFO["depth_floor"]["proposes"])
        self.assertIn("camera.pitch_deg", INFO["depth_floor"]["proposes"])
        self.assertIn("Restart ROS", INFO["depth_floor"]["proposes"])

    def test_limits_come_from_the_config_not_from_the_text(self):
        step = dict(id="lidar_rate", desc="", msg="", data={}, status="pass")
        d = detail_for(step, {"calibration": {"lidar_min_hz": 4.5, "lidar_warn_hz": 7.0, "lidar_min_points": 300}})
        text = " ".join(d["limits"])
        self.assertIn("4.5 scans/s", text)
        self.assertIn("7 scans/s", text)
        self.assertIn("300 points", text)

    def test_missing_calibration_section_falls_back_to_the_defaults(self):
        self.assertIn("3 scans/s", " ".join(live_limits("lidar_rate", {})))
        self.assertEqual(live_limits("rc", {"calibration": {}}), [])

    def test_numbers_are_plain_values_and_lists_are_left_out(self):
        step = dict(id="imu", desc="", msg="", status="pass",
                    data={"hz": np.float64(99.87654), "n": np.int64(7), "ok": True, "label": "x" * 400, "R": [[1, 0], [0, 1]]})
        nums = dict(detail_for(step, {})["numbers"])
        self.assertEqual(nums["hz"], 99.8765)
        self.assertEqual(nums["n"], 7)
        self.assertIs(nums["ok"], True)
        self.assertLessEqual(len(nums["label"]), 160)
        self.assertNotIn("R", nums)

    def test_result_and_what_to_do_are_both_present(self):
        step = dict(id="depth_floor", desc="", msg="floor plane too rough", status="fail", data={})
        d = detail_for(step, {}, META["depth_floor"]["todo"])
        self.assertEqual(d["result"], "floor plane too rough")
        self.assertIn("Clear flat floor", d["todo"])


class SnapshotTests(IsolatedTest):
    def test_status_endpoint_carries_the_detail_of_every_step(self):
        sa = SimApp(stage=5, speed=30, start=front_of_cfg(1, 2.0))
        try:
            snap = sa.app.selftest.snapshot()
            self.assertEqual(len(snap["steps"]), len(SelfTest.STEPS))
            for s in snap["steps"]:
                self.assertIn("detail", s, s["id"])
                self.assertEqual(set(s["detail"]), DETAIL_KEYS, s["id"])
                self.assertTrue(s["detail"]["does"].strip(), s["id"])
        finally:
            sa.stop()

    def test_the_detail_follows_a_result_of_the_step(self):
        sa = SimApp(stage=5, speed=30, start=front_of_cfg(1, 2.0))
        try:
            stt = sa.app.selftest
            s = stt.step("depth_floor")
            s["status"], s["msg"], s["data"] = "fail", "no floor plane", {"rms_m": 0.2}
            d = next(x for x in stt.snapshot()["steps"] if x["id"] == "depth_floor")["detail"]
            self.assertEqual(d["result"], "no floor plane")
            self.assertIn(["rms_m", 0.2], d["numbers"])
            self.assertIn("Clear flat floor", d["todo"])
        finally:
            sa.stop()


if __name__ == "__main__":
    unittest.main()

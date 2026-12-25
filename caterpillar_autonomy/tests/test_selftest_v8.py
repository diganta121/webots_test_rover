"""v8 CAL: the self-test framework (proposals with before / after, quick check, dependencies, passive batch, report) and the two new steps
(self-detection mask, depth marker). Simulator only. python -m unittest tests.test_selftest_v8 -v"""
import os
import sys
import unittest

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
import tests  # noqa: F401,E402
from tests import IsolatedTest
from tests.apprun import SimApp
from tests.harness import front_of_cfg
from autonomy import calreport
from autonomy.selftest import BLOCKED, FAIL, PASS, SKIPPED, WARN, SelfTest

NOISE0 = {"marker_noise_m": 0.0, "marker_noise_deg": 0.0, "depth_tag_boards": True}
PART = {"x": 0.45, "y": 0.0, "r": 0.03, "z0": 0.08, "z1": 0.30}


def app(sim=None, stage=5, start=None, depth=True):
    ov = {"sim": dict(NOISE0, **(sim or {}))}
    if depth:
        ov["depth"] = {"enabled": True, "min_range_m": 0.2}
    return SimApp(stage=stage, speed=30, start=start or front_of_cfg(1, 2.0), overrides=ov).start()


def run(sa, sid, answers=lambda t, o: o[0], **kw):
    stt = sa.app.selftest
    stt.auto_answer = answers
    (stt.run_quick if kw.get("quick") else stt.run)(*([] if kw.get("quick") else [sid]))
    sa.wait_thread(lambda: stt.worker, 300)
    return stt


class StepTests(IsolatedTest):
    def test_selfmask_step_builds_the_mask_proposes_it_and_discard_restores_the_old_one(self):
        sa = app({"self_parts": [PART]})
        try:
            sa.sim.x, sa.sim.y, sa.sim.yaw = 4.5, 2.5, 0.0                   # open space
            sa.wait_sim(1.0)
            sm = sa.core.selfmask
            self.assertIsNone(sm.lidar_r)
            stt = run(sa, "selfmask", lambda t, o: "Capture" if "Capture" in o else o[0])
            s = stt.step("selfmask")
            self.assertIn(s["status"], (PASS, WARN), s["msg"])                # WARN = not verified by a pivot
            self.assertGreater(s["data"]["lidar_bins"], 2)
            self.assertLess(s["data"]["lidar_deg"], 40)
            self.assertIsNotNone(sm.lidar_r)
            ch = [c for c in s["changes"] if c["path"] == "selfmask.mask"]
            self.assertEqual(ch[0]["state"], "applied")
            self.assertEqual(stt.discard("selfmask.mask"), True)
            self.assertIsNone(sm.lidar_r)                                     # back to "no mask"
            self.assertEqual(ch[0]["state"], "discarded")
        finally:
            sa.stop()

    def test_selfmask_step_refuses_a_mask_that_would_hide_the_world(self):
        sa = app({"obstacles": [{"x": 4.5 + 0.7, "y": 2.5, "r": 0.4}, {"x": 4.5 - 0.7, "y": 2.5, "r": 0.4},
                                {"x": 4.5, "y": 2.5 + 0.7, "r": 0.4}, {"x": 4.5, "y": 2.5 - 0.7, "r": 0.4}]})
        try:
            sa.sim.x, sa.sim.y, sa.sim.yaw = 4.5, 2.5, 0.0
            sa.wait_sim(1.0)
            stt = run(sa, "selfmask", lambda t, o: "Capture" if "Capture" in o else o[0])
            s = stt.step("selfmask")
            self.assertEqual(s["status"], FAIL, s["msg"])
            self.assertIn("WORLD", s["msg"])
            self.assertIsNone(sa.core.selfmask.lidar_r, "nothing stored")
        finally:
            sa.stop()

    def test_selfmask_save_writes_the_file_and_the_ledger(self):
        sa = app({"self_parts": [PART]})
        try:
            sa.sim.x, sa.sim.y, sa.sim.yaw = 4.5, 2.5, 0.0
            sa.wait_sim(1.0)
            stt = run(sa, "selfmask", lambda t, o: "Capture" if "Capture" in o else o[0])
            self.assertFalse(os.path.exists(sa.core.selfmask.path()))
            stt.save()
            self.assertTrue(os.path.exists(sa.core.selfmask.path()))
            self.assertIn("selfmask.mask", calreport.load_ledger(sa.cfg))
        finally:
            sa.stop()

    def test_depth_tag_step_finds_and_proposes_the_right_tag_size(self):
        sa = app({"camera_true": {"tag_size_m": 0.30}})
        try:
            sa.wait_sim(1.0)
            stt = run(sa, "depth_tag", lambda t, o: "Skip" if "Skip" in o else o[0])
            s = stt.step("depth_tag")
            self.assertIn(s["status"], (WARN, FAIL), s["msg"])
            ch = {c["path"]: c for c in s["changes"]}
            self.assertAlmostEqual(ch["vision.tag_size_m"]["after"], 0.30, delta=0.02, msg=s["msg"])
            self.assertAlmostEqual(sa.cfg["vision"]["tag_size_m"], ch["vision.tag_size_m"]["after"], places=3)       # applied live
            self.assertEqual(stt.discard("vision.tag_size_m"), True)
            self.assertAlmostEqual(sa.cfg["vision"]["tag_size_m"], ch["vision.tag_size_m"]["before"], places=3)       # taken back
            self.assertTrue(s["todo"])
        finally:
            sa.stop()

    def test_the_tag_size_is_never_changed_without_a_person_saying_so(self):
        sa = app({"camera_true": {"tag_size_m": 0.30}})
        try:
            sa.wait_sim(1.0)
            size = sa.cfg["vision"]["tag_size_m"]
            stt = run(sa, "depth_tag", lambda t, o: "Keep" if "Keep" in o else ("Skip" if "Skip" in o else o[0]))
            self.assertIn("NOT changed", stt.step("depth_tag")["msg"])
            self.assertNotIn("vision.tag_size_m", stt.fixes)
            stt.auto_answer = None                                            # the guided run: a passive batch, nobody is asked
            stt._exec(stt.step("depth_tag"), batch=True)
            self.assertIn("NOT changed", stt.step("depth_tag")["msg"])
            self.assertNotIn("vision.tag_size_m", stt.fixes)
            stt.readonly = True                                               # the full self-test proposes it; its one 'apply all' button leaves it out
            stt._exec(stt.step("depth_tag"), batch=True)
            stt.readonly = False
            self.assertEqual([c["path"] for c in stt.step("depth_tag")["changes"]], ["vision.tag_size_m"])
            self.assertEqual(stt.apply_proposals()["skipped"], ["vision.tag_size_m"])
            self.assertEqual(sa.cfg["vision"]["tag_size_m"], size)
        finally:
            sa.stop()


class ReceiverTests(unittest.TestCase):
    def test_a_missing_receiver_is_skipped_in_webots_and_still_warned_about_on_the_rover(self):
        from types import SimpleNamespace as NS
        for webots, want in ((True, "skipped"), (False, "warn")):
            st = NS(health=dict(motor=dict(connected=True, rc_valid=False)), is_webots=webots)
            self.assertEqual(SelfTest.t_rc(st, {})[0], want)


class FrameworkTests(IsolatedTest):
    def test_quick_check_changes_nothing_and_is_short(self):
        sa = app()
        try:
            sa.wait_sim(1.0)
            before = dict(sa.cfg["vision"]), dict(sa.cfg["depth"]), dict(sa.cfg["imu"])
            t0 = sa.io.t
            stt = run(sa, None, quick=True)
            took = sa.io.t - t0
            self.assertEqual(stt.fixes, {})
            self.assertEqual((dict(sa.cfg["vision"]), dict(sa.cfg["depth"]), dict(sa.cfg["imu"])), before)
            self.assertLess(took, 60.0, "the quick check must stay far below 2 minutes of rover time")
            qr = stt.quick_result
            self.assertIsNotNone(qr)
            ids = {x["id"] for x in qr["steps"]}
            self.assertTrue({"lidar_rate", "depth_floor", "selfmask"} <= ids)
            self.assertNotIn("turn_check", ids)                                # nothing moves in the quick check
        finally:
            sa.stop()

    def test_quick_check_reports_a_setting_that_drifted_without_changing_it(self):
        # depth_true: the simulator took the mount from the same setting, so nothing drifted; the test only passed because the step saw the wall
        sa = app({"camera_true": {}, "depth_true": {"z_m": 0.6}})
        try:
            sa.wait_sim(1.0)
            # STALE (2026-12-24): the simulator renders the depth image from cfg["depth"] unless sim.depth_true is set, and set_param changes that
            # same dict, so the "real mount" followed the drifted setting and the step measured 0.35 = the setting (pass). Pin the real mount.
            real_z = float(sa.cfg["depth"]["z_m"])
            sa.cfg["sim"]["depth_true"] = {"z_m": real_z}
            drifted = real_z + 0.15
            sa.app.set_param("depth.z_m", drifted, persist=False)              # the setting no longer matches the real mount
            stt = run(sa, None, quick=True)
            s = stt.step("depth_floor")
            self.assertEqual(s["status"], FAIL if "wall" in s["msg"] or "not the floor" in s["msg"] else WARN, s["msg"])
            self.assertAlmostEqual(sa.cfg["depth"]["z_m"], drifted)            # untouched
            self.assertEqual(stt.fixes, {})
        finally:
            sa.stop()

    def test_guided_order_blocks_on_failed_deps_and_passive_steps_share_a_window(self):
        sa = app()
        try:
            sa.wait_sim(1.0)
            stt = sa.app.selftest
            stt.auto_answer = lambda t, o: o[0]
            for s in stt.steps:
                if s["id"] not in ("bandwidth", "lidar_rate", "imu", "imu_drift", "depth_floor", "vo_scale", "cam_focal"):
                    s["status"] = SKIPPED
            stt.step("cam_focal")["status"] = FAIL
            t0 = sa.io.t
            stt.run("all")
            sa.wait_thread(lambda: stt.worker, 300)
            took = sa.io.t - t0
            self.assertEqual(stt.step("vo_scale")["status"], BLOCKED)
            self.assertIn("failed", stt.step("vo_scale")["msg"])
            seq = sum(stt.step(i)["dur_s"] or 0 for i in ("bandwidth", "lidar_rate", "imu", "imu_drift", "depth_floor"))
            self.assertLess(took, 0.75 * seq + 5, f"one capture window ({took:.1f} s) instead of the sum ({seq:.1f} s)")
        finally:
            sa.stop()

    def test_report_lists_the_placeholders_and_marks_measured_ones(self):
        sa = app()
        try:
            stt = sa.app.selftest
            r = stt.report()
            paths = {p["path"] for p in r["placeholders"]}
            self.assertIn("imu.yaw_drift_deg_per_min", paths)
            self.assertTrue(all(not p["measured"] for p in r["placeholders"]))
            self.assertEqual(r["placeholders_left"], len(r["placeholders"]))
            calreport.record(sa.cfg, {"imu.yaw_drift_deg_per_min": 2.1}, step="imu_drift")
            r = stt.report()
            row = [p for p in r["placeholders"] if p["path"] == "imu.yaw_drift_deg_per_min"][0]
            self.assertTrue(row["measured"])
            self.assertEqual(row["step"], "imu_drift")
            self.assertEqual(r["placeholders_left"], len(r["placeholders"]) - 1)
        finally:
            sa.stop()

    def test_imu_drift_waits_for_a_rover_that_is_still_coasting(self):
        sa = app(depth=False)
        try:
            sa.wait_sim(1.0)
            sa.sim.yaw += 0.0
            stt = run(sa, "imu_drift")
            s = stt.step("imu_drift")
            self.assertEqual(s["status"], PASS, s["msg"])
            self.assertLess(s["data"]["drift_deg_min"], 3.0)
            self.assertIn("first_half", s["data"])
        finally:
            sa.stop()


if __name__ == "__main__":
    unittest.main()

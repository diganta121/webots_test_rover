"""Tools that run on top of the App: pattern test, auto-tuner, self-test calibration steps, dashboard HTTP API.
Each test runs the full App on the simulator in a background thread (faster than real time).
python -m unittest tests.test_tools -v"""
import json
import math
import os
import socket
import sys
import time
import unittest

from tests import IsolatedTest
import urllib.request

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
import tests  # noqa: F401,E402  (keeps your real settings and data/ out of the tests)
from autonomy.sim.kinsim import rot_zyx
from tests.apprun import SimApp
from tests.harness import front_of_cfg


class PatternTests(IsolatedTest):
    def test_square_pattern_compares_sources_against_truth(self):
        sa = SimApp(stage=3, speed=40).start()
        try:
            sa.wait_sim(1.0)
            self.assertTrue(sa.app.pattern.start("square", size=0.8, speed=0.15, turn=0.6))
            sa.wait_thread(lambda: sa.app.pattern.thread, 120)
            r = sa.app.pattern.state["result"]
            self.assertIsNotNone(r, sa.app.pattern.state)
            src = r["sources"]
            for k in ("cmd", "enc", "imu", "ekf", "truth"):
                self.assertIn(k, src)
            self.assertTrue(r["has_truth"])
            self.assertGreater(src["truth"]["path_m"], 2.5)
            self.assertLess(src["ekf"]["err_vs_truth_m"], src["cmd"]["err_vs_truth_m"] + 0.05)   # fusion no worse than the command model
            r2 = sa.app.pattern.set_measured(0.05, -0.02, 3.0)
            self.assertIn("err_vs_measured_m", r2["sources"]["ekf"])
        finally:
            sa.stop()

    def test_square_closes_and_reports_requested_vs_measured(self):
        sa = SimApp(stage=3, speed=40).start()
        try:
            sa.wait_sim(1.0)
            self.assertTrue(sa.app.pattern.start("square", size=0.8, speed=0.15, turn=0.6))
            sa.wait_thread(lambda: sa.app.pattern.thread, 120)
            r = sa.app.pattern.state["result"]
            self.assertTrue(r["complete"], sa.app.pattern.state["msg"])
            self.assertEqual(len(r["segments"]), 8)
            self.assertEqual([x["kind"] for x in r["segments"]], ["drive", "turn"] * 4)
            for seg in r["segments"]:
                self.assertTrue(seg["ok"])
                self.assertIn("measured", seg)
            for seg in r["segments"][1::2]:
                self.assertGreater(seg["measured"], 80.0)                  # every pivot really happened
            self.assertLess(r["sources"]["truth"]["closure_m"], 0.15)
            self.assertLess(abs(r["sources"]["truth"]["yaw_end_deg"]), 10.0)
        finally:
            sa.stop()

    def test_a_leg_is_as_long_as_asked(self):
        """Until 2026-12-26 the IMU track ended the legs: it reads 16 % too much in this simulator, so 0.8 m became 0.75 m while the wheels were right."""
        sa = SimApp(stage=3, speed=20).start()
        try:
            sa.wait_sim(1.0)
            self.assertTrue(sa.app.pattern.start("straight", size=0.8, speed=0.15))
            sa.wait_thread(lambda: sa.app.pattern.thread, 120)
            r = sa.app.pattern.state["result"]
            self.assertTrue(r["complete"], sa.app.pattern.state["msg"])
            leg, src = r["segments"][0], r["sources"]
            self.assertAlmostEqual(leg["measured"], src["truth"]["path_m"], delta=0.03)      # what ended the leg is what was driven
            self.assertGreaterEqual(src["truth"]["path_m"], 0.79)
        finally:
            sa.stop()

    def test_safety_hold_mid_turn_pauses_then_resumes_never_skips(self):
        sa = SimApp(stage=3, speed=20).start()
        try:
            sa.wait_sim(1.0)
            self.assertTrue(sa.app.pattern.start("square", size=0.5, speed=0.15, turn=0.6))
            pat = sa.app.pattern
            sa.wait_sim(60, until=lambda: pat.state["progress"] >= 0.12 or not pat.thread.is_alive())    # first leg done, now turning
            sa.io.manual = True                                          # RC takes over: the supervisor zeroes the motors
            sa.wait_sim(2.0)
            self.assertIn("held by safety", pat.state["msg"])
            sa.io.manual = False
            sa.wait_thread(lambda: pat.thread, 120)
            r = pat.state["result"]
            self.assertTrue(r["complete"], pat.state["msg"])
            self.assertGreater(r["held_s"], 1.0)
            for seg in r["segments"][1::2]:
                self.assertGreater(seg["measured"], 80.0)
        finally:
            sa.stop()

    def test_long_hold_aborts_with_the_reason(self):
        sa = SimApp(stage=3, speed=20, overrides={"pattern": {"hold_abort_s": 2.0}}).start()
        try:
            sa.wait_sim(1.0)
            self.assertTrue(sa.app.pattern.start("square", size=0.5, speed=0.15, turn=0.6))
            pat = sa.app.pattern
            sa.wait_sim(60, until=lambda: pat.state["progress"] >= 0.12)
            sa.io.manual = True
            sa.wait_thread(lambda: pat.thread, 60)
            r = pat.state["result"]
            self.assertFalse(r["complete"])
            self.assertIn("manual", r["failures"][0]["reason"])
            self.assertIn("FAILED", pat.state["msg"])
        finally:
            sa.stop()

    def test_preflight_refuses_under_manual_estop_and_mission(self):
        sa = SimApp(stage=3, speed=40).start()
        try:
            sa.wait_sim(1.0)
            sa.io.manual = True
            sa.wait_sim(0.5)
            self.assertFalse(sa.app.pattern.start("square"))
            self.assertIn("manual", sa.app.pattern.state["msg"])
            sa.io.manual = False
            sa.wait_sim(0.5)
            sa.app.core.emergency(True)
            self.assertFalse(sa.app.pattern.start("square"))
            self.assertIn("e-stop", sa.app.pattern.state["msg"])
            sa.app.core.emergency(False)
            sa.app.core.mission.running = True
            self.assertFalse(sa.app.pattern.start("square"))
            self.assertIn("mission", sa.app.pattern.state["msg"])
            sa.app.core.mission.running = False
        finally:
            sa.stop()

    def test_segments(self):
        from autonomy.pattern import segments
        seg = segments("out_and_back", 1.0, 0.1, 0.5)
        self.assertAlmostEqual(sum(v * t for v, w, t in seg), 2.0)
        self.assertAlmostEqual(sum(w * t for v, w, t in seg), 2 * math.pi)


class AutoTuneTests(IsolatedTest):
    def test_turn_sweep_finds_a_reliable_rate(self):
        st = front_of_cfg(0, 2.5)
        sa = SimApp(stage=2, speed=40, start=st, overrides={"mission": {"tour": [0]}}).start()
        try:
            t = sa.app.tuner
            t.auto_answer = "Ready"
            t.settings["turn_sweep"].update(rates=[0.4, 0.9, 2.5], revs=1)
            sa.wait_sim(0.5)
            t.run(["turn_sweep"])
            sa.wait_thread(lambda: t.thread, 150)
            r = t.results["turn_sweep"]
            self.assertEqual(r["status"], "done", r["msg"])
            self.assertIn("search.sweep_rate_rad_s", t.pending)
            rates = [row["setting"] for row in r["table"]]
            self.assertIn(0.4, rates)
            self.assertLessEqual(t.pending["search.sweep_rate_rad_s"], 0.9 * 0.9 * 2.5 + 1e-6)
            n = t.apply()
            self.assertGreater(n, 0)
            self.assertAlmostEqual(sa.app.cfg["search"]["sweep_rate_rad_s"], t.pending["search.sweep_rate_rad_s"])
        finally:
            sa.stop()

    def test_heading_pid_grid(self):
        sa = SimApp(stage=2, speed=40).start()
        try:
            t = sa.app.tuner
            t.auto_answer = "Ready"
            t.settings["heading_pid"].update(kp=[0.6, 1.8], kd=[0.0, 0.3])
            sa.wait_sim(0.5)
            t.run(["heading_pid"])
            sa.wait_thread(lambda: t.thread, 150)
            r = t.results["heading_pid"]
            self.assertEqual(r["status"], "done", r["msg"])
            self.assertEqual(len(r["table"]), 4)
            self.assertIn("approach.k_w", t.pending)
        finally:
            sa.stop()


    def test_heading_pid_all_tries_failing_is_an_error(self):
        """No gain settles -> the run is an error and nothing is proposed (it must never read as a pass)."""
        sa = SimApp(stage=2, speed=40).start()
        try:
            t = sa.app.tuner
            t.auto_answer = "Ready"
            t.settings["heading_pid"].update(kp=[0.6], kd=[0.0], settle_deg=0.0001)
            sa.wait_sim(0.5)
            t.run(["heading_pid"])
            sa.wait_thread(lambda: t.thread, 150)
            r = t.results["heading_pid"]
            self.assertEqual(r["status"], "error", r)
            self.assertIn("FAILED", r["msg"])
            self.assertEqual(r["proposal"], {})
            self.assertFalse(any(k.startswith("approach.k_w") for k in t.pending))
        finally:
            sa.stop()


class SelfTestCalibrationTests(IsolatedTest):
    def _run_step(self, sa, sid, answers=None):
        stt = sa.app.selftest
        stt.auto_answer = answers or (lambda text, opts: opts[0])
        stt.run(sid)
        sa.wait_thread(lambda: stt.worker, 120)
        return stt.step(sid)

    def test_imu_mount_calibration_on_a_rotated_imu(self):
        sa = SimApp(stage=2, speed=25, overrides={"sim": {"imu_mount_deg": [90, 0, 180]}}).start()
        try:
            sa.wait_sim(1.0)
            s = self._run_step(sa, "imu_mount")
            self.assertEqual(s["status"], "pass", s["msg"])
            R = np.array(sa.app.selftest.fixes["imu.mount_matrix"])
            R_true = rot_zyx(math.radians(90), 0, math.radians(180))
            err = math.degrees(math.acos(max(-1, min(1, (np.trace(R @ R_true.T) - 1) / 2))))
            self.assertLess(err, 8.0)
            roll, pitch, _ = sa.core.imu.mount.attitude(sa.sim.imu_sample().q)     # applied live: attitude is level again
            self.assertLess(abs(math.degrees(roll)), 4)
            self.assertLess(abs(math.degrees(pitch)), 4)
        finally:
            sa.stop()

    def test_gyro_scale_and_drift(self):
        sa = SimApp(stage=2, speed=25).start()
        try:
            sa.wait_sim(1.0)
            s = self._run_step(sa, "gyro_scale")
            self.assertEqual(s["status"], "pass", s["msg"])
            self.assertAlmostEqual(sa.app.selftest.fixes["imu.gyro_scale"], 1.0)
            s = self._run_step(sa, "imu_drift")
            self.assertIn(s["status"], ("pass", "warn"), s["msg"])
            self.assertIn("imu.yaw_drift_deg_per_min", sa.app.selftest.fixes)
        finally:
            sa.stop()

    def test_depth_floor_and_cam_lidar(self):
        # STALE (2026-12-24): the webots profile camera is now 0.6 m up (owner's CAD rover; was 0.2 m). Its lower image rows then see the floor only
        # up to ~1.4 m while the fit range is 0.4-3 m, so a wall 2 m ahead filled most of them and the step (rightly) refused the wall plane
        # ("probably a wall"). Stand 3.6 m from the wall so the wall is beyond the fit range and the floor is what the step measures.
        st = front_of_cfg(1, 3.6)
        sa = SimApp(stage=5, speed=25, start=st, overrides={"depth": {"enabled": True, "pitch_deg": 6.0}, "sim": {"marker_noise_m": 0.0, "marker_noise_deg": 0.0, "depth_true": {"pitch_deg": 6.0}}}).start()
        try:
            sa.wait_sim(1.5)
            sa.app.cfg["depth"]["pitch_deg"] = 0.0                       # processor believes the wrong pitch; the sim keeps rendering at 6
            s = self._run_step(sa, "depth_floor")
            self.assertEqual(s["status"], "pass", s["msg"])
            self.assertAlmostEqual(sa.app.selftest.fixes["depth.pitch_deg"], 6.0, delta=0.5)     # (depth_true keeps the simulated mount at 6: without it the sim followed the setting)
        finally:
            sa.stop()

    def test_cam_lidar_alignment_detects_a_rotated_lidar(self):
        st = front_of_cfg(1, 2.0)
        sa = SimApp(stage=5, speed=25, start=st, overrides={"lidar": {"yaw_deg": 4.0}, "sim": {"marker_noise_m": 0.0, "marker_noise_deg": 0.0}}).start()
        try:
            sa.wait_sim(1.5)
            s = self._run_step(sa, "cam_lidar")
            self.assertIn(s["status"], ("pass", "warn"), s["msg"])
            self.assertAlmostEqual(s["data"]["bearing_diff_deg"], -4.0, delta=1.5)
        finally:
            sa.stop()


class DashboardTests(IsolatedTest):
    def test_http_api(self):
        with socket.socket() as so:
            so.bind(("127.0.0.1", 0))
            port = so.getsockname()[1]
        sa = SimApp(stage=5, speed=10, overrides={"dashboard": {"enabled": True, "port": port}})
        sa.app.cfg["dashboard"]["enabled"] = True
        sa.app.start_dashboard()
        sa.start()
        base = f"http://127.0.0.1:{port}"

        def get(p):
            with urllib.request.urlopen(base + p, timeout=10) as r:
                return r.read()

        def post(p, body):
            req = urllib.request.Request(base + p, data=json.dumps(body).encode(), headers={"Content-Type": "application/json"})
            with urllib.request.urlopen(req, timeout=10) as r:
                return json.loads(r.read())
        try:
            sa.wait_sim(2.0)
            self.assertIn(b"Caterpillar rover", get("/"))
            self.assertIn(b"function render", get("/app.js"))
            st = json.loads(get("/api/state"))
            for k in ("mission", "params", "toggles", "selftest", "pattern", "tuner", "memory", "flips", "imu", "slam"):
                self.assertIn(k, st)
            w = json.loads(get("/api/world"))
            self.assertEqual((w["W"], w["H"]), (9.0, 5.0))
            self.assertIn("robot", w)
            names = json.loads(get("/api/series/names"))
            self.assertIn("cmd.v", names)
            ser = json.loads(get("/api/series?names=cmd.v,imu.roll"))
            self.assertEqual(len(ser["t"]), len(ser["cmd.v"]))
            lg = json.loads(get("/api/log?level=DEBUG"))
            self.assertTrue(lg["events"])
            self.assertIn(b"t,", get("/api/series.csv")[:10])
            self.assertTrue(get("/lidar.png").startswith(b"\x89PNG"))
            self.assertTrue(get("/depth.jpg").startswith(b"\xff\xd8"))
            self.assertTrue(post("/api/cmd", {"name": "world", "arg": {"op": "add_obstacle", "kind": "rock", "x": 4.0, "y": 2.0}})["ok"])
            self.assertTrue(post("/api/param", {"path": "search.sweep_rate_rad_s", "value": 0.5, "persist": False})["ok"])
            self.assertAlmostEqual(sa.app.cfg["search"]["sweep_rate_rad_s"], 0.5)
            self.assertTrue(post("/api/pattern", {"action": "cancel"})["ok"])
            self.assertTrue(post("/api/tune", {"action": "setting", "exp": "turn_sweep", "key": "revs", "value": 2})["ok"])
            self.assertFalse(json.loads(get("/api/ports"))["hardware"])
        finally:
            sa.app.dashboard.stop()
            sa.stop()


if __name__ == "__main__":
    unittest.main()

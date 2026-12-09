"""v10 GUI: the quick full self-test without hands. Nothing moves unless "allow small motions" is on; steps that need the operator are
listed as "skipped: needs you" with their reason; the report lists every proposal; "Apply all proposals" goes through the same
set_param path as Save fixes. Simulator only (no hardware). python -m unittest tests.test_selftest_full -v"""
import os
import sys
import threading
import unittest

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
import tests  # noqa: F401,E402
from tests import IsolatedTest
from tests.apprun import SimApp
from tests.harness import front_of_cfg
from autonomy.selftest import META, MOTION_ANSWERS, SKIPPED, UNATTENDED, SelfTest


def _sim_app(start_pose_from_tag):
    ov = {"sim": {"marker_noise_m": 0.0, "marker_noise_deg": 0.0, "depth_tag_boards": True}, "depth": {"enabled": True, "min_range_m": 0.2}}
    sa = SimApp(stage=5, speed=30, start=front_of_cfg(1, 2.0), overrides=ov).start()
    if not start_pose_from_tag:
        sa.sim.x, sa.sim.y, sa.sim.yaw = 4.5, 2.5, 0.0                   # open space, no tag in view
    sa.wait_sim(1.0)
    return sa


def open_floor_app():
    return _sim_app(start_pose_from_tag=False)


def tag_view_app():
    """Standing 2 m in front of tag 1 (the depth tag step can see it, so its optional pivot is reachable)."""
    return _sim_app(start_pose_from_tag=True)


def record_motion(app):
    """Every drive command with a non-zero speed or turn that reaches the motor adapter."""
    moves, orig = [], app.io.apply

    def spy(cmd):
        if abs(cmd.v) > 1e-6 or abs(cmd.w) > 1e-6:
            moves.append((round(cmd.v, 3), round(cmd.w, 3)))
        return orig(cmd)
    app.io.apply = spy
    return moves


def run_full_and_wait(sa, allow_small=False):
    stt = sa.app.selftest
    assert stt.run_full(allow_small=allow_small)
    sa.wait_thread(lambda: stt.worker, 600)
    return stt


class DefaultAnswerTests(unittest.TestCase):
    """The answer taken when nobody is asked: never a pivot unless small motions are allowed."""

    def setUp(self):
        self.stt = SelfTest.__new__(SelfTest)                             # no app needed for the answer rule
        self.stt.allow_small = False

    def test_selfmask_takes_capture_not_the_pivot_by_default(self):
        self.assertEqual(self.stt._default_answer(("Capture", "Capture and pivot", "Skip"), False), "Capture")

    def test_depth_tag_pivot_is_skipped_by_default(self):
        self.assertEqual(self.stt._default_answer(("Pivot", "Skip"), False), "Skip")

    def test_small_motions_allowed_take_the_pivot(self):
        self.stt.allow_small = True
        self.assertEqual(self.stt._default_answer(("Capture", "Capture and pivot", "Skip"), False), "Capture and pivot")
        self.assertEqual(self.stt._default_answer(("Pivot", "Skip"), False), "Pivot")

    def test_steps_that_only_move_forward_are_never_chosen_unattended(self):
        self.assertEqual(self.stt._default_answer(("Done", "Back up 0.7 m", "Skip"), False), "Done")
        self.assertNotIn("Back up 0.7 m", MOTION_ANSWERS)

    def test_numbers_are_left_empty(self):
        self.assertIsNone(self.stt._default_answer(("Submit", "Skip"), True))

    def test_the_two_pivot_answers_of_the_steps_are_motion_answers(self):
        self.assertEqual(set(MOTION_ANSWERS), {"Capture and pivot", "Pivot"})


class FullRunTests(IsolatedTest):
    def test_nothing_moves_when_small_motions_are_off(self):
        for make in (open_floor_app, tag_view_app):                      # the tag view is where a pivot could happen
            sa = make()
            try:
                moves = record_motion(sa.app)
                x0, y0, yaw0 = sa.sim.x, sa.sim.y, sa.sim.yaw
                stt = run_full_and_wait(sa, allow_small=False)
                self.assertEqual(moves, [], f"{make.__name__}: a drive command was sent with small motions off")
                self.assertLess(((sa.sim.x - x0) ** 2 + (sa.sim.y - y0) ** 2) ** 0.5, 1e-3, make.__name__)
                self.assertLess(abs(sa.sim.yaw - yaw0), 1e-3, make.__name__)
                self.assertIsNotNone(stt.full_result)
                self.assertNotIn("Pivot check", stt.step("depth_tag")["msg"], make.__name__)
            finally:
                sa.stop()

    def test_steps_that_need_the_operator_are_named_with_the_reason(self):
        sa = open_floor_app()
        try:
            stt = run_full_and_wait(sa)
            rep = stt.full_result
            byid = {r["id"]: r for r in rep["rows"]}
            for sid in ("rc", "lidar_axes", "imu_cal", "imu_mount", "cam_focal", "motors", "encoders", "turn_check", "watchdog"):
                self.assertEqual(byid[sid]["verdict"], "SKIPPED: needs you", sid)
                self.assertTrue(byid[sid]["why"], sid)
                self.assertEqual(stt.step(sid)["status"], SKIPPED)
                self.assertIn("skipped: needs you", stt.step(sid)["msg"])
                self.assertEqual(byid[sid]["why"], META[sid]["todo"])
            for sid in UNATTENDED:
                self.assertNotEqual(byid[sid]["verdict"], "SKIPPED: needs you", sid)
            for s in stt.steps:
                if s["quick"]:
                    self.assertIn(s["id"], {r["id"] for r in rep["rows"] if r["verdict"] != "SKIPPED: needs you"}, s["id"])
        finally:
            sa.stop()

    def test_report_lists_every_proposal_and_changes_nothing_yet(self):
        sa = open_floor_app()
        try:
            cfg_before = {p: _get(sa.app.cfg, p) for p in ("depth.z_m", "depth.pitch_deg", "camera.pitch_deg", "camera.hfov_rad")}
            stt = run_full_and_wait(sa)
            rep = stt.full_result
            listed = [(p["step"], p["path"]) for p in rep["proposals"]]
            expected = [(s["id"], ch["path"]) for s in stt.steps for ch in s["changes"] if ch["state"] == "proposed"]
            self.assertEqual(listed, expected)
            self.assertEqual(sum(rep["counts"].values()), len(rep["rows"]))
            self.assertEqual(stt.snapshot()["fixes"], {}, "nothing applied live")
            for p, v in cfg_before.items():
                self.assertEqual(_get(sa.app.cfg, p), v, p)
        finally:
            sa.stop()

    def test_apply_all_proposals_uses_the_set_param_path_and_records_the_ledger(self):
        sa = open_floor_app()
        try:
            stt = run_full_and_wait(sa)
            props = [p for p in stt.full_result["proposals"] if p["path"] != "selfmask.mask"]
            calls = []
            orig = sa.app.set_param

            def spy(path, value, persist=True):
                calls.append((path, persist))
                return orig(path, value, persist=persist)
            sa.app.set_param = spy
            r = stt.apply_proposals()
            self.assertTrue(r["ok"], r)
            self.assertEqual(sorted(p for p, _ in calls), sorted(p["path"] for p in props))
            self.assertTrue(all(persist for _, persist in calls))
            self.assertEqual(stt.full_result["proposals"], [], "no proposal is left after applying")
            for p in props:
                self.assertEqual(_get(sa.app.cfg, p["path"]), p["after"], p["path"])
        finally:
            sa.stop()

    def test_apply_is_refused_while_a_self_test_runs(self):
        sa = open_floor_app()
        try:
            stop = threading.Event()
            stt = sa.app.selftest
            stt.worker = threading.Thread(target=stop.wait, daemon=True)
            stt.worker.start()
            try:
                r = stt.apply_proposals()
                self.assertFalse(r["ok"])
                self.assertIn("running", r["msg"])
            finally:
                stop.set()
        finally:
            sa.stop()

    def test_small_motions_on_allow_the_depth_tag_pivot(self):
        sa = tag_view_app()
        try:
            moves = record_motion(sa.app)
            stt = run_full_and_wait(sa, allow_small=True)
            self.assertTrue(moves, "with small motions allowed the +-20 degree pivot should turn the rover")
            self.assertIn("Pivot check", stt.step("depth_tag")["msg"])
        finally:
            sa.stop()


class FullRunHttpTests(IsolatedTest):
    def test_round_trip_through_the_http_endpoint(self):
        import json
        import socket
        import urllib.request
        with socket.socket() as so:
            so.bind(("127.0.0.1", 0))
            port = so.getsockname()[1]
        ov = {"dashboard": {"enabled": True, "port": port}, "sim": {"marker_noise_m": 0.0, "marker_noise_deg": 0.0, "depth_tag_boards": True},
              "depth": {"enabled": True, "min_range_m": 0.2}}
        sa = SimApp(stage=5, speed=30, start=front_of_cfg(1, 2.0), overrides=ov)
        sa.app.cfg["dashboard"]["enabled"] = True
        sa.app.start_dashboard()
        sa.start()
        base = f"http://127.0.0.1:{port}"

        def post(path, body):
            req = urllib.request.Request(base + path, data=json.dumps(body).encode(), headers={"Content-Type": "application/json"}, method="POST")
            return json.loads(urllib.request.urlopen(req, timeout=10).read())
        try:
            page = urllib.request.urlopen(base + "/", timeout=10).read()
            self.assertIn(b'id="fullSmallH"', page)                        # the home page button and the self-test page button
            self.assertIn(b'id="stFull"', page)
            self.assertTrue(post("/api/selftest", {"action": "full", "allow_small": False})["ok"])
            sa.wait_thread(lambda: sa.app.selftest.worker, 600)
            st = json.loads(urllib.request.urlopen(base + "/api/state", timeout=10).read())["selftest"]
            self.assertEqual(st["mode"], None)
            self.assertIsNotNone(st["full"])
            self.assertFalse(st["allow_small"])
            r = post("/api/selftest", {"action": "apply_proposals"})
            self.assertTrue(r["ok"])
            self.assertIn("applied", r["result"]["msg"])
        finally:
            sa.app.dashboard.stop()
            sa.stop()


def _get(cfg, dotted):
    from autonomy.app import get_path
    return get_path(cfg, dotted)


if __name__ == "__main__":
    unittest.main()

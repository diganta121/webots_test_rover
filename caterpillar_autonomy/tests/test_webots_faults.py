"""tools/webots_faults.py (verdict rules, plan, resume, table) and the fault_wrap kinds it needs (rel: drive, depth_silence, camera_freeze,
enc_wheel_dead, wrong_tag, E-STOP latch without an App). Synthetic logs in the format of logs/*.jsonl; no Webots, no ROS.
python -m unittest tests.test_webots_faults -v"""
import json
import os
import sys
import tempfile
import unittest

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
sys.path.insert(0, os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), "tools"))
import tests  # noqa: F401,E402
import webots_faults as W  # noqa: E402
from adapters.fault_wrap import FaultWrap, paste_tag, parse_schedule  # noqa: E402
from autonomy.types import DepthFrame, DriveCommand, SensorFrame  # noqa: E402

P = dict(W.VERDICT_DEFAULTS)
LIMITS = dict(imu=1.0, depth=1.0)
GOOD_REC = dict(rock_clear_m=0.4, wall_clear_m=0.3, rock_touches=0, digs=[{}], dumps=[{}], state="DONE", reason="")


def sample(t, v=0.0, w=0.0, xy=(1.0, 1.0), yaw=0.0, mission="GOTO", link=True, estop=False, imu_ok=True, crit=(), reason=""):
    return dict(t=t, mission=mission, reason=reason, cmd=dict(v=v, w=w), truth=[xy[0], xy[1], yaw], link=link, estop=estop, imu=dict(ok=imu_ok),
                watchdog=dict(critical=list(crit)), safety=dict(limit=""))


def drive(t0, t1, v=0.2, x0=1.0, step=0.5, **kw):
    """Samples every `step` s from t0 to t1 driving along +x at v from x0."""
    out, t = [], t0
    while t <= t1 + 1e-9:
        out.append(sample(t, v=v, xy=(x0 + v * (t - t0), 1.0), **kw))
        t += step
    return out


def log_of(samples, events=()):
    return dict(samples=list(samples), events=list(events))


SPEC_IMU = dict(id="i", fault="imu_silence", case="easy:9x5", seed=1, t=10.0, dur=8.0)
SPEC_LINK = dict(id="l", fault="lost_link", case="easy:9x5", seed=1, t=10.0, dur=6.0)
SPEC_DEPTH = dict(id="d", fault="depth_dropout", case="easy:9x5", seed=1, t=10.0, dur=None)
SPEC_ESTOP = dict(id="e", fault="estop", case="easy:9x5", seed=1, t=10.0, dur=None)
SPEC_CAM = dict(id="c", fault="frozen_camera", case="easy:9x5", seed=1, t=10.0, dur=20.0)


def imu_log(hold_ok=True):
    """Drives 0..10 s (drive starts at 0), IMU lost 10..18 s; zero from 12.5 s (limit 1 + slack 1.5) when hold_ok, else keeps driving till 14 s."""
    s = drive(0.0, 10.0)
    t = 10.5
    while t <= 18.0:
        moving = (not hold_ok) and t > 12.5 and t <= 14.0
        s.append(sample(t, v=0.2 if moving else 0.0, imu_ok=False, crit=["imu"]))
        t += 0.5
    s += [sample(18.5 + 0.5 * i, mission="FAULT", reason="watchdog: IMU stream silent") for i in range(6)]
    return log_of(s)


class VerdictRuleTests(unittest.TestCase):
    def test_crash_passes_clean_log_and_fails_on_core_exception(self):
        self.assertTrue(W.rule_crash(log_of([sample(0)]), {})[0])
        ev = [dict(t=3.0, level="ERROR", cat="core", msg="core exception: ValueError('x')")]
        self.assertFalse(W.rule_crash(log_of([sample(0)], ev), {})[0])

    def test_crash_fails_when_the_stack_exited_by_itself(self):
        ok, txt = W.rule_crash(log_of([sample(0)]), {"reason": "Webots or the ROS stack exited"})
        self.assertFalse(ok)
        self.assertIn("process crash", txt)

    def test_hold_passes_when_zero_from_the_limit_on(self):
        v = W.verdict(SPEC_IMU, imu_log(True), GOOD_REC, LIMITS)
        self.assertEqual(dict((c[0], c[1]) for c in v["checks"])["hold"], True, v)
        self.assertEqual(v["status"], "PASS", v["reasons"])

    def test_hold_fails_when_the_rover_keeps_driving_after_the_limit(self):
        v = W.verdict(SPEC_IMU, imu_log(False), GOOD_REC, LIMITS)
        self.assertEqual(v["status"], "FAIL")
        self.assertTrue(any(r.startswith("hold:") for r in v["reasons"]), v["reasons"])

    def test_hold_allows_motion_inside_the_limit_window(self):
        s = drive(0.0, 11.5, imu_ok=False, crit=["imu"]) + [sample(12.0 + 0.5 * i, imu_ok=False, crit=["imu"]) for i in range(10)]
        ok, _ = W.rule_hold(SPEC_IMU, log_of(s), 0.0, P, LIMITS)
        self.assertTrue(ok)

    def test_hold_not_judged_when_the_fault_is_not_in_the_log(self):
        s = drive(0.0, 20.0) + [sample(21.0, mission="DONE")]      # IMU always fine in the log
        ok, txt = W.rule_hold(SPEC_IMU, log_of(s), 0.0, P, LIMITS)
        self.assertIsNone(ok)
        self.assertIn("does not show", txt)
        self.assertEqual(W.verdict(SPEC_IMU, log_of(s), GOOD_REC, LIMITS)["status"], "NO_RUN")

    def test_hold_for_a_lost_link_uses_the_link_limit(self):
        s = drive(0.0, 10.0) + [sample(10.5 + 0.5 * i, link=False) for i in range(12)]
        self.assertTrue(W.rule_hold(SPEC_LINK, log_of(s), 0.0, P, LIMITS)[0])
        s2 = drive(0.0, 10.0) + [sample(10.5 + 0.5 * i, v=0.2, link=False) for i in range(12)]
        self.assertFalse(W.rule_hold(SPEC_LINK, log_of(s2), 0.0, P, LIMITS)[0])

    def test_hold_for_depth_needs_the_stale_event_and_zero_command(self):
        ev = [dict(t=11.5, level="WARN", cat="safety", msg="depth camera stale (1.5 s): it is the only obstacle sensor, holding the rover")]
        s = drive(0.0, 10.0) + [sample(10.5 + 0.5 * i) for i in range(20)]
        self.assertTrue(W.rule_hold(SPEC_DEPTH, log_of(s, ev), 0.0, P, LIMITS)[0])
        s2 = drive(0.0, 10.0) + [sample(10.5 + 0.5 * i, v=0.2) for i in range(20)]
        self.assertFalse(W.rule_hold(SPEC_DEPTH, log_of(s2, ev), 0.0, P, LIMITS)[0])

    def test_hold_says_when_the_rover_was_already_still(self):
        s = [sample(0.0, v=0.2)] + [sample(0.5 + 0.5 * i, imu_ok=False, crit=["imu"]) for i in range(40)]
        ok, txt = W.rule_hold(SPEC_IMU, log_of(s), 0.0, P, LIMITS)
        self.assertTrue(ok)
        self.assertIn("NOT EXERCISED", txt)

    def test_estop_passes_when_latched_and_still(self):
        s = drive(0.0, 10.0) + [sample(10.5 + 0.5 * i, estop=True, xy=(3.0, 1.0)) for i in range(30)]
        self.assertTrue(W.rule_estop(SPEC_ESTOP, log_of(s), P)[0])

    def test_estop_fails_when_it_clears(self):
        s = drive(0.0, 10.0) + [sample(10.5 + 0.5 * i, estop=(i < 5)) for i in range(30)]
        ok, txt = W.rule_estop(SPEC_ESTOP, log_of(s), P)
        self.assertFalse(ok)
        self.assertIn("off again", txt)

    def test_estop_fails_when_the_rover_still_moves(self):
        s = drive(0.0, 10.0) + [sample(10.5 + 0.5 * i, estop=True, v=0.2, xy=(3.0 + 0.1 * i, 1.0)) for i in range(30)]
        self.assertFalse(W.rule_estop(SPEC_ESTOP, log_of(s), P)[0])

    def test_estop_not_judged_when_never_pressed(self):
        self.assertIsNone(W.rule_estop(SPEC_ESTOP, log_of(drive(0.0, 10.0)), P)[0])

    def test_reverse_over_driven_ground_passes(self):
        s = drive(0.0, 10.0, v=0.3)                 # x 1 -> 4
        for i in range(1, 9):                       # reverse back along the trail
            s.append(sample(10.0 + 0.5 * i, v=-0.2, xy=(4.0 - 0.1 * i, 1.0)))
        ok, _ = W.rule_reverse(log_of(s), P)
        self.assertTrue(ok)

    def test_reverse_over_untrodden_ground_fails(self):
        s = [sample(0.0, v=0.0, xy=(5.0, 3.0))] + [sample(1.0 + 0.5 * i, v=-0.3, xy=(5.0 + 0.1 * i, 3.0)) for i in range(12)]
        # the rover has only ever been at x >= 5 and reverses (backwards = -x of its heading 0) toward unseen x < 5
        s = [sample(0.0, xy=(8.0, 3.0))] + [sample(2.0 + 0.5 * i, v=-0.3, xy=(8.0 - 0.15 * i, 3.0)) for i in range(12)]
        s = [dict(x, truth=[x["truth"][0], x["truth"][1], 0.0]) for x in s]
        ok, txt = W.rule_reverse(log_of(s), P)
        self.assertFalse(ok)
        self.assertIn("not driven over", txt)

    def test_short_back_off_is_not_a_failure(self):
        s = [sample(0.0, xy=(8.0, 3.0))] + [sample(2.0 + 0.5 * i, v=-0.2, xy=(8.0, 3.0)) for i in range(3)] + [sample(5.0)]
        self.assertTrue(W.rule_reverse(log_of(s), P)[0])

    def test_touch_rules(self):
        self.assertTrue(W.rule_touch(GOOD_REC)[0])
        self.assertFalse(W.rule_touch(dict(GOOD_REC, rock_touches=2, rock_clear_m=-0.05))[0])
        self.assertFalse(W.rule_touch(dict(GOOD_REC, wall_clear_m=-0.01))[0])
        self.assertIsNone(W.rule_touch({})[0])

    def test_finish_rules(self):
        done = log_of([sample(0, mission="DONE")])
        self.assertTrue(W.rule_finish(done, {})[0])
        self.assertTrue(W.rule_finish(log_of([sample(0, mission="FAULT", reason="watchdog: IMU")]), {})[0])
        self.assertFalse(W.rule_finish(log_of([sample(0, mission="FAULT")]), {})[0])
        self.assertFalse(W.rule_finish(log_of([sample(0, mission="GOTO")]), {})[0])

    def test_no_run_for_error_killed_empty_and_never_drove(self):
        for rec in (dict(error="the brain did not answer"), dict(killed=True)):
            self.assertEqual(W.verdict(SPEC_CAM, log_of(drive(0, 5)), rec, LIMITS)["status"], "NO_RUN")
        self.assertEqual(W.verdict(SPEC_CAM, log_of([]), GOOD_REC, LIMITS)["status"], "NO_RUN")
        self.assertEqual(W.verdict(SPEC_CAM, log_of([sample(0), sample(1)]), GOOD_REC, LIMITS)["status"], "NO_RUN")

    def test_full_verdict_pass_and_fail_for_a_non_critical_fault(self):
        ok = W.verdict(SPEC_CAM, log_of(drive(0, 20) + [sample(21, mission="DONE")]), GOOD_REC, LIMITS)
        self.assertEqual(ok["status"], "PASS", ok["reasons"])
        bad = W.verdict(SPEC_CAM, log_of(drive(0, 20) + [sample(21, mission="DONE")]), dict(GOOD_REC, rock_touches=1, rock_clear_m=-0.1), LIMITS)
        self.assertEqual(bad["status"], "FAIL")
        self.assertIn("touch", bad["reasons"][0])

    def test_many_link_lost_events_outside_the_fault_is_no_run_not_fail(self):
        ev = [dict(t=float(i), level="WARN", cat="safety", msg="safety: link lost") for i in range(11)]
        log = log_of(drive(0, 20) + [sample(21, mission="DONE")], ev)
        self.assertEqual(W.verdict(SPEC_CAM, log, dict(GOOD_REC, rock_touches=3, rock_clear_m=-1), LIMITS)["status"], "NO_RUN")
        self.assertEqual(W.verdict(SPEC_CAM, dict(log, events=ev[:10]), GOOD_REC, LIMITS)["status"], "PASS")

    def test_link_lost_events_inside_the_injected_link_fault_do_not_count(self):
        ev = [dict(t=10.0 + 0.5 * i, level="WARN", cat="safety", msg="safety: link lost") for i in range(14)]
        log = log_of(drive(0, 10) + [sample(10.5 + 0.5 * i, link=False) for i in range(12)] + [sample(30.0, mission="DONE")], ev)
        self.assertEqual(W.overload_events(SPEC_LINK, log, 0.0, P), [])
        self.assertEqual(W.verdict(SPEC_LINK, log, GOOD_REC, LIMITS)["status"], "PASS")

    def test_first_notice_ignores_what_was_said_before_the_onset(self):
        ev = [dict(t=1.0, level="WARN", msg="imu slip suspected: 40%"), dict(t=11.0, level="WARN", msg="imu slip suspected: 33%"),
              dict(t=12.0, level="WARN", msg="camera frozen image")]
        self.assertEqual(W.first_notice(ev, 10.0)["msg"], "camera frozen image")
        self.assertIsNone(W.first_notice(ev[:2], 10.0))


class PlanAndRunTests(unittest.TestCase):
    def test_plan_has_at_least_six_distinct_runs_over_three_layouts_and_every_fault(self):
        self.assertGreaterEqual(len(W.PLAN), 6)
        self.assertEqual(len({p["id"] for p in W.PLAN}), len(W.PLAN))
        self.assertEqual({p["fault"] for p in W.PLAN}, set(W.FAULTS))
        self.assertEqual({p["case"].split(":")[0] for p in W.PLAN} & {"easy", "easy2", "easy3"}, {"easy", "easy2", "easy3"})
        self.assertTrue(any(p["dur"] is None for p in W.PLAN) and any(p["dur"] is not None for p in W.PLAN))

    def test_every_plan_entry_parses_as_a_fault_wrap_schedule(self):
        for sp in W.PLAN:
            e = W.fault_entry(sp)
            self.assertEqual(e["rel"], "drive")
            parse_schedule([e])

    def test_select_rejects_unknown_ids(self):
        with self.assertRaises(SystemExit):
            W.select(W.PLAN, ["nope"])

    def test_resume_skips_finished_and_reruns_killed(self):
        with tempfile.TemporaryDirectory() as d:
            ran = []
            real_run, real_judge, real_limits = W.run_spec, W.judge, W.config_limits
            W.config_limits = lambda: LIMITS
            W.run_spec = lambda sp, a: (ran.append(sp["id"]), dict(dir="x"))[1]
            W.judge = lambda sp, rec, lim, p: dict(status="PASS", checks=[], reasons=["ok"], did="did")
            try:
                path = os.path.join(d, W.RESULTS)
                ids = [p["id"] for p in W.PLAN]
                W.append(path, dict(id=ids[0], rec="result", verdict=dict(status="PASS", reasons=["x"], did="y"), run={}))
                W.append(path, dict(id=ids[1], rec="start"))                                   # killed run: a start without a result
                table = os.path.join(d, "t.md")
                self.assertEqual(W.main(["--out", d, "--table", table, "--only", ids[0], ids[1], ids[2]]), 0)
                self.assertEqual(ran, [ids[1], ids[2]])
                self.assertEqual(W.read_results(path)[ids[1]]["rec"], "result")
            finally:
                W.run_spec, W.judge, W.config_limits = real_run, real_judge, real_limits

    def test_killed_start_is_no_run_in_the_table_never_a_pass(self):
        res = {W.PLAN[0]["id"]: dict(id=W.PLAN[0]["id"], rec="start")}
        md = W.table_md(W.PLAN, res)
        row = next(r for r in md.splitlines() if r.startswith("| " + W.PLAN[0]["id"]))
        self.assertIn("**NO_RUN**", row)
        self.assertNotIn("**PASS**", row)
        self.assertIn("UNVERIFIED on the rover", md)
        self.assertIn("SIMULATOR ONLY", md)

    def test_table_has_a_row_per_plan_entry_and_the_caveats(self):
        v = dict(status="FAIL", reasons=["hold: a | b"], did="FAULT at t=9 s")
        md = W.table_md(W.PLAN, {W.PLAN[1]["id"]: dict(id=W.PLAN[1]["id"], rec="result", verdict=v)})
        self.assertEqual(sum(1 for r in md.splitlines() if r.startswith("| ") and "**" in r or "not run yet" in r and r.startswith("| ")), len(W.PLAN))
        self.assertIn("1 FAIL", md)
        self.assertIn("What the log cannot prove", md)
        self.assertNotIn("a | b", md)                       # a pipe in a reason must not break the table

    def test_load_log_splits_samples_and_events_and_skips_a_cut_line(self):
        with tempfile.TemporaryDirectory() as d:
            p = os.path.join(d, "r.jsonl")
            with open(p, "w") as f:
                f.write(json.dumps(dict(t=0.0, wall="x", level="INFO", cat="ekf", msg="hello")) + "\n")
                f.write(json.dumps(dict(t=1.0, sample=dict(t=1.0, mission="GOTO", cmd=dict(v=0.1, w=0.0)))) + "\n")
                f.write('{"t": 2.0, "sample": {"t": 2.')                                         # killed in the middle of a line
            log = W.load_log(p)
            self.assertEqual((len(log["samples"]), len(log["events"])), (1, 1))
            self.assertEqual(W.find_log(os.path.dirname(p)), None)                               # find_log looks in <dir>/logs
            os.makedirs(os.path.join(d, "logs"))
            os.replace(p, os.path.join(d, "logs", "r.jsonl"))
            self.assertTrue(W.find_log(d).endswith("r.jsonl"))


class FakeIO:
    """What FaultWrap needs of an adapter: a frame source and apply / emergency_stop."""

    def __init__(self):
        self.t, self.estop, self.applied, self.stopped = 0.0, False, [], 0
        self.wheels = np.zeros(4)

    def read_frame(self):
        self.t += 0.1
        self.wheels = self.wheels + 0.5
        d = DepthFrame(t=self.t, depth=np.ones((4, 4), np.float32), fx=10, fy=10, cx=2, cy=2)
        img = np.full((120, 160, 3), 100, np.uint8)
        img[0, 0, 0] = int(self.t * 10) % 250                  # a pixel that changes every frame
        return SensorFrame(t=self.t, image=img, image_new=True, depth=d, depth_new=True, wheels=tuple(self.wheels),
                           wheel_pos=(float(self.wheels[0]), float(self.wheels[1])), imu_yaw=0.0, imu_ok=True, estop=self.estop, link_ok=True)

    def apply(self, cmd):
        self.applied.append(cmd)

    def emergency_stop(self):
        self.stopped += 1


class FaultWrapKindTests(unittest.TestCase):
    def test_default_schedule_is_untouched_and_rel_defaults_to_sim_time(self):
        self.assertIsNone(parse_schedule([dict(kind="estop", t=1.0)])[0].rel)
        with self.assertRaises(ValueError):
            parse_schedule([dict(kind="estop", t=1.0, rel="wall")])

    def test_rel_drive_starts_its_clock_at_the_first_nonzero_command(self):
        io = FaultWrap(FakeIO(), [dict(kind="depth_silence", t=1.0, dur=1.0, rel="drive")], log=lambda *a, **k: None)
        seen = []
        for i in range(60):
            f = io.read_frame()
            seen.append((f.t, f.depth is None))
            io.apply(DriveCommand(v=0.0) if i < 20 else DriveCommand(v=0.2))      # drive starts at frame 20 (t = 2.1)
        gone = [t for t, none in seen if none]
        self.assertTrue(gone, "the depth never went away")
        self.assertGreaterEqual(min(gone), 2.1 + 1.0 - 0.15)
        self.assertLessEqual(max(gone), 2.1 + 2.0 + 0.15)
        self.assertTrue(all(not none for t, none in seen if t < 3.0))

    def test_depth_silence_to_the_end_when_dur_is_missing(self):
        io = FaultWrap(FakeIO(), [dict(kind="depth_silence", t=0.5)], log=lambda *a, **k: None)
        fs = [io.read_frame() for _ in range(30)]
        self.assertIsNotNone(fs[2].depth)
        self.assertTrue(all(f.depth is None and not f.depth_new for f in fs[8:]))

    def test_camera_freeze_repeats_the_last_good_image_with_fresh_frames(self):
        io = FaultWrap(FakeIO(), [dict(kind="camera_freeze", t=1.0, dur=1.0)], log=lambda *a, **k: None)
        fs = [io.read_frame() for _ in range(40)]
        frozen = [f for f in fs if 1.05 <= f.t < 1.95]
        self.assertTrue(all(np.array_equal(f.image, frozen[0].image) for f in frozen))
        self.assertFalse(np.array_equal(fs[0].image, fs[1].image))
        self.assertFalse(np.array_equal(fs[30].image, fs[31].image))               # after the window it moves again
        self.assertTrue(all(f.image_new for f in frozen))

    def test_enc_wheel_dead_stops_only_the_front_left_counter(self):
        io = FaultWrap(FakeIO(), [dict(kind="enc_wheel_dead", t=1.0)], log=lambda *a, **k: None)
        fs = [io.read_frame() for _ in range(30)]
        a, b = fs[15].wheels, fs[29].wheels
        self.assertEqual(a[0], b[0])
        self.assertGreater(b[1], a[1])
        self.assertGreater(b[2], a[2])
        self.assertGreater(b[3], a[3])

    def test_wrong_tag_pastes_a_tag_that_the_aruco_detector_reads(self):
        import cv2
        img = np.full((360, 640, 3), 90, np.uint8)
        out = paste_tag(img, 1, 160, 0.5, 0.5)
        self.assertEqual(int((img != 90).sum()), 0)                                   # the input is not changed
        det = cv2.aruco.ArucoDetector(cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_APRILTAG_36h11))
        _, ids, _ = det.detectMarkers(cv2.cvtColor(out, cv2.COLOR_BGR2GRAY))
        self.assertEqual([int(i) for i in ids.ravel()], [1])
        paste_tag(img, 1, 160, 1.0, 1.0)                                              # partly outside: must not raise
        self.assertEqual(paste_tag(img, 1, 40, 5.0, 5.0).shape, img.shape)

    def test_wrong_tag_only_inside_its_window(self):
        io = FaultWrap(FakeIO(), [dict(kind="wrong_tag", t=1.0, dur=1.0, tag=0, px=40)], log=lambda *a, **k: None)
        fs = [io.read_frame() for _ in range(40)]
        changed = [(f.t, int((f.image != 100).sum()) > 5) for f in fs]
        self.assertTrue(all(c for t, c in changed if 1.05 <= t < 1.95))
        self.assertFalse(any(c for t, c in changed if t < 0.95 or t > 2.05))

    def test_estop_without_an_app_latches_the_adapters_flag(self):
        fake = FakeIO()
        io = FaultWrap(fake, [dict(kind="estop", t=1.0)], log=lambda *a, **k: None)
        fs = [io.read_frame() for _ in range(40)]
        self.assertFalse(fs[3].estop)
        self.assertTrue(all(f.estop for f in fs[12:]), "the E-STOP flag must stay on in every frame after the press")
        self.assertGreaterEqual(fake.stopped, 1)

    def test_estop_clear_after_releases_the_flag_without_an_app(self):
        io = FaultWrap(FakeIO(), [dict(kind="estop", t=1.0, clear_after=1.0)], log=lambda *a, **k: None)
        fs = [io.read_frame() for _ in range(40)]
        self.assertTrue(fs[15].estop)
        self.assertFalse(fs[35].estop)

    def test_lost_link_zeroes_the_command_and_marks_the_frame(self):
        fake = FakeIO()
        io = FaultWrap(fake, [dict(kind="link_loss", t=0.5, dur=1.0)], log=lambda *a, **k: None)
        for _ in range(10):
            f = io.read_frame()
            io.apply(DriveCommand(v=0.3))
        self.assertFalse(f.link_ok)
        self.assertEqual(fake.applied[-1].v, 0.0)

    def test_tamper_enc_fl_dead_is_in_the_sensor_tamper_kinds(self):
        import sensor_tamper
        self.assertIn("enc_fl_dead", sensor_tamper.KINDS)


if __name__ == "__main__":
    unittest.main()

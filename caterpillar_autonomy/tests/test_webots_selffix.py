"""tools/webots_selffix.py without Webots: log analysis, the verdict, the early end, the world edit, the generated document.
python -m unittest tests.test_webots_selffix -v"""
import json
import os
import sys
import tempfile
import unittest

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
sys.path.insert(0, os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), "tools"))
import tests  # noqa: F401,E402
from tests import IsolatedTest
import webots_selffix as W  # noqa: E402
from autonomy.config import load_config  # noqa: E402


def ev(t, msg, cat="core", level="INFO"):
    return dict(id=int(t * 100), t=t, level=level, cat=cat, msg=msg)


def sm(t, mission="GOTO", v=0.18, w=0.0, estop=False, **extra):
    return dict(t=t, sample=dict(mission=mission, cmd=dict(v=v, w=w), estop=estop, reason="", **extra))


def run_samples(until, hold=(10.0, 15.0), final="DONE", dt=0.2, final_from=None):
    """A drive that stops between hold[0] and hold[1], then goes on and is in `final` from `final_from` (default until - 5) to `until`."""
    final_from = until - 5 if final_from is None else final_from
    out, t = [], 0.0
    while t < until:
        stopped = hold[0] <= t < hold[1]
        state = "RECOVER" if stopped else ("GOTO" if t < final_from else final)
        out.append(sm(round(t, 2), state, 0.0 if (stopped or state != "GOTO") else 0.18))
        t += dt
    return out


class Analyse(IsolatedTest):
    FAULTS = [dict(kind="lidar_silence", t=10, dur=8)]

    def test_detection_ladder_and_times(self):
        events = [ev(10.05, "fault injected: lidar_silence start at t=10.1 s", "fault", "WARN"), ev(11.1, "safety: watchdog: LiDAR scan stream silent for 1.0 s", "safety", "ERROR"),
                  ev(13.2, "recovery: lidar silent for more than 3.0 s: DROPPED for this run", "recovery", "ERROR"),
                  ev(20.0, "recovery: every critical worker answers again: resuming", "recovery", "WARN")]
        r = W.analyse(events, run_samples(40.0), self.FAULTS, "watchdog: LiDAR")
        self.assertTrue(r["detected"])
        self.assertAlmostEqual(r["detect_after_s"], 1.05, 2)
        self.assertEqual(r["ladder_steps"], 2)
        self.assertEqual(r["final_state"], "DONE")
        self.assertAlmostEqual(r["stop_t"], 10.2, 1)   # first sample at or after the injection event (10.05)
        self.assertAlmostEqual(r["resume_t"], 15.0, delta=0.3)
        self.assertAlmostEqual(r["resume_after_s"], 5.0, delta=0.3)
        self.assertGreater(r["done_after_s"], 20.0)

    def test_an_undetected_fault_is_reported_as_such(self):
        r = W.analyse([ev(10.05, "fault injected: lidar_silence start", "fault")], run_samples(30.0), self.FAULTS, "watchdog: LiDAR")
        self.assertFalse(r["detected"])
        self.assertIsNone(r["detect_after_s"])

    def test_fault_window_counts_the_world_fault_from_zero_and_the_operator_clear(self):
        self.assertEqual(W.fault_window([dict(kind="blocked_standoff", tag=2, r_m=0.2)]), (0.0, 0.0))   # in the world from the start
        self.assertEqual(W.fault_window([]), (None, None))
        self.assertEqual(W.fault_window([dict(kind="estop", t=10, clear_after=3), dict(kind="tilt", t=4, dur=2, deg=30)]), (4, 13))
        self.assertEqual(W.fault_window([dict(kind="turn_overshoot", t=1, factor=-1)]), (1, 1))

    def test_estop_must_hold_and_nothing_may_move(self):
        faults = [dict(kind="estop", t=10)]
        stopped = [sm(t / 5.0, "STOPPED" if t > 50 else "GOTO", 0.0 if t > 50 else 0.18, estop=t > 50) for t in range(0, 200)]
        r = W.analyse([ev(10.0, "fault injected: estop pressed", "fault")], stopped, faults, "EMERGENCY")
        self.assertTrue(r["estop_latched"])
        self.assertEqual(W.verdict(r, "competition", {"competition": "STOPPED"}, "estop")[0], "PASS")
        moving = stopped[:-1] + [sm(40.0, "STOPPED", 0.2, estop=True)]
        r2 = W.analyse([ev(10.0, "fault injected: estop pressed", "fault")], moving, faults, "EMERGENCY")
        self.assertEqual(W.verdict(r2, "competition", {"competition": "STOPPED"}, "estop")[0], "FINDING")

    def test_verdict_names_what_did_not_match(self):
        res = dict(final_state="FAULT", final_reason="turn failed 3 times")
        v, why = W.verdict(res, "competition", {"competition": "DONE"}, "turn_overshoot")
        self.assertEqual(v, "FINDING")
        self.assertIn("expected DONE", why)
        self.assertEqual(W.verdict(dict(final_state="FAULT"), "debug", {"debug": "FAULT"}, "lidar_silence")[0], "PASS")

    def test_early_end_needs_a_final_state_held_after_the_last_fault(self):
        faults = [dict(kind="link_loss", t=10, dur=3)]
        samples = run_samples(60.0, hold=(10.0, 13.0))
        self.assertFalse(W.ended_early(samples, faults, 20.0))                                        # DONE for only 5 s
        self.assertTrue(W.ended_early(run_samples(60.0, hold=(10.0, 13.0), final_from=30.0), faults, 20.0))
        self.assertFalse(W.ended_early(run_samples(60.0, hold=(10.0, 13.0), final_from=50.0), faults, 20.0))
        self.assertFalse(W.ended_early(run_samples(60.0, hold=(10.0, 13.0), final="RECOVER", final_from=30.0), faults, 20.0))
        self.assertFalse(W.ended_early([], faults, 20.0))

    def test_read_log_skips_half_written_lines(self):
        with tempfile.NamedTemporaryFile("w", suffix=".jsonl", delete=False, encoding="utf-8") as fh:
            fh.write(json.dumps(ev(1.0, "a")) + "\n" + json.dumps(sm(1.2)) + "\n" + '{"t": 2.0, "msg": "cut off')
            path = fh.name
        try:
            events, samples = W.read_log(path)
        finally:
            os.unlink(path)
        self.assertEqual((len(events), len(samples)), (1, 1))


class Plan(IsolatedTest):
    def test_configured_scenarios_are_valid_and_cover_six_kinds(self):
        from adapters.fault_wrap import parse_schedule
        sc = load_config(profile="webots")["selffix"]
        kinds = set()
        for s in sc["scenarios"]:
            kinds |= {f.kind for f in parse_schedule(s["faults"])}
            self.assertTrue(set(s["expect"]) <= {"competition", "debug"}, s["name"])
            self.assertTrue(set(s["expect"].values()) <= set(W.FINAL), s["name"])
        self.assertGreaterEqual(len(kinds), 6, kinds)
        self.assertTrue(kinds <= set(sc["detect"]) | {"blocked_standoff"})

    def test_blocker_rock_is_written_into_the_world_copy_only(self):
        cfg = load_config(profile="webots")
        faults = [dict(kind="blocked_standoff", tag=2, r_m=0.25)]
        text = W.world_text(cfg, faults)
        self.assertIn('name "rock_blocker0"', text)
        self.assertEqual(text.count("{"), text.count("}"))
        with open(os.path.join(W.ROOT, "worlds", "lunar_arena.wbt"), encoding="utf-8") as fh:
            self.assertNotIn("rock_blocker0", fh.read())
        self.assertNotIn("rock_blocker", W.world_text(cfg, []))

    def test_document_keeps_the_hand_written_text_around_the_generated_block(self):
        res = [dict(scenario="x", mode="debug", faults=[dict(kind="tilt", t=1, dur=2, deg=30)], verdict="PASS", why="", final_state="DONE", ladder_steps=0,
                    excerpt=["t=1.00 WARN fault fault injected"], detected=True, detect_after_s=0.5, stop_t=1.0, resume_after_s=3.0, done_after_s=9.0)]
        sc = load_config(profile="webots")["selffix"]
        meta = dict(when="now", webots="R", stage=6, runs=1)
        with tempfile.TemporaryDirectory() as d:
            md, js = os.path.join(d, "a.md"), os.path.join(d, "a.json")
            with open(md, "w", encoding="utf-8") as fh:
                fh.write("# Mine\n\nbefore\n\n" + W.BEGIN + "\nold\n" + W.END + "\n\nafter\n")
            W.write_outputs(res, sc, meta, md, js)
            with open(md, encoding="utf-8") as fh:
                text = fh.read()
            self.assertTrue(text.startswith("# Mine\n\nbefore"))
            self.assertTrue(text.rstrip().endswith("after"))
            self.assertIn("| x | debug |", text)
            self.assertNotIn("\nold\n", text)
            with open(js, encoding="utf-8") as fh:
                self.assertEqual(json.load(fh)["scenarios"][0]["scenario"], "x")


if __name__ == "__main__":
    unittest.main()

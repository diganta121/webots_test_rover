"""A9: turning accuracy. The user's rover turned 180 deg for a 90 deg request and 360 + 90 for a 90: a closed loop whose measured rotation
has the wrong SIGN (or a wrong scale) never converges and only a time-out ends it. These tests reproduce that in the simulator
(sim.turn_sign = -1: the sides are wired the other way round) and check the guards, the 'Turn direction and size' self-test and the
motion budgets of the auto-tuner.   python -m unittest tests.test_turns -v"""
import math
import os
import sys
import unittest

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
import tests  # noqa: F401,E402
from tests import IsolatedTest
from autonomy.mathutil import wrap
from autonomy.turnguard import TurnGuard, guarded_turn, stop_lead
from tests.apprun import SimApp
from tests.harness import front_of_cfg, run_mission


class TurnGuardTests(unittest.TestCase):
    def test_done_when_goal_reached_minus_lead(self):
        g = TurnGuard(math.radians(90), tol=math.radians(2), lead=math.radians(8))
        for _ in range(8):
            g.update(math.radians(10))
        self.assertEqual(g.state, "run")                       # 80 deg turned, goal - lead = 82
        g.update(math.radians(3))
        self.assertEqual(g.state, "done")

    def test_wrong_sign_stops_after_10_deg(self):
        g = TurnGuard(math.radians(90))
        for _ in range(9):
            g.update(-math.radians(1))
        self.assertEqual(g.state, "run")
        g.update(-math.radians(2))
        self.assertEqual(g.state, "wrong_sign")

    def test_cap_is_goal_plus_45(self):
        g = TurnGuard(math.radians(90), tol=-1e9)              # never 'done', so only the cap can stop it
        for _ in range(13):
            g.update(math.radians(10))
        self.assertEqual(g.state, "run")                        # 130 deg <= 135
        g.update(math.radians(10))
        self.assertEqual(g.state, "overshoot")

    def test_negative_goal(self):
        g = TurnGuard(-math.radians(60))
        g.update(math.radians(12))
        self.assertEqual(g.state, "wrong_sign")

    def test_stop_lead(self):
        self.assertAlmostEqual(stop_lead(0.5, 0.2), 0.1)
        self.assertAlmostEqual(stop_lead(-0.5, 0.2, 0.05), 0.15)

    def test_guarded_turn_on_a_fake_rover(self):
        """The helper turns 90 deg and stops by the lead; with the sign reversed it stops after ~15 deg."""
        class Fake:
            def __init__(self, sign):
                self.t, self.y, self.w, self.sign, self.wc = 0.0, 0.0, 0.0, sign, 0.0

            def set_w(self, w):
                self.wc = w

            def sleep(self, dt):
                for _ in range(int(round(dt / 0.01))):
                    self.w += 0.2 * (self.wc * self.sign - self.w)          # motor lag
                    self.y += self.w * 0.01
                    self.t += 0.01

        f = Fake(1)
        r = guarded_turn(f.set_w, lambda: f.y, lambda: f.t, f.sleep, lambda: False, math.radians(90), 0.3, lead_rad=stop_lead(0.3, 0.1))
        self.assertEqual(r["status"], "ok")
        self.assertLess(abs(math.degrees(r["turned"]) - 90), 6)
        f = Fake(-1)
        r = guarded_turn(f.set_w, lambda: f.y, lambda: f.t, f.sleep, lambda: False, math.radians(90), 0.3, wrong_deg=15)
        self.assertEqual(r["status"], "sign")
        self.assertLess(abs(math.degrees(r["turned"])), 25)


def _track_truth(box):
    """Hook for run_mission: accumulate the TRUE rotation of the simulated rover."""
    def hook(i, t, cfg, io, core, cmd):
        y = io.sim.yaw
        if box.get("last") is not None:
            box["acc"] = box.get("acc", 0.0) + wrap(y - box["last"])
            box["abs"] = box.get("abs", 0.0) + abs(wrap(y - box["last"]))
        box["last"] = y
        if core.nav.search is not None and core.nav.search.get("state") == "SEARCH_AIM":
            box["aim"] = box.get("aim", 0) + 1
            box["aim_goal"] = core.nav.search["goal"]
            box["aim_turn_true"] = box.get("acc", 0.0)
        if box.get("aim") and "aim_end" not in box and (core.nav.search is None or core.nav.search.get("state") != "SEARCH_AIM"):
            box["aim_end"] = box.get("acc", 0.0)
    return hook


class NavigatorTurnTests(IsolatedTest):
    def _start(self, sigma=0.0):
        st = front_of_cfg(1, 2.5, yaw_err=math.pi / 2)           # facing 90 deg away from tag 1: the rover has to turn toward it
        if sigma:
            st["sigma_m"] = sigma                                # pose not trusted (> 0.35 m): the search AIMs with the map as a hint
        return st

    def test_inverted_turn_faults_instead_of_spinning(self):
        box = {}
        r = run_mission(stage=4, secs=60, start=self._start(), overrides={"sim": {"turn_sign": -1}, "mission": {"tour": [1], "mode": "tour"}},
                        hook=_track_truth(box), stop_when=lambda core, io: core.mission.state == "FAULT")
        self.assertEqual(r["state"], "FAULT", r["reason"])
        self.assertIn("turn sign mismatch", r["reason"])
        self.assertLess(math.degrees(box["abs"]), 120, "the rover must not keep spinning")
        self.assertLess(r["t"], 30)

    def test_inverted_turn_faults_in_the_search_aim_too(self):
        box = {}
        r = run_mission(stage=4, secs=60, start=self._start(0.8), overrides={"sim": {"turn_sign": -1}, "mission": {"tour": [1], "mode": "tour"}},
                        hook=_track_truth(box), stop_when=lambda core, io: core.mission.state == "FAULT")
        self.assertEqual(r["state"], "FAULT", r["reason"])
        self.assertIn("turn sign mismatch", r["reason"])
        self.assertGreater(box.get("aim", 0), 0, "the search should have been aiming")
        self.assertLess(math.degrees(box["abs"]), 120)

    def test_normal_aim_turn_ends_near_its_goal_without_an_extra_lap(self):
        box = {}
        r = run_mission(stage=4, secs=40, start=self._start(0.8), overrides={"mission": {"tour": [1], "mode": "tour"}},
                        hook=_track_truth(box), stop_when=lambda core, io: core.nav.mode in ("VISUAL", "ARRIVED") and box.get("aim_end") is not None)
        self.assertIsNotNone(box.get("aim_end"), "the search never aimed")
        goal = box["aim_goal"]
        self.assertLess(abs(math.degrees(box["aim_end"] - goal)), 10.0, f"aim goal {math.degrees(goal):.0f}, truly turned {math.degrees(box['aim_end']):.0f}")
        self.assertLess(math.degrees(box["abs"]), math.degrees(abs(goal)) + 45.0)


class TurnCheckTests(IsolatedTest):
    def _run(self, sa, answers=None):
        stt = sa.app.selftest
        stt.auto_answer = answers or (lambda text, opts: opts[0])
        stt.run("turn_check")
        sa.wait_thread(lambda: stt.worker, 150)
        return stt.step("turn_check"), stt

    def test_correct_rover_passes(self):
        sa = SimApp(stage=2, speed=40, start=front_of_cfg(1, 2.5)).start()
        try:
            sa.wait_sim(1.0)
            s, stt = self._run(sa)
            self.assertEqual(s["status"], "pass", s["msg"])
            self.assertNotIn("hardware.invert_turn", stt.fixes)
            self.assertLess(abs(s["data"]["left"]["measured_deg"] - 90), 12)
            self.assertLess(abs(s["data"]["right"]["measured_deg"] + 90), 12)
        finally:
            sa.stop()

    def test_wrong_direction_is_found_and_proposes_invert_turn(self):
        sa = SimApp(stage=2, speed=40, overrides={"sim": {"turn_sign": -1}}).start()
        try:
            sa.wait_sim(1.0)
            s, stt = self._run(sa)
            self.assertEqual(s["status"], "fail", s["msg"])
            self.assertIn("hardware.invert_turn", stt.fixes)
            self.assertLess(abs(s["data"]["left"]["measured_deg"]), 40)             # stopped early, did not spin
        finally:
            sa.stop()

    def test_half_and_double_scaled_heading_get_the_right_fix(self):
        for scale in (0.5, 2.0):
            sa = SimApp(stage=2, speed=40, start=front_of_cfg(1, 2.5), overrides={"sim": {"imu_yaw_scale": scale, "marker_noise_m": 0.0, "marker_noise_deg": 0.0}}).start()
            try:
                sa.wait_sim(1.0)
                # a tag in view is the independent reference; widen the camera so the tag stays in view for the whole turn is not possible,
                # so the reference is the typed angle the user would measure
                s, stt = self._run(sa, answers=lambda text, opts: (opts[0] if "Ready" in opts else "Submit"))
                self.assertIn(s["status"], ("warn", "fail"), (scale, s["msg"]))
                self.assertIn("imu.yaw_scale", stt.fixes, (scale, s["msg"], stt.fixes))
                self.assertAlmostEqual(stt.fixes["imu.yaw_scale"], 1.0 / scale, delta=0.25 / scale)
            finally:
                sa.stop()


if __name__ == "__main__":
    unittest.main()


class TunerBudgetTests(IsolatedTest):
    """Every experiment announces its motion and stays inside the declared budget (measured with the simulator's TRUE motion)."""

    def _monitor(self, sa):
        box = dict(rot=0.0, dist=0.0, last=None)
        sim, adv = sa.sim, sa.io.advance

        def advance(dt):
            adv(dt)
            if box["last"] is not None:
                box["rot"] += abs(wrap(sim.yaw - box["last"][2]))
                box["dist"] += math.hypot(sim.x - box["last"][0], sim.y - box["last"][1])
            box["last"] = (sim.x, sim.y, sim.yaw)
        sa.io.advance = advance
        return box

    def test_declared_budgets_hold(self):
        from autonomy.autotune import EXPERIMENTS, motion_budget
        sa = SimApp(stage=2, speed=40, start=front_of_cfg(0, 2.5), overrides={"mission": {"tour": [0]}, "sim": {"marker_noise_m": 0.0, "marker_noise_deg": 0.0}}).start()
        try:
            t = sa.app.tuner
            t.auto_answer = "Ready"
            t.settings["turn_sweep"].update(rates=[0.4, 0.8], revs=2)
            t.settings["heading_pid"].update(kp=[0.8, 1.6], kd=[0.0])
            sa.wait_sim(0.5)
            ran = []
            for exp in ("turn_sweep", "heading_pid", "ramps", "cmd_model", "latency"):
                m = motion_budget(exp, t.settings, False)
                self.assertTrue(m["text"], exp)                                    # every experiment announces its motion
                self.assertIsNotNone(m["rot_deg"], exp)
                box = self._monitor(sa)
                t.run([exp])
                sa.wait_thread(lambda: t.thread, 200)
                r = t.results[exp]
                self.assertNotIn("budget exceeded", r["msg"], (exp, r["msg"]))
                self.assertLessEqual(math.degrees(box["rot"]), m["rot_deg"] + 10, f"{exp} turned {math.degrees(box['rot']):.0f} deg, declared {m['rot_deg']:.0f}")
                self.assertLessEqual(box["dist"], m["dist_m"] + 0.4, f"{exp} moved {box['dist']:.2f} m, declared {m['dist_m']:.2f}")
                ran.append((exp, r["status"], round(math.degrees(box["rot"])), round(box["dist"], 2)))
            print("tuner motions (true rotation deg, path m):", ran)
            self.assertTrue(any(x[1] == "done" for x in ran), ran)
        finally:
            sa.stop()

    def test_budget_is_enforced(self):
        """A tuner experiment that moves more than declared is stopped with a message."""
        sa = SimApp(stage=2, speed=40).start()
        try:
            t = sa.app.tuner
            t.auto_answer = "Ready"
            sa.wait_sim(0.5)
            t.begin_budget("ramps", False)
            t.budget["dist"] = 0.2
            sa.core.override = (0.15, 0.0, 1e18)
            from autonomy.autotune import BudgetExceeded
            with self.assertRaises(BudgetExceeded):
                for _ in range(2000):
                    t.now()
                    sa.wait_sim(0.01)
        finally:
            sa.core.override = None
            sa.stop()

    def test_inverted_turn_stops_the_tuner(self):
        sa = SimApp(stage=2, speed=40, start=front_of_cfg(0, 2.5), overrides={"sim": {"turn_sign": -1}, "mission": {"tour": [0]}}).start()
        try:
            t = sa.app.tuner
            t.auto_answer = "Ready"
            sa.wait_sim(0.5)
            box = self._monitor(sa)
            t.run(["heading_pid"])
            sa.wait_thread(lambda: t.thread, 120)
            r = t.results["heading_pid"]
            self.assertEqual(r["status"], "error", r)
            self.assertIn("sign mismatch", r["msg"])
            self.assertLess(math.degrees(box["rot"]), 90)
        finally:
            sa.stop()

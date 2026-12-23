"""The spot dig (mission.zones.dig) when something interrupts it: manual switch, Stop / Start, a late or missing answer, tilt, a blocked spot."""
import math
import unittest
from types import SimpleNamespace as NS

from autonomy.mission import ARM_DOWN, ARM_UP, DONE, DUMP, FAULT, GOTO, RECOVER_ARM, SETTLE, Mission
from autonomy.types import MechStatus
from tests import IsolatedTest
from tests.test_spot_dig import _Ctx, _Nav, make


class Board:
    """Answers like the mechanism firmware: one action at a time, another one meanwhile = NACK BUSY, a repeated number is not done again."""

    def __init__(self, dur=2.0, dead=()):
        self.dur, self.dead, self.t_end, self.cur, self.last, self.st, self.done = dur, dead, None, None, 0, MechStatus("idle"), []

    def request(self, action, seq, t):
        if seq == self.last:
            return
        self.last = seq
        if self.cur is not None:
            self.st = MechStatus("error", seq, action, "BUSY")
            return
        self.cur, self.t_end = (seq, action), math.inf if action in self.dead else t + self.dur
        self.st = MechStatus("busy", seq, action, "")

    def tick(self, t):
        if self.cur is not None and t >= self.t_end:
            self.done.append(self.cur[1])
            self.st, self.cur = MechStatus("idle", self.cur[0], self.cur[1], "DONE"), None


class Rig:
    """Mission + board, no simulator. The pose jumps to the waypoint of the step."""

    def __init__(self, cfg, board=None):
        self.cfg, self.b, self.m, self.t = cfg, board or Board(), Mission(cfg, _Nav()), 0.0
        self.pose, self.manual, self.log, self.moved_busy = [1.0, 4.0], False, [], []
        self.m.nav.retry = lambda: None
        self.m.zone._pose = lambda: (self.pose[0], self.pose[1], 0.0)

    def tick(self):
        m, was = self.m, self.m.state
        self.t += 0.1
        self.b.tick(self.t)
        if was == GOTO:
            w = self.cfg["waypoints"][m.nav.target[2:]]
            if self.b.cur is not None and not self.manual:
                self.moved_busy.append((round(self.t, 1), self.b.cur[1]))
            self.pose[:] = [w["x"], w["y"]]
        out = m.step(_Ctx(), self.b.st, self.manual, self.t)
        if out.mech_action:
            self.b.request(out.mech_action, out.mech_seq, self.t)
        if m.state != was:
            self.log.append(m.state)

    def until(self, cond, limit=400.0):
        end = self.t + limit
        while not cond() and self.t < end:
            self.tick()
        return cond()

    def scoop(self):
        """Run to the middle of the first scoop."""
        self.m.start(self.t)
        return self.until(lambda: self.m.state == ARM_DOWN) and [self.tick() for _ in range(5)]

    def finish(self):
        self.until(lambda: not self.m.running)
        return self.m.state


def one(**kw):
    cfg = make(**kw)
    cfg["mission"]["cycles_total"] = 1
    return cfg


def plan_kinds(m):
    return [s["kind"] for s in m.plan]


PLAN2 = ["goto_waypoint", "excavate", "goto_waypoint", "excavate", "goto_waypoint", "dump"]


class ScoopOnlyOnce(IsolatedTest):
    def interrupt_after_the_scoop(self, r):
        r.m.start(0.0)
        self.assertTrue(r.until(lambda: r.m.state == SETTLE and r.m.plan[r.m.idx]["kind"] == "excavate"))
        r.manual = True
        [r.tick() for _ in range(10)]
        r.manual = False
        self.assertEqual(r.finish(), DONE)

    def test_manual_right_after_a_scoop_without_a_mechanism(self):
        r = Rig(one(mech=False))
        self.interrupt_after_the_scoop(r)
        self.assertEqual(plan_kinds(r.m), PLAN2)
        self.assertEqual(r.log.count(ARM_DOWN), 2)

    def test_manual_right_after_a_scoop_with_a_mechanism(self):
        r = Rig(one())
        self.interrupt_after_the_scoop(r)
        self.assertEqual(plan_kinds(r.m), PLAN2)
        self.assertEqual(r.b.done, ["EXCAVATE", "ARM_UP", "EXCAVATE", "DUMP"])


class ArmUpBeforeDriving(IsolatedTest):
    def test_a_scoop_without_an_answer_raises_the_arm_before_the_way_to_the_dump(self):
        r = Rig(one(timeout_s=5.0))
        r.m.start(0.0)
        r.until(lambda: r.m.state == ARM_DOWN)
        r.b.request = lambda a, s, t: r.log.append(a)              # the board is silent from here on
        r.until(lambda: r.m.plan[r.m.idx]["phase"] == "dump")
        self.assertIn("ARM_UP", r.log)
        self.assertNotIn("EXC_RETREAT", r.log)                     # raising it must not drive the chassis

    def test_a_refused_command_moves_nothing(self):
        r = Rig(one())
        r.b.request = lambda a, s, t: (r.log.append(a), setattr(r.b, "st", MechStatus("error", s, a, "UNKNOWN_ACTION" if a == "EXCAVATE" else "DONE")))
        r.m.start(0.0)
        self.assertEqual(r.finish(), DONE)
        self.assertNotIn("ARM_UP", r.log)

    def test_manual_during_a_long_scoop_waits_for_the_busy_board(self):
        r = Rig(one(), Board(dur=8.0))
        r.scoop()
        r.manual = True
        [r.tick() for _ in range(5)]
        r.manual = False
        self.assertEqual(r.finish(), DONE)
        self.assertEqual(r.moved_busy, [])
        self.assertEqual(r.b.done, ["EXCAVATE", "ARM_UP", "EXCAVATE", "EXCAVATE", "DUMP"])

    def test_stop_and_start_during_a_scoop(self):
        r = Rig(one())
        r.scoop()
        r.m.stop()
        r.tick()
        r.m.start(r.t)
        self.assertEqual(r.m.state, RECOVER_ARM)
        self.assertEqual(r.finish(), DONE)
        self.assertEqual(r.moved_busy, [])
        self.assertEqual(r.b.done, ["EXCAVATE", "ARM_UP", "EXCAVATE", "EXCAVATE", "DUMP"])

    def test_retry_after_a_fault_during_a_scoop(self):
        r = Rig(one())
        r.scoop()
        r.m.fault("test", r.t)
        self.assertEqual(r.m.state, FAULT)
        r.m.retry(r.t)
        self.assertEqual(r.m.state, RECOVER_ARM)

    def test_a_normal_start_does_not_touch_the_arm(self):
        r = Rig(one())
        r.m.start(0.0)
        r.finish()
        r.m.start(r.t)
        self.assertEqual(r.m.state, GOTO)

    def test_the_tilt_escape_waits_for_the_arm(self):
        r = Rig(one(), Board(dur=20.0))
        r.scoop()
        rec, fr = r.m.recovery, NS(link_ok=True)
        rec.core = NS(ekf=NS(initialised=False), safety=NS(info={}))
        rec._plan = lambda kind, n, why: iter(())
        for i in range(150):
            r.t += 0.1
            self.assertEqual(rec.gate(fr, True, r.t), "tilt too large")
        self.assertEqual((r.m.state, rec.tilt_escape), (ARM_DOWN, False))


class SpotsStayInside(IsolatedTest):
    def test_a_blocked_random_spot_is_not_moved_out_of_the_accepted_area(self):
        for seed in range(12):
            cfg = one()
            cfg["mission"]["zones"]["dig"]["seed"] = seed
            r = Rig(cfg)
            r.m.start(0.0)
            self.assertTrue(r.m.zone.on_skip(0.1, "blocked"))
            w = cfg["waypoints"]["z_dig_0"]
            self.assertLessEqual(math.dist((w["x"], w["y"]), (w["cx"], w["cy"])), 0.351, seed)


class Dashboard(IsolatedTest):
    def app(self):
        from tests.apprun import SimApp
        cfg = one()
        a = SimApp(stage=6, overrides=dict(start_pose=cfg["start_pose"], mission=cfg["mission"]))
        self.addCleanup(a.stop)
        return a.app

    def test_looking_at_the_behaviour_tab_does_not_move_the_dig_spot(self):
        app = self.app()
        app.core.mission.start(0.0)
        before = dict(app.cfg["waypoints"]["z_dig_0"])
        self.assertGreater(math.dist((before["x"], before["y"]), (before["cx"], before["cy"])), 0.001)
        self.assertEqual(len(app.fsm_state()["plan"]["generated"]), 4)
        self.assertEqual(app.cfg["waypoints"]["z_dig_0"], before)

    def test_a_changed_setting_does_not_restart_the_command_numbers(self):
        """The board (and the adapter) ignore a number they had already: the first scoop would count as done without digging."""
        app = self.app()
        app.core.mission.seq, app.core.mission.arm_out = 1, True
        app.rebuild()
        self.assertEqual((app.core.mission.seq, app.core.mission.arm_out), (1, True))


if __name__ == "__main__":
    unittest.main()

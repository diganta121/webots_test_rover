"""The arm board reconnects during a run (owner 2027-01-01): no confirm_home, fold only, no dig / dump, the mission drives on. Fakes only."""
import time
import unittest
from types import SimpleNamespace
from unittest import mock

from adapters.hardware import HardwareIO, MechanismEsp32
from autonomy import mission as ms
from autonomy.arm.guard import NOT_CONFIRMED
from autonomy.mission import Mission
from autonomy.types import MechStatus
from tests.test_arm_protection import cfg270

HOME = [135.0, 135.0, 200.0, 135.0, 90.0]
NAV = SimpleNamespace(mode="", begin=lambda *a, **k: None, retry=lambda: None)
CTX = SimpleNamespace(ds=0.0, dt=0.05, blocked=False)


class Board:
    """The link to a v2 board (no thread, no port) that reports the home pose; LOCKED until its first JOINTS, as after a reset."""

    def __init__(self):
        self.alive, self.state, self.sent, self.on_line = True, "LOCKED", [], None

    def write_line(self, s):
        self.sent.append(s)
        if s.startswith("JOINTS,"):
            self.state = "IDLE"

    def joints(self):
        return [[int(a) / 10 for a in s.split(",")[2:]] for s in self.sent if s.startswith("JOINTS,")]

    def report(self):
        self.on_line("CUR,0,100,100,300,6000")
        self.on_line("ARM,0," + self.state + "," + ",".join(str(int(a * 10)) for a in HOME))

    def close(self):
        pass


class Rover:
    def __init__(self):
        self.cfg = cfg270()
        self.cfg["features"]["mechanism"] = True
        self.cfg["mission"]["plan"] = None
        self.cfg["arm"]["enabled"], self.cfg["arm"]["board_actions"] = False, ["DUMP"]      # as bots.final: the board's own actions
        self.m = Mission(self.cfg, NAV)
        self.m.arm_out = False                                 # the arm is folded at the program start
        self.m.plan_once = [dict(kind="dump"), dict(kind="excavate"), dict(kind="pause", pause_s=0.1), dict(kind="pause", pause_s=600.0)]
        self.t, self.sent = 100.0, []
        clock = mock.patch.object(time, "monotonic", lambda: self.t)
        clock.start()
        self.unpatch = clock.stop
        self.io = HardwareIO.__new__(HardwareIO)
        self.io.cfg, self.io._mech_port, self.io._mech_fails, self.io.problems, self.io.log = self.cfg, "p", 0, [], lambda s: None
        self.io.mech = self.board()

    def board(self):
        self.link = Board()
        return MechanismEsp32(self.link, self.cfg, v2=True)

    def unplug(self):
        self.link.alive = False
        self.io._mech_lost, self.io._mech_gen = True, getattr(self.io, "_mech_gen", 0) + 1     # what supervise_mechanism does

    def replug(self):
        self.io._open_mechanism = lambda port: self.board()
        self.io._reconnect_mechanism(self.io.mech, "p")

    def tick(self, manual=False):
        """One control cycle, with the adapter's order of read_frame and apply."""
        self.t += 0.05
        self.link.report()
        mech = self.io.mech
        fb = mech.arm_feedback()
        fb.lost, fb.link_gen = getattr(self.io, "_mech_lost", False), getattr(self.io, "_mech_gen", 0)
        out = self.m.step(CTX, MechStatus(mech.st.state, mech.st.seq, mech.st.action, mech.st.result, arm=fb), manual, self.t)
        if out.arm_servo:
            mech.send_joints(out.arm_servo, out.arm_speed_dps)
            self.sent.append(list(out.arm_servo))
        if out.mech_action and out.mech_seq:
            mech.request(out.mech_action, out.mech_seq)
        return out

    def run(self, seconds, **kw):
        for _ in range(int(seconds / 0.05)):
            self.tick(**kw)

    def confirm(self):
        for _ in range(40):
            self.t += 0.05
            self.link.report()
            self.io.mech.arm_feedback()
        return self.io.mech.operator("confirm_home")


class ArmFoldTests(unittest.TestCase):
    def setUp(self):
        self.r = Rover()
        self.addCleanup(self.r.unpatch)
        self.assertEqual(self.r.confirm(), "")

    def start(self):
        self.r.m.start(self.r.t)
        self.r.run(0.5)
        self.assertEqual(self.r.m.state, ms.DUMP)
        self.assertTrue([s for s in self.r.link.sent if s.startswith("ACTION,") and s.endswith("DUMP")])

    def test_reconnect_in_a_run_folds_skips_dig_and_dump_and_drives_on(self):
        r, m = self.r, self.r.m
        self.start()
        r.unplug()
        r.run(1.0)
        self.assertEqual((m.state, m.running, r.sent), (ms.RECOVER_ARM, True, []))
        r.replug()
        r.run(0.5)                                             # not enough current readings yet: nothing moves
        self.assertEqual((m.state, r.link.joints()), (ms.RECOVER_ARM, []))
        r.run(1.5)
        self.assertEqual(m.state, ms.RECOVER_ARM)              # folded, but not yet for fold_settle_s
        r.run(2.0)
        self.assertEqual((m.state, m.idx, m.running), (ms.PAUSE, 3, True))     # past dump, excavate and the short pause
        self.assertTrue(r.link.joints() and all(j == HOME for j in r.link.joints()))
        self.assertTrue(all(s == HOME for s in r.sent))
        self.assertFalse([s for s in r.link.sent if s.startswith(("ACTION", "ARM_"))])
        # the guard and the board adapter refuse anything else, whoever asks
        mech, n = r.io.mech, len(r.link.joints())
        self.assertFalse(mech.send_joints([135.0, 100.0, 200.0, 135.0, 90.0], 30.0))
        mech.request("EXCAVATE", 99)
        self.assertIn("REFUSED", mech.st.result)
        self.assertEqual(len(r.link.joints()), n)
        self.assertEqual(mech.guard.stop_why, "")

        m.stop()                                               # a new mission of the operator resets the flag
        r.m.plan_once = [dict(kind="dump")]
        m.start(r.t)
        r.run(0.2)
        self.assertEqual((m.arm_locked, m.state, mech.guard.fold_only), (False, ms.DUMP, False))
        self.assertTrue([s for s in r.link.sent if s.startswith("ACTION,") and s.endswith("DUMP")])

    def test_second_loss_while_on_manual_is_noticed(self):
        r, m = self.r, self.r.m
        self.start()
        r.unplug()
        r.run(0.2, manual=True)
        r.replug()
        r.run(0.2, manual=True)
        self.assertEqual((m.state, r.link.joints()), (ms.MANUAL, []))
        r.run(8.0)
        self.assertEqual((m.state, m.idx, m.arm_locked), (ms.PAUSE, 3, True))

    def test_not_folded_in_time_is_a_fault_and_the_rover_never_drives(self):
        r, m = self.r, self.r.m
        r.cfg["arm"]["guard"]["fold_timeout_s"] = 5.0
        self.start()
        r.unplug()
        r.run(6.0)
        self.assertEqual((m.state, m.running), (ms.FAULT, False))
        self.assertIn("not folded", m.reason)

    def test_reconnect_while_not_running_still_needs_confirm_home(self):
        r, m = self.r, self.r.m
        r.unplug()
        r.replug()
        m.start(r.t)
        r.run(0.5)
        self.assertEqual((m.state, m.arm_locked, r.link.joints()), (ms.FAULT, False, []))
        self.assertIn(NOT_CONFIRMED, m.reason)


if __name__ == "__main__":
    unittest.main()

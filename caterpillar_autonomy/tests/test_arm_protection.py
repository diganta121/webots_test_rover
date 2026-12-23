"""Host-side protection of the 4-DOF arm (autonomy/arm/guard.py, ARM_FIRMWARE_NOTES.md) against a simulated board that behaves like the
270 degree firmware, faults included. No hardware. python -m unittest tests.test_arm_protection -v"""
import math
import os
import re
import time
import unittest
from types import SimpleNamespace as NS

from adapters.hardware import HardwareIO, MechanismEsp32
from autonomy.config import load_config
from autonomy.mission import ARM_DOWN, ARM_UP, DONE, FAULT, GOTO, RECOVER_ARM, Mission
from autonomy.types import ArmFeedback, DriveCommand, MechStatus
from tests import IsolatedTest
from tests.fakes import FakeMechV2Link
from tests.test_spot_dig import _Ctx, _Nav
from tests.test_spot_dig_faults import Board, Rig, one

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
HOME = [135.0, 135.0, 200.0, 135.0, 90.0]


def cfg270(**arm):
    """The hardware profile with the joints of the 270 degree arm (what the owner has to enter before the arm can be used)."""
    cfg = load_config(profile="hardware", stage=1)
    g = cfg["arm"]["guard"]
    for j in cfg["arm"]["joints"].values():
        c = j["channel"]
        j.update(servo_max_deg=270.0, limit_lo_deg=g["limit_lo_deg"][c], limit_hi_deg=g["limit_hi_deg"][c], home_deg=g["home_deg"][c])
    cfg["arm"]["sim"].update(soil_mA_per_m=0.0, soil_speed_mA_per_m_s=0.0)
    cfg["arm"].update(enabled=True, **arm)
    return cfg


class Board270(FakeMechV2Link):
    """FakeMechV2Link plus what the 270 degree firmware does and the plain fake does not: SPEED / HOLD share the JOINTS sequence number, the
    mode (LOCKED until the first command), ACTION with the old-arm poses, a repeated ACTION number = stored answer, no motion."""
    POSES = dict(ARM_DOWN=[90, 110, 110, 40, 90], DUMP=[90, 100, 100, 150, 90], ARM_UP=HOME)

    def __init__(self, cfg, last_j=0, last_action=-1):
        super().__init__(cfg)
        self.last_j, self.last_action, self.mode = last_j, last_action, "LOCKED"
        self.raw = None                    # (left, right, total) instead of the simulated currents
        self.mute = False                  # no CUR lines
        self.carried_out = []

    def _fw(self):
        t0, last_arm = time.monotonic(), 0.0
        while not self._stop:
            now = time.monotonic() - t0
            with self._lock:
                self.arm.advance(now)
                for s in self.arm.feedback().cur:
                    v = self.raw or (s.left_mA, s.right_mA, s.total_mA)
                    if not self.mute:
                        self.out_q.append(b"CUR,%d,%d,%d,%d,%d\n" % (s.ts_ms, *(int(x) for x in v), int(s.mV)))
                if now - last_arm >= 0.05:
                    last_arm = now
                    if self.mode == "MOVING" and self.arm.servo == self.arm.target:
                        self.mode = "IDLE"
                    self.out_q.append(("ARM,%d,%s,%s\n" % (self.last_j, self.mode, ",".join(str(int(a * 10)) for a in self.arm.servo))).encode())
            time.sleep(0.005)

    def _write(self, data):
        for line in data.decode().splitlines():
            p = line.split(",")
            if p[0] in ("JOINTS", "SPEED", "HOLD", "RELAX"):
                if int(p[1]) <= self.last_j:
                    self.cmds.append("IGNORED " + line)
                    continue
                super()._write((line + "\n").encode())
                self.last_j = int(p[1])
                self.mode = "MOVING" if p[0] == "JOINTS" else "HOLD" if p[0] == "HOLD" and self.mode == "MOVING" else self.mode
            elif p[0] == "ACTION":
                self.cmds.append(line)
                if int(p[1]) != self.last_action:
                    self.last_action = int(p[1])
                    self.carried_out.append(p[2])
                    self.arm.command([float(a) for a in self.POSES.get(p[2], HOME)], 40.0)
                with self._lock:
                    self.out_q.append(f"DONE,{p[1]},{p[2]}\n".encode())
            else:
                super()._write((line + "\n").encode())

    def say(self, line):
        with self._lock:
            self.out_q.append((line + "\n").encode())

    def reset(self):
        with self._lock:
            self.last_j, self.mode, self.arm.servo, self.arm.target = 0, "LOCKED", list(HOME), list(HOME)

    def sent(self, *kinds):
        return [c for c in self.cmds if c.split(",")[0] in kinds]

    def joints(self):
        return [[int(x) / 10 for x in c.split(",")[2:]] for c in self.sent("JOINTS")]


class Bench(unittest.TestCase):
    def board(self, cfg=None, **kw):
        self.cfg = cfg or cfg270()
        self.link = Board270(self.cfg, **kw).start()
        self.addCleanup(self.link.close)
        self.m = MechanismEsp32(self.link, self.cfg, v2=True)
        return self.m

    def run_s(self, s, target=None, speed=60.0, until=None):
        """The control loop for s seconds: read the feedback, send the target. -> last feedback"""
        end = time.monotonic() + s
        fb = None
        while time.monotonic() < end:
            fb = self.m.arm_feedback()
            if target is not None:
                self.m.send_joints(target, speed)
            if until is not None and until(fb):
                break
            time.sleep(0.02)
        return fb

    def ready(self, **kw):
        self.board(**kw)
        self.run_s(1.2)
        self.assertEqual(self.m.operator("confirm_home"), "")
        return self.m

    def to(self, i, delta):
        q = list(HOME)
        q[i] += delta
        return q

    def tearDown(self):
        if hasattr(self, "link"):
            self.assertEqual(self.link.sent("RELAX"), [])                 # never: the arm would fall


class Sequence(Bench):
    def test_1_joints_numbers_continue_from_the_board(self):
        self.ready(last_j=5000)
        fb = self.run_s(1.0, self.to(0, 10))
        self.assertAlmostEqual(fb.servo_deg[0], 145.0, delta=0.5)
        self.assertGreater(self.m.jseq, 5000)
        self.assertFalse([c for c in self.link.cmds if c.startswith("IGNORED")])

    def test_1_the_stop_after_a_restart_is_not_ignored(self):
        self.board(last_j=5000)
        self.run_s(0.4)
        self.m.abort()
        self.assertEqual(self.link.sent("HOLD"), ["HOLD,5001"])

    def test_1_one_garbled_number_is_not_taken_over(self):
        self.board(last_j=7)
        self.run_s(0.4)
        self.m._on_line("ARM,99999999,IDLE,1350,1350,2000,1350,900")
        self.run_s(0.3)
        self.assertEqual(self.m.jseq, 7)

    def test_3_action_numbers_differ_between_program_starts(self):
        self.ready()
        self.m.request("EXCAVATE", 1)
        self.run_s(0.2)
        self.assertEqual((self.m.st.seq, self.m.st.result), (1, "DONE"))       # the mission sees its own number
        time.sleep(1.0)
        again = MechanismEsp32(self.link, self.cfg, v2=True)                   # the program starts again, the board does not
        again._on_line(f"DONE,{self.m.act_base + 1},EXCAVATE")
        self.assertEqual(again.st.result, "")                                  # an old answer is not taken for a new one
        self.m = again
        self.run_s(1.2)
        self.assertEqual(again.operator("confirm_home"), "")
        again.request("EXCAVATE", 1)
        self.run_s(0.2)
        self.assertEqual(self.link.carried_out, ["EXCAVATE", "EXCAVATE"])
        self.assertLess(self.link.last_action, 2 ** 31)


class Refusals(Bench):
    def test_2_old_arm_poses_are_refused(self):
        self.ready()
        for n, a in enumerate(("ARM_DOWN", "DUMP", "ARM_UP"), 1):
            self.m.request(a, n)
            self.assertEqual((self.m.st.state, self.m.st.seq), ("error", n))
            self.assertIn("REFUSED", self.m.st.result)
            self.assertIn(a, self.m.st.result)
        self.run_s(0.2)
        self.assertEqual(self.link.sent("ACTION"), [])

    def test_2_the_one_joint_board_still_gets_its_actions(self):
        lines = []
        m = MechanismEsp32(NS(write_line=lines.append), cfg270())
        m.request("DUMP", 1)
        self.assertEqual(lines, [f"ACTION,{m.act_base + 1},DUMP"])
        self.assertIsNone(m.arm_feedback())

    def test_4_angles_outside_the_limits_are_refused_not_clamped(self):
        for bad in (self.to(0, 91), self.to(0, -91), self.to(1, 46), self.to(2, 61), self.to(3, -96), self.to(4, 91),
                    self.to(0, math.nan), self.to(1, math.inf), HOME[:4]):
            self.ready()
            self.assertFalse(self.m.send_joints(bad, 40.0))
            fb = self.run_s(0.1, HOME)
            self.assertIn("refused", fb.block)
            self.assertEqual(self.link.sent("JOINTS"), [])
            self.link.close()

    def test_4_the_whole_270_degree_range_is_usable_and_tighter_joint_limits_count(self):
        self.board()
        g = self.m.guard
        self.assertEqual(g.bad_target([225.0, 16.0, 260.0, 250.0, 180.0], 40.0), "")
        self.cfg["arm"]["joints"]["yaw"]["limit_hi_deg"] = 150.0
        self.assertIn("servo 0", g.bad_target(self.to(0, 16), 40.0))
        self.assertIn("speed", g.bad_target(HOME, math.nan))

    def test_4_without_a_guard_a_nan_is_not_sent_either(self):
        lines = []
        m = MechanismEsp32(NS(write_line=lines.append))
        self.assertFalse(m.send_joints(self.to(0, math.nan), 40.0))
        self.assertEqual(lines, [])

    def test_5_implausible_resting_currents(self):
        for raw, name in (((-16500, -16500, -16500), "left"), ((8500, 8500, 8500), "left"), ((0, 0, -16500), "total"), ((900, 900, 300), "arm")):
            self.board()
            self.link.raw = raw
            self.run_s(1.2)
            why = self.m.operator("confirm_home")
            self.assertIn("implausible resting current: " + name, why)
            self.assertFalse(self.m.send_joints(self.to(0, 5), 40.0))
            self.assertEqual(self.link.sent("JOINTS"), [])
            self.link.close()

    def test_5_no_current_lines_no_start(self):
        self.board()
        self.link.mute = True
        self.run_s(1.2)
        self.assertIn("current readings", self.m.operator("confirm_home"))

    def test_6_nothing_moves_before_the_operator_confirms(self):
        self.board()
        fb = self.run_s(1.2, self.to(0, 5))
        self.assertIn("confirmed", fb.block)
        self.m.request("EXCAVATE", 1)
        self.assertIn("REFUSED", self.m.st.result)
        self.assertEqual(self.link.sent("JOINTS", "SPEED", "ACTION"), [])
        self.assertEqual(self.m.operator("confirm_home"), "")
        self.assertEqual(self.run_s(0.3, self.to(0, 5)).block, "")
        self.assertTrue(self.link.sent("JOINTS"))

    def test_6_the_confirmation_has_to_agree_with_the_board_and_the_configuration(self):
        self.board()
        self.link.arm.servo = self.to(1, -40)
        self.link.arm.target = self.to(1, -40)
        self.run_s(1.2)
        self.assertIn("shoulder at 95.0", self.m.operator("confirm_home"))
        self.link.close()
        old = load_config(profile="hardware", stage=1)                         # robot.yaml as shipped: the previous arm
        self.board(cfg=old)
        self.link.arm.servo, self.link.arm.target = list(HOME), list(HOME)
        self.run_s(1.2)
        self.assertIn("another arm", self.m.operator("confirm_home"))

    def test_6_a_board_restart_asks_again(self):
        self.ready()
        self.run_s(0.6, self.to(0, 20))
        self.link.reset()
        fb = self.run_s(0.4, self.to(0, 20))
        self.assertIn("restarted", fb.block)
        self.assertEqual(self.m.operator("clear_stop"), "")
        self.assertIn("confirmed", self.run_s(0.1).block)


class Overload(Bench):
    def moving(self):
        self.ready()
        self.run_s(1.0, self.to(0, 60), speed=20.0)
        return len(self.link.cmds)

    def test_7_ovl_stops_the_commands_until_the_operator_clears_it(self):
        n = self.moving()
        self.link.say("OVL,ARM_HARD,5200")
        self.run_s(0.2, self.to(0, 60), until=lambda fb: fb.block)
        n = len(self.link.sent("JOINTS"))
        fb = self.run_s(1.0, self.to(0, 60))
        self.assertIn("ARM_HARD", fb.block)
        self.assertEqual(len(self.link.sent("JOINTS")), n)
        self.assertEqual(len(self.link.sent("HOLD")), 1)
        self.assertEqual(self.m.operator("clear_stop"), "")
        self.assertEqual(self.run_s(0.3, self.to(0, 60)).block, "")
        self.assertGreater(len(self.link.sent("JOINTS")), n)

    def test_7_lost_current_data_stops_the_commands(self):
        self.moving()
        self.link.mute = True
        fb = self.run_s(1.0, self.to(0, 60), until=lambda fb: fb.block)
        self.assertIn("current data", fb.block)
        n = len(self.link.sent("JOINTS"))
        self.run_s(0.5, self.to(0, 60))
        self.assertEqual(len(self.link.sent("JOINTS")), n)
        self.assertEqual(len(self.link.sent("HOLD")), 1)
        self.assertIn("no current data", self.m.operator("clear_stop"))

    def test_8_overload_backs_off_along_the_path_then_stops(self):
        self.moving()
        peak = self.run_s(0.05).servo_deg[0]
        self.link.raw = (250, 250, 4500)
        at = self.run_s(1.0, self.to(0, 60), until=lambda fb: fb.block).servo_deg[0]      # where the board said it was
        n = len(self.link.joints())
        self.link.raw = (250, 250, 700)                                        # one step was enough
        fb = self.run_s(1.2, self.to(0, 60))
        back = self.link.joints()[n - 1:]
        self.assertEqual(len(back), 1)
        self.assertAlmostEqual(at - back[0][0], 3.0, delta=0.15)
        self.assertGreater(back[0][0], HOME[0])
        self.assertGreater(peak, HOME[0] + 10)
        self.assertEqual(back[0][1:], HOME[1:])
        self.assertIn("arm ", fb.block)                                        # and it stays stopped
        self.assertEqual(self.m.operator("clear_stop"), "")

    def test_8_the_back_off_is_limited(self):
        self.moving()
        self.link.raw = (250, 250, 4500)
        before = self.run_s(1.0, self.to(0, 60), until=lambda fb: fb.block).servo_deg[0]
        n = len(self.link.joints())
        self.run_s(3.0, self.to(0, 60))
        back = self.link.joints()[n - 1:]
        self.assertEqual(len(back), 3)
        self.assertLess(before - back[-1][0], 11.0)
        self.assertTrue(all(b[0] < a[0] for a, b in zip(back, back[1:])))
        self.assertIn("still draws", self.m.operator("clear_stop"))

    def test_8_no_back_off_after_an_emergency_stop(self):
        self.moving()
        self.m.abort()
        n = len(self.link.sent("JOINTS"))
        self.link.raw = (250, 250, 4500)
        self.run_s(1.0)
        self.assertEqual(len(self.link.sent("JOINTS")), n)

    def test_8_a_back_off_in_progress_ends_with_the_emergency_stop(self):
        self.moving()
        self.link.raw = (250, 250, 4500)
        self.run_s(1.0, self.to(0, 60), until=lambda fb: fb.block)
        self.m.abort()
        n = len(self.link.sent("JOINTS"))
        self.run_s(1.0, self.to(0, 60))
        self.assertEqual(len(self.link.sent("JOINTS")), n)


class MissionOnTheBoard(Bench):
    def drive(self, mis, s, until):
        """Mission -> adapter -> board, the way App.tick does it."""
        end = time.monotonic() + s
        while time.monotonic() < end and not until():
            st = self.m.st
            out = mis.step(_Ctx(), MechStatus(st.state, st.seq, st.action, st.result, arm=self.m.arm_feedback()), False, time.monotonic())
            self.assertEqual((out.v, out.w), (0.0, 0.0))
            if out.arm_servo is not None:
                self.m.send_joints(out.arm_servo, out.arm_speed_dps)
            time.sleep(0.02)
        return until()

    def test_overload_while_stowing_stops_the_mission_and_retry_finishes_it(self):
        cfg = one()
        cfg["profile"], cfg["arm"] = "hardware", cfg270()["arm"]
        self.board(cfg=cfg)
        mis = Mission(cfg, _Nav())
        mis.nav.retry = lambda: None
        self.run_s(1.2)
        mis.start(time.monotonic())
        self.assertTrue(self.drive(mis, 1.0, lambda: mis.state == FAULT))        # not confirmed: refuses to start
        self.assertIn("confirmed", mis.reason)
        self.assertEqual(self.m.operator("confirm_home"), "")
        self.run_s(2.0, self.to(0, 60))                                         # (the operator jogs the arm out)
        mis.retry(time.monotonic())
        self.assertEqual(mis.state, RECOVER_ARM)
        self.assertTrue(self.drive(mis, 3.0, lambda: self.link.arm.servo[0] < 185.0))
        self.link.raw = (250, 250, 4500)
        self.assertTrue(self.drive(mis, 2.0, lambda: mis.state == FAULT))
        self.assertIn("arm ", mis.reason)
        self.link.raw = None
        self.run_s(1.5)                                                         # the back-off goes on without the mission, then ends
        self.assertIsNone(self.m.guard.back)
        mis.retry(time.monotonic())
        self.assertTrue(self.drive(mis, 0.5, lambda: mis.state == FAULT))        # Retry alone is not enough
        self.assertEqual(self.m.operator("clear_stop"), "")
        mis.retry(time.monotonic())
        self.assertTrue(self.drive(mis, 6.0, lambda: mis.state == GOTO), (mis.state, mis.reason))
        self.assertAlmostEqual(self.link.arm.servo[0], HOME[0], delta=1.0)


class Adapter(IsolatedTest):
    def test_the_connected_board_is_guarded_and_follows_a_rebind(self):
        import adapters.hardware as hw
        cfg = cfg270()
        io = HardwareIO(cfg)
        link = Board270(cfg)
        self.addCleanup(link.close)
        real, hw.SerialLink = hw.SerialLink, lambda *a: link
        try:
            self.assertTrue(io.connect_mechanism("fake"))
        finally:
            hw.SerialLink = real
        self.assertTrue(io.mech.v2)
        self.assertIsNotNone(io.mech.guard)
        io.apply(DriveCommand(arm_servo=[140.0] + HOME[1:], arm_speed_dps=40.0, mech_action="DUMP", mech_seq=1))
        time.sleep(0.1)
        self.assertEqual(link.sent("JOINTS", "ACTION"), [])
        io.mech.guard.stop_why = "test"
        self.assertIn("arm: test", io.health()["problems"])
        new = cfg270()
        io.rebind(new)
        self.assertIs(io.mech.guard.cfg, new)

    def test_the_arm_is_off_by_default(self):
        cfg = load_config(profile="hardware")
        self.assertFalse(cfg["arm"]["enabled"])
        self.assertFalse(cfg["features"]["mechanism"])


def hw_cfg(arm=True):
    cfg = one()
    cfg["profile"] = "hardware"
    cfg["arm"]["enabled"] = arm
    return cfg


class MissionStops(IsolatedTest):
    def test_arm_up_fails_after_the_dig(self):
        for result in (None, "ABORTED"):
            r = Rig(one(timeout_s=5.0), Board(dead=("EXCAVATE",)))
            r.m.start(0.0)
            r.until(lambda: r.m.state == ARM_DOWN)
            r.b.request = lambda a, s, t: result and setattr(r.b, "st", MechStatus("error", s, a, result))
            at = list(r.pose)
            self.assertEqual(r.finish(), FAULT)
            self.assertIn(ARM_UP, r.log)
            self.assertIn("ARM_UP", r.m.reason)
            self.assertEqual(r.pose, at)                                      # not one step towards the dump
            r.m.retry(r.t)
            self.assertEqual(r.m.state, RECOVER_ARM)                          # and Retry raises the arm first

    def test_a_dump_that_does_not_end_is_not_driven_away_from(self):
        r = Rig(one(), Board(dead=("DUMP",)))
        r.m.start(0.0)
        self.assertEqual(r.finish(), FAULT)
        self.assertIn("DUMP", r.m.reason)

    def test_after_a_program_start_the_real_arm_is_raised_first(self):
        r = Rig(hw_cfg(arm=False))
        r.m.start(0.0)
        self.assertEqual(r.m.state, RECOVER_ARM)
        self.assertEqual(r.finish(), DONE)
        self.assertEqual(r.b.done[0], "ARM_UP")
        self.assertEqual(r.moved_busy, [])
        off = one(mech=False)
        off["profile"] = "hardware"
        m = Mission(off, _Nav())
        m.start(0.0)
        self.assertEqual(m.state, GOTO)                                       # mechanism off: as before

    def test_a_refused_arm_up_at_the_start_does_not_drive(self):
        r = Rig(hw_cfg(arm=False))
        r.b.request = lambda a, s, t: setattr(r.b, "st", MechStatus("error", s, a, "REFUSED, nothing sent: test"))
        r.m.start(0.0)
        self.assertEqual(r.finish(), FAULT)
        self.assertIn("REFUSED", r.m.reason)
        self.assertNotIn(GOTO, r.log)

    def step(self, m, fb):
        return m.step(_Ctx(), MechStatus("idle", arm=fb), False, 0.1)

    def test_a_blocked_or_silent_arm_board_stops_the_mission_before_it_drives(self):
        for fb, text in ((ArmFeedback(servo_deg=HOME, block="ask the operator"), "ask the operator"), (None, "no feedback")):
            m = Mission(hw_cfg(), _Nav())
            m.start(0.0)
            out = self.step(m, fb)
            self.assertEqual((m.state, out.arm_servo, out.v), (FAULT, None, 0.0))
            self.assertIn(text, m.reason)

    def test_a_failed_scoop_goes_on_only_with_the_arm_stowed(self):
        for off, state in ((0.0, True), (40.0, False)):
            cfg = one()
            cfg["arm"]["enabled"] = True
            m = Mission(cfg, _Nav())
            m.running, m.state = True, ARM_DOWN
            servo = m.arm.full(m.arm.chain.home_servo())
            servo[1] += off
            ms = MechStatus("idle", arm=ArmFeedback(servo_deg=servo, nack="LIMITS_NOT_CONFIRMED"))
            self.assertEqual(m._arm_run("dig", ms, 1.0, DriveCommand()), state)
            self.assertEqual(m.state == FAULT, not state)


class Dashboard(IsolatedTest):
    def test_operator_buttons(self):
        from tests.apprun import SimApp
        sa = SimApp(stage=6, overrides=dict(arm=dict(enabled=True)))
        self.addCleanup(sa.stop)
        self.assertFalse(sa.app.arm_action(dict(action="confirm_home"))["ok"])     # simulator: nothing to confirm
        said = []
        guard = NS(block=lambda: "stopped: test", bad_target=lambda q, s: "")
        real = sa.app.io
        sa.app.io = NS(mech=NS(operator=lambda a: said.append(a) or "", guard=guard))
        try:
            self.assertTrue(sa.app.arm_action(dict(action="confirm_home"))["ok"])
            sa.app.arm_seen = (HOME, "IDLE", True, "", "", "")
            r = sa.app.arm_action(dict(action="jog", servo=sa.app.arm_state()["home"]))
            self.assertEqual((r["ok"], r["reason"]), (False, "stopped: test"))
        finally:
            sa.app.io = real
        self.assertEqual(said, ["confirm_home"])

    def test_nothing_sends_relax(self):
        for f in ("adapters/hardware.py", "autonomy/arm/guard.py", "autonomy/mission.py", "autonomy/app.py"):
            with open(os.path.join(ROOT, f), encoding="utf-8") as h:
                self.assertIsNone(re.search(r"encode_relax|RELAX,", h.read()), f)


if __name__ == "__main__":
    unittest.main()

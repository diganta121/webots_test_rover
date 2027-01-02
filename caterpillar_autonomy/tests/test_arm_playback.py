"""Recorded motions and the gate played by the host on the servos-only arm board (autonomy/arm/playback.py). Fake board, fake clock."""
import json
import os
import shutil
import tempfile
import unittest
from unittest import mock

from adapters import hardware as hw
from autonomy.config import load_config


class Board:
    """ESP32_2_Servos_Only without a voltage sensor (no CUR): LOCKED and the home angles after a start, slew limit, sequence numbers, HOLD."""
    alive, on_line = True, None

    def __init__(self, home):
        self.home, self.sent, self.stuck = list(home), [], False
        self.reset()

    def reset(self):
        self.servo, self.tgt, self.last_j, self.slew, self.state = list(self.home), list(self.home), 0, 40.0, "LOCKED"

    def write_line(self, s):
        self.sent.append(s)
        self.take(s)

    def take(self, s):
        p = s.split(",")
        if p[0] not in ("JOINTS", "SPEED", "HOLD") or int(p[1]) <= self.last_j:
            return
        self.last_j = int(p[1])
        if p[0] == "JOINTS":
            self.tgt, self.state = [int(x) / 10.0 for x in p[2:]], "MOVING"
        elif p[0] == "SPEED":
            self.slew = int(p[2]) / 10.0
        else:
            self.tgt = list(self.servo)
            self.state = "HOLD" if self.state == "MOVING" else self.state

    def step(self, dt):
        if self.stuck:
            return
        d = self.slew * dt
        self.servo = [b if abs(b - a) <= d else a + (d if b > a else -d) for a, b in zip(self.servo, self.tgt)]
        if self.state == "MOVING" and self.servo == self.tgt:
            self.state = "IDLE"

    def report(self):
        self.on_line(f"ARM,{self.last_j},{self.state}," + ",".join(str(int(round(a * 10))) for a in self.servo))

    def close(self):
        pass


GATE = {"upper": {"deg": 150, "time_s": 2}, "normal": {"deg": 20, "time_s": 1}, "lower": {"deg": 30, "time_s": 2}}


def span(a, b):
    return max(abs(x - y) for x, y in zip(a, b))


class PlaybackTests(unittest.TestCase):
    def setUp(self):
        with mock.patch.dict(os.environ, {"CATERPILLAR_BOT": "final"}):
            self.cfg = load_config(profile="hardware", overrides={})
        self.t = 100.0
        p = mock.patch.object(hw.time, "monotonic", lambda: self.t)
        p.start()
        self.addCleanup(p.stop)
        self.dir = tempfile.mkdtemp()
        self.addCleanup(shutil.rmtree, self.dir)
        src = os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), "movis", "Arm_GUI")
        shutil.copytree(src, self.dir, dirs_exist_ok=True, ignore=shutil.ignore_patterns("gate_config.json"))
        self.cfg["arm"]["playback"]["dir"] = self.dir
        self.cfg["arm"]["guard"]["auto_home"] = False                       # the operator's click; True has its own tests
        self.home = [float(a) for a in self.cfg["arm"]["guard"]["home_deg"]]
        self.rest = [float(a) for a in self.cfg["arm"]["playback"]["rest_deg"]]
        self.b = Board(self.home)
        self.m = hw.MechanismEsp32(self.b, self.cfg, v2=True)
        self.b.report()
        names = self.cfg["arm"]["playback"]["motions"]["EXCAVATE"]
        self.poses = [p[0] for p in self.m.player._motion(names, self.home[4])]

    def board_runs(self, s):
        for _ in range(int(round(s * 20))):
            self.t += 0.05
            self.b.step(0.05)
            self.b.report()

    def run_for(self, s):
        for _ in range(int(round(s * 10))):
            self.board_runs(0.1)
            self.m.arm_feedback()
            if self.m.st.state != "busy":
                break

    def joints(self):
        return [s for s in self.b.sent if s.startswith("JOINTS,")]

    def targets(self, n=0):
        return [[int(x) / 10.0 for x in s.split(",")[2:]] for s in self.joints()[n:]]

    def gate_settings(self, g=GATE):
        with open(os.path.join(self.dir, "gate_config.json"), "w") as f:
            json.dump(g, f)

    def dig(self, s):
        """Home confirmed, EXCAVATE running for s seconds."""
        self.assertEqual(self.m.operator("confirm_home"), "")
        self.m.request("EXCAVATE", 1)
        self.run_for(s)
        self.assertEqual(self.m.st.state, "busy", self.m.st.result)

    def finish(self, action, seq, s=150):
        """-> the targets sent for it, which ended well."""
        n = len(self.joints())
        self.m.request(action, seq)
        self.run_for(s)
        self.assertEqual(self.m.st.result, "DONE")
        return self.targets(n)

    def assertStopped(self, word):
        """The motion ended with this reason and no target follows."""
        self.assertEqual(self.m.st.state, "error")
        self.assertIn(word, self.m.st.result)
        self.assertFalse(self.m.player.active)
        n = len(self.joints())
        for _ in range(30):
            self.board_runs(0.1)
            self.m.arm_feedback()
        self.assertEqual(len(self.joints()), n, "moved on after the stop")

    def assertVisits(self, sent, poses):
        """All of these poses were commanded, in this order."""
        it = iter(sent)
        for p in poses:
            self.assertTrue(any(span(q[:4], p[:4]) < 0.11 for q in it), p)

    def test_nothing_moves_before_the_operator_confirms_home(self):
        self.m.request("EXCAVATE", 1)
        self.assertTrue(self.m.st.result.startswith("REFUSED"))
        self.assertEqual(self.joints(), [])

    def test_the_whole_dig_motion_is_played_and_ends_at_rest(self):
        self.assertEqual(self.m.operator("confirm_home"), "")
        t0 = self.t
        self.m.request("EXCAVATE", 1)
        self.run_for(120)
        self.assertEqual(self.m.st.result, "DONE")
        self.board_runs(0.5)                                                # DONE comes within done_tol_deg, the board finishes the last degrees
        self.assertEqual(self.b.servo[:4], self.poses[-1][:4])
        self.assertGreater(self.t - t0, 49.0)
        self.assertFalse([s for s in self.b.sent if s.startswith("ACTION")])

    def test_stop_freezes_and_arm_up_goes_back_the_way_it_came(self):
        self.dig(20)
        self.m.halt_motion("test")
        stopped, n = list(self.b.servo), len(self.joints())
        way = self.m.player.trail[-2::-1]
        self.assertGreater(len(way), 3)
        self.run_for(5)
        self.assertEqual((self.b.servo, len(self.joints())), (stopped, n))
        self.assertVisits(self.finish("ARM_UP", 3), way + [self.rest])
        self.board_runs(0.5)
        self.assertEqual(self.b.servo[:4], self.rest)

    def test_dig_after_an_interrupted_dig_goes_back_first_in_the_same_action(self):
        self.dig(20)
        self.m.halt_motion("test")
        way = self.m.player.trail[-2::-1]
        self.assertVisits(self.finish("EXCAVATE", 2), way + self.poses)
        self.assertEqual(self.m.player.trail, [])

    def test_dump_after_an_interrupted_dig_goes_back_to_rest_first(self):
        self.gate_settings()
        self.dig(20)
        self.m.halt_motion("test")
        way = self.m.player.trail[-2::-1]
        sent = self.finish("DUMP", 2)
        self.assertVisits(sent, way + [self.rest])
        k = [q[4] for q in sent].index(150.0)
        self.assertTrue(all(q[4] == 20.0 for q in sent[:k]))
        self.assertTrue(all(span(q[:4], self.rest) < 0.11 for q in sent[k:]), "the gate opened before the arm was at rest")

    def test_interrupted_again_on_the_way_back_and_in_the_new_dig(self):
        self.dig(20)
        for seq, s in ((2, 4), (3, 3), (4, 60)):
            self.m.halt_motion("test")
            self.m.request("EXCAVATE", seq)
            self.run_for(s)
            self.assertEqual(self.m.st.state, "busy")
        self.assertGreaterEqual(self.m.player.i, self.m.player.back, "not in the new dig yet")
        self.m.halt_motion("test")
        way = self.m.player.trail[-2::-1]
        self.assertVisits(self.finish("ARM_UP", 9), way + [self.rest])

    def test_dump_is_refused_without_gate_settings(self):
        self.m.operator("confirm_home")
        self.m.request("DUMP", 1)
        self.assertIn("gate", self.m.st.result)
        self.assertEqual(self.joints(), [])

    def test_dump_moves_only_the_gate_and_returns_it(self):
        self.gate_settings(dict(GATE, normal={"deg": 90, "time_s": 1}))
        self.m.operator("confirm_home")
        self.m.request("DUMP", 1)
        self.run_for(30)
        self.assertEqual(self.m.st.result, "DONE")
        gates = [int(s.split(",")[-1]) / 10 for s in self.joints()]
        self.assertEqual([g for i, g in enumerate(gates) if i == 0 or g != gates[i - 1]], [150, 90, 30, 90])
        self.assertTrue(all(q[:4] == self.home[:4] for q in self.targets()))

    def test_a_silent_board_stops_the_motion(self):
        self.m.operator("confirm_home")
        self.m.request("EXCAVATE", 1)
        self.run_for(2)
        self.t += 2.0
        self.m.arm_feedback()
        self.assertIn("no report", self.m.st.result)

    # ---- arm.guard.auto_home: no click, no home check
    def test_auto_home_needs_no_click_and_starts_from_the_reported_angles(self):
        self.cfg["arm"]["guard"]["auto_home"] = True
        self.b.servo = self.b.tgt = [p + 20.0 if i == 1 else p for i, p in enumerate(self.home)]
        self.b.report()
        self.m.request("EXCAVATE", 1)                                       # also before the first frame
        self.assertEqual(self.m.st.state, "busy", self.m.st.result)
        self.run_for(0.1)
        self.assertLess(span(self.targets()[0], self.b.servo), 7.0)
        self.run_for(120)
        self.assertEqual(self.m.st.result, "DONE")

    def test_auto_home_waits_for_the_first_report_and_needs_an_arm_without_current_sensors(self):
        self.cfg["arm"]["guard"]["auto_home"] = True
        m = hw.MechanismEsp32(Board(self.home), self.cfg, v2=True)
        m.request("EXCAVATE", 1)
        self.assertIn("REFUSED", m.st.result)
        self.cfg["arm"]["current"]["fitted"] = True
        self.m.request("EXCAVATE", 1)
        self.assertIn("REFUSED", self.m.st.result)

    def test_auto_home_keeps_the_joint_limits_and_the_stops(self):
        self.cfg["arm"]["guard"]["auto_home"] = True
        self.m.arm_feedback()
        self.assertFalse(self.m.send_joints([300.0] + self.home[1:], 40.0))
        self.assertIn("outside", self.m.guard.stop_why)
        self.m.arm_feedback()
        self.m.request("EXCAVATE", 1)
        self.assertIn("REFUSED", self.m.st.result)
        self.assertEqual(self.joints(), [])

    # ---- board restart in the middle of a motion (review item 4)
    def test_restart_without_a_LOCKED_line_stops_the_motion(self):
        self.dig(15)
        self.b.reset()
        self.m.jseq += 1
        self.b.take("JOINTS,%d,%s" % (self.m.jseq, self.joints()[-1].split(",", 2)[2]))      # taken before the first report
        self.assertEqual(self.b.state, "MOVING")
        self.run_for(0.3)
        self.assertStopped("restarted")
        self.assertIn("jumped", self.m.guard.stop_why)
        self.m.request("ARM_UP", 2)
        self.assertIn("REFUSED", self.m.st.result)

    def test_restart_seen_only_between_two_frames_stops_the_motion(self):
        for line in ("ARM,0,LOCKED," + ",".join(str(int(a * 10)) for a in self.home), "rst:0xf (BROWNOUT_RST),boot:0x13 (SPI_FAST_FLASH_BOOT)"):
            with self.subTest(line):
                self.setUp()
                self.dig(15)
                self.b.on_line(line)
                self.run_for(0.1)
                self.assertStopped("restarted")

    def test_after_a_restart_the_old_way_back_is_forgotten(self):
        self.dig(15)
        self.b.reset()
        self.run_for(0.3)
        self.assertStopped("restarted")
        self.assertEqual(self.m.operator("clear_stop"), "")
        self.assertEqual(self.m.operator("confirm_home"), "")
        for q in self.finish("ARM_UP", 2):
            for a, h, r in zip(q, self.home, self.rest):
                self.assertTrue(min(h, r) - 0.1 <= a <= max(h, r) + 0.1, q)

    def test_garbled_lines_and_a_held_up_reader_are_not_a_restart(self):
        self.dig(15)
        self.b.on_line(f"ARM,{self.b.last_j},MOVING," + ",".join(str(int(a)) for a in self.home))        # a digit lost everywhere
        self.b.on_line("ARM,1,MOVING," + ",".join(str(int(a * 10)) for a in self.home))                   # one line only
        self.run_for(1)
        real, self.b.report = self.b.report, lambda: None                  # 0.8 s without a line, then it goes on
        self.board_runs(0.8)
        self.b.report = real
        self.run_for(60)
        self.assertEqual((self.m.st.result, self.m.guard.stop_why), ("DONE", ""))

    # ---- gate (item 8)
    def interrupted_dump(self):
        self.gate_settings()
        self.assertEqual(self.m.operator("confirm_home"), "")
        self.m.request("DUMP", 1)
        self.run_for(1.9)
        self.m.halt_motion("test")
        self.assertGreater(self.b.servo[4], 120.0)

    def assertGateFirst(self, sent):
        """The gate is closed before the arm moves, and stays closed."""
        arm = [span(q[:4], sent[0][:4]) > 0.11 for q in sent].index(True)
        self.assertTrue(all(q[4] == 20.0 for q in sent[arm - 1:]), sent[:arm + 1])

    def test_arm_up_after_an_interrupted_dump_closes_the_gate_first(self):
        self.interrupted_dump()
        self.b.servo[1] += 4.0                                              # so that ARM_UP has to move the arm too
        self.b.tgt = list(self.b.servo)
        self.b.report()
        self.assertGateFirst(self.finish("ARM_UP", 2))

    def test_dig_after_an_interrupted_dump_closes_the_gate_first_and_the_way_back_keeps_it_closed(self):
        self.interrupted_dump()
        n = len(self.joints())
        self.m.request("EXCAVATE", 2)
        self.run_for(20)
        self.assertGateFirst(self.targets(n))
        self.m.halt_motion("test")
        self.assertEqual({q[4] for q in self.finish("ARM_UP", 3)}, {20.0})

    def test_without_gate_settings_the_gate_stays(self):
        self.dig(10)
        self.assertEqual({q[4] for q in self.targets()}, {self.home[4]})

    # ---- stalled loop (item 12)
    def test_a_stalled_loop_skips_no_recorded_pose(self):
        self.assertEqual(self.m.operator("confirm_home"), "")
        self.m.request("EXCAVATE", 1)
        for k in range(3000):
            if k % 40 == 39:
                self.board_runs(8.0)                                        # the reader thread goes on, the control loop does not
                before = self.targets()[-1]
                self.m.arm_feedback()
                self.assertLessEqual(span(self.targets()[-1], before), 12.1)
            self.run_for(0.1)
            if self.m.st.state != "busy":
                break
        self.assertEqual(self.m.st.result, "DONE")
        self.assertVisits(self.targets(), self.poses)

    def test_the_motion_waits_for_an_arm_that_does_not_follow_and_gives_up(self):
        self.dig(6)
        self.b.stuck = True
        self.run_for(5)
        self.assertLess(span(self.targets()[-1], self.b.servo), 25.0)
        self.run_for(20)
        self.assertStopped("does not follow")

    # ---- ARM_UP asked again (item 13)
    def test_arm_up_again_never_goes_forward(self):
        self.dig(20)
        self.m.halt_motion("test")
        poses = [p[:4] for p in self.m.player.trail]
        for seq in range(2, 9):                                             # interrupted again and again on the way back
            self.m.request("ARM_UP", seq)
            self.run_for(2.3)
            self.m.halt_motion("test")
            at, n, left = list(self.b.servo), len(self.joints()), len(self.m.player.trail)
            self.m.request("ARM_UP", seq + 100)
            self.run_for(0.3)
            self.m.halt_motion("test")
            goal = poses[left - 2] if left > 1 else self.rest
            for q in self.targets(n):
                self.assertLessEqual(span(q[:4], goal), span(at[:4], goal) + 0.11, (seq, q, at, goal))
        self.finish("ARM_UP", 200)
        self.board_runs(0.5)
        self.assertEqual(self.b.servo[:4], self.rest)

    # ---- who stops a motion
    def io(self):
        io = hw.HardwareIO(self.cfg, log=lambda *_: None)
        io.mech = self.m
        io.motor = mock.Mock(manual=False, link_ok=True, rc=[1000], rc_valid=True)
        for name in ("_read_wheels", "_route_imu", "heartbeats", "supervise_mechanism"):
            p = mock.patch.object(io, name, mock.Mock(return_value={}))
            p.start()
            self.addCleanup(p.stop)
        return io

    def test_emergency_stop_halts(self):
        self.dig(15)
        self.io().emergency_stop()
        self.assertTrue([s for s in self.b.sent[-4:] if s.startswith("ABORT")])
        self.assertEqual(self.b.tgt, self.b.servo)
        self.assertStopped("emergency stop")

    def test_CH5_manual_halts(self):
        self.dig(15)
        io = self.io()
        io.read_frame()
        self.assertTrue(self.m.player.active)
        io.motor.manual = True
        self.assertTrue(io.read_frame().manual)
        self.assertEqual(self.b.tgt, self.b.servo)
        self.assertStopped("CH5")


if __name__ == "__main__":
    unittest.main()

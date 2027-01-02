"""The arm over the ROS link (rover.sh up hw): the board hangs on io_server, the operator and the mission are in the brain. Real IoServer, RosIO and
MechanismEsp32 with a fake board; every message goes through JSON like on the wire. No ROS, no socket, no serial port."""
import json
import os
import threading
import time
import unittest
from unittest import mock

from adapters import hardware as hw
from adapters.ros_io import RosIO
from autonomy.config import load_config
from autonomy.ioserver import IoServer
from autonomy.roslink import arm_word, drive_to_dict
from autonomy.ros_profile import ros_overrides
from autonomy.types import DriveCommand, SensorFrame
from tests import IsolatedTest


class Board:
    alive, on_line = True, None

    def __init__(self, servo):
        self.servo, self.sent = list(servo), []

    def write_line(self, s):
        self.sent.append(s)

    def report(self):
        self.on_line("ARM,0,IDLE," + ",".join(str(int(a * 10)) for a in self.servo))

    def close(self):
        pass


class Host:
    """HardwareIO as io_server uses it, only the arm board connected."""

    def __init__(self, cfg):
        self.b = Board(cfg["arm"]["guard"]["home_deg"])
        self.mech, self.manual, self.stops = hw.MechanismEsp32(self.b, cfg, v2=True), False, 0
        self.b.report()

    def read_frame(self):
        self.b.report()
        f = SensorFrame(t=time.monotonic(), link_ok=True, imu_ok=True)
        f.manual = self.manual
        if f.manual:
            self.mech.halt_motion("manual (CH5)")                 # as HardwareIO.read_frame
        fb, st = self.mech.arm_feedback(), self.mech.st
        f.mech = hw.MechStatus(st.state, st.seq, st.action, st.result, arm=fb)
        return f

    def apply(self, cmd):
        if cmd.mech_action and cmd.mech_seq:
            self.mech.request(cmd.mech_action, cmd.mech_seq)

    def emergency_stop(self):
        self.stops += 1
        self.mech.abort()

    def health(self):
        return dict(problems=[])


class Player:
    """A recorded motion that never ends: what is tested is who stops it."""
    speed = 30.0

    def __init__(self, servo):
        self.active, self.servo = False, list(servo)

    def start(self, action, servo, now):
        self.active = True

    def tick(self, now, servo):
        return self.servo, "busy"

    def halt(self):
        self.active = False

    def forget(self):
        pass


class RosArmTests(IsolatedTest):
    def setUp(self):
        super().setUp()
        p = mock.patch.dict(os.environ, {"CATERPILLAR_BOT": "final", "CATERPILLAR_NO_WALLS": "1"})
        p.start()
        self.addCleanup(p.stop)
        self.cfg = load_config(profile="hardware", overrides=ros_overrides("hw"))
        self.cfg["arm"]["guard"]["auto_home"] = False             # here the operator's click is what has to cross
        self.host, self.log, self.cut = Host(self.cfg), [], False
        self.host.mech.player = Player(self.cfg["arm"]["guard"]["home_deg"])
        self.srv = IoServer(self.host, self.cfg, "hw", "hardware", 6, host="127.0.0.1", log=self.log.append)
        self.words = []
        self.wall = 0.0
        self.io = RosIO(self.cfg, lambda c, e: self.cmd(drive_to_dict(c, e)), state_timeout_s=2.0, log=lambda m: None, real_rover=True,
                        wall=lambda: time.monotonic() + self.wall, arm_send=self.arm)
        self.io.mech.timeout_s = 0.3
        self.step()

    def cmd(self, d):
        if not self.cut:
            self.srv._on_cmd(json.loads(json.dumps(d)))

    def arm(self, d):
        self.words.append(d)
        self.cmd(arm_word(json.loads(json.dumps(d))))

    def step(self, n=1):
        for _ in range(n):
            f = self.srv.step()
            self.assertIsNotNone(f, self.log)
            s = json.loads(json.dumps(self.srv._state(f), allow_nan=False))
            self.io.on_state(s["t"] + 1.79e9, s)
        return self.io.read_frame().mech

    def say(self, action):
        """The operator's click while the host's loop runs on its own thread, as on the rover."""
        out = []
        th = threading.Thread(target=lambda: out.append(self.io.mech.operator(action)))
        th.start()
        while th.is_alive():
            self.step()
            time.sleep(0.005)
        return out[0]

    def dig(self, seq=1):
        self.assertEqual(self.say("confirm_home"), "")
        self.io.apply(DriveCommand(mech_action="EXCAVATE", mech_seq=seq))
        self.assertEqual(self.step(2).state, "busy")
        self.assertTrue(self.host.mech.player.active)

    def assertStopped(self, m):
        self.assertFalse(self.host.mech.player.active)
        self.assertTrue(any(s.startswith("HOLD,") for s in self.host.b.sent))
        self.assertEqual(m.state, "error")
        self.assertIn("ABORTED", m.result)

    # ---- the operator's word
    def test_the_block_reaches_the_mission_and_confirm_home_frees_the_arm(self):
        m = self.step()
        self.assertTrue(m.arm.block)
        self.io.apply(DriveCommand(mech_action="EXCAVATE", mech_seq=1))
        self.assertIn("REFUSED", self.step(2).result)
        self.assertEqual(self.say("confirm_home"), "")
        self.assertEqual(self.step().arm.block, "")
        self.assertEqual(self.step().arm.servo_deg, [float(x) for x in self.cfg["arm"]["guard"]["home_deg"]])

    def test_a_refusal_comes_back_with_its_reason(self):
        self.host.b.servo[1] += 60.0
        self.step(3)                                      # the board reports the pose before the click
        why = self.say("confirm_home")
        self.assertIn("shoulder", why)
        self.assertTrue(self.step().arm.block)

    def test_clear_stop_crosses(self):
        said = []
        self.host.mech.operator = lambda a: said.append(a) or ""
        self.assertEqual(self.say("clear_stop"), "")
        self.assertEqual(said, ["clear_stop"])

    def test_no_answer_is_not_a_yes(self):
        self.cut = True
        self.assertIn("no answer", self.io.mech.operator("confirm_home"))
        self.wall = 10.0
        self.assertIn("no news", self.io.mech.operator("confirm_home"))

    def test_no_board_on_the_host(self):
        self.host.mech = None
        self.host.read_frame = lambda: SensorFrame(t=time.monotonic(), link_ok=True, imu_ok=True)
        self.assertIn("no 4-DOF arm board", self.say("confirm_home"))

    def test_a_silent_link_never_looks_like_a_free_arm(self):
        self.say("confirm_home")
        self.assertEqual(self.step().arm.block, "")
        self.wall = 2.5
        a = self.io.read_frame().mech.arm
        self.assertTrue(a.lost)
        self.assertIn("no news", a.block)

    def test_current_samples_of_several_states_arrive_once_on_ros_time(self):
        from autonomy.arm.protocol import CurSample
        t = time.monotonic()
        self.io.read_frame()
        for k in range(2):
            f = self.srv.step()
            f.mech.arm.cur = [CurSample(k, 1.0, 2.0, 3.0, 4.0, t=f.t)]
            s = json.loads(json.dumps(self.srv._state(f)))
            self.io.on_state(f.t + 1.79e9, s)
        cur = self.io.read_frame().mech.arm.cur
        self.assertEqual([c.ts_ms for c in cur], [0, 1])
        self.assertAlmostEqual(cur[0].t - 1.79e9, t, delta=1.0)
        self.assertEqual(self.io.read_frame().mech.arm.cur, [])

    # ---- what stops a motion the host plays
    def test_stop(self):
        self.dig()
        self.io.mech.halt_motion("stopped by the operator")
        self.assertStopped(self.step())

    def test_halt_every_tick_sends_next_to_nothing_while_idle(self):
        self.step()
        for _ in range(200):
            self.io.mech.halt_motion("the mission is not running")
        self.assertEqual(self.words, [])
        self.dig()
        n = len(self.words)
        for _ in range(200):
            self.io.mech.halt_motion("the mission is not running")
        self.assertEqual(len(self.words), n + 1)
        self.assertStopped(self.step())

    def test_a_lost_halt_is_sent_again_while_the_arm_is_busy(self):
        self.dig()
        self.cut = True
        self.io.mech.halt_motion("x")
        self.cut = False
        self.assertEqual(self.step(2).state, "busy")
        self.io.mech._halt_t -= 1.0
        self.io.mech.halt_motion("x")
        self.assertStopped(self.step())

    def test_an_action_that_arrives_after_its_stop_is_not_started(self):
        self.say("confirm_home")
        held, self.srv._on_cmd = self.srv._on_cmd, mock.Mock()
        self.io.apply(DriveCommand(mech_action="EXCAVATE", mech_seq=5))
        late = self.srv._on_cmd.call_args[0][0]
        self.srv._on_cmd = held
        self.io.mech.halt_motion("stopped by the operator")
        self.srv._on_cmd(late)
        self.step(2)
        self.assertFalse(self.host.mech.player.active)
        self.io.apply(DriveCommand(mech_action="EXCAVATE", mech_seq=6))           # the next one works
        self.assertEqual(self.step(2).state, "busy")

    def test_dashboard_e_stop_aborts_the_arm_once(self):
        self.dig()
        for _ in range(3):
            self.io.publish(DriveCommand(reason="estop"), True)
        self.assertEqual(self.host.stops, 1)
        self.assertStopped(self.step())

    def test_ch5(self):
        self.dig()
        self.host.manual = True
        self.assertStopped(self.step())

    def test_a_silent_brain_stops_the_motion_but_a_hiccup_does_not(self):
        self.dig()
        self.srv.gate._cmd_wall -= 1.0
        self.assertEqual(self.step(2).state, "busy")
        self.srv.gate._cmd_wall -= 1.5
        self.step()
        self.assertStopped(self.step())

    def test_base_link_lost(self):
        self.dig()
        self.srv._on_base_link(False)
        self.assertStopped(self.step())

    # ---- App on top, as in brain_node
    def test_app_buttons(self):
        from autonomy.app import App
        app = App(self.cfg, self.io, profile="hardware", log_dir=None, overrides=ros_overrides("hw"))
        try:
            app.tick()
            out = []
            th = threading.Thread(target=lambda: out.append(app.arm_action(dict(action="confirm_home"))))
            th.start()
            while th.is_alive():
                self.step()
                time.sleep(0.005)
            self.assertTrue(out[0]["ok"], out)
            self.step()
            app.tick()
            self.assertEqual(app.arm_state()["block"], "")
            jog = app.arm_action(dict(action="jog", servo=self.cfg["arm"]["guard"]["home_deg"][:4]))
            self.assertFalse(jog["ok"])
            self.io.apply(DriveCommand(mech_action="EXCAVATE", mech_seq=1))
            self.step()
            self.assertTrue(self.host.mech.player.active)
            app.command("stop")
            self.step()
            self.assertFalse(self.host.mech.player.active)
        finally:
            app.core.close()
            app.logger.close()


class BotProfileTests(IsolatedTest):
    def build(self, bot):
        import io_server
        seen = []

        class Io:
            problems = ()

            def __init__(self, cfg, log=print):
                seen.append(cfg)

            def connect(self):
                return self
        a = mock.Mock(source="hw", motor_port=None, lidar=None, imu_port=None, mech_port=None, stage=None)
        with mock.patch.dict(os.environ, {"CATERPILLAR_BOT": bot}), mock.patch.object(hw, "HardwareIO", Io):
            cfg = io_server.build(a, log=lambda m: None)[0]
            log = []
            IoServer(mock.Mock(), cfg, "hw", "hardware", 5, host="127.0.0.1", log=log.append)
        self.assertIs(seen[0], cfg)
        return cfg, " ".join(log)

    def test_io_server_gives_the_board_the_settings_of_the_bot(self):
        cfg, log = self.build("final")
        self.assertTrue(cfg["arm"]["playback"]["enabled"])
        self.assertIn("bot final", log)
        self.assertFalse(((self.build("")[0]["arm"].get("playback")) or {}).get("enabled"))


if __name__ == "__main__":
    unittest.main()

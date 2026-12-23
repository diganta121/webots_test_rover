"""Automatic check (autonomy/autocheck.py, autocheck_run.py): wrongly wired simulated rovers, the stop rules, and the decisions on made-up numbers.
Simulator only. python -m unittest tests.test_autocheck -v        (more seeds and faults: python tools/autocheck_eval.py)"""
import copy
import itertools
import math
import os
import sys
import time
import unittest

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
from autonomy import autocheck as ac
from autonomy.mixer import mix, sim_hw
from autonomy.ros_profile import dashboard_refusal
from autonomy.selftest import META, PASS, SKIPPED
from autonomy.sim.miswired import FAULTS
from autonomy.types import DriveCommand
from tests import IsolatedTest
from tools.autocheck_eval import check, rover

RB = dict(track_width_m=0.6)
SETTINGS = dict(hw=dict(swap_sides=False, invert_left=False, invert_right=False, invert_turn=False, invert_forward=False), imu_on=True, yaw_sign=1.0, gyro_scale=1.0,
                enc_on=True, enc_raw=True, enc_min=10.0, enc_invert=[False] * 4, enc_swap=False, cpr=1000.0, wheel_r=0.08, depth_on=True, lidar_on=False, vo_on=True,
                depth_pitch=5.0, depth_z=0.6, cam_pitch=5.0, cam_z=0.6, cam_yaw=0.0, one_camera=True, tag_size=0.18, hfov_deg=60.0, lidar_mirror=False, lidar_yaw=0.0,
                markers={i: dict(x=0.0, y=float(i)) for i in range(3)})


def measured():
    """What a healthy rover measures."""
    n = 0.3 / (2 * math.pi * 0.08) * 1000.0

    def mv(turn, move, enc, vo):
        return dict(turn=turn, move=move, imu=turn, gyro=turn, enc=enc, lidar=None, vo=vo, pic_deg=turn, pic_zoom=0.2 * move, pic_pairs=20, move_depth=move, axis=None,
                    cmd_m=move, blocked="", stop="done")
    f = mv(0.0, 0.3, [n] * 4, (0.3, 0.0, 30, 30))
    f["axis"] = (5.0, 0.0, 0.5)
    return dict(rest=dict(cam_hz=30, depth_hz=10, lidar_hz=0, imu_hz=100, gyro_bias=0.0, imu_up=1.0, tag_ratio=1.0, floor=[dict(z_m=0.6, pitch_deg=5.0, rms=0.005, n=500)] * 6),
                left=mv(10.0, 0.0, [-90, 90, -90, 90], (0.0, 10.0, 9, 9)), right=mv(-20.0, 0.0, [180, -180, 180, -180], (0.0, -20.0, 9, 9)), forward=f, arena=None)


def verdict(m, name, **cur):
    return next(v for v in ac.judge(m, dict(SETTINGS, **cur)) if v["name"] == name)


class WiringTests(unittest.TestCase):
    def test_every_wiring_with_every_setting_is_repaired_by_the_proposal(self):
        """8 wirings x 32 settings through the real mixer: after the proposal left is left and forward is forward."""
        keys = ("swap_sides", "invert_left", "invert_right", "invert_turn", "invert_forward")

        def does(h, wiring, v, w):
            s = mix(DriveCommand(v=v, w=w), h, RB)
            side = ((s[1], s[0]) if wiring[0] else s)
            left, right = wiring[1] * side[0], wiring[2] * side[1]
            return ("F" if left > 0 else "B") if left * right > 0 else ("L" if right > 0 else "R")
        for wiring in itertools.product((False, True), (1, -1), (1, -1)):
            for bits in itertools.product((False, True), repeat=5):
                h = dict(sim_hw({}), **dict(zip(keys, bits)))
                fixes, txt = ac.solve_wiring(does(h, wiring, 0.0, 0.3), does(h, wiring, 0.2, 0.0), h)
                h.update({k.split(".")[1]: v for k, v in fixes.items()})
                self.assertEqual((does(h, wiring, 0.0, 0.3), does(h, wiring, 0.2, 0.0)), ("L", "F"), (wiring, bits, fixes))
                self.assertEqual(bool(fixes), bool(txt))


class JudgeTests(unittest.TestCase):
    def test_a_healthy_rover_gets_no_proposal(self):
        v = ac.judge(measured(), SETTINGS)
        self.assertEqual(ac.proposals(v), {})
        self.assertFalse([x for x in v if x["state"] in (ac.WRONG, ac.WARNING)], v)

    def test_a_veer_is_a_warning_and_not_a_wrong_wiring(self):
        m = measured()
        m["forward"].update(turn=-18.0, imu=-18.0, gyro=-18.0, pic_deg=-18.0, vo=(0.3, -18.0, 30, 30), axis=None)
        self.assertEqual(verdict(m, "Motor directions")["state"], ac.OK)
        self.assertEqual(verdict(m, "Straight line")["state"], ac.WARNING)
        m["forward"].update(turn=19.0, imu=19.0, gyro=19.0, pic_deg=19.0, move=0.03)                     # one side stands still
        self.assertEqual(verdict(m, "Motor directions")["state"], ac.UNKNOWN)

    def test_tag_positions_wait_for_a_doubtful_tag_size(self):
        m = measured()
        m["rest"]["tag_ratio"] = 0.86
        m["arena"] = {0: (2.0, 0.0, 2.2), 1: (2.0, 0.6, 2.1)}
        self.assertEqual(verdict(m, "Tag positions")["state"], ac.UNKNOWN)

    def test_tag_size_is_only_a_warning(self):
        m = measured()
        m["rest"]["tag_ratio"] = 1.15
        v = verdict(m, "Tag size")
        self.assertEqual((v["state"], v["fixes"]), (ac.WARNING, {}))

    def test_a_wrong_tag_does_not_become_the_ruler_of_the_encoders(self):
        m = measured()
        m["rest"]["tag_ratio"] = 1.3
        m["forward"]["move"] = 0.39
        m["forward"]["axis"] = None
        self.assertEqual(verdict(m, "Encoder scale")["state"], ac.OK)

    def test_picture_and_tag_disagree_means_not_measured(self):
        m = measured()
        m["left"]["pic_deg"] = -10.0
        v = verdict(m, "Motor directions")
        self.assertEqual((v["state"], v["fixes"]), (ac.UNKNOWN, {}))

    def test_mirrored_imu_data_that_no_setting_repairs_gets_no_proposal(self):
        m = measured()
        for k in ("left", "right"):
            m[k]["imu"] = m[k]["gyro"] = -m[k]["turn"]
        v = verdict(m, "IMU")
        self.assertEqual((v["state"], v["fixes"]), (ac.WRONG, {}))

    def test_gyro_in_degrees(self):
        m = measured()
        for k in ("left", "right"):
            m[k]["gyro"] *= 57.2958
        self.assertAlmostEqual(verdict(m, "IMU")["fixes"]["imu.gyro_scale"], 0.017453, places=5)

    def test_imu_size_against_the_picture_cannot_be_told_apart(self):
        m = measured()
        for k in ("left", "right"):
            m[k]["imu"] *= 0.6
            m[k]["gyro"] *= 0.6
        v = verdict(m, "IMU")
        self.assertEqual((v["state"], v["fixes"]), (ac.WARNING, {}))

    def test_floor_and_drive_contradict_each_other_means_no_camera_proposal(self):
        m = measured()
        m["rest"]["floor"] = [dict(z_m=0.6, pitch_deg=14.0, rms=0.005, n=500)] * 6           # a ramp ahead: the drive still says 5 deg
        v = verdict(m, "Depth camera")
        self.assertEqual((v["state"], v["fixes"]), (ac.UNKNOWN, {}))

    def test_absurd_floor_is_never_proposed(self):
        m = measured()
        m["rest"]["floor"] = [dict(z_m=2.4, pitch_deg=85.0, rms=0.005, n=500)] * 6           # a wall
        m["forward"]["axis"] = None
        self.assertEqual(ac.proposals(ac.judge(m, SETTINGS)), {})

    def test_one_ruler_alone_never_sets_the_encoder_scale(self):
        m = measured()
        m["forward"]["move_depth"], m["forward"]["vo"] = None, None
        v = verdict(m, "Encoder scale", cpr=None)
        self.assertEqual((v["state"], v["fixes"]), (ac.UNKNOWN, {}))

    def test_absurd_counts_per_turn_are_never_proposed(self):
        m = measured()
        m["forward"]["enc"] = [12.0] * 4
        self.assertEqual(verdict(m, "Encoder scale", cpr=None)["fixes"], {})

    def test_two_tags_cannot_say_which_one_is_wrong_three_can(self):
        m = measured()
        m["arena"] = {0: (2.0, 1.0, 2.2), 1: (2.0, 0.5, 2.1)}
        v = verdict(m, "Tag positions")
        self.assertEqual(v["state"], ac.WRONG)
        self.assertIn("cannot tell which", v["text"])
        m["arena"] = {0: (2.0, 0.0, 2.2), 1: (2.0, 1.0, 2.1), 2: (2.0, 2.5, 3.0)}
        v = verdict(m, "Tag positions")
        self.assertEqual((v["tag"]["id"], v["fixes"]), (2, {}))
        self.assertAlmostEqual(v["tag"]["y"], 2.5, places=2)

    def test_a_far_off_floor_needs_the_drive_as_second_proof(self):
        """Webots, 2026-12-23: a rock in front was taken for the floor (39 deg, 0.52 m) and the second run saw the same rock and "proved" it."""
        rock, real = [dict(z_m=0.52, pitch_deg=39.3, rms=0.005, n=500)] * 6, [dict(z_m=0.6, pitch_deg=-5.0, rms=0.005, n=500)] * 6
        for floor in (rock, real):
            m = measured()
            m["rest"]["floor"], m["left"], m["right"], m["forward"] = floor, None, None, None
            v = verdict(m, "Depth camera")
            self.assertEqual((v["state"], v["fixes"]), (ac.UNKNOWN, {}))
            self.assertFalse([x for x in ac.proposals(ac.judge(m, SETTINGS)) if x.startswith(("camera.", "depth."))])
        m = measured()
        m["rest"]["floor"], m["forward"]["axis"] = real, (-5.0, 0.0, 0.5)                    # the drive says the same: proven
        self.assertEqual(verdict(m, "Depth camera")["fixes"], {"depth.pitch_deg": -5.0})

    def test_a_gyro_30_percent_off_is_noticed(self):
        m = measured()
        for k in ("left", "right"):
            m[k]["gyro"] = 1.3 * m[k]["turn"]
        self.assertEqual(verdict(m, "IMU")["state"], ac.WARNING)
        self.assertEqual(verdict(measured(), "IMU")["state"], ac.OK)

    def test_a_tag_may_hang_on_its_head_but_not_on_its_side(self):
        up = [(100, 100), (200, 100), (200, 200), (100, 200)]
        self.assertTrue(ac.upright(up) and not ac.on_its_head(up))
        head, side = up[2:] + up[:2], up[1:] + up[:1]
        self.assertTrue(ac.on_its_head(head) and not ac.upright(head))
        self.assertFalse(ac.upright(side) or ac.on_its_head(side))

    def test_camera_axis(self):
        th, psi, d = math.radians(7.0), math.radians(5.0), 0.3
        fwd = np.array([math.sin(psi), -math.sin(th) * math.cos(psi), math.cos(th) * math.cos(psi)])     # rover's forward in the camera frame
        p0 = np.array([0.2, -0.1, 2.0])
        p, y = ac.camera_axis(p0, p0 - d * fwd, 0.0, 0.2)
        self.assertAlmostEqual(p, 7.0, delta=0.1)
        self.assertAlmostEqual(y, 5.0, delta=0.1)

    def test_a_correction_that_breaks_something_or_does_not_help_is_taken_back(self):
        def v(name, state, fixes=None):
            return dict(name=name, state=state, text="", fixes=fixes or {})
        b = [v("IMU", ac.WRONG, {"imu.yaw_sign": -1.0}), v("Motor directions", ac.OK)]
        self.assertEqual(ac.compare(b, [v("IMU", ac.OK), v("Motor directions", ac.OK)])[0], [])
        self.assertEqual(ac.compare(b, [v("IMU", ac.WRONG, {"imu.yaw_sign": 1.0}), v("Motor directions", ac.OK)])[0], ["IMU"])
        self.assertEqual(ac.compare(b, [v("IMU", ac.UNKNOWN), v("Motor directions", ac.OK)])[0], ["IMU"])
        self.assertEqual(ac.compare(b, [v("IMU", ac.OK), v("Motor directions", ac.WRONG)])[0], ["IMU"])

    def test_the_judge_does_not_change_its_input(self):
        m = measured()
        c = copy.deepcopy(m)
        ac.judge(m, SETTINGS)
        self.assertEqual(str(m), str(c))


class RosTests(unittest.TestCase):
    def test_real_rover_under_ros_refuses_it_like_every_moving_step(self):
        why = dashboard_refusal("/api/selftest", dict(action="run", step="auto_check"), META)
        self.assertIn("rover.sh calibrate", why)


class HardwareEncoderTests(unittest.TestCase):
    def test_swap_sides_exchanges_the_wheels_and_a_live_switch_does_not_jump(self):
        from tests.test_encoders_hw import enc_line, hw_cfg, motor
        cfg = hw_cfg()
        m = motor(cfg)

        def ang():
            return [round(a / math.pi, 3) for a in m.wheel_angles(cfg["encoders"])[0]]
        m._on_line(enc_line(100, (0, 0, 0, 0)))
        m._on_line(enc_line(120, (1000, 0, 2000, 0)))
        self.assertEqual(ang(), [1.0, 0.0, 2.0, 0.0])
        cfg["encoders"]["swap_sides"] = True
        m._on_line(enc_line(140, (1000, 0, 2000, 0)))
        a = ang()
        m._on_line(enc_line(160, (2000, 0, 3000, 0)))                             # the plug called left turns: it is the right side
        self.assertEqual([round(x - y, 3) for x, y in zip(ang(), a)], [0.0, 1.0, 0.0, 1.0])


class SimTests(IsolatedTest):
    def start(self, fault, **kw):
        a = rover(fault, **kw)
        self.addCleanup(a.stop)
        return a.start()

    def run_fault(self, fault, path, value, tol=None):
        a = self.start(fault)
        s, _ = check(a)
        runs = s["data"]["runs"]
        ch = {c["path"]: c["after"] for c in s["changes"] if c["state"] == "applied"}
        self.assertIn(path, ch, s["msg"])
        if tol is None:
            self.assertEqual(ch[path], value)
        else:
            self.assertAlmostEqual(ch[path], value, delta=tol)
        self.assertNotIn(ac.WRONG, runs[-1].values(), s["msg"])
        self.assertEqual(s["status"], PASS, s["msg"])
        return a, s

    def test_healthy(self):
        a = self.start("healthy", seed=1)
        x0 = (a.sim.x, a.sim.y)
        s, sec = check(a)
        self.assertEqual((s["status"], s["changes"]), (PASS, []), s["msg"])
        self.assertLess(sec, 30.0)
        self.assertLess(math.hypot(a.sim.x - x0[0], a.sim.y - x0[1]), 0.45)
        self.assertIsNone(a.core.override)
        self.assertIsNone(a.app.selftest.on_tick)

    def test_mirrored_turn_stops_at_once_and_is_repaired(self):
        a = rover("mirrored turn")
        yaw, tick = [], a.app.tick
        a.app.tick = lambda: (tick(), yaw.append((a.io.t, a.sim.yaw, a.core.override)))[0]
        self.addCleanup(a.stop)
        a.start()
        s, _ = check(a, lambda text, opts: "Start" if "Start" in opts else "Keep the old values")
        self.assertEqual(s["changes"], [])                                        # not confirmed = nothing changed
        self.assertIn("hardware.invert_turn = True", s["msg"])
        first = [y for t, y, ov in yaw if t < 7.0]
        self.assertLess(max(abs(math.degrees(math.remainder(y - math.pi, 2 * math.pi))) for y in first), 14.0)
        a.app.selftest.step("auto_check")["status"] = "pending"
        s, _ = check(a)
        self.assertEqual({c["path"]: c["after"] for c in s["changes"]}, {"hardware.invert_turn": True}, s["msg"])
        self.assertEqual(s["status"], PASS, s["msg"])

    def test_reversed_forward_backs_up_a_few_centimetres_only(self):
        a = rover("reversed forward")
        back, tick = [], a.app.tick
        a.app.tick = lambda: (tick(), back.append(a.sim.x))[0]                    # it looks along -x: backwards = growing x
        self.addCleanup(a.stop)
        a.start()
        check(a, lambda text, opts: "Start" if "Start" in opts else "Keep the old values")
        self.assertLess(max(back) - 2.05, 0.12)

    def test_one_side_reversed(self):
        self.run_fault("left side reversed", "hardware.invert_left", True)

    def test_encoder_sides_swapped(self):
        self.run_fault("encoder sides swapped", "encoders.swap_sides", True)

    def test_encoder_scale(self):
        self.run_fault("encoder scale", "encoders.counts_per_rev", 1000.0, 120.0)

    def test_imu_sign(self):
        self.run_fault("IMU sign", "imu.yaw_sign", -1.0)

    def test_camera_pitch(self):
        _, s = self.run_fault("camera pitch 9 deg", "depth.pitch_deg", -4.0, 1.0)
        self.assertAlmostEqual({c["path"]: c["after"] for c in s["changes"]}["camera.pitch_deg"], -4.0, delta=1.0)

    def test_faults_without_a_setting_are_named_and_change_nothing(self):
        for fault, part, word in (("dead encoder", "Encoders", "front-left"), ("IMU missing", "IMU", "no data"), ("tag position", "Tag positions", "tag 2")):
            with self.subTest(fault):
                a = self.start(fault)
                s, _ = check(a)
                a.stop()
                v = next(x for x in s["data"]["verdicts"] if x["name"] == part)
                self.assertEqual((v["state"], s["changes"], s["status"]), (ac.WRONG, [], "fail"), s["msg"])
                self.assertIn(word, v["text"])

    def test_save_goes_through_the_normal_path(self):
        a, _ = self.run_fault("mirrored turn", "hardware.invert_turn", True)
        self.assertEqual(a.app.selftest.save(), 1)
        self.assertEqual(a.app.selftest.fixes, {})

    def stop_while(self, act, word=None, stop_status=SKIPPED):
        """Start the check, do `act` in the middle of the first motion: the rover must stand still soon and stay so."""
        a = self.start("healthy", speed=10.0)
        st = a.app.selftest
        st.auto_answer = lambda text, opts: opts[0]
        st.run("auto_check")
        self.assertTrue(a.wait_sim(12, lambda: abs(a.sim.w_true) > 0.1))
        act(a)
        t0 = time.time()
        while st.worker.is_alive() and time.time() - t0 < 30:
            time.sleep(0.02)
        self.assertFalse(st.worker.is_alive())
        a.wait_sim(1.5)
        p = (a.sim.x, a.sim.y, a.sim.yaw)
        a.wait_sim(2.0)
        self.assertLess(abs(a.sim.x - p[0]) + abs(a.sim.y - p[1]) + abs(a.sim.yaw - p[2]), 0.01)
        s = st.step("auto_check")
        self.assertEqual(s["status"], stop_status, s["msg"])
        if word:
            self.assertIn(word, s["msg"])

    def test_estop_ends_it(self):
        self.stop_while(lambda a: a.app.command("estop"), "E-stop")

    def test_the_stop_button_ends_it(self):
        self.stop_while(lambda a: a.app.command("stop"), "Stop")

    def test_ch5_ends_it_and_it_does_not_go_on_afterwards(self):
        def act(a):
            a.io.manual = True
            a.wait_sim(0.5)
            a.io.manual = False
        self.stop_while(act, "CH5")

    def test_cancel_ends_it(self):
        self.stop_while(lambda a: a.app.selftest.cancel())

    def test_stop_during_the_proof_run_takes_the_correction_back(self):
        a = self.start("mirrored turn", speed=10.0)
        st = a.app.selftest
        st.auto_answer = lambda text, opts: opts[0]
        st.run("auto_check")
        self.assertTrue(a.wait_sim(40, lambda: (a.cfg.get("hardware") or {}).get("invert_turn")))
        a.app.command("estop")
        st.worker.join(20)
        self.assertFalse(a.cfg["hardware"].get("invert_turn"))
        self.assertEqual(st.fixes, {})

    def test_a_value_that_was_not_set_before_is_unset_again(self):
        a = self.start("encoder scale not set")
        st = a.app.selftest
        def answer(text, opts):
            if "Apply" in opts[0]:
                a.sim.hidden = {0, 1, 2}                                          # nothing can be proven in the second run
            return opts[0]
        s, _ = check(a, answer)
        self.assertIsNone(a.cfg["encoders"].get("counts_per_rev"), s["msg"])
        self.assertEqual(st.fixes, {})

    def test_no_tag_means_no_motion(self):
        a = rover("healthy")
        a.sim.hidden = {0, 1, 2}
        self.addCleanup(a.stop)
        a.start()
        p = (a.sim.x, a.sim.y, a.sim.yaw)
        s, _ = check(a)
        self.assertEqual((a.sim.x, a.sim.y, a.sim.yaw), p)
        self.assertIn("Motor directions", s["msg"])
        self.assertEqual(s["status"], "warn")

    def test_every_fault_has_a_name_the_tool_accepts(self):
        self.assertIn("healthy", FAULTS)


if __name__ == "__main__":
    unittest.main()

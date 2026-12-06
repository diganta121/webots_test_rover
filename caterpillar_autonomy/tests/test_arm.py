"""4-DOF arm (autonomy/arm/, ARM.md): kinematics, protocol, current monitor, excavation, simulator, adapter, dashboard logic.
python -m unittest tests.test_arm -v"""
import copy
import math
import os
import sys
import time
import unittest

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
import tests  # noqa: F401,E402
from tests import IsolatedTest
from autonomy.arm import protocol, tool
from autonomy.arm.current import CurrentMonitor
from autonomy.arm.excavate import Excavator
from autonomy.arm.kinematics import ArmChain
from autonomy.arm.protocol import CurSample
from autonomy.arm.sim import SimArm
from autonomy.config import load_config
from autonomy.types import ArmFeedback, DriveCommand

ROCK = [dict(x=0.9, y=0.0, z=-0.10, r=0.055)]       # top at z = -0.045: the default 0.06 m dig hits it, 0.6 x that does not


def cfg_arm(mode="competition", rocks=None, **over):
    cfg = load_config(profile="hardware", stage=1)
    cfg["autonomy"] = {"mode": mode}
    cfg["arm"]["sim"]["rocks"] = copy.deepcopy(rocks or [])
    for k, v in over.items():
        cfg["arm"][k].update(v)
    return cfg


def run_dig(cfg, task="dig", jam=None, maxt=150.0):
    sim, ex = SimArm(cfg), Excavator(cfg)
    sim.jam_joint = jam
    ex.start(task, 0.0)
    t, peak = 0.0, 0.0
    while t < maxt:
        t += 0.02
        sim.advance(t)
        out = ex.step(t, sim.feedback())
        sim.command(out.servo_deg, out.speed_dps)
        peak = max(peak, sim.arm_mA)
        if out.done:
            break
    return out, ex, sim, t, peak


class KinematicsTests(unittest.TestCase):
    def setUp(self):
        self.cfg = load_config(profile="hardware", stage=1)
        self.ch = ArmChain.from_cfg(self.cfg)

    def test_home_is_inside_the_limits(self):
        self.assertEqual(self.ch.check_limits(self.ch.home_servo()), [])

    def test_fk_of_a_straight_arm_is_the_sum_of_links(self):
        servo = [j.zero_deg for j in self.ch.joints]                       # every joint angle 0
        tip = self.ch.tip(servo)
        m = self.cfg["arm"]["mount"]
        links = [self.cfg["arm"]["joints"][n]["link"] for n in self.cfg["arm"]["joint_order"]]
        self.assertAlmostEqual(tip[0], m["x_m"] + sum(l[0] for l in links), 6)
        self.assertAlmostEqual(tip[2], m["z_m"] + sum(l[2] for l in links), 6)

    def test_ik_fk_round_trip_under_1mm_with_free_and_fixed_pitch(self):
        rng = np.random.default_rng(1)
        n_ok = worst = 0
        for _ in range(300):
            q = [rng.uniform(j.limit_lo_deg + 5, j.limit_hi_deg - 5) for j in self.ch.joints]
            tgt = self.ch.tip(q)
            for pitch in (None, self.ch.tool_pitch_deg(q)):
                r = self.ch.ik(tgt, pitch, q)
                if not r.ok:
                    continue
                n_ok += 1
                err = float(np.linalg.norm(self.ch.tip(r.servo_deg) - tgt))
                worst = max(worst, err)
                self.assertEqual(self.ch.check_limits(r.servo_deg), [])
                if pitch is not None:
                    self.assertAlmostEqual(self.ch.tool_pitch_deg(r.servo_deg), pitch, 3)
        self.assertGreater(n_ok, 400)                                      # almost every pose that exists is found again
        self.assertLess(worst, 1e-3)

    def test_numeric_fallback_solves_a_chain_the_analytic_solver_cannot(self):
        cfg = copy.deepcopy(self.cfg)
        cfg["arm"]["joints"]["shoulder"]["link"] = [0.40, 0.02, 0.0]       # a sideways offset: not the standard layout
        ch = ArmChain.from_cfg(cfg)
        self.assertFalse(ch._is_standard())
        q = [95.0, 80.0, 120.0, 90.0]
        r = ch.ik(ch.tip(q), None, [90.0, 85.0, 115.0, 95.0])
        self.assertTrue(r.ok, r.reason)
        self.assertEqual(r.method, "dls")
        self.assertLess(float(np.linalg.norm(ch.tip(r.servo_deg) - ch.tip(q))), 1e-3)

    def test_unreachable_target_is_reported_not_raised(self):
        r = self.ch.ik([3.0, 0.0, 0.0], None)
        self.assertFalse(r.ok)
        self.assertIn("out of reach", r.reason)
        r2 = self.ch.ik([0.3, 0.0, -0.4], 55)                              # behind / under the arm base
        self.assertFalse(r2.ok)
        self.assertTrue(r2.reason)

    def test_a_joint_limit_is_named(self):
        cfg = copy.deepcopy(self.cfg)
        cfg["arm"]["joints"]["elbow"]["limit_hi_deg"] = 60.0
        r = ArmChain.from_cfg(cfg).ik([1.0, 0.0, 0.0], 55)
        self.assertFalse(r.ok)
        self.assertIn("limit", r.reason)

    def test_straight_line_is_straight_and_continuous(self):
        start = self.ch.ik([1.0, 0.0, 0.12], 55).servo_deg
        end = [0.8, 0.0, -0.05]
        lr = self.ch.line(start, end, 55, 0.01)
        self.assertTrue(lr.ok, lr.reason)
        p0, p1 = self.ch.tip(start), np.array(end)
        d = p1 - p0
        for q in lr.servo_path:
            off = np.cross(self.ch.tip(q) - p0, d / np.linalg.norm(d))
            self.assertLess(float(np.linalg.norm(off)), 1e-3)
        steps = [max(abs(a - b) for a, b in zip(p, q)) for p, q in zip(lr.servo_path, lr.servo_path[1:])]
        self.assertLess(max(steps), 5.0)                                   # no jumps between neighbouring points
        self.assertLess(float(np.linalg.norm(self.ch.tip(lr.servo_path[-1]) - p1)), 1e-3)

    def test_line_to_an_unreachable_point_fails_with_the_index(self):
        start = self.ch.ik([1.0, 0.0, 0.12], 55).servo_deg
        lr = self.ch.line(start, [2.5, 0.0, 0.12], 55)
        self.assertFalse(lr.ok)
        self.assertGreater(lr.fail_index, 0)

    def test_servo_pulse_map(self):
        j = self.ch.joints[0]
        self.assertAlmostEqual(j.deg_to_us(0), j.us_min)
        self.assertAlmostEqual(j.deg_to_us(180), j.us_max)
        self.assertAlmostEqual(j.deg_to_us(90), (j.us_min + j.us_max) / 2)


class ProtocolAndCurrentTests(unittest.TestCase):
    def test_cur_line_parsing_and_garbage(self):
        m = protocol.parse_line("CUR,1200,310,295,1830,5980")
        self.assertEqual((m.ts_ms, m.left_mA, m.right_mA, m.total_mA, m.mV), (1200, 310, 295, 1830, 5980))
        for bad in ("CUR,1,2,3", "CUR,a,b,c,d,e", "", "CUR", "ARM,1,IDLE,1,2", "XYZ,1,2"):
            self.assertIsNone(protocol.parse_line(bad))
        a = protocol.parse_line("ARM,7,MOVING,900,400,1700,1600,900")
        self.assertEqual((a.jseq, a.state, a.servo_deg[1]), (7, "MOVING", 40.0))
        self.assertEqual(protocol.parse_line("NACKJ,3,LIMITS_NOT_CONFIRMED").code, "LIMITS_NOT_CONFIRMED")

    def test_encode_joints(self):
        self.assertEqual(protocol.encode_joints(5, [90, 40.25, 170, 160, 90]), "JOINTS,5,900,402,1700,1600,900")
        with self.assertRaises(ValueError):
            protocol.encode_joints(1, [1, 2])

    def _mon(self, **over):
        c = load_config(profile="hardware", stage=1)["arm"]["current"]
        c.update(over)
        return CurrentMonitor(c)

    def feed(self, mon, t0, t1, arm, left=300.0, right=300.0, mV=6000.0, hz=50):
        t, ev = t0, []
        while t < t1:
            mon.feed(CurSample(int(t * 1000), left, right, arm + left + right, mV, t), t)
            ev += mon.update(t)
            t += 1.0 / hz
        return ev

    def test_arm_current_is_total_minus_drivers_and_calibration_applies(self):
        m = self._mon()
        self.feed(m, 0, 1, 800)
        self.assertAlmostEqual(m.arm_mA, 800, delta=1)
        c = load_config(profile="hardware", stage=1)["arm"]["current"]
        c["sensors"]["total"] = dict(offset_mA=100.0, scale=2.0)
        m2 = CurrentMonitor(c)
        m2.feed(CurSample(0, 0, 0, 600, 6000, 0.0), 0.0)
        self.assertAlmostEqual(m2.total, 1000.0)

    def test_level_overload_needs_the_duration(self):
        m = self._mon(overload_mA=3000.0, overload_s=0.25, rise_mA_s=1e9)
        self.assertEqual(self.feed(m, 0, 1, 1000), [])
        ev = self.feed(m, 1, 1.15, 3500)
        self.assertEqual(ev, [])                                           # 0.15 s: a blip
        ev = self.feed(m, 1.15, 1.6, 3500)
        self.assertEqual([e.kind for e in ev], ["level"])

    def test_rise_hit_is_caught_before_the_level(self):
        m = self._mon(overload_s=5.0)
        self.feed(m, 0, 1, 600)
        ev = []
        for i in range(10):
            t = 1.0 + i * 0.02
            m.feed(CurSample(0, 300, 300, 600 + 3000 * (i + 1) / 10 + 600, 6000, t), t)
            ev += m.update(t)
        self.assertIn("rise", [e.kind for e in ev])

    def test_brownout_and_stale_and_latch(self):
        m = self._mon()
        ev = self.feed(m, 0, 1, 500, mV=4000.0)
        self.assertEqual([e.kind for e in ev], ["brownout"])               # one event per hit (latched)
        m.reset()
        self.assertEqual(m.update(5.0, moving=True)[0].kind, "stale")

    def test_drive_current_is_only_a_hint(self):
        m = self._mon(drive_stall_mA=1000.0)
        ev = self.feed(m, 0, 1, 500, left=1500.0)
        self.assertEqual(ev, [])
        self.assertIn("left", m.drive_hint)


class ExcavationTests(unittest.TestCase):
    def test_nominal_scoop_completes_below_the_warning_current(self):
        cfg = cfg_arm()
        out, ex, sim, t, peak = run_dig(cfg)
        self.assertTrue(out.done and out.ok, ex.result)
        self.assertEqual(ex.n_overloads, 0)
        self.assertLess(peak, cfg["arm"]["current"]["warn_mA"])
        self.assertLess(float(np.linalg.norm(sim.chain.tip(sim._chain_servo()) - sim.chain.tip(sim.chain.home_servo()))), 0.01)   # back in the stow pose

    def test_rock_spike_competition_backs_off_and_finishes_shallower(self):
        cfg = cfg_arm(rocks=ROCK)
        out, ex, sim, t, peak = run_dig(cfg)
        self.assertTrue(out.done and out.ok, ex.result)
        self.assertGreaterEqual(ex.n_overloads, 1)
        self.assertGreaterEqual(ex.retries, 1)
        self.assertLess(ex.depth_scale, 1.0)
        self.assertGreater(peak, cfg["arm"]["current"]["overload_mA"])     # the spike really happened
        self.assertTrue(any(e["kind"] == "rise" or e["kind"] == "level" for e in ex.events))

    def test_rock_spike_debug_mode_stops_and_reports(self):
        out, ex, sim, t, peak = run_dig(cfg_arm("debug", rocks=ROCK))
        self.assertTrue(out.done)
        self.assertFalse(out.ok)
        self.assertEqual(ex.state, "FAULT")
        self.assertIn("stopped", out.fault)
        self.assertEqual(ex.retries, 0)

    def test_retries_are_bounded_then_the_scoop_is_skipped_and_the_arm_stowed(self):
        rocks = [dict(x=0.9, y=0.0, z=0.0, r=0.20)]                        # a boulder no depth avoids
        out, ex, sim, t, peak = run_dig(cfg_arm(rocks=rocks))
        self.assertTrue(out.done)
        self.assertFalse(out.ok)
        self.assertEqual(ex.state, "DONE")                                 # competition: not a fault
        self.assertEqual(ex.retries, ex.a["overload"]["max_retries"] + 1)
        self.assertIn("skipped", ex.result["why"])
        self.assertLess(t, 150.0)

    def test_stalled_joint_is_handled_like_an_overload(self):
        out, ex, sim, t, peak = run_dig(cfg_arm(), jam="elbow")
        self.assertTrue(out.done)
        self.assertFalse(out.ok)
        self.assertTrue(any(e["kind"] == "stall" for e in ex.events))
        out2, ex2, *_ = run_dig(cfg_arm("debug"), jam="elbow")
        self.assertTrue(out2.done and not out2.ok)
        self.assertEqual(ex2.retries, 0)

    def test_unreachable_dig_point_is_pulled_in_in_competition_and_reported_in_debug(self):
        far = dict(dig={"reach_x_m": 1.40})
        out, ex, *_ = run_dig(cfg_arm(**far))
        self.assertTrue(out.ok, ex.result)
        self.assertGreater(ex.reach_dx, 0.0)
        out2, ex2, *_ = run_dig(cfg_arm("debug", **far))
        self.assertFalse(out2.ok)
        self.assertEqual(ex2.state, "FAULT")

    def test_lost_current_sensor_competition_goes_on_slowly(self):
        cfg = cfg_arm()
        sim, ex = SimArm(cfg), Excavator(cfg)
        ex.start("dig", 0.0)
        t = 0.0
        while t < 200:
            t += 0.02
            sim.advance(t)
            fb = sim.feedback()
            if t > 2.0:
                fb.cur = []                                                # the CUR stream stops
            out = ex.step(t, fb)
            sim.command(out.servo_deg, out.speed_dps)
            if out.done:
                break
        self.assertTrue(out.done and out.ok, ex.result)
        self.assertTrue(ex.blind)
        self.assertLess(ex.speed_scale, 1.0)

    def test_dump_and_stow(self):
        for task in ("dump", "stow"):
            out, ex, *_ = run_dig(cfg_arm(), task)
            self.assertTrue(out.done and out.ok, (task, ex.result))

    def test_commands_stay_inside_the_limits(self):
        cfg = cfg_arm(rocks=ROCK)
        sim, ex = SimArm(cfg), Excavator(cfg)
        ex.start("dig", 0.0)
        t = 0.0
        while t < 100:
            t += 0.02
            sim.advance(t)
            out = ex.step(t, sim.feedback())
            sim.command(out.servo_deg, out.speed_dps)
            self.assertEqual(ex.chain.check_limits([out.servo_deg[j.channel] for j in ex.chain.joints]), [])
            if out.done:
                break


class MissionAndSimTests(IsolatedTest):
    def test_arm_off_changes_nothing(self):
        from autonomy.core import AutonomyCore
        cfg = load_config(profile="webots", stage=6)
        self.assertFalse(cfg["arm"]["enabled"])
        self.assertIsNone(AutonomyCore(cfg).mission.arm)

    def test_full_cycle_with_a_rock_in_the_sand_completes(self):
        from tests.harness import run_mission
        from tests.test_sim_missions import front_of
        cfg = load_config(profile="webots", stage=6)
        r = run_mission(6, seed=0, secs=600, start=front_of(cfg, 2, 3.0),
                        overrides={"mission": {"cycles_total": 1}, "arm": {"enabled": True, "sim": {"rocks": ROCK}},
                                   "autonomy": {"mode": "competition"}})        # the rock overload retries (tests/harness defaults to debug)
        self.assertEqual(r["state"], "DONE", r["reason"])
        ex = r["core"].mission.arm
        self.assertTrue(any(e["kind"] in ("rise", "level") for e in ex.events))
        self.assertEqual(r["mech"], [])                                    # the legacy actions are not used


class AdapterTests(unittest.TestCase):
    def test_hardware_adapter_streams_joints_and_reads_current(self):
        from adapters.hardware import HardwareIO, MechanismEsp32
        from tests.fakes import FakeMechV2Link
        cfg = load_config(profile="hardware", stage=1)
        cfg["arm"]["enabled"] = True
        link = FakeMechV2Link(cfg).start()
        m = MechanismEsp32(link)
        io = HardwareIO(cfg)
        io.mech = m
        try:
            target = list(ArmChain.from_cfg(cfg).home_servo()) + [90.0]
            target[1] += 20.0
            t_end = time.time() + 3.0
            fbs = []
            while time.time() < t_end:
                io.apply(DriveCommand(arm_servo=target, arm_speed_dps=100.0))
                fb = m.arm_feedback()
                if fb is not None:
                    fbs.append(fb)
                time.sleep(0.05)
            self.assertTrue(any(l.startswith("JOINTS,") for l in link.cmds))
            self.assertTrue(any(l.startswith("SPEED,") for l in link.cmds))
            self.assertLess(len([l for l in link.cmds if l.startswith("JOINTS,")]), 40)       # only on change + heartbeat
            self.assertGreater(sum(len(f.cur) for f in fbs), 40)
            self.assertAlmostEqual(fbs[-1].servo_deg[1], target[1], delta=1.0)
            self.assertTrue(fbs[-1].limits_ok)
            seq_before = m.jseq
            m.send_joints(target, 100.0, now=time.monotonic() + 10)
            self.assertEqual(m.jseq, seq_before + 1)
        finally:
            link.close()

    def test_unconfirmed_limits_show_up_as_a_nack_and_the_mission_does_not_hang(self):
        from adapters.hardware import MechanismEsp32
        from tests.fakes import FakeMechV2Link
        cfg = load_config(profile="hardware", stage=1)
        link = FakeMechV2Link(cfg, limits_confirmed=False).start()
        m = MechanismEsp32(link)
        try:
            m.send_joints([90, 40, 170, 160, 90], 40.0)
            time.sleep(0.4)
            fb = m.arm_feedback()
            self.assertEqual(fb.nack, "LIMITS_NOT_CONFIRMED")
            self.assertFalse(fb.limits_ok)
        finally:
            link.close()

    def test_mission_gives_up_a_task_the_board_refuses_in_competition(self):
        from autonomy.core import AutonomyCore
        cfg = load_config(profile="webots", stage=6, overrides=dict(arm=dict(enabled=True)))
        mis = AutonomyCore(cfg).mission
        from autonomy.mission import ARM_DOWN
        mis.running = True
        mis.state = ARM_DOWN
        from autonomy.types import MechStatus
        out = DriveCommand()
        ms = MechStatus("idle", arm=ArmFeedback(servo_deg=[90, 40, 170, 160, 90], nack="LIMITS_NOT_CONFIRMED", limits_ok=False))
        self.assertTrue(mis._arm_run("dig", ms, 1.0, out))                 # competition: logged, mission goes on
        cfg["autonomy"] = {"mode": "debug"}
        mis.arm = Excavator(cfg)
        self.assertFalse(mis._arm_run("dig", ms, 2.0, out))
        self.assertEqual(mis.state, "FAULT")


class DashboardLogicTests(IsolatedTest):
    def test_describe_fk_ik_and_jog_rules(self):
        cfg = load_config(profile="webots", stage=6)
        d = tool.describe(cfg)
        self.assertTrue(d["ok"])
        self.assertEqual(d["order"], ["yaw", "shoulder", "elbow", "wrist"])
        f = tool.fk(cfg, d["home"])
        self.assertEqual(f["violations"], [])
        r = tool.ik(cfg, f["tip"], f["pitch_deg"], d["home"])
        self.assertTrue(r["ok"])
        self.assertFalse(tool.ik(cfg, [5, 0, 0])["ok"])
        self.assertFalse(tool.jog_allowed(cfg, False, False, True, True)[0])               # arm.enabled false
        cfg["arm"]["enabled"] = True
        self.assertTrue(tool.jog_allowed(cfg, False, False, False, False)[0])               # simulator
        self.assertFalse(tool.jog_allowed(cfg, False, True, True, False)[0])                # hardware, limits not confirmed
        self.assertFalse(tool.jog_allowed(cfg, False, True, False, True)[0])                # hardware, not connected
        self.assertFalse(tool.jog_allowed(cfg, True, False, True, True)[0])                 # a mission runs
        self.assertTrue(tool.jog_allowed(cfg, False, True, True, True)[0])

    def test_app_endpoints_edit_through_the_param_path_and_jog_the_sim(self):
        from tests.apprun import SimApp
        sa = SimApp(stage=6, overrides=dict(arm=dict(enabled=True)))
        app = sa.app
        st = app.arm_state()
        self.assertTrue(st["ok"])
        app.set_param("arm.joints.shoulder.link", [0.42, 0.0, 0.0], persist=False)
        self.assertAlmostEqual(app.arm_state()["joints"]["shoulder"]["link"][0], 0.42)
        q = list(app.arm_state()["home"])
        q[1] += 10
        r = app.arm_action(dict(action="jog", servo=q))
        self.assertTrue(r["ok"], r)
        bad = list(q)
        bad[1] = 500
        self.assertFalse(app.arm_action(dict(action="jog", servo=bad))["ok"])


if __name__ == "__main__":
    unittest.main()

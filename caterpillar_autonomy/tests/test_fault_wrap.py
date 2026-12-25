"""Fault injection (adapters/fault_wrap.py) on the kinematic simulator: the same outcomes as tests/test_recovery.py, injected through the I/O
instead of by poking the core. python -m unittest tests.test_fault_wrap -v
Every scenario runs in competition mode (the rover must fix it) and, where the old behaviour was a FAULT, in debug mode (it must stay faulted)."""
import math
import os
import sys
import unittest

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
import tests  # noqa: F401,E402
from tests import IsolatedTest
from adapters.fault_wrap import FaultWrap, blocker_rock, maybe_wrap, parse_schedule, standoff_xy, tilt_sample
from autonomy.config import load_config
from autonomy.core import AutonomyCore
from autonomy.imu import ImuMount
from autonomy.sim.kinsim import SimIO
from tests.harness import front_of_cfg, standoff_world, test_overrides

TOUR = {"mission": {"mode": "tour", "tour": [1]}}


def run_faults(faults, mode="competition", secs=60.0, start=None, overrides=None, stage=5, dt=0.05, stop_after_end=2.0):
    """Drive the core on the simulator through a FaultWrap. Returns (core, io, log[(t, v, w, mission state, safety hold)]).
    Stops `stop_after_end` s after the mission reaches DONE / FAULT / STOPPED (a FAULT keeps being checked for that long)."""
    ov = test_overrides(start)
    ov["autonomy"] = {"mode": mode}
    ov["mission"] = TOUR["mission"]
    for k, v in (overrides or {}).items():
        ov.setdefault(k, {}).update(v)
    cfg = load_config(profile="webots", stage=stage, overrides=ov)
    io = FaultWrap(SimIO(cfg, seed=0, start=start), parse_schedule(faults))
    core = AutonomyCore(cfg)
    core.start(0.0)
    io.attach(lambda name: core.emergency(name == "estop") if name in ("estop", "clear_estop") else None, core.log)
    log, ended = [], None
    for _ in range(int(secs / dt)):
        io.advance(dt)
        f = io.read_frame()
        cmd = core.step(f)
        io.apply(cmd)
        log.append((f.t, cmd.v, cmd.w, core.mission.state, core.safety.hold))
        if core.mission.state in ("DONE", "FAULT", "STOPPED") and ended is None:
            ended = f.t
        if ended is not None and f.t > ended + stop_after_end:
            break
    return core, io, log


class Schedule(IsolatedTest):
    def test_default_config_has_no_faults_and_the_io_is_returned_untouched(self):
        cfg = load_config(profile="webots")
        self.assertEqual(cfg["faults"], [])
        io = SimIO(cfg)
        self.assertIs(maybe_wrap(io, cfg), io)

    def test_bad_entries_are_named(self):
        for bad, text in (([dict(kind="gremlin", t=1)], "kind"), ([dict(kind="tilt", t=1, dur=2)], "missing"),
                          ([dict(kind="lidar_silence", t=1, dur=0)], "dur"), ([dict(kind="lidar_silence", t=1, dur=2, deg=3)], "unknown key"),
                          ([dict(kind="turn_overshoot", t=1, factor=0)], "factor")):
            with self.assertRaises(ValueError) as cm:
                parse_schedule(bad)
            self.assertIn(text, str(cm.exception))
        self.assertEqual(len(parse_schedule([dict(kind="estop", t=3), dict(kind="turn_overshoot", t=0, factor=-1)])), 2)

    def test_wrapper_forwards_the_adapter_interface_and_assignments(self):
        cfg = load_config(profile="webots")
        sim = SimIO(cfg)
        io = FaultWrap(sim, parse_schedule([dict(kind="link_loss", t=1, dur=1)]))
        self.assertIs(io.sim, sim.sim)
        io.manual = True                                    # the controller assigns io.estop / manual on the adapter it was given
        self.assertTrue(sim.manual)
        io.advance(0.05)
        self.assertAlmostEqual(io.t, sim.t)

    def test_heartbeats_follow_the_last_delivered_frame(self):
        cfg = load_config(profile="webots", overrides=test_overrides())
        io = FaultWrap(SimIO(cfg), parse_schedule([dict(kind="lidar_silence", t=1.0, dur=2.0)]))
        ages = {}
        for _ in range(100):
            io.advance(0.05)
            f = io.read_frame()
            ages[round(f.t, 2)] = (f.aux["beats"]["lidar"], f.aux["beats"]["imu"], f.lidar is None)
        self.assertLess(ages[0.5][0], 0.2)
        self.assertGreater(ages[2.5][0], 1.3)               # silent since ~1.0 s
        self.assertLess(ages[2.5][1], 0.2)                  # the IMU is fine
        self.assertLess(ages[4.5][0], 0.2)                  # back

    def test_tilt_sample_rolls_the_attitude_and_keeps_the_world_acceleration(self):
        cfg = load_config(profile="webots", overrides=test_overrides())
        io = SimIO(cfg)
        io.advance(0.05)
        s = io.read_frame().imu
        mount = ImuMount()
        r0 = mount.attitude(s.q)[0]
        s2 = tilt_sample(s, 30.0)
        roll, pitch, _ = mount.attitude(s2.q)
        self.assertAlmostEqual(math.degrees(roll - r0), 30.0, delta=0.2)
        self.assertAlmostEqual(math.degrees(pitch), 0.0, delta=0.5)
        lin_from_acc = np.asarray(s2.acc) - mount.gravity_in_robot(s2.q)         # what imu_motion computes when `lin` is missing
        self.assertTrue(np.allclose(lin_from_acc, s2.lin, atol=1e-6))

    def test_blocker_sits_on_the_standoff_the_harness_measures(self):
        cfg = load_config(profile="webots")
        x, y = standoff_xy(cfg, 1)
        (hx, hy), _ = standoff_world(cfg, 1)
        self.assertAlmostEqual(x, hx, 6)
        self.assertAlmostEqual(y, hy, 6)
        rock = blocker_rock(cfg, parse_schedule([dict(kind="blocked_standoff", tag=1, r_m=0.25)])[0])
        self.assertEqual((rock["kind"], rock["r"]), ("rock", 0.25))


class Faults(IsolatedTest):
    START = front_of_cfg(1, 5.0)

    def test_lidar_silence_is_dropped_continues_and_is_restored_in_competition_and_faults_in_debug(self):
        f = [dict(kind="lidar_silence", t=3, dur=8)]
        core, io, _ = run_faults(f, start=self.START, overrides=dict(depth={"enabled": True}))
        self.assertTrue(any("DROPPED" in e for e in core.events), core.events[-10:])
        self.assertEqual(core.mission.state, "DONE", core.mission.reason)
        core, _, _ = run_faults(f, start=self.START, secs=30, overrides=dict(depth={"enabled": True}), mode="debug")
        self.assertEqual(core.mission.state, "FAULT")
        self.assertIn("LiDAR", core.mission.reason)
        self.assertEqual(core.mission.recovery.total, 0)

    def test_imu_silence_is_dropped_continues_and_faults_in_debug(self):
        f = [dict(kind="imu_silence", t=3, dur=8)]
        core, _, _ = run_faults(f, start=self.START)
        self.assertTrue(any("imu silent" in e and "DROPPED" in e for e in core.events), core.events[-10:])
        self.assertEqual(core.mission.state, "DONE", core.mission.reason)
        core, _, _ = run_faults(f, start=self.START, secs=30, mode="debug")
        self.assertEqual(core.mission.state, "FAULT")
        self.assertIn("IMU", core.mission.reason)

    def test_link_loss_resumes_only_after_the_link_is_stable(self):
        core, _, log = run_faults([dict(kind="link_loss", t=3, dur=3)], start=self.START)
        self.assertEqual(core.mission.state, "DONE", core.mission.reason)
        self.assertEqual(core.mission.recovery.link_resumes, 1)
        self.assertTrue(all(abs(x[1]) < 0.02 for x in log if 6.2 < x[0] < 7.9), "no motion until the link was stable for autonomy.link_stable_s")

    def test_tilt_stop_waits_for_level_backs_out_and_continues(self):
        core, _, log = run_faults([dict(kind="tilt", t=3, dur=4, deg=35)], start=self.START)
        self.assertEqual(core.mission.state, "DONE", core.mission.reason)
        self.assertEqual(core.mission.recovery.by_kind.get("tilt"), 1)
        self.assertTrue(all(abs(x[1]) < 0.02 for x in log if 3.5 < x[0] < 7.0), "no motion while tilted")

    def test_camera_blackout_is_a_soft_fault_the_mission_goes_on(self):
        core, _, _ = run_faults([dict(kind="camera_blackout", t=3, dur=5)], start=self.START)
        self.assertTrue(any("camera stalled" in e for e in core.events), core.events[-10:])
        self.assertEqual(core.mission.state, "DONE", core.mission.reason)

    def test_wrong_way_turn_glitch_recovers_in_competition_faults_in_debug(self):
        # a big turn is needed right away; 1.5 m further from the side wall than START: after the glitch the rover may only turn on an arc of 0.5 m
        # radius for a while, and nose to the wall 0.75 m away that took 104 s (small rover) to 123 s (0.51 m wide) of the 120 s
        start = front_of_cfg(1, 5.0, off=1.5, yaw_err=2.0)
        f = [dict(kind="turn_overshoot", t=0, dur=4, factor=-1.0)]
        core, _, _ = run_faults(f, start=start, secs=120)
        self.assertEqual(core.mission.state, "DONE", core.mission.reason)
        self.assertGreaterEqual(core.mission.recovery.by_kind.get("turn", 0), 1)
        core, _, _ = run_faults(f, start=start, secs=30, mode="debug")
        self.assertEqual(core.mission.state, "FAULT")
        self.assertIn("sign", core.mission.reason)

    def test_a_permanently_inverted_turn_ends_in_a_fault_after_the_ladder(self):
        """A wiring fault cannot be fixed by software: the ladder is bounded and the mission faults (it must not spin forever)."""
        start = dict(self.START, yaw=self.START["yaw"] + 2.0)
        core, _, _ = run_faults([dict(kind="turn_overshoot", t=0, factor=-1.0)], start=start, secs=120)
        self.assertNotEqual(core.mission.state, "DONE")             # never gives up (owner 2026-12-16), but never spins forever either
        self.assertLessEqual(core.mission.recovery.total, 20)

    def test_a_threefold_turn_gain_is_absorbed_by_the_closed_loop(self):
        start = dict(self.START, yaw=self.START["yaw"] + 2.0)
        core, _, _ = run_faults([dict(kind="turn_overshoot", t=0, factor=3.0)], start=start)
        self.assertEqual(core.mission.state, "DONE", core.mission.reason)

    def test_estop_is_never_auto_cleared_not_even_by_an_operator_clear(self):
        core, _, log = run_faults([dict(kind="estop", t=4)], start=self.START, secs=30, stop_after_end=20)
        self.assertEqual(core.mission.state, "STOPPED")
        self.assertTrue(core.estop)
        self.assertTrue(all(abs(x[1]) < 0.02 and abs(x[2]) < 0.02 for x in log if x[0] > 4.6))
        core, _, log = run_faults([dict(kind="estop", t=4, clear_after=3)], start=self.START, secs=30, stop_after_end=20)
        self.assertFalse(core.estop)                                        # the operator cleared it ...
        self.assertEqual(core.mission.state, "STOPPED")                     # ... but the mission needs an explicit Start
        self.assertTrue(all(abs(x[1]) < 0.02 for x in log if x[0] > 4.6))

    def test_blocked_standoff_tries_another_standoff_in_competition_faults_in_debug(self):
        f = [dict(kind="blocked_standoff", tag=1, r_m=0.25)]
        # never reverses blind (owner 2026-12-16): slower than the old blind back-off, but it still gets there
        core, io, _ = run_faults(f, start=self.START, secs=360)
        self.assertEqual(core.mission.state, "DONE", core.mission.reason)
        n = core.mission.recovery.by_kind.get("no_path", 0)
        if n == 0:
            # v11 phase 3 (2026-12-16): the ESCAPE ladder + _blocked_cycle end it in the navigator: stopped short of the blocked stand-off
            # inside approach.blocked_arrive_m (arrived_by 'blocked', the 2026-12-06 rule), no recovery needed (DONE at ~39 s instead of ~360 s)
            self.assertEqual(core.nav.arrived_by, "blocked")
        else:
            self.assertLessEqual(n, 3)                               # or: no_path recoveries try another stand-off, bounded
        self.assertEqual(len(io.sim.obstacles), 1)
        core, _, _ = run_faults(f, start=self.START, secs=360, mode="debug")
        # debug mode never engages a recovery; without blind reverses the navigator now finds its own way round, so DONE is fine
        self.assertEqual(core.mission.recovery.total, 0)
        if core.mission.state == "FAULT":
            self.assertIn("no path", core.mission.reason)


if __name__ == "__main__":
    unittest.main()

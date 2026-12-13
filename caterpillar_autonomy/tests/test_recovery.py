"""Competition-mode recovery (autonomy/recovery.py) on the kinematic simulator.  python -m unittest tests.test_recovery -v"""
import math
import os
import sys
import unittest

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
import tests  # noqa: F401,E402
from tests import IsolatedTest
from autonomy import navigator as nv
from autonomy.config import load_config
from tests.harness import front_of_cfg, run_mission, test_overrides


def _loop(secs, start, mode="competition", beats=None, link=None, stage=5, overrides=None, hook=None, dt=0.05):
    """Run the core on the simulator for `secs` (keeps going after a FAULT). beats(t) / link(t) fake the adapter."""
    from autonomy.core import AutonomyCore
    from autonomy.sim.kinsim import SimIO
    ov = test_overrides(start)
    ov["autonomy"] = {"mode": mode}
    for k, v in (overrides or {}).items():
        ov.setdefault(k, {}).update(v)
    cfg = load_config(profile="webots", stage=stage, overrides=ov)
    io = SimIO(cfg, seed=0, start=start)
    core = AutonomyCore(cfg)
    core.start(0.0)
    log = []
    for i in range(int(secs / dt)):
        io.advance(dt)
        f = io.read_frame()
        if beats:
            f.aux["beats"] = beats(f.t)
        if link:
            f.link_ok = link(f.t)
        if hook:
            hook(i, f.t, core, io)
        cmd = core.step(f)
        io.apply(cmd)
        log.append((f.t, cmd.v, cmd.w, core.mission.state, core.safety.hold))
    return core, io, log


TOUR = {"mission": {"mode": "tour", "tour": [1]}}


class ArenaAcceptance(IsolatedTest):
    def test_cluttered_full_cycle_finishes_in_competition_and_faults_in_debug(self):
        ov = {"mission": {"cycles_total": 1}}
        r = run_mission(6, seed=4, secs=400, clutter=True, overrides=dict(ov, autonomy={"mode": "competition"}))
        self.assertEqual(r["state"], "DONE", r["reason"])
        self.assertFalse(r["collided"])
        self.assertEqual([m for _, m in r["mech"]], ["ARM_DOWN", "ARM_UP", "DUMP"])
        self.assertGreaterEqual(r["core"].mission.recovery.total, 1)
        d = run_mission(6, seed=4, secs=400, clutter=True, overrides=dict(ov, autonomy={"mode": "debug"}))
        self.assertEqual(d["state"], "FAULT")
        self.assertEqual(d["core"].mission.recovery.total, 0)


class Ladders(IsolatedTest):
    def _force(self, mode, mode_to_force, at=4.0, times=1):
        state = dict(n=0)

        def hook(i, t, core, io):
            if t > at and state["n"] < times and core.mission.state == "GOTO" and core.nav.mode not in nv.END_MODES and core.nav.mode != nv.IDLE:
                state["n"] += 1
                if mode_to_force == "turn":
                    core.nav._turn_fault("cap", None, 1.0, 3.0)
                else:
                    core.nav._go(mode_to_force, "forced by the test")
        return _loop(120, front_of_cfg(1, 3.0), mode=mode, overrides=TOUR, hook=hook, stage=4)

    def test_forced_turn_overshoot_recovers_in_competition_faults_in_debug(self):
        core, _, _ = self._force("competition", "turn")
        self.assertEqual(core.mission.state, "DONE", core.mission.reason)
        self.assertEqual(core.mission.recovery.by_kind.get("turn"), 1)
        self.assertTrue(any("recovery" in e and "turn #1" in e for e in core.events))
        core, _, _ = self._force("debug", "turn")
        self.assertEqual(core.mission.state, "FAULT")
        self.assertIn("turn went too far", core.mission.reason)

    def test_blocked_standoff_tries_another_standoff_then_arrives(self):
        core, _, _ = self._force("competition", nv.NO_PATH)
        self.assertEqual(core.mission.state, "DONE", core.mission.reason)
        self.assertEqual(core.mission.recovery.by_kind.get("no_path"), 1)

    def test_ladder_ends_in_skip_then_fault_budget(self):
        core, _, _ = self._force("competition", "turn", times=10)
        rec = core.mission.recovery
        self.assertLessEqual(rec.total, 20)
        self.assertGreaterEqual(rec.by_kind.get("turn", 0), 3)             # 1 small steps, 2 arcs, 3 skip
        self.assertTrue(any("skipping" in h for h in rec.history), rec.history)

    def test_budget_over_faults_like_debug(self):
        core, _, _ = _loop(60, front_of_cfg(1, 3.0), overrides=dict(TOUR, autonomy={"max_recoveries": 0}), stage=4,
                           hook=lambda i, t, core, io: core.nav._go(nv.NO_PATH, "forced") if t > 3 and core.nav.mode not in nv.END_MODES and core.mission.state == "GOTO" else None)
        self.assertEqual(core.mission.state, "FAULT")


class LookAround(IsolatedTest):
    """Repeated AVOID back-offs at one spot -> spin to find a marker (kind "stuck"), bounded by autonomy.look_around_max."""

    def _toggle_avoid(self, mode, times, extra=None):
        """Every 0.4 s of sim time put the navigator into AVOID and back into MAP, `times` times (the rover barely moves meanwhile)."""
        st = dict(n=0, next=4.0)

        def hook(i, t, core, io):
            if st["n"] < times and t >= st["next"] and core.mission.state == "GOTO" and core.nav.mode not in nv.END_MODES and core.nav.mode != nv.IDLE:
                st["n"] += 1
                st["next"] = t + 0.4
                core.nav._go(nv.AVOID, "forced by the test")
            elif core.nav.mode == nv.AVOID and core.mission.state == "GOTO" and t >= st["next"] - 0.3:
                core.nav._go(nv.MAP, "forced by the test")
        ov = dict(TOUR, autonomy=dict({"mode": mode}, **(extra or {})))
        return _loop(120, front_of_cfg(1, 3.0), mode=mode, overrides=ov, hook=hook, stage=4)

    def test_repeated_avoid_at_one_spot_triggers_a_look_around_and_the_tour_goes_on(self):
        core, _, _ = self._toggle_avoid("competition", 3)
        rec = core.mission.recovery
        self.assertEqual(rec.by_kind.get("stuck"), 1, rec.history)
        self.assertTrue(any("look around" in e for e in core.events))
        self.assertEqual(core.mission.state, "DONE", core.mission.reason)

    def test_look_around_is_bounded(self):
        core, _, _ = self._toggle_avoid("competition", 12, extra={"look_around_max": 1})
        self.assertLessEqual(core.mission.recovery.by_kind.get("stuck", 0), 1)

    def test_debug_mode_does_not_recover(self):
        core, _, _ = self._toggle_avoid("debug", 3)
        self.assertEqual(core.mission.recovery.total, 0)


class Sensors(IsolatedTest):
    def test_lidar_silence_is_dropped_continues_and_is_restored(self):
        silent = lambda t: {"imu": 0.05, "lidar": 9.0 if 3 < t < 25 else 0.05, "motor": 0.01}
        core, _, log = _loop(60, front_of_cfg(1, 5.0), beats=silent, overrides=dict(TOUR, depth={"enabled": True}))
        rec = core.mission.recovery
        self.assertTrue(any("DROPPED" in e for e in core.events), core.events[-8:])
        self.assertTrue(any("restored" in e for e in core.events), core.events[-8:])
        self.assertTrue(core.f["lidar"])
        self.assertNotEqual(core.mission.state, "FAULT", core.mission.reason)
        self.assertEqual(core.mission.state, "DONE")

    def test_lidar_silence_in_debug_still_faults(self):
        core, _, _ = _loop(20, front_of_cfg(1, 5.0), mode="debug", beats=lambda t: {"imu": 0.05, "lidar": 9.0 if t > 3 else 0.05, "motor": 0.01},
                           overrides=dict(TOUR, depth={"enabled": True}))
        self.assertEqual(core.mission.state, "FAULT")

    def test_short_watchdog_stall_resumes_by_itself(self):
        core, _, log = _loop(60, front_of_cfg(1, 5.0), beats=lambda t: {"imu": 2.5 if 3 < t < 4.5 else 0.05, "lidar": 0.05, "motor": 0.01}, overrides=TOUR)
        self.assertNotIn("FAULT", {x[3] for x in log})
        self.assertEqual(core.mission.state, "DONE")

    def test_link_loss_resumes_after_it_is_stable(self):
        core, _, log = _loop(60, front_of_cfg(1, 5.0), link=lambda t: not (3 < t < 6), overrides=TOUR)
        self.assertEqual(core.mission.state, "DONE", core.mission.reason)
        self.assertEqual(core.mission.recovery.link_resumes, 1)
        held = [x for x in log if 6.0 < x[0] < 7.9]
        self.assertTrue(all(abs(x[1]) < 0.02 for x in held), "no motion until the link was stable for link_stable_s")

    def test_estop_is_never_auto_cleared(self):
        def hook(i, t, core, io):
            if abs(t - 4.0) < 0.03:
                core.emergency(True)
            if abs(t - 6.0) < 0.03:
                core.emergency(False)
        core, _, log = _loop(40, front_of_cfg(1, 5.0), overrides=TOUR, hook=hook)
        self.assertEqual(core.mission.state, "STOPPED")
        self.assertTrue(all(abs(x[1]) < 0.02 for x in log if x[0] > 4.6))

    def test_manual_hands_back_after_one_second_of_auto(self):
        core, io, log = _loop(60, front_of_cfg(1, 5.0), overrides=TOUR,
                              hook=lambda i, t, core, io: setattr(io, "manual", 3 < t < 5))
        self.assertEqual(core.mission.state, "DONE")
        moving = [x for x in log if 5.0 < x[0] < 5.9 and abs(x[1]) > 0.02]
        self.assertEqual(moving, [])


if __name__ == "__main__":
    unittest.main()

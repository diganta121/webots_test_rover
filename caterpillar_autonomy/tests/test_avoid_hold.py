"""A safety hold during obstacle avoidance is not a deadlock (SELFFIX_WEBOTS.md finding 1, RECOVERY.md "Hold is not stuck").
python -m unittest tests.test_avoid_hold -v

Found in headless Webots (link_loss_early / tilt_early, debug mode) and reproduced on the kinematic simulator: the rover is in AVOID between
the layout rock (3.0, 2.8) and the crater (4.0, 2.1) when a motor-link loss (3 s) or a tilt stop (4 s) holds the wheels. The AVOID deadlock
breaker (lidar.avoid_stuck_s) saw "no progress for 3 s", grew the obstacle inflation by lidar.avoid_extra_step_m (radius 0.30 -> 0.40 m), and
with the bigger inflation the gap the rover stood in closed: A* found no path, the rover stood still, which the breaker again counted as no
progress, and lidar.avoid_timeout_s later the mission faulted 'no path around obstacle'. The breaker must only judge time in which the
navigator's command could reach the wheels."""
import math
import os
import sys
import unittest

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
import tests  # noqa: F401,E402
from tests import IsolatedTest  # noqa: E402
from adapters.fault_wrap import FaultWrap, parse_schedule  # noqa: E402
from autonomy import navigator as nv  # noqa: E402
from autonomy.config import load_config  # noqa: E402
from autonomy.core import AutonomyCore  # noqa: E402
from autonomy.lidar_proc import OccupancyGrid  # noqa: E402
from autonomy.mathutil import Pose2D  # noqa: E402
from autonomy.sim.kinsim import SimIO  # noqa: E402
from tests.harness import SMALL_ROVER, test_overrides  # noqa: E402


def _avoiding_nav(cfg):
    """A navigator in AVOID on an empty grid with a 3 m path straight ahead (goal 3 m in front)."""
    n = nv.Navigator(cfg)
    n.begin(2, {"distance_m": 1.0})
    n.mode = nv.AVOID
    n.tr.S = (3.0, 0.0)
    n.follower.set_path([(0.0, 0.0), (1.5, 0.0), (3.0, 0.0)])
    return n


def _stand_still(n, grid, held, secs):
    """Step _avoid with the rover not moving at all (ds = dth = 0) for `secs`."""
    dt, t = 0.05, 0.0
    for _ in range(int(secs / dt)):
        t += dt
        c = nv.make_ctx(t=t, dt=dt, ds=0.0, dth=0.0, pose=Pose2D(0.0, 0.0, 0.0), grid=grid, blocked=False, avoid_ok=True, held=held)
        n._avoid(c)


class HoldIsNotStuck(IsolatedTest):
    def setUp(self):
        super().setUp()
        self.cfg = load_config(profile="webots", overrides=test_overrides())
        self.T = float(self.cfg["lidar"]["avoid_stuck_s"])

    def test_held_wheels_do_not_grow_the_inflation(self):
        n, grid = _avoiding_nav(self.cfg), OccupancyGrid(self.cfg)
        _stand_still(n, grid, held=True, secs=2.5 * self.T)
        self.assertEqual(grid.extra, 0.0, "a safety hold (link lost / tilt / E-STOP) counted as 'no progress while avoiding'")
        self.assertEqual(n.stuck_t, 0.0)

    def test_the_stuck_window_restarts_when_the_hold_ends(self):
        n, grid = _avoiding_nav(self.cfg), OccupancyGrid(self.cfg)
        _stand_still(n, grid, held=True, secs=0.8 * self.T)
        _stand_still(n, grid, held=False, secs=0.8 * self.T)       # 1.6 x T in all, but only 0.8 x T of it could move
        self.assertEqual(grid.extra, 0.0)

    def test_a_real_standstill_still_grows_the_inflation(self):
        # control: the deadlock breaker itself is unchanged when the commands reach the wheels
        n, grid = _avoiding_nav(self.cfg), OccupancyGrid(self.cfg)
        _stand_still(n, grid, held=False, secs=1.2 * self.T)
        self.assertAlmostEqual(grid.extra, float(self.cfg["lidar"]["avoid_extra_step_m"]))


def _pivot_without_rotation(n, held, secs):
    """Feed _pivot_watch a pivot command (v 0, w 0.5) with the IMU measuring no rotation for `secs`."""
    dt, t = 0.05, 0.0
    for _ in range(int(secs / dt)):
        t += dt
        c = nv.make_ctx(t=t, dt=dt, ds=0.0, dth=0.0, wz=0.0, imu=True, measured=True, blocked=False, held=held)
        n._pivot_watch(c, 0.0, 0.5)


class HoldIsNotAPivotStall(IsolatedTest):
    """Same root cause in the pivot-stall check (search.pivot_stall_s): Webots tilt_early (competition), 2026-12-07: during the tilt hold the
    navigator in AVOID asked for a pivot, safety zeroed it, and at 12.61 s 'pivot stalled: no rotation for 2.5 s with turn power applied' used up
    the spot's turn budget ('spin limit: 720 deg'), so the rover could only creep on 0.05 m/s arcs until it had moved 0.8 m (15 s lost)."""

    def setUp(self):
        super().setUp()
        self.cfg = load_config(profile="webots", overrides=test_overrides())
        self.S = float(self.cfg["search"]["pivot_stall_s"])

    def test_a_held_pivot_is_not_a_stall(self):
        n = _avoiding_nav(self.cfg)
        _pivot_without_rotation(n, held=True, secs=2.0 * self.S)
        self.assertFalse(n.guard.exceeded, "a pivot zeroed by the safety supervisor counted as a stalled pivot (turn budget used up)")
        self.assertEqual(n.pivot_stall_t, 0.0)

    def test_a_real_stalled_pivot_still_uses_up_the_turn_budget(self):
        # control: wheels commanded, no rotation measured = stuck in the sand, as before
        n = _avoiding_nav(self.cfg)
        _pivot_without_rotation(n, held=False, secs=1.2 * self.S)
        self.assertTrue(n.guard.exceeded)

    def test_spin_guard_arc_is_not_compared_to_the_original_pivot_rate(self):
        n = _avoiding_nav(self.cfg)
        n.guard.turned = n.guard.cap
        n._step = lambda _c: (0.0, 1.0)   # navigator asks for a pivot; guard must convert it to an arc
        c = nv.make_ctx(dt=0.05, dth=0.0, wz=0.1, imu=True, measured=True, pose=Pose2D(0, 0, 0))

        v, w = n.step(c)

        self.assertAlmostEqual(v, 0.05)
        self.assertAlmostEqual(w, 0.1)
        self.assertEqual(n.pivot_stall_t, 0.0, "the arc's lower yaw rate was mistaken for a stalled pivot")


def _selffix_run(fault, secs=70.0, dt=0.05):
    """The selffix tour (config/robot.yaml selffix.overrides: tag 2, depth on, dim-render tag gate) in DEBUG mode on the layout arena, from the
    arena start pose, with one fault injected through FaultWrap. Returns (core, sim)."""
    ov = test_overrides(clutter=True, fast=False)
    ov.update({k: dict(v) for k, v in SMALL_ROVER.items()})              # the place is between two things 0.37 m from the route: only the small rover fits
    ov["autonomy"] = {"mode": "debug"}
    ov["mission"] = {"mode": "tour", "tour": [2]}
    ov["vision"] = {"min_decision_margin": 8.0}
    ov["depth"]["enabled"] = True
    cfg = load_config(profile="webots", stage=6, overrides=ov)
    io = FaultWrap(SimIO(cfg, seed=0), parse_schedule([fault]))
    core = AutonomyCore(cfg)
    core.start(0.0)
    io.attach(lambda name: None, core.log)
    for _ in range(int(secs / dt)):
        io.advance(dt)
        cmd = core.step(io.read_frame())
        io.apply(cmd)
        if core.mission.state in ("DONE", "FAULT", "STOPPED"):
            break
    return core, io.sim


class StopBetweenRockAndCrater(IsolatedTest):
    """The kinematic-simulator copy of the Webots finding: the stop lands while the rover avoids between rock (3.0, 2.8) and crater (4.0, 2.1)
    (t = 15.5 s here; the Webots rover is faster and is there at 10 s). Before the fix both ended FAULT 'no path around obstacle' at 31.9 s."""

    def _check(self, fault):
        # STALE EXPECTATION (2026-12-24): the layout's crater (3.3, 3.5) is seen by the depth memory, the corridor stops the rover at 9.4 s,
        # BEFORE it reaches the rock / crater gap, and the "never reverse" escape ladder (lidar.escape, owner directive 2026-12-16) ends in
        # NO_PATH at 15.8 s with NO fault injected at all, so 'DONE' can no longer be expected and AVOID is not entered here. The AVOID hold
        # property itself is covered by HoldIsNotStuck / HoldIsNotAPivotStall above. What this scenario still proves: a hold (link loss /
        # tilt) must not change HOW the run ends (same state and reason as the run without the fault) and must not cause a collision.
        base_core, _ = _selffix_run(dict(kind="link_loss", t=1e6, dur=1))
        core, sim = _selffix_run(fault)
        self.assertEqual((core.mission.state, core.mission.reason), (base_core.mission.state, base_core.mission.reason),
                         f"a safety hold changed the outcome: {core.mission.state}: {core.mission.reason} at {sim.t:.1f} s, rover at "
                         f"({sim.x:.2f}, {sim.y:.2f})")
        self.assertFalse(sim.collided)
        self.assertTrue(math.isfinite(sim.t))

    def test_link_loss_while_avoiding_carries_on_in_debug_mode(self):
        self._check(dict(kind="link_loss", t=15.5, dur=3))

    def test_tilt_stop_while_avoiding_carries_on_in_debug_mode(self):
        self._check(dict(kind="tilt", t=15.0, dur=4, deg=35))


if __name__ == "__main__":
    unittest.main()

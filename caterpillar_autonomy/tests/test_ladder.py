"""The ladder of explorer mode (autonomy/ladder.py, docs/PLAN_BT.md): the right rung for the situation, budgets kept, nothing repeated without new information.
python -m unittest tests.test_ladder"""
import math
import os
import sys
import unittest

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
import tests  # noqa: F401,E402
from autonomy.config import load_config  # noqa: E402
from autonomy.explorer import ExternalDrive  # noqa: E402
from autonomy.ladder import Env, StandWatch  # noqa: E402
from autonomy.mathutil import Pose2D  # noqa: E402

DT = 0.05
STRAIGHT = [(x / 10.0, 0.0) for x in range(0, 60)]
AROUND = [(0.0, 0.0), (0.3, 0.4), (0.8, 0.8), (1.6, 0.8), (3.0, 0.0), (5.9, 0.0)]


class Rover:
    """A point rover that does what the ladder says. `route(t, rover)` answers like Route.result; `blocked(cmd)` is our safety check."""

    def __init__(self, route=None, rear=lambda d: True, tilt=0.0, blocked=lambda v, w: False, limit=""):
        self.cfg = load_config(profile="webots")
        self.cfg["explorer"]["ladder"]["enabled"] = True
        self.log = []
        self.e = ExternalDrive(self.cfg, log=lambda m, *a, **k: self.log.append(m))
        self.p, self.t = Pose2D(0.0, 0.0, 0.0), 0.0
        self.route, self.rear, self.tilt, self.blocked, self.limit = route or (lambda t, r: dict(ok=True, t=t, path=STRAIGHT)), rear, tilt, blocked, limit
        self.cmds, self.why, self.goals, self.blk = [], None, [], False

    def run(self, secs, until=lambda r: False, held=False):
        for _ in range(int(secs / DT)):
            env = Env(rear_free=self.rear, tilt_deg=self.tilt, route=self.route(self.t, self), limit=self.limit)
            (v, w), self.why = self.e.drive(self.t, ("w:a", 1), self.p.to_robot((5.9, 0.0)), None, self.p, blocked=self.blk, dt=DT, env=env, held=held)
            g = self.e.pending()
            if g:
                self.goals.append((round(self.t, 2), g["seq"]))
            self.blk = self.blocked(v, w)
            if self.blk or held:
                v = w = 0.0
            self.cmds.append((v, w))
            self.p = Pose2D(self.p.x + v * math.cos(self.p.yaw) * DT, self.p.y + v * math.sin(self.p.yaw) * DT, self.p.yaw + w * DT)
            self.t += DT
            if self.why or until(self):
                break
        return self

    def abort(self):
        self.e.on_result(self.e.seq, False, self.t, "aborted")

    def rungs(self):
        return [m.split(": ")[-1].split(" ")[0] for m in self.log]


class LadderTests(unittest.TestCase):
    def start(self, **k):
        r = Rover(**k)
        r.run(0.2)
        r.abort()
        return r

    def test_another_route_is_taken_at_once_and_the_spot_is_marked(self):
        r = self.start(route=lambda t, r: dict(ok=True, t=t, path=AROUND if r.e.marks(t) else STRAIGHT))
        r.run(3.0, until=lambda r: len(r.goals) > 1)
        self.assertEqual(len(r.goals), 2)
        self.assertLess(r.goals[1][0], 1.0, "one abort, one new route: no 2 s waits, no three tries")
        self.assertEqual(len(r.log), 1)
        x, y, rad, w = r.e.marks(r.t)[0]
        self.assertAlmostEqual(x, 0.485, delta=0.05)
        self.assertGreater(w, 0.9)
        self.assertEqual(r.e.marks(r.t + 60.0), [], "the mark fades")
        self.assertTrue(all(abs(v) < 1e-9 and abs(w) < 1e-9 for v, w in r.cmds))

    def test_the_same_route_again_is_no_answer_so_it_backs_out(self):
        r = self.start()
        r.run(8.0, until=lambda r: len(r.goals) > 1)
        self.assertAlmostEqual(r.p.x, -0.35, delta=0.03)
        self.assertLess(r.t, 5.0, "budget: 0.35 m and one route")
        self.assertIn("backing", " ".join(r.log))

    def test_never_backs_over_ground_not_known_free(self):
        r = self.start(rear=lambda d: False)
        r.run(30.0)
        self.assertGreaterEqual(min(v for v, w in r.cmds), 0.0)
        self.assertGreater(max(abs(w) for v, w in r.cmds), 0.1, "it looked from another angle instead")

    def test_no_turn_on_a_side_slope(self):
        r = self.start(rear=lambda d: False, tilt=9.0)
        r.run(30.0)
        self.assertTrue(all(w == 0.0 for v, w in r.cmds))

    def test_each_rung_once_per_spot_then_the_leg_is_handed_back_with_longer_moves_later(self):
        r = self.start()
        for _ in range(12):
            r.run(12.0, until=lambda r: not r.e.lad.active and r.t > 0.5)
            if r.why:
                break
            r.p = Pose2D(0.0, 0.0, 0.0)                          # it came back to the same spot and is blocked again
            r.run(0.2)
            r.abort()
        self.assertIsNotNone(r.why)
        used = {k: v[0] for k, v in r.e.lad.used.items()}
        self.assertEqual(max(used.values()), 1, used)
        self.assertEqual(r.e.lad.spots[0].round, 2)
        self.assertGreater(r.e.lad._len("back", r.e.lad.spots[0]), 0.5)

    def test_a_new_leg_from_the_same_spot_does_not_start_from_the_first_rung(self):
        r = self.start()
        r.run(0.5)
        n = list(r.e.lad.spots[0].tried)
        self.assertIn("back", n)
        env = Env(rear_free=lambda d: True, route=dict(ok=True, t=r.t, path=STRAIGHT))
        r.e.drive(r.t, ("w:a", 2), (5.9, 0.0), None, Pose2D(0, 0, 0), env=env)
        r.e.on_result(r.e.seq, False, r.t, "aborted")
        r.e.drive(r.t + DT, ("w:a", 2), (5.9, 0.0), None, Pose2D(0, 0, 0), env=env)
        self.assertNotIn(r.e.lad.rung, n)

    def test_our_safety_blocking_starts_it_after_blocked_s_not_after_four_seconds(self):
        r = Rover(blocked=lambda v, w: v > 0.0)
        r.run(0.2)
        for _ in range(60):
            r.e.accepted(r.e.seq)
            r.e.set_cmd(0.2, 0.0, r.t)
            r.run(DT)
            if r.e.lad.active:
                break
        self.assertTrue(r.e.lad.active)
        self.assertLess(r.t, 1.4)

    def test_nothing_is_concluded_while_the_rover_is_held(self):
        r = Rover()
        r.run(0.2)
        r.run(20.0, held=True)
        self.assertFalse(r.e.lad.active)
        self.assertIsNone(r.why)

    def test_nav2_is_cancelled_while_the_ladder_moves_the_rover(self):
        r = self.start()
        r.run(1.0)
        self.assertTrue(r.e.lad.active and r.e.cancel_wanted)
        r.e.accepted(r.e.seq)
        r.e.set_cmd(0.3, 0.0, r.t)
        r.run(DT)
        self.assertLessEqual(r.cmds[-1][0], 0.0)

    def test_at_the_end_of_a_partial_route_it_looks_first(self):
        r = Rover()
        r.run(0.2)
        r.e.partial = True
        r.e.on_result(r.e.seq, True, r.t)
        r.run(0.3)
        self.assertEqual(r.e.lad.rung, "look")
        self.assertEqual(r.e.marks(r.t), [])

    def test_a_blocked_back_out_goes_on_with_the_next_rung(self):
        r = self.start(blocked=lambda v, w: v < 0.0)
        r.run(6.0, until=lambda r: any(abs(w) > 0 for v, w in r.cmds))
        self.assertLess(r.t, 2.5)
        self.assertGreater(max(abs(w) for v, w in r.cmds), 0.1)


class StandWatchTests(unittest.TestCase):
    """Told to drive, but the camera sees the rover standing."""

    def watch(self, seen, v=0.18, secs=8.0, **k):
        w = StandWatch(dict(enabled=True, **k))
        for i in range(int(secs / DT)):
            if w.add(i * DT, DT, v(i * DT) if callable(v) else v, seen(i * DT) if callable(seen) else seen):
                return round(i * DT, 1)
        return None

    def test_standing_against_a_stone_is_noticed_after_the_window(self):
        self.assertAlmostEqual(self.watch(0.0), 5.0, delta=0.4)
        self.assertAlmostEqual(self.watch(lambda t: 0.06 * math.sin(20 * t)), 5.0, delta=0.4, msg="camera noise is no movement")

    def test_driving_slowly_or_slipping_is_not_standing(self):
        self.assertIsNone(self.watch(0.17))
        self.assertIsNone(self.watch(0.06), "a third of the commanded speed still gets on")

    def test_no_opinion_without_a_camera_answer_a_command_or_the_switch(self):
        self.assertIsNone(self.watch(None))
        self.assertIsNone(self.watch(lambda t: 0.0 if t % 1.0 < 0.4 else None), "an answer for less than 60 % of the time")
        self.assertIsNone(self.watch(0.0, v=0.0))
        self.assertIsNone(self.watch(0.0, v=-0.1))
        self.assertIsNone(self.watch(0.0, v=lambda t: 0.0 if t % 4.0 < 0.1 else 0.18), "a stop in between starts it again")
        self.assertIsNone(StandWatch(None).add(0.0, DT, 0.2, 0.0) or None)

    def drive(self, seen, on=True):
        r = Rover()
        r.e.stand.c["enabled"] = on
        for i in range(int(8.0 / DT)):
            r.e.accepted(r.e.seq)
            r.e.set_cmd(0.18, 0.0, r.t)
            env = Env(rear_free=lambda d: True, route=dict(ok=True, t=r.t, path=STRAIGHT), v=0.18, seen_mps=seen)
            r.e.drive(r.t, ("w:a", 1), r.p.to_robot((5.9, 0.0)), None, r.p, blocked=False, dt=DT, env=env)
            if r.e.lad.active:
                return round(r.t, 1), r.e.last_reason
            r.t += DT
        return None, ""

    def test_the_explorer_starts_the_ladder(self):
        t, why = self.drive(0.0)
        self.assertAlmostEqual(t, 5.0, delta=0.4)
        self.assertIn("camera sees the rover standing", why)
        self.assertIsNone(self.drive(0.18)[0])
        self.assertIsNone(self.drive(0.0, on=False)[0])

    def test_on_in_the_simulator_and_on_the_rover(self):
        self.assertTrue(load_config(profile="webots")["explorer"]["ladder"]["stand"]["enabled"])
        self.assertTrue(load_config(profile="hardware")["explorer"]["ladder"]["stand"]["enabled"])


class WholeCoreTests(unittest.TestCase):
    """Core + mission + navigator in the kinematic simulator; Nav2 is played by a few lines that follow the route and abort where told."""

    def go(self, native):
        """One leg with one abort. Returns (modes, core)."""
        from autonomy.config import deep_merge
        from autonomy.core import AutonomyCore
        from autonomy.fsm_spec import resolve
        from autonomy.sim.kinsim import SimIO
        from tests.harness import test_overrides
        st = dict(x=1.5, y=2.5, yaw=0.0)
        ov = deep_merge(test_overrides(st, False, True), {"explorer": {"enabled": True, "native_fallback": native}, "features": {"lidar": False}, "depth": {"enabled": True},
                                                          "terrain": {"enabled": native, "route": {"enabled": True}, "use": {"planner": True, "safety": True, "speed": False}},
                                                          "autonomy": {"mode": "competition"}, "runtime": {"deterministic": True}})
        cfg = load_config(profile="webots", stage=5, overrides=ov)
        cfg["waypoints"] = {"a": dict(x=5.0, y=2.5, yaw=None, tol_m=0.3, pass_through=False)}
        cfg["mission"]["plan"] = [dict(kind="goto_waypoint", target="w:a")]
        io, core = SimIO(cfg, seed=1, start=st), AutonomyCore(cfg)
        core.mission.reload_plan()
        core.start(0.0)
        x0, aborts, modes, seq = None, 0, set(), None
        for _ in range(int(60 / 0.05)):
            io.advance(0.05)
            io.apply(core.step(io.read_frame()))
            t, e = core.t_prev, core.ext
            modes.add(core.nav.mode)
            g = e.pending()
            if g:
                seq = g["seq"]
                e.accepted(seq)
            if e.cancel_wanted:
                seq, e.cancel_wanted = None, False
            if seq is not None and core.ekf.initialised:
                x, y, yaw = (float(v) for v in core.ekf.x[:3])
                if aborts == 0 and x > 2.5:                        # Pure Pursuit: "collision detected ahead"
                    aborts, x0 = 1, x
                    e.on_result(seq, False, t, "aborted")
                    seq = None
                    continue
                b = math.atan2(2.5 - y, 5.0 - x) - yaw
                e.set_cmd(0.25, max(-0.6, min(0.6, 1.5 * math.atan2(math.sin(b), math.cos(b)))), t)
            if core.mission.state in ("DONE", "FAULT"):
                break
        self.assertEqual(aborts, 1)
        self.assertNotIn("NO_PATH", modes)
        self.assertEqual(core.mission.state, "DONE", core.mission.reason)
        for q in core.timeline.entries if hasattr(core.timeline, "entries") else list(core.timeline.ring):
            if q["which"] == "nav" and "UNBLOCK" in (q["frm"], q["to"]):
                self.assertTrue(resolve("nav", q["frm"], q["to"]), q)
        return modes, core

    def test_a_block_on_the_way_is_worked_on_and_the_point_is_reached(self):
        modes, core = self.go(native=False)                              # Nav2 alone: every abort is for the ladder
        self.assertIn("UNBLOCK", modes)
        self.assertEqual(core.ext.seconds["native"], 0.0)

    def test_our_own_driver_takes_the_leg_over_and_reaches_the_point(self):
        modes, core = self.go(native=True)
        self.assertNotIn("UNBLOCK", modes)
        self.assertEqual(core.ext.switches["to_native"], 1)
        self.assertGreater(core.ext.seconds["native"], 5.0)
        self.assertFalse({"AVOID", "ESCAPE"} & modes)


if __name__ == "__main__":
    unittest.main()

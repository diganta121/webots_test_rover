"""Review fixes: reverse budget in the backing leg, exception hold over a running recovery, keep_alive count, carried tag sightings. Fakes only."""
import dataclasses
import types
import unittest
from unittest import mock

from autonomy import workers
from autonomy.core import AutonomyCore
from autonomy.recovery import STOP, Recovery

NS = types.SimpleNamespace


class ReverseBudgetTests(unittest.TestCase):
    def test_the_strip_is_not_good_when_the_reverse_run_cannot_cover_it(self):
        sf = NS(back_m=0.0, reverse_limit=lambda work: 4.0)
        tr = NS(use=lambda k: True, trusted=lambda c: True, free_behind=lambda *a: True)
        core = NS(terrain=tr, safety=sf, t_prev=0.0, _position_sure=lambda t: True,
                  cfg={"robot": {"length_m": 0.5, "width_m": 0.5}, "safety": {"reverse_max_seen_m": 1.0}})
        behind = AutonomyCore._behind_good(core, NS(x=0.0, y=0.0, yaw=0.0))
        self.assertTrue(behind(2.0))
        sf.back_m = 2.5
        self.assertFalse(behind(2.0))
        self.assertTrue(behind(0.5))
        sf.reverse_limit = lambda work: 1.0          # "sure" lapsed: the run is already longer than what is allowed now
        self.assertFalse(behind(0.5))


class ExceptionHoldTests(unittest.TestCase):
    def test_the_running_manoeuvre_waits_and_then_goes_on(self):
        ms = NS(running=True, state="RECOVER", RECOVER="RECOVER", GOTO="GOTO", zone=None, nav=NS(guard=NS(update=lambda *a: None)),
                enter_recover=lambda t, why: None)
        rc = Recovery({"autonomy": {"mode": "competition", "max_recoveries": 10, "exception_clear_s": 2.0}}, ms)
        move = (-0.1, 0.0, None, False, "back")

        def manoeuvre():
            yield move
            yield move
            return "resume"

        ctx = lambda t: NS(t=t, ds=0.0, dth=0.0)
        rc.gen, rc.kind = manoeuvre(), "stall"
        self.assertEqual(rc.step(ctx(0.0), 0.0), (move, None))
        self.assertTrue(rc.engage("exception", "boom", 0.1))
        self.assertEqual(rc.step(ctx(1.0), 1.0), (STOP, None))
        self.assertTrue(rc.engage("stall", "again", 1.5))                    # the waiting kind is not started a second time
        self.assertEqual(rc.step(ctx(2.0), 2.0), (STOP, None))
        self.assertEqual(rc.step(ctx(2.2), 2.2), (move, None))
        self.assertEqual(rc.kind, "stall")
        self.assertEqual(rc.step(ctx(2.3), 2.3), (None, "resume"))


class KeepAliveQuietTests(unittest.TestCase):
    def run_spaced(self, gap_s, n):
        now, calls, said = [1000.0], [], []

        def spin():
            calls.append(1)
            now[0] += gap_s
            raise RuntimeError("boom")

        fake = NS(monotonic=lambda: now[0], sleep=lambda s: None)
        with mock.patch.object(workers, "time", fake):
            workers.keep_alive(spin, lambda: len(calls) < n, said.append, retries=3, wait_s=0.0, quiet_s=30.0)
        return len(calls), said

    def test_spread_errors_do_not_add_up(self):
        calls, said = self.run_spaced(40.0, 10)
        self.assertEqual(calls, 10)
        self.assertFalse([m for m in said if m.startswith("ERROR")])

    def test_errors_close_together_still_end_it_with_an_error(self):
        calls, said = self.run_spaced(1.0, 10)
        self.assertEqual(calls, 4)
        self.assertTrue(said[-1].startswith("ERROR"))


@dataclasses.dataclass
class Obs:
    id: int
    t: float
    p_robot: tuple
    range_m: float
    bearing: float
    normal_heading: float


class CarriedSightingTests(unittest.TestCase):
    def test_a_stored_sighting_counts_a_few_times_only(self):
        core = NS(mission=NS(recovery=NS(active=True, kind="doubt")), hist=NS(pose_at=lambda t: (0.0, 0.0, 0.0)),
                  cfg={"autonomy": {}, "ekf": {"reinit_count": 3}}, _carry={})
        a, b = Obs(0, 0.0, (2.0, 0.0), 2.0, 0.0, 3.14), Obs(1, 0.0, (2.0, 1.0), 2.2, 0.46, 3.14)
        look = lambda o, t: [q.id for q, _ in AutonomyCore._with_carried(core, [(o, {})], t, False)]
        self.assertEqual(look(a, 0.0), [0])
        with_a = [t for t in (1.0 + 0.1 * i for i in range(50)) if 0 in look(b, t)]
        self.assertEqual(len(with_a), 3)
        self.assertGreaterEqual(with_a[-1] - with_a[0], 0.3)
        look(a, 7.0)                                             # really seen again: a new witness
        self.assertIn(0, look(b, 8.0))


if __name__ == "__main__":
    unittest.main()

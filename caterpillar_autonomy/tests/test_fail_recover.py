"""A part fails in the middle of a run and comes back: the run goes on by itself, and nothing moves while it is broken."""
import os
import sys
import time
import types
import unittest

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
import tests  # noqa: F401,E402
from tests import IsolatedTest  # noqa: E402
from tests.harness import front_of_cfg  # noqa: E402
from tests.test_recovery import TOUR, _loop  # noqa: E402

from adapters.hardware import HardwareIO  # noqa: E402
from autonomy.config import load_config  # noqa: E402


def _breaker(t0, t1):
    """Hook: core._step raises between t0 and t1."""
    def hook(i, t, core, io):
        if not hasattr(core, "_real_step"):
            core._real_step = core._step

            def step(frame, t, dt):
                if t0 <= t < t1:
                    raise ValueError("forced")
                return core._real_step(frame, t, dt)
            core._step = step
    return hook


class CoreExceptionTests(IsolatedTest):
    def _run(self, t1, secs=12.0, mode="competition"):
        return _loop(secs, front_of_cfg(1, 3.0), mode=mode, overrides=TOUR, stage=4, hook=_breaker(3.0, t1))

    def test_a_short_fault_in_the_core_holds_the_rover_and_the_mission_goes_on(self):
        core, _, log = self._run(3.2)
        self.assertTrue(all(v == 0 and w == 0 for t, v, w, *_ in log if 3.0 <= t < 5.0), "moved while broken / not yet settled")
        self.assertIn(core.mission.state, ("GOTO", "PAUSE", "DONE"), core.mission.reason)
        self.assertTrue(any(abs(v) + abs(w) > 0 for t, v, w, *_ in log if t > 6.0), "did not drive again")

    def test_a_fault_that_stays_ends_in_FAULT(self):
        core, _, log = self._run(1e9)
        self.assertEqual(core.mission.state, "FAULT")
        self.assertTrue(all(v == 0 and w == 0 for t, v, w, *_ in log if t >= 3.0))

    def test_debug_mode_still_waits_for_a_human(self):
        core, _, _ = self._run(3.2, mode="debug")
        self.assertEqual(core.mission.state, "FAULT")


class LateWorkerTests(IsolatedTest):
    def test_a_worker_back_after_the_wait_limit_still_resumes(self):
        beats = lambda t: {"motor": t - 3.0 if 3.0 <= t < 9.0 else 0.0}       # silent for 6 s, the limit here is 2 s
        core, _, log = _loop(16.0, front_of_cfg(1, 3.0), overrides=dict(TOUR, autonomy={"wait_max_s": 2.0}), stage=4, beats=beats)
        self.assertTrue(all(v == 0 and w == 0 for t, v, w, *_ in log if 4.5 <= t < 9.0))
        self.assertIn(core.mission.state, ("GOTO", "PAUSE", "DONE"), core.mission.reason)
        self.assertTrue(any(abs(v) + abs(w) > 0 for t, v, w, *_ in log if t > 11.5), "did not drive again")


class FakeMechLink:
    def __init__(self):
        self.alive, self.on_line, self.error, self.sent = True, None, "", []

    def write_line(self, s):
        self.sent.append(s)
        if s == "HELLO,1":
            self.on_line("HELLO_ACK,1,ESP32_MECHANISM,1")

    def close(self):
        self.alive = False


def _until(cond, step, secs=3.0):
    t0 = time.time()
    while time.time() - t0 < secs and not cond():
        step()
        time.sleep(0.02)
    return cond()


class MechanismLinkTests(unittest.TestCase):
    def setUp(self):
        cfg = load_config(profile="hardware", stage=6)
        cfg["hardware"].update(mechanism_boot_s=0.0, mechanism_reconnect_s=0.05, mechanism_reconnect_max_s=0.2)
        self.links, self.fail = [], 0
        self.io = HardwareIO(cfg, log=lambda *_: None)
        self.io.mech_link_factory = self._open
        self.assertTrue(self.io.connect_mechanism("COM_FAKE"))

    def _open(self, port, baud):
        if self.fail:
            self.fail -= 1
            raise OSError("cable out")
        self.links.append(FakeMechLink())
        return self.links[-1]

    def test_dead_link_is_reopened_and_no_action_is_sent_by_itself(self):
        old, self.fail = self.io.mech, 2
        self.links[0].alive = False
        self.assertTrue(_until(lambda: self.io.mech is not old, self.io.supervise_mechanism))
        self.assertEqual([s for s in self.links[-1].sent if s.startswith(("ACTION", "JOINTS"))], [])

    def test_a_deliberate_disconnect_stays_disconnected(self):
        self.io.disconnect("mechanism")
        _until(lambda: False, self.io.supervise_mechanism, 0.3)
        self.assertEqual(len(self.links), 1)


class Bno085Tests(unittest.TestCase):
    def test_a_stopped_reader_is_started_again_with_a_growing_wait(self):
        io = HardwareIO(load_config(profile="hardware", stage=3), log=lambda *_: None)
        starts = []

        class Bno:
            running = True

            def start(self):
                starts.append(time.monotonic())
                self.running = len(starts) >= 3
                self.off_reason = "" if self.running else "chip silent"
                return self
        io.bno = Bno()
        io.cfg["hardware"].update(sensor_reconnect_s=0.05, sensor_reconnect_max_s=0.2)
        io.supervise_bno085()
        io.bno.running = False                                    # 20 failed reads: bno085.py gave up
        self.assertTrue(_until(lambda: io.bno.running, io.supervise_bno085))
        self.assertEqual(len(starts), 3)
        self.assertGreater(starts[2] - starts[1], starts[1] - starts[0] - 0.02)


class RouteProcessTests(unittest.TestCase):
    def test_a_dead_route_process_is_replaced_not_moved_into_the_control_process(self):
        from unittest import mock
        from autonomy.terrain import route as R
        pools = []

        class Pool:
            def __init__(self, *a, **k):
                pools.append(self)
                self.n = len(pools)

            def apply_async(self, fn, args):
                def get(timeout=None):
                    if self.n == 1:
                        raise TimeoutError("worker died")
                    return dict(goal=(1.0, 0.0), shown={}, times={})
                return types.SimpleNamespace(get=get)

            def terminate(self):
                pass
        cfg = load_config(profile="hardware")
        r = R.Route(cfg)
        ctx = types.SimpleNamespace(Pool=Pool)
        with mock.patch("multiprocessing.get_context", return_value=ctx), mock.patch.object(R, "solve", side_effect=AssertionError("in-process")):
            r._last = (0.0, (1.0, 0.0))
            r._run((100.0,))
            r._run((101.0,))
        self.assertEqual(len(pools), 2)
        self.assertEqual(r.result["goal"], (1.0, 0.0))


class KeepAliveTests(unittest.TestCase):
    def test_a_thread_body_that_raises_is_run_again_a_bounded_number_of_times(self):
        from autonomy.workers import keep_alive
        calls, said = [], []

        def spin():
            calls.append(1)
            if len(calls) != 3:
                raise RuntimeError("boom")
        keep_alive(spin, lambda: len(calls) < 3, said.append, retries=5, wait_s=0.0)
        self.assertEqual(len(calls), 3)
        calls.clear()
        keep_alive(lambda: (calls.append(1), 1 / 0), lambda: True, said.append, retries=2, wait_s=0.0)
        self.assertEqual(len(calls), 3)


if __name__ == "__main__":
    unittest.main()

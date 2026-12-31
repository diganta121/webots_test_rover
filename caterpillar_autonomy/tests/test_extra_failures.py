"""Rear camera failures and the arm after a mechanism reconnect. Fakes only: no process is spawned, no hardware, no camera."""
import pickle
import threading
import time
import unittest
from types import SimpleNamespace
from unittest import mock

from adapters import rear_camera
from adapters.hardware import HardwareIO


class FakePipe:
    def __init__(self, *msgs):
        self.msgs = list(msgs)

    def poll(self, timeout=0.0):
        return bool(self.msgs)

    def recv(self):
        m = self.msgs.pop(0)
        if isinstance(m, Exception):
            raise m
        return m

    def close(self):
        pass


class FakeProc:
    alive = True

    def is_alive(self):
        return self.alive

    def terminate(self):
        self.alive = False


class Rear(rear_camera.RearCameraProcess):
    starts, fail_start = 0, False

    def _start(self):
        self.starts += 1
        if self.fail_start:
            raise OSError(12, "Cannot allocate memory")
        self.proc, self.pipe = FakeProc(), FakePipe()


class RearFailureTests(unittest.TestCase):
    def setUp(self):
        self.now = 100.0
        p = mock.patch.object(rear_camera.time, "monotonic", lambda: self.now)
        p.start()
        self.addCleanup(p.stop)
        self.r = Rear({}, log=lambda s: None)

    def test_a_bad_message_or_a_failed_start_never_raises(self):
        self.r.pipe.msgs.append(pickle.UnpicklingError("garbled"))
        self.r.fill({})
        self.assertIsNone(self.r.proc)
        self.assertIn("garbled", self.r.problem)
        self.r.fail_start = True
        self.now += 100.0
        self.r.fill({})
        self.assertIn("Cannot allocate memory", self.r.problem)

    def test_the_wait_grows_then_it_gives_up(self):
        waits = []
        for _ in range(Rear.GIVE_UP):
            self.r.proc.alive = False
            self.r.fill({})
            waits.append(self.r._next - self.now)
            self.now = self.r._next
            self.r.fill({})
        self.assertEqual(waits[:5], [2.0, 4.0, 8.0, 16.0, 30.0])
        self.assertEqual(self.r.starts, Rear.GIVE_UP)
        self.assertIn("given up", self.r.problem)

    def test_only_data_clears_the_problem(self):
        self.r.proc.alive = False
        self.r.fill({})
        self.now += 2.0
        self.r.fill({})
        self.r.pipe.msgs.append(("log", "starting"))
        self.r.fill({})
        self.assertTrue(self.r.problem)
        self.r.pipe.msgs.append(("aux", {"rear_tags": 1}))
        aux = {}
        self.r.fill(aux)
        self.assertEqual((aux, self.r.problem), ({"rear_tags": 1}, ""))


class ChildSendTests(unittest.TestCase):
    def test_the_two_threads_never_send_at_once(self):
        busy, overlaps, sent = [False], [], []

        class Pipe(FakePipe):
            def poll(self, timeout=0.0):
                return len(sent) >= 6

            def recv(self):
                return "stop"

            def send(self, msg):
                overlaps.append(busy[0])
                busy[0] = True
                time.sleep(0.005)
                busy[0] = False
                sent.append(msg[0])

        class Cam:
            def __init__(self, cfg, log):
                self.th = threading.Thread(target=lambda: [log("x") for _ in range(3)])
                self.th.start()

            def fill(self, aux):
                aux["rear_tags"] = 1

            def close(self):
                self.th.join()

        rear_camera._child({}, Pipe(), Cam)
        self.assertIn("log", sent)
        self.assertFalse(any(overlaps))


class ReconnectedArmTests(unittest.TestCase):
    def test_the_problem_stays_until_the_arm_is_confirmed(self):
        guard = SimpleNamespace(confirmed=False)
        old = SimpleNamespace(link=SimpleNamespace(close=lambda: None))
        new = SimpleNamespace(guard=guard, v2=True)
        io = HardwareIO.__new__(HardwareIO)
        io.mech, io._mech_port, io._mech_fails, io.problems, io.log = old, "p", 0, [], lambda s: None
        io._open_mechanism = lambda port: new
        io._reconnect_mechanism(old, "p")
        self.assertIn("confirm_home", io._extra_problems()[0])
        guard.confirmed = True
        self.assertEqual(io._extra_problems(), [])


if __name__ == "__main__":
    unittest.main()

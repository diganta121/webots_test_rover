"""The rear camera runs in a process of its own (adapters/rear_camera.RearCameraProcess): its data arrives, and it comes back after dying."""
import os
import time
import unittest

from adapters.rear_camera import RearCameraProcess


class FakeRear:
    def __init__(self, cfg, log):
        self.born = time.monotonic()

    def fill(self, aux):
        aux["rear_tags"] = {"pid": os.getpid()}

    def close(self):
        pass


class RearProcessTests(unittest.TestCase):
    def wait(self, r, ok, secs=20.0):
        end = time.monotonic() + secs
        while time.monotonic() < end:
            aux = {}
            r.fill(aux)
            if ok(aux):
                return aux
            time.sleep(0.02)
        self.fail("timed out")

    def test_data_arrives_from_another_process_and_it_is_restarted(self):
        r = RearCameraProcess({"camera_rear": {}}, log=lambda s: None, factory=FakeRear, retry_s=0.1)
        self.addCleanup(r.close)
        pid = self.wait(r, lambda a: "rear_tags" in a)["rear_tags"]["pid"]
        self.assertNotEqual(pid, os.getpid())
        r.proc.terminate()
        self.wait(r, lambda a: a.get("rear_tags", {}).get("pid", pid) != pid)


if __name__ == "__main__":
    unittest.main()

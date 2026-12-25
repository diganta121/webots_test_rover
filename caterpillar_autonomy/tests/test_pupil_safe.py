"""The tag detector must survive being created, used and dropped many times (each crash is a segmentation fault, so it runs in its own process)."""
import os
import subprocess
import sys
import unittest

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))

CODE = """
import autonomy, numpy as np
from autonomy.pupil_safe import Detector
from autonomy.vision import render_tag_image
import sys
noise = np.random.default_rng(0).integers(0, 255, (480, 640), np.uint8)
tag = np.full((480, 640), 255, np.uint8); t = render_tag_image(2, 200)[0]; tag[140:140 + t.shape[0], 220:220 + t.shape[1]] = t
for i in range(int(sys.argv[1])):
    d = Detector(nthreads=2 + i % 3, quad_decimate=(1.0, 1.5, 2.0, 3.0)[i % 4])
    d.detect(noise)
    assert [r.tag_id for r in d.detect(tag)] == [2]
    del d
    junk = [bytes(80) for _ in range(50)]
print('alive')
"""


class PupilSafeTests(unittest.TestCase):
    def test_many_detectors_come_and_go(self):
        try:
            import pupil_apriltags  # noqa: F401
        except ImportError:
            self.skipTest("pupil_apriltags is not installed")
        r = subprocess.run([sys.executable, "-X", "faulthandler", "-c", CODE, "150"], cwd=ROOT, capture_output=True, text=True, timeout=600)
        self.assertEqual((r.returncode, r.stdout.strip()), (0, "alive"), r.stderr[-1500:])

    def test_program_end_while_the_vision_thread_works(self):
        """Python that ends while the thread is inside OpenCV: exit code 134 in about one of four ends."""
        code = """
import autonomy, cv2, time, numpy as np
from autonomy.workers import VisionWorker
im = np.zeros((720, 1280), np.uint8)
def job(j):
    t = time.time()
    while time.time() - t < 0.5: cv2.GaussianBlur(im, (9, 9), 0)
    return {}
w = VisionWorker(job, 'thread'); w.submit({}); time.sleep(0.2)
"""
        for _ in range(8):
            r = subprocess.run([sys.executable, "-c", code], cwd=ROOT, capture_output=True, text=True, timeout=60)
            self.assertEqual(r.returncode, 0, r.stderr[-800:])


if __name__ == "__main__":
    unittest.main()

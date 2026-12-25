"""Linux: the packages of `rover.sh fix-opencv` are used by every program (autonomy/__init__.py). python -m unittest tests.test_own_packages"""
import os
import subprocess
import sys
import tempfile
import unittest

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
ASK = "import sys; sys.path.insert(0, sys.argv[1]); import autonomy, cv2; print(cv2.WHO)"


@unittest.skipUnless(sys.platform.startswith("linux"), "Linux only")
class OwnPackages(unittest.TestCase):
    def run_it(self, make):
        with tempfile.TemporaryDirectory() as d:
            if make:
                with open(os.path.join(d, "cv2.py") if make == "file" else os.path.join(os.makedirs(os.path.join(d, "cv2")) or d, "cv2", "__init__.py"), "w") as f:
                    f.write("WHO = 'ours'\n")
            return subprocess.run([sys.executable, "-c", ASK, ROOT], env=dict(os.environ, CATERPILLAR_PYLIB=d), capture_output=True, text=True).stdout.strip()

    def test_the_folder_comes_first(self):
        self.assertEqual(self.run_it("package"), "ours")

    def test_without_the_folder_nothing_changes(self):
        self.assertEqual(self.run_it(None), "")


@unittest.skipUnless(sys.platform.startswith("linux"), "Linux only")
class RealSensePackage(unittest.TestCase):
    """rover.sh fix-realsense: what the package says about the camera decides between done, BNO055 and the build (the Jetson has no other way to tell)."""
    FAKE = """
import types
class E:
    def __getattr__(s, k): return k
stream, camera_info = E(), E()
__version__ = '9.9'
class P:
    def __init__(s, k): s.k = k
    def stream_type(s): return s.k
class D:
    def get_info(s, k): return 'Intel RealSense D435i'
    def query_sensors(s): return [types.SimpleNamespace(get_stream_profiles=lambda: [P(k) for k in KINDS])]
def context(): return types.SimpleNamespace(query_devices=lambda: [D()] if KINDS else [])
"""

    def status(self, kinds):
        with tempfile.TemporaryDirectory() as d:
            with open(os.path.join(d, "pyrealsense2.py"), "w") as f:
                f.write("raise ImportError('broken')" if kinds is None else f"KINDS = {kinds!r}\n" + self.FAKE)
            sh = os.path.join(ROOT, "scripts", "rover.sh")
            return subprocess.run(["bash", "-c", f"source '{sh}'; rs_status"], env=dict(os.environ, PYTHONPATH=d), capture_output=True, text=True).stdout.split()[0]

    def test_the_states(self):
        self.assertEqual(self.status(["depth", "color", "gyro", "accel"]), "ok")
        self.assertEqual(self.status(["depth", "color"]), "noimu")
        self.assertEqual(self.status(["color"]), "nodepth")
        self.assertEqual(self.status([]), "nocam")
        self.assertEqual(self.status(None), "missing")


if __name__ == "__main__":
    unittest.main()

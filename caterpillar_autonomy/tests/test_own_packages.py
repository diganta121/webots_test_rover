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


if __name__ == "__main__":
    unittest.main()

"""Native Linux paths: scripts/rover.sh and scripts/install_ubuntu.sh parse, the installer's dry run names its steps, and tools/terrain_eval
builds the right command on Linux (bash scripts/rover.sh) and on Windows (wsl ... rover.sh).

Skipped where bash is missing. Run from the stack folder:  python -m unittest tests.test_linux_paths
"""
import os
import shutil
import subprocess
import sys
import unittest
from unittest import mock

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(HERE)
sys.path.insert(0, ROOT)
sys.path.insert(0, os.path.join(ROOT, "tools"))
ROVER_SH = os.path.join(ROOT, "scripts", "rover.sh")
INSTALL_SH = os.path.join(ROOT, "scripts", "install_ubuntu.sh")
BASH = shutil.which("bash")


def _bash(*args):
    """Run bash on a script (paths as given). Returns the CompletedProcess."""
    return subprocess.run([BASH, *args], capture_output=True, text=True, timeout=120)


@unittest.skipUnless(BASH, "bash is not installed here")
class ShellSyntaxTests(unittest.TestCase):
    def test_rover_sh_parses(self):
        r = _bash("-n", ROVER_SH)
        self.assertEqual(r.returncode, 0, r.stderr)

    def test_install_ubuntu_sh_parses(self):
        r = _bash("-n", INSTALL_SH)
        self.assertEqual(r.returncode, 0, r.stderr)

    def test_scripts_use_lf_line_endings(self):
        for path in (ROVER_SH, INSTALL_SH):
            with open(path, "rb") as fh:
                data = fh.read()
            self.assertNotIn(b"\r\n", data, f"{path} has CRLF line endings")


@unittest.skipUnless(BASH, "bash is not installed here")
class InstallerDryRunTests(unittest.TestCase):
    def test_dry_run_exits_zero_and_names_dialout_and_udev(self):
        r = _bash(INSTALL_SH, "--dry-run")
        self.assertEqual(r.returncode, 0, r.stdout + r.stderr)
        self.assertIn("dialout", r.stdout)
        self.assertIn("udev", r.stdout)
        self.assertIn("nothing will be changed", r.stdout)

    def test_dry_run_prints_the_changes_with_the_dry_run_prefix(self):
        r = _bash(INSTALL_SH, "--dry-run")
        self.assertIn("[dry-run]", r.stdout)

    def test_unknown_option_is_refused(self):
        r = _bash(INSTALL_SH, "--no-such-option")
        self.assertNotEqual(r.returncode, 0)


class RosCommandTests(unittest.TestCase):
    def test_linux_runs_rover_sh_in_bash(self):
        import terrain_eval as T
        with mock.patch.object(os, "name", "posix"):
            cmd = T.ros_cmd(["up", "sim", "--no-rviz"], distro="cac-jazzy")
        self.assertEqual(cmd[0], "bash")
        self.assertEqual(os.path.basename(cmd[1]), "rover.sh")
        self.assertEqual(os.path.basename(os.path.dirname(cmd[1])), "scripts")
        self.assertEqual(cmd[2:], ["up", "sim", "--no-rviz"])
        self.assertNotIn("wsl", cmd)

    def test_windows_runs_rover_sh_through_wsl(self):
        import terrain_eval as T
        with mock.patch.object(os, "name", "nt"):
            cmd = T.ros_cmd(["check"], distro="cac-jazzy")
        self.assertEqual(cmd[:4], ["wsl", "-d", "cac-jazzy", "--"])
        self.assertEqual(cmd[4], "bash")
        self.assertTrue(cmd[5].endswith("/scripts/rover.sh"), cmd[5])
        self.assertEqual(cmd[6:], ["check"])


if __name__ == "__main__":
    unittest.main()

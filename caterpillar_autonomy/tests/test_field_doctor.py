"""tools/field_doctor.py: every check on its PASS and FAIL / WARN path, GO / NO-GO, the layout rule, and a Windows host.
No hardware and no serial port: the doctor gets an injected environment. Config is loaded under tests.IsolatedTest."""
import os
import sys
import unittest

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
import tests  # noqa: F401,E402  (keeps your real settings and data/ out of the tests)
from autonomy.config import load_config  # noqa: E402
from tools import field_doctor as fd  # noqa: E402


def good_layout_checker(world, expected):
    return []


def good_env(**over):
    env = dict(platform="linux", version=(3, 10, 12), environ={"ROS_DISTRO": "jazzy"}, ros_dirs=["/opt/ros/jazzy"],
               ports=([("/dev/ttyUSB0", "a"), ("/dev/ttyUSB1", "b")], ""), groups=["dialout", "adm"],
               udev={"/etc/udev/rules.d/99.rules": 'ATTRS{idVendor}=="10c4" ... ATTRS{idVendor}=="8086"'},
               usb=[("8086", 5000.0), ("1d6b", 480.0)], timedate=("yes\n", 0), free_mb={".": 50000.0},
               info=dict(name="linux", ram_gb=16.0), layout=({}, {}), comparer=good_layout_checker)
    env.update(over)
    return env


class CheckTests(unittest.TestCase):
    def test_python(self):
        self.assertEqual(fd.check_python((3, 10, 1), (3, 10))[0], fd.PASS)
        self.assertEqual(fd.check_python((3, 9, 9), (3, 10))[0], fd.FAIL)

    def test_ros(self):
        self.assertEqual(fd.check_ros("jazzy", ["/opt/ros/jazzy"], {}, True)[0], fd.PASS)
        self.assertEqual(fd.check_ros("jazzy", [], {"ROS_DISTRO": "jazzy"}, True)[0], fd.PASS)
        self.assertEqual(fd.check_ros("jazzy", [], {}, True)[0], fd.FAIL)
        self.assertEqual(fd.check_ros("jazzy", [], {}, False)[0], fd.SKIP)

    def test_serial_ports(self):
        self.assertEqual(fd.check_serial_ports([("a", ""), ("b", "")], 2)[0], fd.PASS)
        self.assertEqual(fd.check_serial_ports([("a", "")], 2)[0], fd.WARN)
        self.assertEqual(fd.check_serial_ports([], 2)[0], fd.WARN)
        self.assertEqual(fd.check_serial_ports([], 2, "ImportError")[0], fd.WARN)

    def test_dialout(self):
        self.assertEqual(fd.check_dialout("dialout", ["dialout"], True)[0], fd.PASS)
        self.assertEqual(fd.check_dialout("dialout", ["adm"], True)[0], fd.FAIL)
        self.assertEqual(fd.check_dialout("dialout", None, True)[0], fd.SKIP)
        self.assertEqual(fd.check_dialout("dialout", ["adm"], False)[0], fd.SKIP)

    def test_udev(self):
        pats = {"esp32": ["10c4"], "realsense": ["8086"]}
        self.assertEqual(fd.check_udev({"f": "10c4 8086"}, pats, True)[0], fd.PASS)
        self.assertEqual(fd.check_udev({"f": "10c4"}, pats, True)[0], fd.WARN)
        self.assertEqual(fd.check_udev({}, pats, True)[0], fd.FAIL)
        self.assertEqual(fd.check_udev({}, pats, False)[0], fd.SKIP)

    def test_realsense_usb(self):
        self.assertEqual(fd.check_realsense_usb([("8086", 5000.0)], "8086", 5000, True)[0], fd.PASS)
        self.assertEqual(fd.check_realsense_usb([("8086", 480.0)], "8086", 5000, True)[0], fd.WARN)
        self.assertEqual(fd.check_realsense_usb([("1d6b", 5000.0)], "8086", 5000, True)[0], fd.WARN)
        self.assertEqual(fd.check_realsense_usb([("8086", None)], "8086", 5000, True)[0], fd.WARN)
        self.assertEqual(fd.check_realsense_usb(None, "8086", 5000, True)[0], fd.SKIP)

    def test_clock(self):
        self.assertEqual(fd.check_clock("yes\n", 0)[0], fd.PASS)
        self.assertEqual(fd.check_clock("no\n", 0)[0], fd.WARN)
        self.assertEqual(fd.check_clock(None, 0)[0], fd.SKIP)
        self.assertEqual(fd.check_clock("", 1)[0], fd.SKIP)

    def test_disk(self):
        self.assertEqual(fd.check_disk({"a": 9000.0}, 2000, 5000)[0], fd.PASS)
        self.assertEqual(fd.check_disk({"a": 9000.0, "b": 3000.0}, 2000, 5000)[0], fd.WARN)
        self.assertEqual(fd.check_disk({"a": 100.0}, 2000, 5000)[0], fd.FAIL)
        self.assertEqual(fd.check_disk({"a": None}, 2000, 5000)[0], fd.SKIP)

    def test_ram(self):
        self.assertEqual(fd.check_ram(8.0, 3, 6)[0], fd.PASS)
        self.assertEqual(fd.check_ram(4.0, 3, 6)[0], fd.WARN)
        self.assertEqual(fd.check_ram(2.0, 3, 6)[0], fd.FAIL)
        self.assertEqual(fd.check_ram(None, 3, 6)[0], fd.SKIP)

    def test_jetson(self):
        self.assertEqual(fd.check_jetson(dict(name="jetson", jetson="Orin Nano"))[0], fd.PASS)
        self.assertEqual(fd.check_jetson(dict(name="windows"))[0], fd.SKIP)

    def test_layout_uses_the_comparer(self):
        self.assertEqual(fd.check_layout({"markers": {1: {}}}, {}, lambda w, e: [])[0], fd.PASS)
        self.assertEqual(fd.check_layout({}, {}, lambda w, e: ["marker 1 moved"])[0], fd.FAIL)


class DoctorTests(tests.IsolatedTest):
    def setUp(self):
        super().setUp()
        self.cfg = load_config(profile="hardware")

    def run_doctor(self, **over):
        return fd.Doctor(self.cfg, good_env(**over)).run()

    def test_all_good_is_go(self):
        rep = self.run_doctor()
        self.assertTrue(rep.go, rep.render())
        self.assertEqual(rep.exit_code(), 0)
        self.assertTrue(rep.render().endswith("\nGO"))
        for line in rep.render().splitlines()[:-1]:
            self.assertRegex(line, r"^(PASS|WARN|FAIL|SKIP)  \w+: ")

    def test_one_fail_is_no_go(self):
        rep = self.run_doctor(groups=["adm"])
        self.assertFalse(rep.go)
        self.assertEqual(rep.exit_code(), 1)
        self.assertTrue(rep.render().endswith("\nNO-GO"))

    def test_warnings_stay_go(self):
        rep = self.run_doctor(usb=[("8086", 480.0)])
        self.assertTrue(rep.go)
        self.assertIn("WARN  realsense_usb", rep.render())

    def test_clock_can_be_made_a_fail(self):
        self.cfg["doctor"]["require_clock_sync"] = True
        self.assertFalse(self.run_doctor(timedate=("no\n", 0)).go)

    def test_windows_gives_skips_not_a_crash(self):
        rep = self.run_doctor(platform="win32", ros_dirs=[], environ={}, groups=None, udev={}, usb=None, timedate=(None, 0),
                              info=dict(name="windows", ram_gb=16.0))
        by = {r.name: r.status for r in rep.results}
        for name in ("ros2", "dialout", "udev", "realsense_usb", "clock", "jetson"):
            self.assertEqual(by[name], fd.SKIP, name)
        self.assertTrue(rep.go, rep.render())

    def test_real_host_never_crashes(self):
        rep = fd.Doctor(self.cfg, dict(good_env(), layout=({}, {}), comparer=good_layout_checker)).run()
        self.assertTrue(rep.results)

    def test_layout_with_obstacles_is_a_fail(self):
        """The real comparer (tools/zone_eval.check_brain_world) on a layout that holds a rock."""
        from zone_eval import check_brain_world
        exp = dict(W=9, H=5, markers={1: dict(x=1.0, y=1.0, facing_deg=0.0)})
        world = dict(W=9, H=5, markers={1: dict(x=1.0, y=1.0, facing_deg=0.0)}, obstacles=[dict(uid=1, kind="rock", x=2, y=2, r=0.2)])
        rep = self.run_doctor(layout=(world, exp), comparer=check_brain_world)
        self.assertFalse(rep.go)
        self.assertIn("obstacles", [r for r in rep.results if r.name == "layout"][0].reason)
        world["obstacles"] = []
        self.assertTrue(self.run_doctor(layout=(world, exp), comparer=check_brain_world).go)

    def test_layout_marker_mismatch_is_a_fail(self):
        from zone_eval import check_brain_world
        exp = dict(W=9, H=5, markers={1: dict(x=1.0, y=1.0, facing_deg=0.0)})
        world = dict(W=9, H=5, markers={1: dict(x=2.0, y=1.0, facing_deg=0.0)}, obstacles=[])
        self.assertFalse(self.run_doctor(layout=(world, exp), comparer=check_brain_world).go)

    def test_layout_error_is_reported_not_raised(self):
        def boom(w, e):
            raise RuntimeError("x")
        rep = self.run_doctor(comparer=boom)
        self.assertFalse(rep.go)

    def test_zones_arena_loaded_for_real_passes_the_layout_check(self):
        cfg = load_config(profile="hardware", overrides={"world": {"arena_file": "config/arena_2026_zones.yaml"}})
        from zone_eval import check_brain_world
        loaded, expected = fd.layout_inputs(cfg)
        self.assertEqual(check_brain_world(loaded, expected), [])


class NeverWritesTests(unittest.TestCase):
    def test_code_does_not_use_the_motor_classes_or_open_ports(self):
        import ast
        with open(fd.__file__, encoding="utf-8") as f:
            tree = ast.parse(f.read())
        used = set()
        for n in ast.walk(tree):                       # code only: docstrings and comments may name what the tool avoids
            if isinstance(n, ast.Name):
                used.add(n.id)
            elif isinstance(n, ast.Attribute):
                used.add(n.attr)
            elif isinstance(n, (ast.Import, ast.ImportFrom)):
                used.update(a.name.split(".")[-1] for a in n.names)
        for banned in ("MotorEsp32", "HardwareIO", "Serial", "open_link"):
            self.assertNotIn(banned, used)


if __name__ == "__main__":
    unittest.main()

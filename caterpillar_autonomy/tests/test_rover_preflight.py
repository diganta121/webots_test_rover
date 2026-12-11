"""tools/rover_preflight.py (read-only GO / NO-GO) and the main_real.py startup banner, tested with the fake boards of tests/fakes.py.

No real serial port is ever opened: the preflight gets an injected environment (port list, link factory, RealSense query, disk, environ).
The central test records every line that reached a fake port and asserts that it is the identify line and nothing else."""
import contextlib
import io
import os
import sys
import tempfile
import threading
import types
import unittest

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
import tests  # noqa: F401,E402  (keeps your real settings and data/ out of the tests)
from adapters.hardware import LineLink  # noqa: E402
from autonomy.config import load_config  # noqa: E402
from tests.fakes import FakeMechV2Link, FakeMotorLink  # noqa: E402
from tools import rover_preflight as rp  # noqa: E402

SECRET = "s3cr3t-token-value-0123456789"
FAST = {"probe_reset_wait_s": 0.05, "probe_reply_wait_s": 0.4}      # the real waits (1.8 s + 1.0 s) are for an ESP32 that resets on open


class FakeSensorLink(LineLink):
    """A fake LiDAR + IMU ESP32: answers HELLO,1 and streams a few scan / IMU lines. Records every line written to it."""

    def __init__(self):
        super().__init__("fake-sensor")
        self.cmds = []
        self.out_q = []
        self._lock = threading.Lock()
        self._stop = False

    def _open(self):
        with self._lock:
            self.out_q += [b"P,1,2,3\n"] * 5

    def _read(self):
        with self._lock:
            return self.out_q.pop(0) if self.out_q else b""

    def _write(self, data):
        for line in data.decode().splitlines():
            self.cmds.append(line)
            with self._lock:
                if line == "HELLO,1":
                    self.out_q += [b"HELLO_ACK,1,ESP32_SENSOR,1\n", b"CAPS,lidar=1,imu=1,imu_mode=IMUPLUS,fw=1\n"]

    def _close(self):
        self._stop = True


class SilentLink(LineLink):
    """A port with something on it that never answers (a Bluetooth serial port, a modem)."""

    def __init__(self):
        super().__init__("fake-silent")
        self.cmds = []

    def _open(self):
        pass

    def _read(self):
        return b""

    def _write(self, data):
        self.cmds += data.decode().splitlines()

    def _close(self):
        pass


class World:
    """Fake bench: `boards` maps a port name to a factory; every opened link is kept in `opened` so a test can see what was written to it."""

    def __init__(self, boards=None, realsense=(), free_mb=50000.0, environ=None, busy=()):
        self.boards, self.busy, self.opened = dict(boards or {}), set(busy), []
        self.realsense_names = list(realsense)
        self.env = rp.Env(ports=lambda: [(p, "fake") for p in self.boards],
                          open_link=self._open, realsense=lambda: list(self.realsense_names),
                          free_mb=lambda path: free_mb, environ=dict(environ or {}), sleep=__import__("time").sleep)

    def _open(self, spec, baud):
        if spec in self.busy:
            raise OSError(f"could not open port {spec!r}: PermissionError(13, 'Access is denied.')")
        link = self.boards[spec]().start()
        self.opened.append((spec, baud, link))
        return link

    def written(self):
        return [line for _, _, link in self.opened for line in link.cmds]


def run_pf(argv, world, overrides=None):
    args = rp.build_parser().parse_args(argv)
    pf = rp.Preflight(args, world.env)
    pf.ov.setdefault("preflight", {}).update(FAST)
    for k, v in (overrides or {}).items():
        pf.ov.setdefault(k, {}).update(v)
    return pf.run(), pf


def status(report, name):
    return [c.status for c in report.checks if c.name == name]


def motor():
    return FakeMotorLink()


def mech(limits=True):
    return lambda: FakeMechV2Link(load_config(profile="hardware", stage=6), limits_confirmed=limits)


class GoNoGoTests(unittest.TestCase):
    def test_go_with_fake_boards(self):
        w = World({"COM_M": motor, "COM_S": FakeSensorLink})
        rep, _ = run_pf(["--stage", "5", "--mode", "debug"], w)
        self.assertTrue(rep.go, rep.render())
        self.assertEqual(rep.exit_code(), 0)
        self.assertEqual(status(rep, "motor board"), [rp.OK])
        self.assertEqual(status(rep, "sensor board"), [rp.OK])
        text = rep.render()
        self.assertIn("RESULT: GO", text)
        self.assertIn("COM_M", text)
        self.assertIn("Wheels lifted + physical power cut-off within reach + E-STOP and RC CH5 tested", text)

    def test_no_go_without_any_board(self):
        w = World({})
        rep, _ = run_pf(["--stage", "5", "--mode", "debug"], w)
        self.assertFalse(rep.go)
        self.assertEqual(rep.exit_code(), 1)
        self.assertEqual(status(rep, "motor board"), [rp.FAIL])
        self.assertEqual(status(rep, "sensor board"), [rp.INFO])  # RPLIDAR is the hardware default; no sensor ESP32 is required
        self.assertIn("RESULT: NO-GO", rep.render())
        self.assertEqual(w.opened, [])                           # no ports, nothing opened

    def test_stage5_with_rplidar_only_needs_motor_board(self):
        rep, _ = run_pf(["--stage", "5", "--mode", "debug"], World({"COM_M": motor}))
        self.assertTrue(rep.go, rep.render())
        self.assertEqual(status(rep, "motor board"), [rp.OK])
        self.assertEqual(status(rep, "sensor board"), [rp.INFO])

    def test_stage0_needs_no_board(self):
        w = World({})
        rep, _ = run_pf(["--stage", "0", "--mode", "debug"], w)
        self.assertEqual(status(rep, "motor board"), [rp.INFO])
        self.assertTrue(rep.go, rep.render())

    def test_warn_only_still_goes(self):
        w = World({"COM_M": motor})
        rep, _ = run_pf(["--stage", "1"], w)                     # competition mode (robot.yaml default) + CALIBRATE placeholders: warnings
        self.assertTrue(rep.go, rep.render())
        self.assertEqual(rep.exit_code(), 0)
        self.assertEqual(status(rep, "autonomy.mode"), [rp.WARN])
        self.assertEqual(status(rep, "calibration"), [rp.WARN])
        self.assertTrue(rep.warns and not rep.fails)
        self.assertIn("RESULT: GO", rep.render())
        self.assertIn("--mode debug", rep.render())              # the recommendation names the flag

    def test_debug_mode_is_ok(self):
        rep, _ = run_pf(["--stage", "1", "--mode", "debug"], World({"COM_M": motor}))
        self.assertEqual(status(rep, "autonomy.mode"), [rp.OK])

    def test_silent_port_does_not_count_as_a_board(self):
        w = World({"COM_BT": SilentLink})
        rep, _ = run_pf(["--stage", "1", "--mode", "debug"], w)
        self.assertEqual(status(rep, "motor board"), [rp.FAIL])
        self.assertIn("no port answered", rep.render())
        self.assertFalse(rep.go)

    def test_busy_port_is_reported_not_crashed(self):
        w = World({"COM_M": motor}, busy={"COM_M"})
        rep, _ = run_pf(["--stage", "1", "--mode", "debug", "--motor-port", "COM_M"], w)
        self.assertFalse(rep.go)
        self.assertEqual(status(rep, "port COM_M"), [rp.WARN])
        self.assertIn("Access is denied", rep.render())

    def test_main_prints_and_returns_the_exit_code(self):
        for boards, code in (({"COM_M": motor}, 0), ({}, 1)):
            buf = io.StringIO()
            with contextlib.redirect_stdout(buf):
                rc = rp.main(["--stage", "1", "--mode", "debug"], World(boards).env)
            self.assertEqual(rc, code)
            self.assertIn("RESULT:", buf.getvalue())

    def test_no_probe_opens_nothing_and_says_so(self):
        w = World({"COM_M": motor})
        rep, _ = run_pf(["--stage", "1", "--mode", "debug", "--no-probe"], w)
        self.assertEqual(w.opened, [])
        self.assertIn("NOT verified", rep.render())
        self.assertEqual(status(rep, "motor board"), [rp.WARN])


class ReadOnlyTests(unittest.TestCase):
    def test_only_the_identify_line_reaches_a_port(self):
        w = World({"COM_M": motor, "COM_S": FakeSensorLink, "COM_X": mech(True), "COM_BT": SilentLink})
        rep, _ = run_pf(["--stage", "6", "--mode", "debug"], w)
        self.assertTrue(w.opened)
        self.assertEqual(len(w.opened) >= 4, True)
        for spec, baud, link in w.opened:
            self.assertTrue(link.cmds, f"{spec}: the identify line was never sent")
            self.assertEqual(set(link.cmds), {"HELLO,1"}, f"{spec} received something besides the identify line: {link.cmds}")
        self.assertEqual(set(w.written()), {"HELLO,1"})
        for bad in ("DRIVE", "STOP", "RC,", "ACTION", "JOINTS", "SPEED", "HOLD", "ENCRATE"):
            self.assertFalse(any(line.startswith(bad) for line in w.written()), bad)
        self.assertEqual(status(rep, "mechanism board"), [rp.OK])
        for _, _, link in w.opened:                              # the fake motor firmware never applied anything
            if isinstance(link, FakeMotorLink):
                self.assertEqual(link.applied, (0, 0))
                self.assertFalse(link.host_seen)

    def test_non_read_only_identify_line_is_refused_and_nothing_is_opened(self):
        w = World({"COM_M": motor})
        rep, _ = run_pf(["--stage", "1", "--mode", "debug"], w, overrides={"preflight": {"identify_line": "DRIVE,1,200,200"}})
        self.assertFalse(rep.go)
        self.assertEqual(w.opened, [])
        self.assertEqual(w.written(), [])
        self.assertEqual(status(rep, "board probe"), [rp.FAIL])
        self.assertIn("not read-only", rep.render())

    def test_identify_line_ok(self):
        for good in ("HELLO,1", "IDENT?", "HELLO"):
            self.assertTrue(rp.identify_line_ok(good), good)
        for bad in ("DRIVE,1,10,10", "STOP,1", "RC,1500,0,0", "HELLO,1\nDRIVE,1,10,10", "", None, "ACTION,1,DUMP", "hello,1"):
            self.assertFalse(rp.identify_line_ok(bad), repr(bad))

    def test_the_tool_does_not_call_a_motor_command_path(self):
        with open(rp.__file__, encoding="utf-8") as f:
            code = " ".join(line for line in f.read().splitlines() if not line.lstrip().startswith("#"))
        for name in ("MotorEsp32", "MechanismEsp32", "HardwareIO", "set_pwm", "emergency_stop", "send_joints", "apply"):
            self.assertNotIn(f"{name}(", code, f"{name} is a command path; the preflight must not call it")


class TokenTests(unittest.TestCase):
    def test_token_value_is_never_printed(self):
        w = World({"COM_M": motor}, environ={"CATERPILLAR_TOKEN": SECRET})
        rep, _ = run_pf(["--stage", "1", "--mode", "debug", "--host", "0.0.0.0"], w)
        self.assertEqual(status(rep, "token"), [rp.OK])
        self.assertNotIn(SECRET, rep.render())
        self.assertNotIn(SECRET, repr(rep.checks))
        buf = io.StringIO()
        with contextlib.redirect_stdout(buf):
            rp.main(["--stage", "1", "--mode", "debug"], World({"COM_M": motor}, environ={"CATERPILLAR_TOKEN": SECRET}).env)
        self.assertNotIn(SECRET, buf.getvalue())
        self.assertIn("CATERPILLAR_TOKEN is set", buf.getvalue())

    def test_missing_token_warns_only_when_a_listener_is_on_the_network(self):
        local, _ = run_pf(["--stage", "1", "--mode", "debug"], World({"COM_M": motor}))
        self.assertEqual(status(local, "token"), [rp.INFO])
        lan, _ = run_pf(["--stage", "1", "--mode", "debug", "--host", "0.0.0.0"], World({"COM_M": motor}))
        self.assertEqual(status(lan, "token"), [rp.WARN])
        self.assertTrue(lan.go)                                  # a warning, never a blocker

    def test_banner_never_prints_the_token(self):
        import main_real
        args = types.SimpleNamespace(autostart=False, record=False)
        os.environ["CATERPILLAR_TOKEN"] = SECRET
        try:
            cfg = load_config(profile="hardware", stage=0, overrides={"autonomy": {"mode": "debug"}})
            text = "\n".join(main_real.startup_banner(cfg, args, mode_from_flag=True))
        finally:
            del os.environ["CATERPILLAR_TOKEN"]
        self.assertNotIn(SECRET, text)
        self.assertIn("CATERPILLAR_TOKEN set", text)


class ConfigCheckTests(unittest.TestCase):
    def test_depth_on_a_webcam_is_inconsistent(self):
        rep, _ = run_pf(["--stage", "1", "--mode", "debug", "--depth"], World({"COM_M": motor}))
        self.assertEqual(status(rep, "camera source"), [rp.FAIL])
        self.assertFalse(rep.go)

    def test_realsense_missing_vs_present(self):
        argv = ["--stage", "1", "--mode", "debug", "--depth", "--camera-source", "realsense"]
        rep, _ = run_pf(argv, World({"COM_M": motor}))
        self.assertEqual(status(rep, "realsense"), [rp.FAIL])
        rep, _ = run_pf(argv, World({"COM_M": motor}, realsense=["Intel RealSense D435I"]))
        self.assertEqual(status(rep, "realsense"), [rp.OK])
        self.assertEqual(status(rep, "camera source"), [rp.OK])
        self.assertTrue(rep.go, rep.render())

    def test_realsense_is_optional_for_a_webcam_rover(self):
        rep, _ = run_pf(["--stage", "1", "--mode", "debug"], World({"COM_M": motor}))
        self.assertEqual(status(rep, "realsense"), [rp.INFO])

    def test_wheel_radius_typo_is_caught(self):
        rep, _ = run_pf(["--stage", "1", "--mode", "debug"], World({"COM_M": motor}), overrides={"robot": {"wheel_radius_m": 0.80}})
        self.assertEqual(status(rep, "config sanity"), [rp.FAIL])
        self.assertIn("wheel_radius_m", rep.render())

    def test_low_disk_fails_and_medium_disk_warns(self):
        rep, _ = run_pf(["--stage", "1", "--mode", "debug"], World({"COM_M": motor}, free_mb=300.0))
        self.assertEqual(status(rep, "disk"), [rp.FAIL])
        rep, _ = run_pf(["--stage", "1", "--mode", "debug"], World({"COM_M": motor}, free_mb=3000.0))
        self.assertEqual(status(rep, "disk"), [rp.WARN])
        self.assertTrue(rep.go)

    def test_python_version_and_required_module(self):
        rep, _ = run_pf(["--stage", "1", "--mode", "debug"], World({"COM_M": motor}), overrides={"preflight": {"min_python": [99, 0]}})
        self.assertEqual(status(rep, "python"), [rp.FAIL])
        rep, _ = run_pf(["--stage", "1", "--mode", "debug"], World({"COM_M": motor}), overrides={"preflight": {"modules_required": ["numpy", "no_such_module_xyz"]}})
        self.assertEqual(status(rep, "modules"), [rp.FAIL])
        self.assertIn("no_such_module_xyz", rep.render())

    def test_a_crashing_check_is_a_failed_check_not_a_crash(self):
        w = World({"COM_M": motor})
        w.env.free_mb = lambda path: 1 / 0
        rep, _ = run_pf(["--stage", "1", "--mode", "debug"], w)
        self.assertFalse(rep.go)
        self.assertIn("the check itself failed", rep.render())

    def test_calibrate_paths_walk(self):
        text = ("camera:\n  z_m: 0.3     # CALIBRATE: height\n  x_m: 0.0\n  yaw_deg: 0  # CALIBRATE\n"
                "imu:\n  fusion:    # noise priors CALIBRATE\n    q: 1\n"
                "profiles:\n  webots:\n    robot:\n      a: 1  # CALIBRATE\n  hardware:\n    robot:\n      track_width_m: 0.6  # CALIBRATE\n"
                "# CALIBRATE in a comment line only\n")
        self.assertEqual(rp.calibrate_paths(text, "CALIBRATE", "hardware"),
                         ["camera.z_m", "camera.yaw_deg", "imu.fusion", "robot.track_width_m"])

    def test_calibrated_value_leaves_the_warning(self):
        rep, _ = run_pf(["--stage", "1", "--mode", "debug"], World({"COM_M": motor}), overrides={"camera": {"yaw_deg": 1.5}})
        text = [c.detail for c in rep.checks if c.name == "calibration"][0]
        self.assertNotIn("camera.yaw_deg=", text)


class MechanismFlagTests(unittest.TestCase):
    def test_locked_board_warns_at_stage_6(self):
        rep, _ = run_pf(["--stage", "6", "--mode", "debug"], World({"COM_M": motor, "COM_S": FakeSensorLink, "COM_X": mech(False)}))
        self.assertEqual(status(rep, "mechanism limits"), [rp.WARN])
        self.assertIn("LOCKED", rep.render())
        self.assertTrue(rep.go, rep.render())                    # WARN, not a blocker

    def test_confirmed_board_is_ok(self):
        rep, _ = run_pf(["--stage", "6", "--mode", "debug"], World({"COM_M": motor, "COM_S": FakeSensorLink, "COM_X": mech(True)}))
        self.assertEqual(status(rep, "mechanism limits"), [rp.OK])

    def test_sketch_source_flag_is_read_from_the_declaration(self):
        rep, _ = run_pf(["--stage", "1", "--mode", "debug"], World({"COM_M": motor}))
        text = [c.detail for c in rep.checks if c.name == "mechanism limits"][0]
        self.assertIn("LIMITS_CONFIRMED = false", text)          # not the "set LIMITS_CONFIRMED = true" in the header comment


class StageFlagTests(unittest.TestCase):
    """main_real.py --stage 0 ran stage 6 when user_overrides.yaml said `stage: 6`: the saved stage beat the flag."""

    def test_explicit_stage_beats_the_saved_stage(self):
        d = tempfile.mkdtemp(prefix="cat_cfg_")
        with open(os.path.join(d, "user_overrides.yaml"), "w", encoding="utf-8") as f:
            f.write("hardware:\n  stage: 6\n")
        old = os.environ["CATERPILLAR_CONFIG_DIR"]
        os.environ["CATERPILLAR_CONFIG_DIR"] = d
        try:
            self.assertEqual(load_config(profile="hardware")["stage"], 6)                  # no flag: the saved stage applies
            cfg = load_config(profile="hardware", stage=0)
            self.assertEqual(cfg["stage"], 0)
            self.assertFalse(cfg["features"]["motion"])
            rep, _ = run_pf(["--stage", "0"], World({}))
            self.assertEqual(status(rep, "stage"), [rp.OK])
            rep, _ = run_pf([], World({}))
            self.assertEqual(status(rep, "stage"), [rp.WARN])
        finally:
            os.environ["CATERPILLAR_CONFIG_DIR"] = old


class BannerTests(unittest.TestCase):
    def banner(self, stage, mode=None, **kw):
        import main_real
        args = types.SimpleNamespace(autostart=kw.get("autostart", False), record=False)
        ov = {"autonomy": {"mode": mode}} if mode else {}
        cfg = load_config(profile="hardware", stage=stage, overrides=ov)
        return "\n".join(main_real.startup_banner(cfg, args, mode_from_flag=bool(mode)))

    def test_banner_shows_mode_stage_camera_lidar_dashboard(self):
        t = self.banner(0, "debug")
        for want in ("mode      : debug", "stage     : 0", "NOTHING MOVES", "camera    :", "lidar     : off", "dashboard : http://127.0.0.1:8765",
                     "token     : CATERPILLAR_TOKEN", "does not move until you press Start", "(--mode)"):
            self.assertIn(want, t)

    def test_banner_flags_autostart_and_competition(self):
        t = self.banner(1, "competition", autostart=True)
        self.assertIn("mode      : competition", t)
        self.assertIn("begins IMMEDIATELY", t)

    def test_mode_flag_reaches_the_config(self):
        from autonomy.cli_overrides import add_config_args, overrides_from_args
        import argparse
        ap = add_config_args(argparse.ArgumentParser())
        self.assertEqual(overrides_from_args(ap.parse_args(["--mode", "debug"]))["autonomy"], {"mode": "debug"})
        self.assertNotIn("autonomy", overrides_from_args(ap.parse_args([])))
        with self.assertRaises(SystemExit):
            with contextlib.redirect_stderr(io.StringIO()):
                ap.parse_args(["--mode", "yolo"])
        cfg = load_config(profile="hardware", stage=1, overrides=overrides_from_args(ap.parse_args(["--mode", "debug"])))
        self.assertEqual(cfg["autonomy"]["mode"], "debug")


if __name__ == "__main__":
    unittest.main()

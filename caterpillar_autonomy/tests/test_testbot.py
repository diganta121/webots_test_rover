"""The small test bot (robot.yaml bots.testbot): its own block, its own saved settings, never mixed with the rover's. python -m unittest tests.test_testbot"""
import os
import tempfile
import types
import unittest
from unittest import mock

import yaml

from tests import IsolatedTest
from autonomy.config import load_config, user_config_dir


def bot(name="testbot"):
    return mock.patch.dict(os.environ, {"CATERPILLAR_BOT": name})


class TestBotTests(IsolatedTest):
    def test_the_rover_is_untouched_by_the_bot_block(self):
        c = load_config(profile="hardware")
        self.assertEqual((c["bot"], c["lidar"]["kind"], c["memory"]["dir"]), ("", "rplidar", os.environ["CATERPILLAR_DATA_DIR"]))
        self.assertGreater(c["robot"]["width_m"], 0.4)
        self.assertTrue(c["competition"]["no_walls"], "the rover must never use walls, whatever the test bot may do")
        self.assertNotIn("bots", c)

    def test_the_bot_has_its_own_size_and_sensors_but_the_hardware_rules(self):
        with bot():
            c = load_config(profile="hardware")
        r = c["robot"]
        self.assertEqual((r["wheel_radius_m"], r["track_width_m"], r["length_m"], r["width_m"]), (0.025, 0.10, 0.30, 0.15))
        self.assertEqual((c["profile"], c["bot"], c["lidar"]["kind"], c["camera"]["source"]), ("hardware", "testbot", "delta2c", "webcam"))
        self.assertEqual((c["features"]["lidar"], c["features"]["encoders"], c["features"]["depth"], c["features"]["mechanism"]), (True, False, False, False))
        self.assertTrue(c["lidar"]["required"])                       # a dead LiDAR stops it: its only obstacle sensor

    def test_simulators_ignore_it_and_a_wrong_name_is_refused(self):
        with bot():
            self.assertEqual(load_config(profile="webots")["bot"], "")
        with bot("tesbot"), self.assertRaises(ValueError):
            load_config(profile="hardware")

    def test_saved_settings_stay_apart(self):
        with open(os.path.join(user_config_dir(), "user_overrides.yaml"), "w", encoding="utf-8") as f:
            yaml.safe_dump({"hardware": {"hardware": {"invert_turn": True}}, "testbot": {"hardware": {"pwm_min": 55}}}, f)
        from autonomy.app import App
        with bot():
            c = load_config(profile="hardware")
            App._persist(types.SimpleNamespace(cfg=c, profile="hardware"), "hardware.invert_left", True)
        self.assertEqual((c["hardware"]["invert_turn"], c["hardware"]["pwm_min"]), (False, 55))
        c = load_config(profile="hardware")
        self.assertEqual((c["hardware"]["invert_turn"], c["hardware"]["invert_left"], c["hardware"]["pwm_min"]), (True, False, 70))


class EstopTests(IsolatedTest):
    def test_start_does_not_release_the_estop(self):
        from autonomy.app import App
        from autonomy.sim.kinsim import SimIO
        c = load_config(profile="webots", stage=5, overrides={"dashboard": {"enabled": False}, "log": {"enabled": False}})
        app = App(c, SimIO(c), profile="webots")
        self.addCleanup(app.shutdown)
        app.command("estop")
        app.command("start")
        self.assertTrue(app.core.estop)
        self.assertFalse(app.core.mission.running)
        app.command("clear_estop")
        app.command("start")
        self.assertTrue(app.core.mission.running)


class PortTests(unittest.TestCase):
    def test_ports_that_do_not_exist_are_not_searched(self):
        from adapters.hardware import list_serial_ports
        P = lambda d, h: types.SimpleNamespace(device=d, hwid=h)            # noqa: E731
        ports = [P("/dev/ttyS0", "n/a"), P("/dev/ttyS4", "PNP0501"), P("/dev/ttyTHS1", "n/a"), P("/dev/ttyUSB0", "USB VID:PID=10C4:EA60"), P("COM7", "n/a")]
        with mock.patch("serial.tools.list_ports.comports", return_value=ports):
            self.assertEqual(list_serial_ports(), ["/dev/ttyS4", "/dev/ttyTHS1", "/dev/ttyUSB0", "COM7"])

    def test_the_camera_is_found_by_name_and_never_replaced_by_the_laptops(self):
        from adapters.hardware import find_camera
        d = tempfile.mkdtemp()
        for n, name, i in ((0, "Integrated Camera", 0), (1, "Integrated Camera", 1), (3, "USB Video: USB Video", 1), (2, "USB Video: USB Video", 0)):
            os.makedirs(os.path.join(d, f"video{n}"))
            for f, v in (("name", name), ("index", i)):
                with open(os.path.join(d, f"video{n}", f), "w", encoding="utf-8") as fh:
                    fh.write(f"{v}\n")
        self.assertEqual(find_camera("usb video", d), (2, ["Integrated Camera", "USB Video: USB Video"]))
        self.assertEqual(find_camera("FPV", d)[0], None)


if __name__ == "__main__":
    unittest.main()

"""`rover.sh up hw --nav explorer`: the config the nodes load on the REAL rover, checked on the dev machine (FIELD_TEST.md).

Nothing here opens a serial port, starts ROS or moves anything: `common.load_for("hw")` only reads the YAML (the hardware PROFILE, as the brain and
every node do), `params` renders the Nav2 template, and the bash checks run rover.sh only up to the lines that refuse (before any build or start).
Each test names what it protects. Python 3.10 compatible.
"""
import json
import os
import re
import shutil
import subprocess
import sys
import tempfile
import unittest

from tests import IsolatedTest

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
ROVER_SH = os.path.join(ROOT, "scripts", "rover.sh")
FIELD_FILE = os.path.join(ROOT, "config", "user_overrides.field.yaml")
PKG = os.path.join(ROOT, "ros2_ws", "src", "caterpillar_ros")
TEMPLATE = os.path.join(PKG, "config", "nav2_explorer.yaml")
ENV = "CATERPILLAR_OVERRIDES"

if PKG not in sys.path:
    sys.path.insert(0, PKG)
from caterpillar_ros import common, params  # noqa: E402


def read_text(path):
    with open(path, encoding="utf-8") as fh:
        return fh.read()


def switch_json(name):
    """The JSON rover.sh gives to --floor-map NAME, read from the script text (so the test needs no bash)."""
    text = read_text(ROVER_SH)
    m = re.search(r"\n\s*" + name + r"\)\s+printf '%s' '(\{.*?\})' ;;", text)
    if not m:
        raise AssertionError(f"floor_map_overrides has no '{name}' branch in rover.sh")
    return json.loads(m.group(1))


def git_bash():
    """A bash that does not start WSL (a Windows PC has C:\\Windows\\System32\\bash.exe, the WSL launcher: not used here)."""
    if os.name == "nt":
        path = r"C:\Program Files\Git\usr\bin\bash.exe"
        return path if os.path.isfile(path) else None
    return shutil.which("bash")


BASH = git_bash()


class HwConfigCase(IsolatedTest):
    """A temp settings dir that holds the rover's settings file (config/user_overrides.field.yaml, what FIELD_TEST.md tells you to copy)."""

    with_settings = True

    def setUp(self):
        super().setUp()
        self._saved = {k: os.environ.get(k) for k in (ENV, "CATERPILLAR_STACK")}
        os.environ["CATERPILLAR_STACK"] = ROOT
        os.environ.pop(ENV, None)
        self.cfg_dir = os.environ["CATERPILLAR_CONFIG_DIR"]
        if self.with_settings:
            shutil.copy(FIELD_FILE, os.path.join(self.cfg_dir, "user_overrides.yaml"))
        self.out = tempfile.mkdtemp(prefix="hwexp_")
        self.addCleanup(shutil.rmtree, self.out, True)

    def tearDown(self):
        for k, v in self._saved.items():
            if v is None:
                os.environ.pop(k, None)
            else:
                os.environ[k] = v
        super().tearDown()

    def load(self, overrides=None):
        if overrides is None:
            os.environ.pop(ENV, None)
        else:
            os.environ[ENV] = json.dumps(overrides)
        cfg, _ov, _lc = common.load_for("hw", -1)             # config only: no port, no device
        return cfg

    def render(self, cfg):
        """The Nav2 parameter file the explorer launch writes for this config."""
        path = params.fill_file(TEMPLATE, params.values(cfg, False), out_dir=self.out, blocks=params.explorer_blocks(cfg))
        return read_text(path)


class DefaultOnHardwareTests(HwConfigCase):
    """`up hw --nav explorer` with no --floor-map: what the profile and the settings file give."""

    def test_the_new_navigation_is_the_default_and_the_floor_map_steers(self):
        cfg = self.load()
        self.assertEqual(cfg["explorer"]["controller"], "pursuit")
        use = cfg["terrain"]["use"]
        self.assertTrue(cfg["terrain"]["enabled"])                                 # the map is built ...
        self.assertEqual((use["planner"], use["safety"], use["speed"]), (True, True, True))        # ... and steers, slows and stops (owner 2026-12-25)
        self.assertTrue(cfg["terrain"]["route"]["enabled"])
        self.assertFalse(cfg["memory"]["load_map"])                                # only what this run measured
        self.assertFalse(cfg["map3d"]["planner"]["enabled"])
        self.assertFalse(cfg["map3d"]["safety"]["stop"])

    def test_nodes_see_the_range_sensor_and_the_settings_of_the_field_file(self):
        cfg = self.load()
        self.assertEqual(params.range_sensors(cfg), (True, False))                 # RealSense only (the field file)
        self.assertEqual(cfg["stage"], 6)
        self.assertEqual(cfg["explorer"]["odom_source"], "fused")
        self.assertFalse(cfg["rockmap"]["enabled"])                                # bad results in Webots: stay off
        self.assertFalse(cfg["jam"]["enabled"])
        self.assertFalse(cfg["features"]["mechanism"])                              # the arm stays off
        self.assertEqual(cfg["robot"]["v_max_mps"], 0.15)

    def test_what_the_webots_runs_needed_is_on(self):
        cfg = self.load()
        for on in (cfg["ekf"]["tag_heading"]["enabled"], cfg["odometry"]["fuse"]["steer"], cfg["vo"]["use_for_odometry"],
                   cfg["explorer"]["ladder"]["stand"]["enabled"], cfg["safety"]["sweep"]["enabled"], cfg["mission"]["zones"]["limits"]["bank"],
                   cfg["lanes"]["enabled"], cfg["ekf"]["redraw_stuck_s"], cfg["ekf"]["tag_heading"]["drift_from_tags"]):      # owner 2026-12-26: useful in the simulator = on
            self.assertTrue(on)

    def test_blocks_and_rendered_nav2_file_are_smac_and_pure_pursuit_on_the_floor_layer(self):
        cfg = self.load()
        self.assertEqual(params.explorer_blocks(cfg), {"pursuit", "terrain", "depth", "nolidar", "cleanmap"})
        self.assertTrue(params.terrain_layer_on(cfg))
        self.assertEqual(params.plan_frame(cfg), "odom")
        text = self.render(cfg)
        self.assertIn('plugin: "nav2_smac_planner::SmacPlanner2D"', text)                    # the two names FIELD_TEST.md tells you to look for in ros.log
        self.assertIn('plugin: "nav2_regulated_pure_pursuit_controller::RegulatedPurePursuitController"', text)
        self.assertNotIn('plugin: "dwb_core::DWBLocalPlanner"', text)
        self.assertIn("terrain_layer:", text)
        self.assertIn("allow_reversing: false", text)

    def test_the_rendering_does_not_depend_on_ros_or_a_device(self):
        # a second render of the same config must not change anything (no hidden state, no port, no home folder write)
        cfg = self.load()
        self.assertEqual(self.render(cfg), self.render(cfg))

    def test_rendered_speeds_come_from_the_rover_not_the_template(self):
        cfg = self.load()
        text = self.render(cfg)
        self.assertEqual(cfg["robot"]["v_max_mps"], 0.15)
        self.assertIn("desired_linear_vel: 0.150", text)


class SwitchTests(HwConfigCase):
    """--floor-map record | steer: the JSON rover.sh puts into CATERPILLAR_OVERRIDES, applied by common.load_for on top of everything else."""

    def test_record_takes_the_wheel_from_the_floor_map(self):
        rec = self.load(switch_json("record"))
        self.assertEqual(rec["terrain"]["use"], {"planner": False, "safety": False, "speed": False})
        self.assertFalse(rec["terrain"]["route"]["enabled"])
        self.assertTrue(rec["terrain"]["enabled"])
        self.assertEqual(params.explorer_blocks(rec), {"pursuit", "noterrain", "depth", "nolidar", "rawmap"})
        self.assertEqual(params.plan_frame(rec), "map")                            # RTAB-Map's grid is the global static layer

    def test_steer_turns_on_the_floor_map_the_route_and_the_pursuit_controller(self):
        cfg = self.load(switch_json("steer"))
        self.assertEqual(cfg["explorer"]["controller"], "pursuit")
        self.assertEqual(cfg["explorer"]["odom_source"], "fused")                  # the floor map layer is in odom = the arena frame only then
        self.assertTrue(cfg["terrain"]["enabled"])
        self.assertEqual(cfg["terrain"]["use"], {"planner": True, "safety": True, "speed": True})
        self.assertTrue(cfg["terrain"]["route"]["enabled"])
        self.assertTrue(params.terrain_layer_on(cfg))
        self.assertEqual(params.plan_frame(cfg), "odom")
        self.assertEqual(params.explorer_blocks(cfg), {"pursuit", "terrain", "depth", "nolidar", "cleanmap"})
        text = self.render(cfg)
        self.assertIn("terrain_layer:", text)
        self.assertIn("RegulatedPurePursuitController", text)

    def test_steer_beats_a_settings_file_that_says_record(self):
        # even when the rover's own settings file asks for odom_source raw and the old controller, the switch wins for this run
        text = read_text(FIELD_FILE).replace("    odom_source: fused", "    odom_source: raw\n    controller: dwb")
        with open(os.path.join(self.cfg_dir, "user_overrides.yaml"), "w", encoding="utf-8") as fh:
            fh.write(text)
        self.assertEqual(self.load()["explorer"]["controller"], "dwb")
        cfg = self.load(switch_json("steer"))
        self.assertEqual((cfg["explorer"]["controller"], cfg["explorer"]["odom_source"]), ("pursuit", "fused"))

    def test_the_switch_is_off_again_without_the_variable(self):
        self.load(switch_json("record"))
        cfg = self.load()
        self.assertEqual(cfg["terrain"]["use"], {"planner": True, "safety": True, "speed": True})
        self.assertTrue(cfg["terrain"]["route"]["enabled"])

    def test_steer_without_the_depth_camera_cannot_steer(self):
        # LiDAR only: no floor map is built, so the layer is off and rover.sh refuses the start (explorer_summary exit 1)
        cfg = self.load(dict(switch_json("steer"), depth={"enabled": False}, features={"lidar": True}))
        self.assertFalse(params.terrain_layer_on(cfg))
        self.assertTrue(params.lidar_only(cfg))

    def test_the_two_switch_values_are_json_objects_of_known_keys(self):
        base = self.load()
        for name in ("record", "steer"):
            ov = switch_json(name)
            self.assertEqual(set(ov) - {"explorer", "terrain"}, set(), name)
            for key in ov["terrain"].get("use", {}):
                self.assertIn(key, base["terrain"]["use"])


class OldSetupTests(HwConfigCase):
    """One key brings the old navigation back: explorer.controller: dwb in the settings file."""

    def test_dwb_key_in_the_settings_file_gives_navfn_and_dwb(self):
        text = read_text(FIELD_FILE).replace("    odom_source: fused", "    odom_source: fused\n    controller: dwb")
        with open(os.path.join(self.cfg_dir, "user_overrides.yaml"), "w", encoding="utf-8") as fh:
            fh.write(text)
        cfg = self.load()
        self.assertEqual(cfg["explorer"]["controller"], "dwb")
        self.assertEqual(params.explorer_blocks(cfg), {"dwb", "noterrain", "depth", "nolidar", "rawmap"})
        out = self.render(cfg)
        self.assertIn("nav2_navfn_planner::NavfnPlanner", out)
        self.assertIn('primary_controller: "dwb_core::DWBLocalPlanner"', out)      # inside the rotation shim
        self.assertNotIn('plugin: "nav2_smac_planner', out)
        self.assertNotIn('plugin: "nav2_regulated_pure_pursuit', out)


class NoSettingsFileTests(HwConfigCase):
    with_settings = False

    def test_a_fresh_checkout_has_no_range_sensor_and_the_explorer_says_so(self):
        # profiles.hardware leaves depth and the LiDAR off: the settings file (depth.enabled) is a REQUIRED part of the start
        cfg = self.load()
        self.assertEqual(params.range_sensors(cfg), (False, False))
        with self.assertRaises(ValueError) as cm:
            params.explorer_blocks(cfg)
        self.assertIn("depth.enabled", str(cm.exception))


class RoverShTests(unittest.TestCase):
    def test_lf_line_endings_and_a_floor_map_option(self):
        with open(ROVER_SH, "rb") as fh:
            raw = fh.read()
        self.assertNotIn(b"\r", raw)
        self.assertIn(b"--floor-map", raw)

    def test_the_stale_message_says_what_to_type(self):
        text = read_text(ROVER_SH)
        self.assertIn("cd $STACK_DIR && bash scripts/rover.sh build", text)         # behaviour of the check itself: tests/test_zone_slots.py

    def test_powershell_passes_the_option_on(self):
        text = read_text(os.path.join(ROOT, "scripts", "rover.ps1"))
        self.assertIn("$FloorMap", text)
        self.assertIn("'--floor-map'", text)

    @unittest.skipIf(BASH is None, "no bash that is not WSL")
    def test_bash_syntax(self):
        r = subprocess.run([BASH, "-n", ROVER_SH.replace("\\", "/")], capture_output=True, text=True, timeout=60, stdin=subprocess.DEVNULL)
        self.assertEqual(r.returncode, 0, r.stderr)

    def run_up(self, *args, config_dir=None):
        env = dict(os.environ)
        env.pop(ENV, None)
        if config_dir is not None:
            env["CATERPILLAR_CONFIG_DIR"] = config_dir
        r = subprocess.run([BASH, ROVER_SH.replace("\\", "/"), "up", *args], capture_output=True, text=True, timeout=60, env=env,
                           stdin=subprocess.DEVNULL)
        return r.returncode, r.stdout + r.stderr

    @unittest.skipIf(BASH is None, "no bash that is not WSL")
    def test_the_function_gives_the_same_json_as_the_script_text(self):
        for name in ("record", "steer"):
            script = f'source "{ROVER_SH.replace(chr(92), "/")}"\nfloor_map_overrides {name}\n'
            r = subprocess.run([BASH, "-c", script], capture_output=True, text=True, timeout=60, stdin=subprocess.DEVNULL)
            self.assertEqual(json.loads(r.stdout), switch_json(name))
        r = subprocess.run([BASH, "-c", f'source "{ROVER_SH.replace(chr(92), "/")}"\nfloor_map_overrides bogus; echo "rc=$?"'],
                           capture_output=True, text=True, timeout=60, stdin=subprocess.DEVNULL)
        self.assertIn("rc=1", r.stdout)

    @unittest.skipIf(BASH is None, "no bash that is not WSL")
    def test_refusals_happen_before_anything_is_built_or_started(self):
        empty = tempfile.mkdtemp(prefix="hwexp_cfg_")
        self.addCleanup(shutil.rmtree, empty, True)
        rc, out = self.run_up("hw", "--nav", "explorer", "--floor-map", "bogus")
        self.assertEqual(rc, 2)
        self.assertIn("must be record or steer", out)
        rc, out = self.run_up("hw", "--nav", "native", "--floor-map", "steer")
        self.assertEqual(rc, 2)
        self.assertIn("needs --nav explorer", out)
        rc, out = self.run_up("hw", "--nav", "explorer", "--allow-stale")
        self.assertEqual(rc, 2)
        self.assertIn("not allowed on the real rover", out)
        self.assertIn("scripts/rover.sh build", out)
        rc, out = self.run_up("hw", "--nav", "explorer", config_dir=empty)         # no settings file
        self.assertEqual(rc, 2)
        self.assertIn("cp -n config/user_overrides.field.yaml config/user_overrides.yaml", out)

    @unittest.skipIf(BASH is None, "no bash that is not WSL")
    def test_the_variable_and_the_option_cannot_both_be_set(self):
        env = dict(os.environ, **{ENV: "{}"})
        r = subprocess.run([BASH, ROVER_SH.replace("\\", "/"), "up", "sim", "--nav", "explorer", "--floor-map", "record"], capture_output=True, text=True,
                           timeout=60, env=env, stdin=subprocess.DEVNULL)
        self.assertEqual(r.returncode, 2)
        self.assertIn("CATERPILLAR_OVERRIDES", r.stdout + r.stderr)


class DefaultNavTests(unittest.TestCase):
    """The Nav2 stack on the floor map is what starts when nobody says otherwise (owner, 2026-12-25)."""

    def test_the_default_is_the_explorer_everywhere(self):
        root = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
        with open(os.path.join(root, "scripts", "rover.sh"), encoding="utf-8") as fh:
            sh = fh.read()
        with open(os.path.join(root, "scripts", "rover.ps1"), encoding="utf-8-sig") as fh:
            ps = fh.read()
        self.assertIn("local nav=explorer ", sh)
        self.assertIn("[string]$Nav = 'explorer'", ps)
        from autonomy.config import load_config
        self.assertEqual(load_config(profile="webots")["explorer"]["controller"], "pursuit")

    def test_zone_eval_drives_with_the_same_settings_as_rover_sh(self):
        import json
        import re
        root = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
        with open(os.path.join(root, "scripts", "rover.sh"), encoding="utf-8") as fh:
            steer = json.loads(re.search(r"steer\)\s+printf '%s' '(.*?)'", fh.read())[1])
        sys.path.insert(0, os.path.join(root, "tools"))
        import zone_eval
        self.assertEqual(zone_eval.STEER, steer)


if __name__ == "__main__":
    unittest.main()

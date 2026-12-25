"""Run slots and the stale-build check (docs/PLAN_STRATEGY.md Task C): tools/zone_eval.py --slot N and scripts/rover.sh.

Pure parts run everywhere. The bash parts run `scripts/rover.sh` functions in bash (WSL distro `zone_eval.distro` on Windows) against throw-away
folders and harmless `sleep` processes started here; nothing starts a stack, Webots or touches a real run. They skip when no bash is available.
"""
import os
import shutil
import subprocess
import sys
import tempfile
import unittest

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(ROOT, "tools"))
import tests  # noqa: F401,E402
import zone_eval as Z  # noqa: E402
from autonomy.config import load_config  # noqa: E402

ROVER_SH = os.path.join(ROOT, "scripts", "rover.sh")
ZC = Z.zone_cfg()


def all_ports(plan):
    return [plan["dashboard"], plan["webots"], *plan["link"].values()]


class PlanTests(unittest.TestCase):
    def setUp(self):
        self.cfg = load_config(profile="webots")

    def test_slot_zero_is_the_config_as_it_is(self):
        plan = Z.slot_plan(self.cfg, 0)
        self.assertEqual(plan["dashboard"], self.cfg["dashboard"]["port"])
        self.assertEqual(plan["link"], self.cfg["ros"]["link"]["ports"])
        self.assertEqual(plan["domain"], self.cfg["ros"]["domain_id"])
        self.assertEqual(Z.slot_overrides(plan), {})
        self.assertIsNone(Z.slot_run_config(plan))

    def test_the_slots_share_no_port_and_no_domain(self):
        n_slots = int(ZC["parallel_max"]) + 1                                # one more than run at once: slot 0 may be left to somebody else
        plans = [Z.slot_plan(self.cfg, n) for n in range(n_slots)]
        ports = [p for plan in plans for p in all_ports(plan)]
        self.assertEqual(len(ports), len(set(ports)))
        self.assertEqual(len({plan["domain"] for plan in plans}), n_slots)

    def test_brain_and_webots_get_the_same_ports(self):
        plan = Z.slot_plan(self.cfg, 1)
        ov = Z.slot_overrides(plan)
        got = load_config(profile="webots", overrides=ov)                    # the config both sides build from the same overrides JSON
        self.assertEqual(got["dashboard"]["port"], plan["dashboard"])
        self.assertEqual(got["ros"]["link"]["ports"], plan["link"])
        self.assertNotEqual(plan["link"], self.cfg["ros"]["link"]["ports"])

    def test_webots_gets_its_own_port_flag(self):
        rc = Z.slot_run_config(Z.slot_plan(self.cfg, 2))
        port = Z.WEBOTS_BASE_PORT + 2 * ZC["slot_webots_step"]
        for key in ("flags", "flags_render"):
            self.assertEqual([f for f in rc[key] if f.startswith("--port")], [f"--port={port}"])
        self.assertFalse(any(f.startswith("--port") for f in load_config(profile="webots")["webots_run"]["flags"]))   # the shared config is not edited

    def test_absurd_slot_is_refused(self):
        with self.assertRaises(SystemExit):
            Z.slot_plan(self.cfg, 5000)
        with self.assertRaises(SystemExit):
            Z.slot_plan(self.cfg, -1)


class EnvTests(unittest.TestCase):
    def test_without_a_slot_nothing_is_added(self):
        env = Z.brain_env("{}", os.path.join(tempfile.gettempdir(), "x"))
        self.assertNotIn("CATERPILLAR_SLOT", {k for k in env if k not in os.environ})
        if os.name == "nt":
            self.assertNotIn("CATERPILLAR_SLOT", env["WSLENV"].split(":"))

    def test_slot_and_domain_reach_the_brain_and_the_down_command(self):
        plan = Z.slot_plan(load_config(profile="webots"), 2)
        env = Z.brain_env("{}", os.path.join(tempfile.gettempdir(), "x"), plan)
        self.assertEqual((env["CATERPILLAR_SLOT"], env["ROS_DOMAIN_ID"]), ("2", str(plan["domain"])))
        if os.name == "nt":
            names = [p.split("/")[0] for p in env["WSLENV"].split(":")]
            for k in ("CATERPILLAR_OVERRIDES", "CATERPILLAR_LOG_DIR", Z.RTAB_DB_ENV, "CATERPILLAR_SLOT", "ROS_DOMAIN_ID"):
                self.assertIn(k, names)

    def test_two_slots_get_different_rtab_databases_and_logs(self):
        cfg = load_config(profile="webots")
        a = Z.brain_env("{}", os.path.join(tempfile.gettempdir(), "a"), Z.slot_plan(cfg, 0))
        b = Z.brain_env("{}", os.path.join(tempfile.gettempdir(), "b"), Z.slot_plan(cfg, 1))
        self.assertNotEqual(a[Z.RTAB_DB_ENV], b[Z.RTAB_DB_ENV])
        self.assertNotEqual(a["CATERPILLAR_LOG_DIR"], b["CATERPILLAR_LOG_DIR"])


class RefusalTests(unittest.TestCase):
    def setUp(self):
        self.plan = Z.slot_plan(load_config(profile="webots"), 1)

    def test_free_ports_and_memory_start(self):
        self.assertEqual(Z.slot_refusals(self.plan, True, ZC, is_listening=lambda h, p: False, free_mb=lambda: 99999), [])

    def test_a_dashboard_that_answers_refuses(self):
        bad = Z.slot_refusals(self.plan, False, ZC, is_listening=lambda h, p: p == self.plan["dashboard"], free_mb=lambda: 99999)
        self.assertEqual(len(bad), 1)
        self.assertIn(str(self.plan["dashboard"]), bad[0])
        self.assertIn("poll", bad[0])

    def test_slot_zero_dashboard_is_checked_without_the_option(self):
        plan = Z.slot_plan(load_config(profile="webots"), 0)
        bad = Z.slot_refusals(plan, False, ZC, is_listening=lambda h, p: p == plan["dashboard"], free_mb=lambda: 0)
        self.assertEqual(len(bad), 1)                                        # memory is not looked at without --slot

    def test_a_link_port_and_the_webots_port_refuse(self):
        busy = {self.plan["link"]["base"], self.plan["webots"]}
        self.assertEqual(len(Z.slot_refusals(self.plan, False, ZC, is_listening=lambda h, p: p in busy, free_mb=lambda: 99999)), 2)

    def test_little_memory_refuses_only_with_a_slot(self):
        self.assertEqual(len(Z.slot_refusals(self.plan, True, ZC, is_listening=lambda h, p: False, free_mb=lambda: ZC["slot_min_free_mb"] - 1)), 1)
        self.assertEqual(Z.slot_refusals(self.plan, False, ZC, is_listening=lambda h, p: False, free_mb=lambda: 1), [])


def rows(spec):
    """spec: (t, x, y, v, w) -> score rows with the fields jam_stats reads."""
    return [dict(t=t, truth=[x, y, 0.0], cmd=dict(v=v, w=w)) for t, x, y, v, w in spec]


class JamTests(unittest.TestCase):
    def test_driving_against_a_rock_for_five_seconds_is_one_jam(self):
        spec = [(0.0, 0, 0, 0.3, 0), *[(t, 1.0, 0.0, 0.3, 0) for t in range(1, 7)], (7.0, 1.5, 0.0, 0.3, 0)]
        r = Z.jam_stats(rows(spec), ZC)
        self.assertEqual((r["jams"], r["jam_s"]), (1, 5.0))
        self.assertEqual(r["jam_max_s"], 5.0)

    def test_standing_without_a_command_or_moving_is_no_jam(self):
        self.assertEqual(Z.jam_stats(rows([(t, 0, 0, 0.0, 0.0) for t in range(10)]), ZC)["jams"], 0)       # a hold
        self.assertEqual(Z.jam_stats(rows([(t, 0.3 * t, 0, 0.3, 0.0) for t in range(10)]), ZC)["jams"], 0)  # moving

    def test_a_short_stop_is_not_counted_and_two_jams_are_two(self):
        short = [(0.0, 0, 0, 0.3, 0), (1.0, 0, 0, 0.3, 0), (1.5, 0.2, 0, 0.3, 0)]
        self.assertEqual(Z.jam_stats(rows(short), ZC)["jams"], 0)
        two = [(0, 0, 0, .3, 0), (1, 0, 0, .3, 0), (2, 0, 0, .3, 0), (3, 0, 0, .3, 0), (4, 1, 0, .3, 0), (5, 1, 0, .3, 0), (6, 1, 0, .3, 0), (7, 1, 0, .3, 0), (8, 1, 0, .3, 0)]
        r = Z.jam_stats(rows(two), ZC)
        self.assertEqual((r["jams"], r["jam_max_s"]), (2, 4.0))

    def test_empty_run(self):
        self.assertEqual(Z.jam_stats([], ZC), dict(jams=0, jam_s=0.0, jam_max_s=0.0))


# ------------------------------------------------------------------------------------------------ bash parts
def bash_argv(script_path):
    if os.name != "nt":
        return ["bash", script_path]
    return ["wsl", "-d", ZC["distro"], "--", "bash", Z.win_to_wsl(script_path)]


def to_shell(path):
    return Z.win_to_wsl(path) if os.name == "nt" else path


def have_bash():
    try:
        probe = ["bash", "-c", "command -v python3 pgrep sed tr"] if os.name != "nt" else ["wsl", "-d", ZC["distro"], "--", "bash", "-c", "command -v python3 pgrep sed tr"]
        return subprocess.run(probe, capture_output=True, timeout=60).returncode == 0
    except (OSError, subprocess.TimeoutExpired):
        return False


HAVE_BASH = have_bash()


def run_script(tmp, text, name="t.sh", timeout=120):
    path = os.path.join(tmp, name)
    with open(path, "w", newline="\n") as fh:                            # LF: bash reads it
        fh.write(text)
    return subprocess.run(bash_argv(path), capture_output=True, text=True, timeout=timeout)


@unittest.skipUnless(HAVE_BASH, "no bash with python3 / pgrep (WSL distro zone_eval.distro on Windows)")
class BashTests(unittest.TestCase):
    def setUp(self):
        self.tmp = tempfile.mkdtemp(prefix="zslots_")
        self.addCleanup(shutil.rmtree, self.tmp, True)

    def test_syntax(self):
        r = subprocess.run(bash_argv(ROVER_SH)[:-1] + ["-n", to_shell(ROVER_SH)], capture_output=True, text=True)
        self.assertEqual(r.returncode, 0, r.stderr)

    def test_the_file_keeps_lf_line_endings(self):
        self.assertNotIn(b"\r", open(ROVER_SH, "rb").read())

    def test_slot_names_the_run_folder_and_domain(self):
        out = run_script(self.tmp, f'source {to_shell(ROVER_SH)}\necho "$SLOT $RUN_DIR $WEBOTS_PID_FILE $ROS_DOMAIN_ID"\n')
        self.assertEqual(out.returncode, 0, out.stderr)
        s0 = out.stdout.split()
        self.assertEqual(s0[0], "0")
        self.assertFalse(s0[1].endswith("_slot0"))
        self.assertEqual(s0[3], "42")
        out = run_script(self.tmp, f'export CATERPILLAR_SLOT=2\nsource {to_shell(ROVER_SH)}\necho "$SLOT $RUN_DIR $WEBOTS_PID_FILE $ROS_DOMAIN_ID"\n')
        s2 = out.stdout.split()
        self.assertEqual((s2[0], s2[3]), ("2", "44"))
        self.assertTrue(s2[1].endswith("_slot2") and s2[2].endswith("webots_slot2.pid"), out.stdout)

    def test_a_bad_slot_is_refused(self):
        out = run_script(self.tmp, f'export CATERPILLAR_SLOT=x1\nsource {to_shell(ROVER_SH)}\necho reached\n')
        self.assertEqual(out.returncode, 2)
        self.assertNotIn("reached", out.stdout)

    def test_down_in_one_slot_leaves_the_other_slots_processes_alone(self):
        name = f"zslotproc_{os.getpid()}"
        # a driver FILE per slot: a `bash -c '...'` command line would itself match the pattern (it contains it) and be counted as a process of the run
        run_text = "\n".join([f"source {to_shell(ROVER_SH)}", f"NAME_PATTERNS=({name})", f"ALIVE_PATTERN='{name}'",
                             'echo "mine: $(slot_pids | sort -n | paste -sd, -)"', "kill_slot", ""])
        with open(os.path.join(self.tmp, "drv.sh"), "w", newline="\n") as fh:
            fh.write(run_text)
        script = f"""
env -u CATERPILLAR_SLOT bash -c "exec -a {name} sleep 120" & P_UNSET=$!
CATERPILLAR_SLOT=0 bash -c "exec -a {name} sleep 120" & P_ZERO=$!
CATERPILLAR_SLOT=1 bash -c "exec -a {name} sleep 120" & P_ONE=$!
CATERPILLAR_SLOT=2 bash -c "exec -a {name} sleep 120" & P_TWO=$!
sleep 1
alive() {{ kill -0 "$1" 2>/dev/null && echo alive || echo dead; }}
cleanup() {{ kill $P_UNSET $P_ZERO $P_ONE $P_TWO 2>/dev/null; }}
trap cleanup EXIT
run_slot() {{ CATERPILLAR_SLOT=$1 bash {to_shell(os.path.join(self.tmp, "drv.sh"))}; sleep 1; }}
echo "before: $(alive $P_UNSET) $(alive $P_ZERO) $(alive $P_ONE) $(alive $P_TWO)"
run_slot 1
echo "after slot 1: $(alive $P_UNSET) $(alive $P_ZERO) $(alive $P_ONE) $(alive $P_TWO)"
run_slot 0
echo "after slot 0: $(alive $P_UNSET) $(alive $P_ZERO) $(alive $P_ONE) $(alive $P_TWO)"
echo "pids $P_UNSET $P_ZERO $P_ONE $P_TWO"
"""
        out = run_script(self.tmp, script)
        lines = out.stdout.splitlines()
        self.assertIn("before: alive alive alive alive", lines, out.stdout + out.stderr)
        self.assertIn("after slot 1: alive alive dead alive", lines, out.stdout + out.stderr)       # only slot 1 died
        self.assertIn("after slot 0: dead dead dead alive", lines, out.stdout + out.stderr)         # unset counts as slot 0; slot 2 still runs
        pids = [ln for ln in lines if ln.startswith("pids")][0].split()[1:]
        mine1 = [ln for ln in lines if ln.startswith("mine:")][0]
        self.assertEqual(mine1, f"mine: {pids[2]}")                                                  # slot 1 saw exactly its own process

    def test_down_leaves_the_shell_that_called_it_alone(self):
        """Native Ubuntu 2026-12-25: `down` killed the terminal command it was typed in, because that command line contained "rtabmap"."""
        name = f"catsim_{os.getpid()}"
        with open(os.path.join(self.tmp, "drv2.sh"), "w", newline="\n") as fh:
            fh.write("\n".join([f"source {to_shell(ROVER_SH)}", f"ALIVE_PATTERN='{name}'", "kill_slot", ""]))
        r = run_script(self.tmp, f"""
env -u CATERPILLAR_SLOT bash -c "exec -a {name} sleep 60" & P=$!
sleep 1
bash -c 'bash {to_shell(os.path.join(self.tmp, "drv2.sh"))}; sleep 1; echo "caller of {name} lives"'
kill -0 $P 2>/dev/null && echo "run alive" || echo "run dead"
kill $P 2>/dev/null
true
""")
        self.assertIn(f"caller of {name} lives", r.stdout, r.stderr)
        self.assertIn("run dead", r.stdout)

    # --- output of an older colcon run
    def test_leftovers_of_another_build_are_named(self):
        def leftovers(home, link, py):
            b = os.path.join(tempfile.mkdtemp(dir=self.tmp), "build")
            d = os.path.join(b, "p1", "ament_cmake_python", "p1")
            os.makedirs(d)
            with open(os.path.join(b, "p1", "CMakeCache.txt"), "w", newline="\n") as fh:
                fh.write(f"CMAKE_HOME_DIRECTORY:INTERNAL={home}\nAMENT_CMAKE_SYMLINK_INSTALL:BOOL={link}\n")
            if py == "folder":
                os.makedirs(os.path.join(d, "p1"))
            else:
                os.symlink(d, os.path.join(d, "p1"))
            r = run_script(self.tmp, f"source {to_shell(ROVER_SH)}\nbuild_leftovers {to_shell(b)} /ws/src\n")
            self.assertEqual(r.returncode, 0, r.stderr)
            return r.stdout.strip()
        self.assertEqual(leftovers("/ws/src/p1", "OFF", "folder"), "")                # a normal build: colcon copies, so a folder is right
        self.assertIn("a link is expected", leftovers("/ws/src/p1", "1", "folder"))
        self.assertIn("was made for /old/src/p1", leftovers("/old/src/p1", "OFF", "folder"))
        if os.name != "nt":
            self.assertEqual(leftovers("/ws/src/p1", "1", "link"), "")

    # --- stale build
    def make_tree(self, root):
        """A colcon-like pair: src/p1 (ament_python) and install/p1 with copies made as colcon does (the entry script is generated, not a copy)."""
        files = {"src/p1/package.xml": "<package/>\n", "src/p1/setup.py": "setup()\n", "src/p1/p1/__init__.py": "",
                 "src/p1/p1/node.py": "#!/usr/bin/env python3\nprint(1)\n", "src/p1/config/a.yaml": "a: 1\n", "src/p1/launch/x.launch.py": "x = 1\n",
                 "src/p1/config/NOTES.md": "never installed\n", "src/p1/test/test_x.py": "test\n",
                 "install/p1/share/p1/package.xml": "<package/>\n", "install/p1/share/p1/config/a.yaml": "a: 1\n", "install/p1/share/p1/launch/x.launch.py": "x = 1\n",
                 "install/p1/lib/python3.12/site-packages/p1/__init__.py": "", "install/p1/lib/python3.12/site-packages/p1/node.py": "#!/usr/bin/python3\nprint(1)\n",
                 "install/p1/lib/p1/node": "#!/usr/bin/python3\n# generated entry point\n"}
        for rel, text in files.items():
            path = os.path.join(root, *rel.split("/"))
            os.makedirs(os.path.dirname(path), exist_ok=True)
            with open(path, "w", newline="") as fh:
                fh.write(text)

    def stale(self, root):
        r = run_script(self.tmp, f'source {to_shell(ROVER_SH)}\nbuild_stale_report {to_shell(root)}/src {to_shell(root)}/install\necho "rc=$?"\n')
        self.assertEqual(r.returncode, 0, r.stderr)
        return r.stdout

    def test_a_matching_build_is_fresh_despite_shebang_and_line_endings(self):
        root = os.path.join(self.tmp, "ws")
        self.make_tree(root)
        with open(os.path.join(root, "src", "p1", "p1", "node.py"), "w", newline="") as fh:        # CRLF checkout, other interpreter line
            fh.write("#!/usr/bin/env python3\r\nprint(1)\r\n")
        with open(os.path.join(root, "src", "p1", "config", "a.yaml"), "w", newline="") as fh:
            fh.write("a: 1\r\n")
        self.assertEqual(self.stale(root).strip(), "rc=0")

    def test_an_edited_module_or_config_is_stale_and_named(self):
        root = os.path.join(self.tmp, "ws")
        self.make_tree(root)
        with open(os.path.join(root, "src", "p1", "p1", "node.py"), "w", newline="") as fh:
            fh.write("#!/usr/bin/env python3\nprint(2)\n")
        with open(os.path.join(root, "src", "p1", "config", "a.yaml"), "w", newline="") as fh:
            fh.write("a: 2\n")
        out = self.stale(root)
        self.assertIn("p1/p1/node.py: differs", out)
        self.assertIn("p1/config/a.yaml: differs", out)
        self.assertIn("rc=1", out)

    def test_a_new_module_or_launch_file_is_stale(self):
        root = os.path.join(self.tmp, "ws")
        self.make_tree(root)
        for rel in (("p1", "new_node.py"), ("launch", "y.launch.py")):
            with open(os.path.join(root, "src", "p1", *rel), "w", newline="") as fh:
                fh.write("x = 2\n")
        out = self.stale(root)
        self.assertIn("p1/p1/new_node.py: not installed", out)
        self.assertIn("p1/launch/y.launch.py: not installed", out)

    def test_a_package_that_was_never_installed_is_stale(self):
        root = os.path.join(self.tmp, "ws")
        self.make_tree(root)
        shutil.rmtree(os.path.join(root, "install", "p1"))
        self.assertIn("p1: not installed", self.stale(root))

    def test_up_refuses_a_stale_build_and_names_the_build_command(self):
        root = os.path.join(self.tmp, "ws")
        self.make_tree(root)
        with open(os.path.join(root, "src", "p1", "p1", "node.py"), "w", newline="") as fh:
            fh.write("print(3)\n")
        script = f'source {to_shell(ROVER_SH)}\nWS={to_shell(root)}\nrequire_fresh_build false\necho REACHED\n'
        r = run_script(self.tmp, script)
        self.assertEqual(r.returncode, 2)
        self.assertNotIn("REACHED", r.stdout)
        self.assertIn("bash scripts/rover.sh build", r.stdout)
        self.assertIn("p1/p1/node.py", r.stdout)
        r = run_script(self.tmp, script.replace("require_fresh_build false", "require_fresh_build true"))          # --allow-stale
        self.assertEqual(r.returncode, 0)
        self.assertIn("REACHED", r.stdout)


if __name__ == "__main__":
    unittest.main()

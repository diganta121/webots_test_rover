#!/usr/bin/env python3
"""Read-only checks for the ROS wrapper / GUI setup. Changes nothing, sends nothing to the rover, never publishes a command.
Modelled on ROS_LAB waypoint_mission/lab_preflight.py.

    python3 -m ros.preflight                  # static checks + listen 4 s for the wrapper's telemetry
    python3 -m ros.preflight --no-live        # static checks only (no rclpy needed)
    python3 -m ros.preflight --role jetson    # also checks serial ports and the dialout group

Exit code 0 = no FAIL (WARN is allowed), 1 = at least one FAIL.
"""
import argparse
import glob
import json
import os
import sys
import time

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

from ros import messages as M  # noqa: E402

PASS, WARN, FAIL = "PASS", "WARN", "FAIL"
EXPECTED_UBUNTU = {"jazzy": "24.04", "humble": "22.04"}


def parse_os_release(text):
    """/etc/os-release text -> dict (KEY=value, quotes removed)."""
    out = {}
    for line in text.splitlines():
        if "=" in line and not line.lstrip().startswith("#"):
            k, v = line.split("=", 1)
            out[k.strip()] = v.strip().strip('"').strip("'")
    return out


def check_os(osr, distro):
    want = EXPECTED_UBUNTU.get(distro)
    ver = osr.get("VERSION_ID")
    if osr.get("ID") != "ubuntu":
        return (FAIL, "os", f"not Ubuntu ({osr.get('PRETTY_NAME', 'unknown')}); ROS 2 {distro} packages target Ubuntu {want}")
    if want and ver != want:
        return (FAIL, "os", f"Ubuntu {ver}, but ROS 2 {distro} needs {want}")
    return (PASS, "os", f"Ubuntu {ver}")


def check_ros_distro(env, distro):
    got = env.get("ROS_DISTRO")
    if not got:
        return (FAIL, "ros", f"ROS_DISTRO is not set: run `source /opt/ros/{distro}/setup.bash`")
    if got != distro:
        return (FAIL, "ros", f"ROS_DISTRO is {got}, expected {distro} (laptop and Jetson must run the same distro)")
    return (PASS, "ros", f"ROS_DISTRO={got}")


def check_domain(env, ros_cfg):
    got, want = env.get("ROS_DOMAIN_ID"), str(ros_cfg["domain_id"])
    if got is None:
        return (WARN, "domain", f"ROS_DOMAIN_ID not exported; the programs fall back to ros.domain_id = {want} from robot.yaml, "
                                f"but `ros2 topic list` in this shell would use 0")
    if got != want:
        return (WARN, "domain", f"ROS_DOMAIN_ID={got} differs from robot.yaml ros.domain_id={want}: the shell wins, so make sure BOTH machines use {got}")
    return (PASS, "domain", f"ROS_DOMAIN_ID={got}")


def check_serial(ports, groups):
    out = []
    out.append((PASS, "serial", f"{len(ports)} port(s): {', '.join(sorted(ports))}") if ports
               else (WARN, "serial", "no /dev/ttyUSB* or /dev/ttyACM* (ESP32 boards not plugged in?)"))
    out.append((PASS, "dialout", "user is in the dialout group") if "dialout" in groups
               else (FAIL, "dialout", "user is not in the dialout group: `sudo usermod -aG dialout $USER`, then log out and in"))
    return out


def check_telemetry(tel, ros_cfg):
    """One telemetry message (dict) from the wrapper -> checks."""
    out = []
    g = tel.get("guard") or {}
    out.append((PASS, "telemetry", f"stage {tel.get('stage')}, mission {tel.get('mission')}, seq {tel.get('seq')}"))
    out.append((PASS, "heartbeat", "wrapper hears a GUI heartbeat") if g.get("link_ok")
               else (WARN, "heartbeat", "wrapper does not hear a GUI yet (start `python3 -m ros.gui`); motion commands will be refused"))
    if g.get("estop_latched"):
        out.append((WARN, "estop", "software E-STOP is latched"))
    kbps, limit = tel.get("tx_kbps"), float(ros_cfg["max_link_kbps"])
    if kbps is not None:
        out.append((PASS if kbps < 0.8 * limit else WARN, "bandwidth", f"wrapper payload {kbps} kbps of {limit:.0f} (DDS overhead not counted)"))
    for p in tel.get("problems") or []:
        out.append((WARN, "problem", str(p)))
    return out


def live_check(ros_cfg, listen_s):
    """Listen for telemetry. Needs rclpy. Returns (checks, telemetry-or-None)."""
    try:
        import rclpy
        from std_msgs.msg import String

        from ros.rosutil import QOS, apply_domain_id
    except ImportError as e:
        return [(FAIL, "rclpy", f"cannot import rclpy ({e}); source /opt/ros/<distro>/setup.bash and use the system python3 or a venv made with --system-site-packages")], None
    apply_domain_id(ros_cfg)
    rclpy.init()
    node = rclpy.create_node("caterpillar_preflight")
    got = []
    topic = M.topic(ros_cfg["namespace"], M.TOPIC_TELEMETRY)
    node.create_subscription(String, topic, lambda m: got.append(m.data), QOS["telemetry"])
    t_end = time.monotonic() + listen_s
    while time.monotonic() < t_end and not got:
        rclpy.spin_once(node, timeout_sec=0.2)
    topics = {n for n, _ in node.get_topic_names_and_types()}
    node.destroy_node()
    rclpy.try_shutdown()
    checks = [(PASS if topic in topics else FAIL, "topic", f"{topic} " + ("is visible" if topic in topics else
              "not visible: wrapper not running, different ROS_DOMAIN_ID, or different network"))]
    if not got:
        checks.append((FAIL, "telemetry", f"nothing received in {listen_s:.0f} s"))
        return checks, None
    ok, tel = M.parse_json(got[0])
    if not ok or not isinstance(tel, dict):
        checks.append((FAIL, "telemetry", "received something that is not telemetry JSON"))
        return checks, None
    return checks + check_telemetry(tel, ros_cfg), tel


def run(args, env=None):
    env = os.environ if env is None else env
    ros_cfg = M.load_ros_config(args.config)
    results = []
    try:
        with open("/etc/os-release", encoding="utf-8") as f:
            results.append(check_os(parse_os_release(f.read()), args.distro))
    except OSError:
        results.append((WARN, "os", "cannot read /etc/os-release (not Linux?)"))
    results.append(check_ros_distro(env, args.distro))
    results.append(check_domain(env, ros_cfg))
    if args.role == "jetson":
        import grp                                       # POSIX only: imported here so the pure checks load on any OS
        import pwd
        ports = glob.glob("/dev/ttyUSB*") + glob.glob("/dev/ttyACM*")
        try:
            user = pwd.getpwuid(os.getuid()).pw_name
            groups = {grp.getgrgid(g).gr_name for g in os.getgroups()} | {g.gr_name for g in grp.getgrall() if user in g.gr_mem}
        except KeyError:
            groups = set()
        results += check_serial(ports, groups)
    if not args.no_live:
        checks, _ = live_check(ros_cfg, args.listen)
        results += checks
    return results


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--distro", default="jazzy", choices=sorted(EXPECTED_UBUNTU))
    ap.add_argument("--role", default="laptop", choices=["laptop", "jetson"])
    ap.add_argument("--config", default=None)
    ap.add_argument("--listen", type=float, default=4.0, help="seconds to wait for telemetry")
    ap.add_argument("--no-live", action="store_true")
    ap.add_argument("--json", action="store_true")
    args = ap.parse_args(argv)
    results = run(args)
    if args.json:
        print(json.dumps([dict(status=s, name=n, detail=d) for s, n, d in results], indent=1))
    else:
        for s, n, d in results:
            print(f"[{s}] {n}: {d}")
    return 1 if any(s == FAIL for s, _, _ in results) else 0


if __name__ == "__main__":
    sys.exit(main())

#!/usr/bin/env python3
"""Field doctor: a READ-ONLY host check before a field test on an Ubuntu laptop / Jetson Orin Nano.

    python tools/field_doctor.py                      # the hardware profile, the settings `python main_real.py` would start with
    python tools/field_doctor.py --stage 5 --mode competition        # same configuration flags as main_real.py / rover_preflight.py

One line per check: `PASS|WARN|FAIL|SKIP  name: reason`, then `GO` (no FAIL, exit code 0) or `NO-GO` (exit code 1).

What it NEVER does: open a serial port (it only LISTS ports), send a line to any board, import MotorEsp32 / HardwareIO. It reads /sys, /proc,
/etc, the environment and `timedatectl`. Checks that need Linux print SKIP on Windows / macOS instead of crashing.
It cannot check that the wheels are lifted or that the power cut-off is in reach: tools/rover_preflight.py and ROVER_DAY.md cover the rover.
Every threshold is in the `doctor:` block of config/robot.yaml. Every check is a small function that takes its inputs as arguments.
"""
import argparse
import glob
import os
import shutil
import subprocess
import sys
from dataclasses import dataclass, field

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, ROOT)
sys.path.insert(0, os.path.join(ROOT, "tools"))
from autonomy.cli_overrides import add_config_args, overrides_from_args  # noqa: E402  (standard library only)

PASS, WARN, FAIL, SKIP = "PASS", "WARN", "FAIL", "SKIP"


@dataclass
class Result:
    name: str
    status: str
    reason: str

    def line(self):
        return f"{self.status}  {self.name}: {self.reason}"


@dataclass
class Report:
    results: list = field(default_factory=list)

    def add(self, name, outcome):
        """`outcome` = (status, reason), what every check function returns."""
        self.results.append(Result(name, outcome[0], outcome[1]))

    @property
    def go(self):
        return not any(r.status == FAIL for r in self.results)

    def exit_code(self):
        return 0 if self.go else 1

    def render(self):
        return "\n".join([r.line() for r in self.results] + ["GO" if self.go else "NO-GO"])


# ----------------------------------------------------------------------------- the checks (pure: inputs in, (status, reason) out)
def check_python(version, minimum):
    """version, minimum: tuples such as (3, 10, 12) and (3, 10)."""
    want = ".".join(str(v) for v in minimum)
    have = ".".join(str(v) for v in tuple(version)[:3])
    if tuple(version)[:len(minimum)] >= tuple(minimum):
        return PASS, f"Python {have} (needs >= {want})"
    return FAIL, f"Python {have} is older than {want}"


def check_ros(distro, dirs, environ, is_linux):
    """ROS 2 present: one of `dirs` exists (callable exists(path) is not needed: `dirs` is the list already found) or ROS_DISTRO matches."""
    env = environ.get("ROS_DISTRO", "")
    if dirs:
        return PASS, f"ROS 2 {distro} found at {dirs[0]}" + ("" if env in ("", distro) else f" (but ROS_DISTRO={env})")
    if env == distro:
        return PASS, f"ROS_DISTRO={env} (no install folder found)"
    if not is_linux:
        return SKIP, f"ROS 2 {distro} is run on Linux (WSL on Windows); not checked here"
    return FAIL, f"ROS 2 {distro} not found (no install folder, ROS_DISTRO={env or 'unset'})"


def check_serial_ports(ports, minimum, listing_error=""):
    """ports: list of (device, description)."""
    if listing_error:
        return WARN, f"cannot list serial ports: {listing_error}"
    if not ports:
        return WARN, "no serial ports listed (boards unplugged?)"
    names = ", ".join(d for d, _ in ports)
    if len(ports) < minimum:
        return WARN, f"{len(ports)} port(s) ({names}); {minimum} expected (motor + sensor ESP32)"
    return PASS, f"{len(ports)} port(s): {names}"


def check_dialout(group, group_names, is_linux):
    """group_names: names of the groups of the current user (None when the platform cannot say)."""
    if not is_linux or group_names is None:
        return SKIP, f"group membership is a Linux check ({group})"
    if group in group_names:
        return PASS, f"user is in group {group}"
    return FAIL, f"user is not in group {group}: `sudo usermod -aG {group} $USER`, then log out and in"


def check_udev(rule_texts, patterns, is_linux):
    """rule_texts: {file: text} of every udev rules file found; patterns: {device kind: [substring, ...]}."""
    if not is_linux:
        return SKIP, "udev rules are a Linux check"
    if not rule_texts:
        return FAIL, "no udev rules files found"
    missing = []
    for kind, subs in patterns.items():
        if not any(s.lower() in t.lower() for t in rule_texts.values() for s in subs):
            missing.append(kind)
    if missing:
        return WARN, f"no udev rule mentions: {', '.join(missing)} (ports may need sudo or change names)"
    return PASS, f"udev rules for {', '.join(patterns)} present ({len(rule_texts)} files scanned)"


def check_realsense_usb(devices, vendor, min_mbps, is_linux):
    """devices: list of (vendor id, speed in Mbps or None) read from /sys/bus/usb/devices; None = cannot be read."""
    if not is_linux or devices is None:
        return SKIP, "USB speed is read from /sys on Linux"
    seen = [(v, s) for v, s in devices if v.lower() == vendor.lower()]
    if not seen:
        return WARN, f"no USB device with vendor {vendor} (RealSense unplugged?)"
    speeds = [s for _, s in seen if s is not None]
    if not speeds:
        return WARN, "RealSense seen but its USB speed is unreadable"
    best = max(speeds)
    if best >= min_mbps:
        return PASS, f"RealSense on USB at {best:g} Mbps"
    return WARN, f"RealSense negotiated {best:g} Mbps (< {min_mbps:g}): USB 2 port or cable, use a USB 3 port and cable"


def check_clock(output, returncode):
    """output: stdout of `timedatectl show -p NTPSynchronized --value`, or None when timedatectl is absent."""
    if output is None:
        return SKIP, "timedatectl not available"
    if returncode != 0:
        return SKIP, "timedatectl failed"
    return (PASS, "clock is NTP synchronised") if output.strip().lower() == "yes" else (WARN, "clock is not NTP synchronised")


def check_disk(free_mb_by_path, fail_mb, warn_mb):
    """free_mb_by_path: {path: free MB or None}."""
    known = {p: v for p, v in free_mb_by_path.items() if v is not None}
    if not known:
        return SKIP, "free disk space could not be measured"
    path, low = min(known.items(), key=lambda kv: kv[1])
    if low < fail_mb:
        return FAIL, f"{low:.0f} MB free at {path} (needs >= {fail_mb:g})"
    if low < warn_mb:
        return WARN, f"{low:.0f} MB free at {path} (< {warn_mb:g} recommended)"
    return PASS, f"{low:.0f} MB free at the fullest of {len(known)} location(s)"


def check_ram(ram_gb, fail_gb, warn_gb):
    if ram_gb is None:
        return SKIP, "RAM size unknown"
    if ram_gb < fail_gb:
        return FAIL, f"{ram_gb:g} GB RAM (needs >= {fail_gb:g})"
    if ram_gb < warn_gb:
        return WARN, f"{ram_gb:g} GB RAM (< {warn_gb:g} recommended)"
    return PASS, f"{ram_gb:g} GB RAM"


def check_jetson(info):
    """info: autonomy.hostinfo.info()."""
    name = info.get("name", "unknown")
    if name == "jetson":
        extra = ", ".join(str(info[k]) for k in ("jetson", "l4t") if info.get(k))
        return PASS, "Jetson detected" + (f": {extra}" if extra else "")
    return SKIP, f"host is {name}, not a Jetson (nothing to check)"


def check_layout(world, expected, comparer):
    """world: display_json() of the loaded layout; expected: display_json() of the arena file; comparer: zone_eval.check_brain_world
    (arena size, marker ids / poses, and the owner rule: no rocks or craters are ever given to the rover)."""
    bad = comparer(world, expected)
    if bad:
        return FAIL, "; ".join(bad)
    return PASS, f"layout has no obstacles, {len(world.get('markers') or {})} markers match the arena file"


# ----------------------------------------------------------------------------- gathering the real inputs (every one never raises)
def user_groups():
    try:
        import grp
        return [grp.getgrgid(g).gr_name for g in os.getgroups()]
    except Exception:                         # Windows has no grp
        return None


def list_serial_ports():
    """-> (ports, error). Lists only: no port is opened."""
    try:
        from serial.tools import list_ports
        return [(p.device, p.description or "") for p in list_ports.comports()], ""
    except Exception as e:
        return [], repr(e)


def read_udev_rules(dirs):
    out = {}
    for d in dirs:
        for f in sorted(glob.glob(os.path.join(d, "*.rules"))):
            try:
                with open(f, "r", encoding="utf-8", errors="replace") as fh:
                    out[f] = fh.read()
            except OSError:
                pass
    return out


def read_usb_devices(sysfs):
    """-> [(vendor, Mbps or None)] or None when the folder does not exist."""
    if not os.path.isdir(sysfs):
        return None
    out = []
    for d in glob.glob(os.path.join(sysfs, "*")):
        def rd(name):
            try:
                with open(os.path.join(d, name), "r", encoding="ascii", errors="replace") as f:
                    return f.read().strip()
            except OSError:
                return ""
        v = rd("idVendor")
        if v:
            try:
                s = float(rd("speed"))
            except ValueError:
                s = None
            out.append((v, s))
    return out


def run_timedatectl(timeout_s):
    """-> (stdout or None when the program is absent, returncode)."""
    if not shutil.which("timedatectl"):
        return None, 0
    try:
        p = subprocess.run(["timedatectl", "show", "-p", "NTPSynchronized", "--value"], capture_output=True, text=True, timeout=timeout_s)
        return p.stdout, p.returncode
    except (OSError, subprocess.SubprocessError):
        return "", 1


def nearest_existing(path):
    p = os.path.abspath(path)
    while p and not os.path.exists(p) and os.path.dirname(p) != p:
        p = os.path.dirname(p)
    return p


def free_mb(path):
    try:
        return shutil.disk_usage(nearest_existing(path)).free / 1e6
    except OSError:
        return None


def layout_inputs(cfg):
    """-> (loaded display layout, expected display layout from world.arena_file). The loaded one includes a saved data/layout.json."""
    from autonomy.world import WorldMap
    w = cfg["world"]
    L = WorldMap.default_layout(os.path.join(ROOT, w["arena_file"]))
    expected = WorldMap(L, w["flip_h"], w["flip_v"]).display_json()
    return cfg["_world"].display_json(), expected


# ----------------------------------------------------------------------------- the whole run
class Doctor:
    """`env` overrides what the host would say (every key optional), so tests need no hardware:
    platform, version, environ, ros_dirs, ports, groups, udev, usb, timedate, free_mb, info, comparer."""

    def __init__(self, cfg, env=None):
        self.cfg, self.env = cfg, env or {}

    def _get(self, key, default_fn):
        return self.env[key] if key in self.env else default_fn()

    def run(self):
        d = self.cfg.get("doctor", {})
        is_linux = self._get("platform", lambda: sys.platform).startswith("linux")
        rep = Report()
        rep.add("python", check_python(self._get("version", lambda: tuple(sys.version_info[:3])), tuple(self.cfg["preflight"]["min_python"])))
        distro = d["ros_distro"]
        found = self._get("ros_dirs", lambda: [p for p in (t.format(distro=distro) for t in d["ros_dirs"]) if os.path.isdir(p)])
        rep.add("ros2", check_ros(distro, found, self._get("environ", lambda: os.environ), is_linux))
        ports, err = self._get("ports", list_serial_ports)
        rep.add("serial_ports", check_serial_ports(ports, d["min_serial_ports"], err))
        rep.add("dialout", check_dialout(d["serial_group"], self._get("groups", user_groups), is_linux))
        rules = self._get("udev", lambda: read_udev_rules(d["udev_dirs"]) if is_linux else {})
        rep.add("udev", check_udev(rules, d["udev_patterns"], is_linux))
        rep.add("realsense_usb", check_realsense_usb(self._get("usb", lambda: read_usb_devices(d["usb_sysfs"]) if is_linux else None),
                                                      d["realsense_vendor"], d["realsense_min_mbps"], is_linux))
        out, rc = self._get("timedate", (lambda: run_timedatectl(d["timedatectl_timeout_s"])) if is_linux else (lambda: (None, 0)))
        clock = check_clock(out, rc)
        if clock[0] == WARN and d.get("require_clock_sync"):
            clock = (FAIL, clock[1])
        rep.add("clock", clock)
        free = self._get("free_mb", lambda: {p: free_mb(os.path.join(ROOT, p)) for p in d["disk_paths"]})
        rep.add("disk", check_disk(free, d["min_free_disk_mb"], d["warn_free_disk_mb"]))
        info = self._get("info", lambda: __import__("autonomy.hostinfo", fromlist=["info"]).info())
        rep.add("ram", check_ram(info.get("ram_gb"), d["min_ram_gb"], d["warn_ram_gb"]))
        rep.add("jetson", check_jetson(info))
        rep.add("layout", self._layout())
        return rep

    def _layout(self):
        try:
            comparer = self.env.get("comparer")
            if comparer is None:
                from zone_eval import check_brain_world as comparer      # imported late: it redirects config / data to temp folders (tests/__init__)
            loaded, expected = self.env["layout"] if "layout" in self.env else layout_inputs(self.cfg)
            return check_layout(loaded, expected, comparer)
        except Exception as e:                                           # a doctor must report, not crash
            return FAIL, f"layout could not be checked: {e!r}"


def build_parser():
    ap = argparse.ArgumentParser(description="Read-only field doctor: GO / NO-GO (exit 0 / 1). Accepts the configuration flags of main_real.py.")
    add_config_args(ap)
    return ap


def main(argv=None, env=None):
    args = build_parser().parse_args(argv)
    from autonomy.config import load_config
    cfg = load_config(profile=args.profile, stage=args.stage, overrides=overrides_from_args(args))     # BEFORE zone_eval is imported (see _layout)
    report = Doctor(cfg, env).run()
    print(report.render())
    return report.exit_code()


if __name__ == "__main__":
    sys.exit(main())

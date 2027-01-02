#!/usr/bin/env python3
"""Rover preflight: a READ-ONLY check that says GO or NO-GO before the first start of the day (ROVER_DAY.md step 1).

    python tools/rover_preflight.py                       # the setup `python main_real.py` would start with
    python tools/rover_preflight.py --stage 5 --mode debug --motor-port COM9      # same flags as main_real.py
    python tools/rover_preflight.py --no-probe            # list the serial ports only, open none
    python tools/rover_preflight.py --verbose             # every CALIBRATE placeholder, not the first few

Exit code 0 = GO (warnings allowed), 1 = NO-GO (at least one check failed).

What it NEVER does: send a motor command. The only line written to any port is `preflight.identify_line` (HELLO,1, the stack's own
board handshake), and the tool refuses to run a probe if that line's first word is not HELLO or IDENT?. It does not use MotorEsp32 /
HardwareIO (their sender thread writes STOP / DRIVE lines); it opens a port with the plain line transport, writes the identify line,
listens, and closes. Opening a port can reset an ESP32 dev board (DTR): do it with the wheels lifted, as always.

What it cannot check: that the wheels are lifted, that the power cut-off is within reach, that E-STOP and RC CH5 work. Those stay with you.
Thresholds, ports and paths come from the `preflight:` block of config/robot.yaml.
"""
import argparse
import concurrent.futures
import importlib
import importlib.util
import os
import re
import shutil
import sys
import time
from dataclasses import dataclass, field
from typing import Callable

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, ROOT)
from autonomy.cli_overrides import add_config_args, overrides_from_args  # noqa: E402  (standard library only)

OK, WARN, FAIL, INFO, SKIP = "OK", "WARN", "FAIL", "INFO", "SKIP"
PLAYBACK_SKETCH = "movis/Rover_Esp32/ESP32_2_Servos_Only/ESP32_2_Servos_Only.ino"    # the arm board when arm.playback is on
READ_ONLY_VERBS = ("HELLO", "IDENT?")        # the only first words a board may be sent (safety constant, not a tunable)
MANUAL_CHECKPOINT = "Wheels lifted + physical power cut-off within reach + E-STOP and RC CH5 tested"
REALSENSE_IMU = ("realsense", "rs", "d435i")


# ----------------------------------------------------------------------------- report
@dataclass
class Check:
    name: str
    status: str
    detail: str
    action: str = ""


@dataclass
class Report:
    checks: list = field(default_factory=list)
    title: str = ""

    def add(self, name, status, detail, action=""):
        self.checks.append(Check(name, status, detail, action))

    @property
    def fails(self):
        return [c for c in self.checks if c.status == FAIL]

    @property
    def warns(self):
        return [c for c in self.checks if c.status == WARN]

    @property
    def go(self):
        return not self.fails

    def exit_code(self):
        return 0 if self.go else 1

    def render(self):
        w = max([len(c.name) for c in self.checks] + [8])
        lines = [self.title, "", f"  [YOU ]  {'manual':<{w}}  {MANUAL_CHECKPOINT} (this tool cannot check it)", ""]
        for c in self.checks:
            lines.append(f"  [{c.status:<4}]  {c.name:<{w}}  {c.detail}")
            if c.action and c.status in (WARN, FAIL):
                lines.append(f"  {'':8}  {'':<{w}}  -> {c.action}")
        lines.append("")
        if self.go:
            lines.append(f"RESULT: GO  ({len(self.warns)} warning(s), 0 failure(s)).  Warnings are not blockers; read them.")
        else:
            lines.append(f"RESULT: NO-GO  ({len(self.fails)} failure(s), {len(self.warns)} warning(s)):")
            lines += [f"   - {c.name}: {c.detail}" for c in self.fails]
        return "\n".join(lines)


# ----------------------------------------------------------------------------- environment (injected in the tests)
@dataclass
class Env:
    ports: Callable            # () -> [(device, description)]
    open_link: Callable        # (spec, baud) -> a started LineLink (serial or tcp)
    realsense: Callable        # () -> [device names]; raises ImportError without pyrealsense2
    free_mb: Callable          # (path) -> free megabytes
    environ: dict
    sleep: Callable = time.sleep


def default_env():
    def ports():
        from serial.tools import list_ports
        return [(p.device, p.description or "") for p in list_ports.comports()]

    def open_link(spec, baud):
        from adapters.hardware import open_link as _open
        return _open(spec, baud)

    def realsense():
        import pyrealsense2 as rs
        devs = rs.context().query_devices()
        return [d.get_info(rs.camera_info.name) for d in devs]

    def free_mb(path):
        return shutil.disk_usage(path).free / 1e6

    return Env(ports, open_link, realsense, free_mb, os.environ)


# ----------------------------------------------------------------------------- helpers
def get_path(cfg, path, default=None):
    cur = cfg
    for k in path.split("."):
        if not isinstance(cur, dict) or k not in cur:
            return default
        cur = cur[k]
    return cur


def flatten(d, prefix=""):
    """{a: {b: 1}} -> {"a.b": 1} (lists and scalars are leaves)."""
    out = {}
    for k, v in (d or {}).items():
        p = f"{prefix}.{k}" if prefix else str(k)
        if isinstance(v, dict) and v:
            out.update(flatten(v, p))
        else:
            out[p] = v
    return out


def read_user_overrides(profile):
    """The profile's block of user_overrides.yaml (what the dashboard saved), or {} if there is none."""
    import yaml
    from autonomy.config import bot_name, user_config_dir
    path = os.path.join(user_config_dir(), "user_overrides.yaml")
    if not os.path.exists(path):
        return {}
    with open(path, "r", encoding="utf-8") as f:
        return (yaml.safe_load(f) or {}).get(bot_name(profile) or profile, {}) or {}


def calibrate_paths(text, marker, profile):
    """Dotted config paths whose line in robot.yaml carries `marker` in its trailing comment (an indentation walk, no YAML parser: comments
    are what we need). `profiles.<other>.x` is skipped, `profiles.<profile>.x` is `x`."""
    stack, out = [], []
    for line in text.splitlines():
        if not line.strip() or line.lstrip().startswith(("#", "-")):
            continue
        m = re.match(r"^(\s*)([A-Za-z0-9_.\"'-]+):(.*)$", line)
        if not m:
            continue
        indent, key, rest = len(m.group(1)), m.group(2).strip("\"'"), m.group(3)
        while stack and stack[-1][0] >= indent:
            stack.pop()
        stack.append((indent, key))
        i = rest.find(" #")
        if i < 0 or marker not in rest[i:]:
            continue
        keys = [k for _, k in stack]
        if keys[0] == "profiles":
            if len(keys) < 3 or keys[1] != profile:
                continue
            keys = keys[2:]
        out.append(".".join(keys))
    return out


def nearest_existing(path):
    p = os.path.abspath(path)
    while not os.path.exists(p) and os.path.dirname(p) != p:
        p = os.path.dirname(p)
    return p


# ----------------------------------------------------------------------------- read-only board identification
def identify_line_ok(line):
    """True only for a one-line identify request whose first word is read-only (HELLO / IDENT?)."""
    return isinstance(line, str) and "\n" not in line and "\r" not in line and line.split(",")[0].strip() in READ_ONLY_VERBS


class Listener:
    """Line handler for a probe: remembers the HELLO_ACK and counts what the board streams by itself (never stores the stream)."""

    def __init__(self, prefixes):
        self.prefixes = prefixes
        self.hello = None
        self.counts = {}
        self.arm_state = None

    def __call__(self, line):
        if line.startswith("HELLO_ACK"):
            self.hello = self.hello or line
            return
        for pre, role in self.prefixes.items():
            if line.startswith(pre):
                self.counts[role] = self.counts.get(role, 0) + 1
                if pre == "ARM,":
                    p = line.split(",")
                    self.arm_state = p[2] if len(p) > 2 else self.arm_state
                return

    def role(self, identities):
        if self.hello:
            p = self.hello.split(",")
            if len(p) > 2 and p[2] in identities:
                return identities[p[2]], p[2], "HELLO_ACK"
        if self.counts:
            role = max(self.counts, key=self.counts.get)
            return role, "", "unsolicited lines"
        return None, "", ""


def probe_port(spec, bauds, env, pcfg):
    """Open `spec` at each baud in turn, write the identify line, listen, close. Returns dict(role, name, baud, how, arm_state, error).
    The ONLY thing written is pcfg['identify_line'] (checked by the caller)."""
    last_err = ""
    for baud in bauds:
        try:
            link = env.open_link(spec, baud)
        except Exception as e:                        # busy port, missing driver, unreachable host
            return dict(role=None, name="", baud=baud, how="", arm_state=None, error=f"could not open: {e}")
        lis = Listener(pcfg["identity_prefixes"])
        try:
            link.on_line = lis
            env.sleep(float(pcfg["probe_reset_wait_s"]))           # opening a port usually resets an ESP32 dev board
            link.write_line(pcfg["identify_line"])
            env.sleep(float(pcfg["probe_reply_wait_s"]))
            for line in link.drain():                              # lines that arrived before the handler was set
                lis(line)
            last_err = link.error or last_err
        finally:
            link.close()
        role, name, how = lis.role(pcfg["identities"])
        if role:
            return dict(role=role, name=name, baud=baud, how=how, arm_state=lis.arm_state, error="")
    return dict(role=None, name="", baud=bauds[-1] if bauds else 0, how="", arm_state=None, error=last_err)


# ----------------------------------------------------------------------------- the checks
class Preflight:
    def __init__(self, args, env=None):
        self.args = args
        self.env = env or default_env()
        self.report = Report()
        self.cfg = None
        self.ov = overrides_from_args(args)
        self.user = {}
        self.found = {}                # role -> [probe result + port]
        self.errors = {}               # port -> why it could not be opened
        self.ports = []

    def add(self, *a, **k):
        self.report.add(*a, **k)

    def guarded(self, fn):
        try:
            fn()
        except Exception as e:                        # a check that crashes is a failed check, never a crashed preflight
            self.add(fn.__name__.replace("check_", "").replace("_", " "), FAIL, f"the check itself failed: {e!r}")

    # ------------------------------------------------------------ run
    def run(self):
        if not self.load():
            return self.report
        p = self.cfg["preflight"]
        self.report.title = (f"ROVER PREFLIGHT  profile {self.cfg['profile']}  stage {self.cfg['stage']}  autonomy.mode {self.mode()}"
                             f"   (read-only: the only line sent to a board is {p['identify_line']!r})")
        for fn in (self.check_python, self.check_modules, self.check_config, self.check_stage, self.check_features, self.check_camera_source,
                   self.check_calibrate, self.check_mode, self.check_token, self.check_disk, self.check_boards, self.check_mechanism_flag,
                   self.check_arm_playback, self.check_realsense):
            self.guarded(fn)
        return self.report

    def load(self):
        try:
            from autonomy.config import load_config
            self.cfg = load_config(profile=self.args.profile, stage=self.args.stage, overrides=self.ov)
            self.user = read_user_overrides(self.args.profile)
            if not isinstance(self.cfg.get("preflight"), dict):
                raise KeyError("the `preflight:` block is missing from config/robot.yaml")
            return True
        except Exception as e:
            self.report.title = "ROVER PREFLIGHT"
            self.add("config", FAIL, f"cannot load the configuration: {e!r}", "fix config/robot.yaml / config/user_overrides.yaml, or install pyyaml")
            return False

    def mode(self):
        return "competition" if self.cfg["autonomy"]["mode"] == "competition" else "debug"

    @property
    def feats(self):
        return self.cfg["features"]

    # ------------------------------------------------------------ python + modules
    def check_python(self):
        need = tuple(int(x) for x in self.cfg["preflight"]["min_python"])
        have = sys.version_info[:3]
        ok = have >= need
        self.add("python", OK if ok else FAIL, f"{'.'.join(map(str, have))} (needs >= {'.'.join(map(str, need))})",
                 "" if ok else "use a Python 3.10 or newer virtualenv")

    def check_modules(self):
        pc, cfg = self.cfg["preflight"], self.cfg
        required, bad = list(pc["modules_required"]), []
        for path, mod in (pc.get("modules_by_feature") or {}).items():
            if get_path(cfg, path) and mod not in required:
                required.append(mod)
        for m in required:
            try:
                importlib.import_module(m)
            except Exception as e:
                bad.append(f"{m} ({type(e).__name__})")
        optional_missing = [m for m in pc["modules_optional"] if m not in required and importlib.util.find_spec(m) is None]
        self.add("modules", FAIL if bad else OK, ("missing / broken: " + ", ".join(bad)) if bad else f"{len(required)} required import fine ({', '.join(required)})",
                 "pip install -r requirements.txt (and the optional extras you switched on)" if bad else "")
        if optional_missing:
            self.add("modules (optional)", WARN, "not installed: " + ", ".join(optional_missing) +
                     "  (the stack falls back or skips that feature)", "only needed if you use it; see requirements.txt")
        else:
            self.add("modules (optional)", OK, "all present: " + ", ".join(pc["modules_optional"]))

    # ------------------------------------------------------------ configuration
    def check_config(self):
        from autonomy.app import check_value
        cfg, pc = self.cfg, self.cfg["preflight"]
        problems = list(cfg.get("_config_warnings") or [])
        for path, value in flatten(self.user).items():
            if path.startswith(("platform", "mission.plan", "mission.tour")):
                continue
            try:
                check_value(cfg, path, value)
            except ValueError as e:
                problems.append(f"user_overrides.yaml: {e}")
        for path, (lo, hi) in (pc.get("limits") or {}).items():
            v = get_path(cfg, path)
            if v is None:
                problems.append(f"{path} is not in the config (limit {lo}..{hi})")
                continue
            try:
                check_value(cfg, path, v)
            except ValueError as e:
                problems.append(str(e))
                continue
            if not isinstance(v, (int, float)) or isinstance(v, bool) or not (lo <= v <= hi):
                problems.append(f"{path} = {v!r} is outside {lo}..{hi}")
        if not identify_line_ok(pc["identify_line"]):
            problems.append(f"preflight.identify_line {pc['identify_line']!r} is not read-only (first word must be one of {READ_ONLY_VERBS})")
        n = len(pc.get("limits") or {})
        self.add("config sanity", FAIL if problems else OK,
                 ("; ".join(problems)) if problems else f"effective '{cfg['profile']}' profile loads; {n} limits hold; "
                 f"{len(flatten(self.user))} user_overrides.yaml value(s) accepted",
                 "fix the value in config/robot.yaml or delete the line from config/user_overrides.yaml" if problems else "")
        for note in cfg.get("_config_notes") or []:
            self.add("measure by tape", WARN, note, "FIELD_TEST.md, measure list")

    def check_stage(self):
        st, uo = int(self.cfg["stage"]), get_path(self.user, "stage")
        if self.args.stage is not None:
            self.add("stage", OK, f"{st} (from --stage)")
        elif uo is not None:
            self.add("stage", WARN, f"{st} comes from config/user_overrides.yaml (the dashboard saved it), not from robot.yaml",
                     "pass --stage N to choose it explicitly (the first run: --stage 1)")
        else:
            self.add("stage", OK, f"{st} (from robot.yaml)")

    def check_features(self):
        from autonomy.config import STAGE_FEATURES
        st = int(self.cfg["stage"])
        diff = [f"{k}={'on' if self.feats.get(k) else 'off'} (stage {st} says {'on' if v else 'off'})"
                for k, v in STAGE_FEATURES[st].items() if k != "motion" and bool(self.feats.get(k)) != bool(v)]
        on = ", ".join(k for k in ("camera", "imu", "encoders", "ekf", "lidar", "mechanism", "slam", "depth", "yolo", "vo") if self.feats.get(k))
        if diff:
            self.add("features", WARN, f"on: {on or 'nothing'}. Differs from the stage: " + "; ".join(diff),
                     "set by features: in config/user_overrides.yaml (the dashboard wrote it); delete it to follow the stage")
        else:
            self.add("features", OK, f"stage {st}; on: {on or 'nothing'}; motion {'allowed' if self.feats.get('motion') else 'NOT allowed (nothing moves)'}")

    def base_camera_source(self):
        """camera.source as robot.yaml + the profile overlay say it, before user_overrides.yaml and flags."""
        import yaml
        with open(os.path.join(ROOT, "config", "robot.yaml"), "r", encoding="utf-8") as f:
            raw = yaml.safe_load(f)
        prof = (raw.get("profiles") or {}).get(self.args.profile) or {}
        return get_path(prof, "camera.source") or get_path(raw, "camera.source")

    def check_camera_source(self):
        cfg = self.cfg
        src = cfg["camera"].get("source")
        uo = get_path(self.user, "camera.source")
        base = self.base_camera_source()
        if src not in ("webcam", "realsense"):
            self.add("camera source", FAIL, f"camera.source = {src!r} (must be webcam or realsense)", "fix camera.source")
            return
        problems = []
        if get_path(cfg, "depth.enabled") and src != "realsense":
            problems.append("depth.enabled is on but camera.source is webcam (only the RealSense gives depth)")
        if str(get_path(cfg, "imu.source", "")).lower() in REALSENSE_IMU and src != "realsense":
            problems.append(f"imu.source = {cfg['imu']['source']} needs the RealSense camera but camera.source is webcam")
        where = "--camera-source flag" if self.args.camera_source else ("user_overrides.yaml" if uo is not None else "robot.yaml")
        note = f"{src} (from {where})"
        if uo is not None and uo != base and not self.args.camera_source:
            note += f"; robot.yaml says {base}, user_overrides.yaml overrides it"
        if problems:
            self.add("camera source", FAIL, "; ".join(problems) + f"  [{note}]",
                     "pass --camera-source realsense (or delete the user_overrides.yaml line), or switch depth off")
        elif uo is not None and uo != base and not self.args.camera_source:
            self.add("camera source", WARN, note, "make sure this is the camera that is plugged in; change it in the dashboard Connections tab")
        else:
            self.add("camera source", OK, note)

    def check_calibrate(self):
        pc, cfg = self.cfg["preflight"], self.cfg
        path = pc["calibrate_file"] if os.path.isabs(pc["calibrate_file"]) else os.path.join(ROOT, pc["calibrate_file"])
        with open(path, "r", encoding="utf-8") as f:
            marked = calibrate_paths(f.read(), pc["calibrate_marker"], cfg["profile"])
        measured = set(flatten(self.user)) | set(flatten(self.ov))
        open_ = []
        for p in dict.fromkeys(marked):
            if any(m == p or m.startswith(p + ".") for m in measured):
                continue
            open_.append(f"{p}={get_path(cfg, p)!r}" if not isinstance(get_path(cfg, p), dict) else f"{p}(section)")
        if not open_:
            self.add("calibration", OK, f"all {len(marked)} {pc['calibrate_marker']} values have been set by you (user_overrides.yaml / flags)")
            return
        shown = open_ if self.args.verbose else open_[:int(pc["calibrate_show"])]
        more = len(open_) - len(shown)
        self.add("calibration", WARN, f"{len(open_)} of {len(marked)} {pc['calibrate_marker']} placeholders still at their default: " + ", ".join(shown)
                 + (f", ... +{more} more (--verbose lists all)" if more > 0 else ""),
                 "expected on the first run: measure them with the self-tests (CALIBRATION.md); keep the speeds low until you have")

    def check_mode(self):
        pc, mode = self.cfg["preflight"], self.mode()
        src = "--mode flag" if self.args.mode else "config autonomy.mode"
        if mode == pc["first_run_mode"]:
            self.add("autonomy.mode", OK, f"{mode} (from {src}): a fault stops and waits for you")
        else:
            self.add("autonomy.mode", WARN, f"{mode} (from {src}): the rover recovers by itself and keeps going",
                     f"use --mode {pc['first_run_mode']} for the first runs (python main_real.py --mode {pc['first_run_mode']})")

    def check_token(self):
        from autonomy.auth import get_token, is_loopback, token_env_name
        cfg = self.cfg
        name = token_env_name(cfg["security"])
        have = bool(get_token(cfg["security"], environ=self.env.environ))
        listeners = [("dashboard", cfg["dashboard"]["host"])] if cfg["dashboard"]["enabled"] else []
        if cfg["telemetry"]["enabled"]:
            listeners.append(("telemetry", cfg["telemetry"]["host"]))
        open_ = [f"{n} on {h}" for n, h in listeners if not is_loopback(h) and h not in ("", None)]
        if have:
            self.add("token", OK, f"{name} is set (value not shown)")
        elif open_:
            self.add("token", WARN, f"{name} is NOT set and {', '.join(open_)} is reachable from the network: anyone there can drive the rover",
                     f"set {name} in the environment of this process (and of every client), or bind to 127.0.0.1")
        else:
            self.add("token", INFO, f"{name} is not set; every listener is local only (127.0.0.1): fine for a one-laptop run")

    def check_disk(self):
        pc = self.cfg["preflight"]
        worst = None
        for rel in pc["disk_paths"]:
            where = nearest_existing(rel if os.path.isabs(rel) else os.path.join(ROOT, rel))
            free = self.env.free_mb(where)
            if worst is None or free < worst[0]:
                worst = (free, where)
        free, where = worst
        if free < pc["min_free_disk_mb"]:
            self.add("disk", FAIL, f"{free:,.0f} MB free on {where} (needs {pc['min_free_disk_mb']:,} MB)", "free some space before recording")
        elif free < pc["warn_free_disk_mb"]:
            self.add("disk", WARN, f"{free:,.0f} MB free on {where} (recommended {pc['warn_free_disk_mb']:,} MB)", "recordings are large: free some space")
        else:
            self.add("disk", OK, f"{free:,.0f} MB free (lowest of {len(pc['disk_paths'])} paths)")

    # ------------------------------------------------------------ ports and boards
    def required_roles(self):
        f, cfg = self.feats, self.cfg
        req = {}
        if f.get("motion"):
            req["motor"] = f"stage {cfg['stage']} moves the rover"
        sensor_why = []
        if f.get("lidar") and str(cfg["lidar"].get("kind", "delta2c")).lower() != "rplidar":
            sensor_why.append("LiDAR on the sensor board")
        if f.get("imu") and str(cfg["imu"].get("source", "bno055")).lower() == "bno055" and not cfg["hardware"].get("imu_port"):
            sensor_why.append("BNO055 IMU on the sensor board")
        if sensor_why:
            req["sensor"] = " + ".join(sensor_why)
        if f.get("mechanism"):
            req["mechanism"] = "mechanism stage is on"
        return req

    def probe_specs(self):
        """What to open: every listed serial port + any tcp:// board address in the config (the sensor board speaks TCP 8888)."""
        h = self.cfg["hardware"]
        specs = [dev for dev, _ in self.ports]
        for key in ("motor_port", "lidar_port", "imu_port", "mechanism_port"):
            v = str(h.get(key) or "")
            if v.startswith("tcp://") and v not in specs:
                specs.append(v)
        return specs

    def check_boards(self):
        cfg, pc, h = self.cfg, self.cfg["preflight"], self.cfg["hardware"]
        try:
            self.ports = list(self.env.ports())
        except Exception as e:
            self.ports = []
            self.add("serial ports", FAIL, f"cannot list the serial ports: {e!r}", "pip install pyserial")
        else:
            desc = ", ".join(f"{d} ({t})" if t else d for d, t in self.ports)
            self.add("serial ports", INFO, f"{len(self.ports)} found" + (f": {desc}" if desc else ""))
        req = self.required_roles()
        probe_on = bool(pc["probe"]) and not self.args.no_probe
        if probe_on and not identify_line_ok(pc["identify_line"]):
            probe_on = False
            self.add("board probe", FAIL, f"refusing to probe: identify_line {pc['identify_line']!r} is not read-only", "restore it to HELLO,1")
        elif probe_on:
            self.probe_all()
        else:
            self.add("board probe", INFO, "skipped (--no-probe / preflight.probe false): board presence NOT verified")
        want_ports = {"motor": h.get("motor_port"), "sensor": h.get("lidar_port"), "mechanism": h.get("mechanism_port")}
        titles = {"motor": "motor board", "sensor": "sensor board", "mechanism": "mechanism board"}
        for role in ("motor", "sensor", "mechanism"):
            self.report_role(role, titles[role], req.get(role), want_ports[role], probe_on)
        for spec, r in sorted(self.errors.items()):
            self.add(f"port {spec}", INFO if spec not in {str(want_ports[k]) for k in want_ports} else WARN, r,
                     "close whatever else uses this port (dashboard, Arduino IDE, another run)")

    def probe_all(self):
        pc, h = self.cfg["preflight"], self.cfg["hardware"]
        bauds = list(dict.fromkeys(int(h[k]) for k in ("motor_baud", "lidar_baud", "mechanism_baud") if h.get(k)))
        specs = self.probe_specs()
        self.errors, results = {}, {}
        if specs:
            with concurrent.futures.ThreadPoolExecutor(max_workers=len(specs)) as ex:
                futs = {s: ex.submit(probe_port, s, [0] if s.startswith("tcp://") else bauds, self.env, pc) for s in specs}
                for s, fu in futs.items():
                    results[s] = fu.result()
        for spec, r in results.items():
            if r["role"]:
                self.found.setdefault(r["role"], []).append(dict(r, port=spec))
            elif r["error"]:
                self.errors[spec] = r["error"]

    def report_role(self, role, title, why, wanted, probed):
        found = self.found.get(role, [])
        if found:
            r = found[0]
            via = f"HELLO_ACK {r['name']} at {r['baud']} baud" if r["how"] == "HELLO_ACK" else "streaming its telemetry (no HELLO_ACK)"
            detail = f"{r['port']}: {via}"
            status, action = OK, ""
            if len(found) > 1:
                status, action = WARN, "two ports answer as the same board; unplug the extra one or set the port explicitly"
                detail += f"; also on {', '.join(x['port'] for x in found[1:])}"
            if wanted not in (None, "", "auto") and str(wanted) != r["port"] and not str(wanted).startswith("tcp://"):
                status, action = WARN, f"hardware.{'lidar' if role == 'sensor' else role}_port is {wanted} but the board answered on {r['port']}"
            self.add(title, status, detail, action)
        elif not probed:
            self.add(title, WARN if why else INFO, "not probed" + (f" (needed: {why})" if why else ""), "run without --no-probe before the first start" if why else "")
        elif why:
            reason = "no serial port found" if not self.ports and not str(wanted).startswith("tcp://") else "no port answered the identify line"
            self.add(title, FAIL, f"not found: {reason} (needed: {why})",
                     "plug the board in (USB), check the cable / power / driver, pick the port with --motor-port / --lidar / --mech-port; "
                     "close the dashboard or any serial monitor that holds the port")
        else:
            self.add(title, INFO, "not found (not needed at this stage / config)")

    def check_mechanism_flag(self):
        pc, f = self.cfg["preflight"], self.feats
        flag = pc["mechanism_flag"]
        states = []
        playback = bool(get_path(self.cfg, "arm.playback.enabled"))
        for rel in ([PLAYBACK_SKETCH] if playback else pc["mechanism_sketches"]):
            path = rel if os.path.isabs(rel) else os.path.join(ROOT, rel)
            try:
                with open(path, "r", encoding="utf-8", errors="replace") as fh:
                    m = re.search(rf"\bbool\s+{re.escape(flag)}\s*=\s*(true|false)\s*;", fh.read())     # the declaration, not the comments
            except OSError:
                m = None
            states.append((os.path.basename(rel), m.group(1) if m else "not found"))
        board = (self.found.get("mechanism") or [{}])[0].get("arm_state")
        text = "; ".join(f"{n}: {flag} = {s}" for n, s in states)
        locked = board == "LOCKED" or any(s == "false" for _, s in states)
        if board:
            text += f"; the board reports ARM state {board}"
        needed = bool(f.get("mechanism"))
        if playback:                               # this sketch reports LOCKED until its first JOINTS: normal, only the source flag counts
            s = states[0][1]
            if s == "true":
                self.add("mechanism limits", OK, text)
            elif s == "false":
                self.add("mechanism limits", WARN if needed else INFO, text + ": the arm NACKs every JOINTS", "set the flag true and reflash")
            else:
                self.add("mechanism limits", FAIL, text + f" ({PLAYBACK_SKETCH})", "restore the sketch of the servos-only arm board")
        elif board == "LOCKED" or (board is None and any(s == "false" for _, s in states)):
            self.add("mechanism limits", WARN if needed else INFO, text + ": the arm NACKs every action until the servo angles are measured and the flag is true",
                     "ARM.md: measure the servo angles, set the flag true, reflash" if needed else "")
        elif board:
            self.add("mechanism limits", OK, text)
        else:
            self.add("mechanism limits", INFO if not locked else WARN, text + " (source file only: the flashed board was not asked)")

    def check_arm_playback(self):
        if not get_path(self.cfg, "arm.playback.enabled"):
            return
        from tools.comp_preflight import NO_CURRENT_WARNING, arm_playback_problems, no_current_sensors
        problems = arm_playback_problems(self.cfg)
        for p in problems:
            self.add("arm playback", FAIL, p, "fix it before a run with the arm")
        if not problems:
            self.add("arm playback", OK, "motion files and gate settings are readable (the motion itself is not checked)")
        if no_current_sensors(self.cfg):
            self.add("arm current", WARN, NO_CURRENT_WARNING, "test the switch before the first motion; first runs without sand and slowly")

    def check_realsense(self):
        cfg = self.cfg
        needs = (cfg["camera"].get("source") == "realsense" and self.feats.get("camera")) or self.feats.get("depth") \
            or str(get_path(cfg, "imu.source", "")).lower() in REALSENSE_IMU
        try:
            names = self.env.realsense()
        except ImportError:
            self.add("realsense", FAIL if needs else INFO, "pyrealsense2 is not installed" + (" but the config uses the RealSense" if needs else " (optional)"),
                     "pip install pyrealsense2 (or switch camera.source / depth off)" if needs else "")
            return
        except Exception as e:
            self.add("realsense", FAIL if needs else INFO, f"could not query devices: {e!r}", "check the USB 3 cable and port" if needs else "")
            return
        if names:
            extra = "" if needs else f"; camera.source is {cfg['camera'].get('source')}, so it is not used"
            self.add("realsense", OK if needs else INFO, f"{len(names)} device(s): {', '.join(names)}{extra}")
        elif needs:
            self.add("realsense", FAIL, "no RealSense device found but the config uses it", "plug it into a USB 3 port; or --camera-source webcam and depth off")
        else:
            self.add("realsense", INFO, "none found (not needed with camera.source " + str(cfg["camera"].get("source")) + ")")


# ----------------------------------------------------------------------------- command line
def build_parser():
    ap = argparse.ArgumentParser(description="Read-only rover preflight: GO / NO-GO (exit 0 / 1). Accepts the same configuration flags as main_real.py.")
    add_config_args(ap)
    ap.add_argument("--no-probe", action="store_true", help="list the serial ports only; open none, send nothing")
    ap.add_argument("--verbose", action="store_true", help="list every CALIBRATE placeholder")
    return ap


def main(argv=None, env=None):
    args = build_parser().parse_args(argv)
    t0 = time.time()
    report = Preflight(args, env).run()
    print(report.render())
    print(f"({time.time() - t0:.1f} s)")
    return report.exit_code()


if __name__ == "__main__":
    sys.exit(main())

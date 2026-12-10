"""Shared helper for tools that run Webots headless from Python (tools/webots_run.py, tools/webots_calib_check.py).

    run = WebotsRun("demo", secs=60, telemetry=True).start()      # a temp copy of the world, the controller env, Webots, wait until it answers
    ... use run.telemetry_port / run.dashboard_port ...
    run.stop()                                                    # kills ONLY the process tree this object started, then removes the temp folder

Never touches worlds/*.wbt, config/user_overrides.yaml or data/ (temp folders through CATERPILLAR_CONFIG_DIR / CATERPILLAR_DATA_DIR /
CATERPILLAR_LOG_DIR). Settings: the `webots_run:` section of config/robot.yaml. The controller's own switches: adapters/webots_env.py.
The token (`security.token_env`) is never read, printed or written here: the controller and the telemetry client inherit it from the environment.
"""
import glob
import json
import os
import shutil
import socket
import subprocess
import sys
import tempfile
import time

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
if ROOT not in sys.path:
    sys.path.insert(0, ROOT)
from adapters import webots_env as E  # noqa: E402
from autonomy.config import load_config  # noqa: E402


def run_config():
    """The `webots_run` section of robot.yaml (read only)."""
    return load_config(profile="webots")["webots_run"]


def webots_exe(rc=None):
    """Webots executable: env WEBOTS_EXE, then webots_run.exe, then `webots` on PATH. Returns None when none exists."""
    rc = rc or run_config()
    for cand in (os.environ.get("WEBOTS_EXE"), rc.get("exe"), shutil.which("webots")):
        if cand and os.path.isfile(cand):
            return cand
    return None


def find_protos(rc=None, arg=None):
    """Folder holding Rosbot.proto (not in this repo's protos/): --protos, else the webots_run.protos_search patterns (newest sibling first)."""
    rc = rc or run_config()
    cands = [arg] if arg else []
    for pat in rc["protos_search"]:
        cands += sorted(glob.glob(os.path.join(ROOT, pat)), reverse=True)
    for c in cands:
        if c and os.path.exists(os.path.join(c, "Rosbot.proto")):
            return c
    raise FileNotFoundError("Rosbot.proto not found: pass --protos <folder> (looked in " + ", ".join(rc["protos_search"]) + ")")


def world_path(name, rc=None):
    """worlds/<name>.wbt, or `name` itself when it is an existing .wbt path."""
    if os.path.isfile(name):
        return os.path.abspath(name)
    return os.path.join(ROOT, "worlds", name if name.endswith(".wbt") else name + ".wbt")


def pick_free_port(host="127.0.0.1"):
    """A TCP port nobody listens on right now (bind to 0, read it back). A tiny race remains; the caller reports a clash from the controller log."""
    with socket.socket() as s:
        s.bind((host, 0))
        return s.getsockname()[1]


def available_mb():
    """Free physical memory in MB, or None when it cannot be read (no psutil needed)."""
    try:
        if os.name == "nt":
            import ctypes

            class MS(ctypes.Structure):
                _fields_ = [("dwLength", ctypes.c_ulong), ("dwMemoryLoad", ctypes.c_ulong), ("ullTotalPhys", ctypes.c_ulonglong),
                            ("ullAvailPhys", ctypes.c_ulonglong), ("ullTotalPageFile", ctypes.c_ulonglong), ("ullAvailPageFile", ctypes.c_ulonglong),
                            ("ullTotalVirtual", ctypes.c_ulonglong), ("ullAvailVirtual", ctypes.c_ulonglong), ("sullAvailExtendedVirtual", ctypes.c_ulonglong)]
            st = MS()
            st.dwLength = ctypes.sizeof(MS)
            ctypes.windll.kernel32.GlobalMemoryStatusEx(ctypes.byref(st))
            return st.ullAvailPhys / 1048576.0
        with open("/proc/meminfo") as fh:
            for line in fh:
                if line.startswith("MemAvailable:"):
                    return int(line.split()[1]) / 1024.0
    except Exception:
        pass
    return None


def wait_for_memory(min_mb, max_wait_s, poll_s=5.0, log=print):
    """Block until `min_mb` MB are free (0 = no check, unreadable = go on). Raises MemoryError after max_wait_s."""
    if not min_mb:
        return
    t0 = time.time()
    while True:
        mb = available_mb()
        if mb is None or mb >= min_mb:
            return
        if time.time() - t0 > max_wait_s:
            raise MemoryError(f"only {mb:.0f} MB free (< {min_mb} MB) after waiting {max_wait_s:.0f} s")
        log(f"[webots] waiting for memory: {mb:.0f} MB free, need {min_mb}")
        time.sleep(poll_s)


def pid_alive(pid):
    """Is the process `pid` still running? (os.kill(pid, 0) is not safe on Windows, so ask the kernel.)"""
    if os.name == "nt":
        import ctypes
        k32 = ctypes.windll.kernel32
        k32.OpenProcess.restype = ctypes.c_void_p
        h = k32.OpenProcess(0x1000, False, int(pid))          # PROCESS_QUERY_LIMITED_INFORMATION
        if not h:
            return False
        code = ctypes.c_ulong()
        ok = k32.GetExitCodeProcess(ctypes.c_void_p(h), ctypes.byref(code))
        k32.CloseHandle(ctypes.c_void_p(h))
        return bool(ok) and code.value == 259                  # STILL_ACTIVE
    try:
        os.kill(int(pid), 0)
    except OSError:
        return False
    return True


def stop_process_tree(proc, timeout=10.0):
    """Stop the process `proc` (a Popen WE started) and every process it started, by PID only. Never touches anything else. True when it is gone."""
    if proc is None or proc.poll() is not None:
        return True
    pid = proc.pid
    if os.name == "nt":
        subprocess.run(["taskkill", "/PID", str(pid), "/T", "/F"], capture_output=True)       # /T = this PID's children by parent PID
    else:
        import signal
        try:
            os.killpg(os.getpgid(pid), signal.SIGKILL)                                         # Popen(start_new_session=True): its own group
        except OSError:
            proc.kill()
    try:
        proc.wait(timeout)
    except subprocess.TimeoutExpired:
        return False
    return True


def tcp_ready(host, port):
    try:
        with socket.create_connection((host, int(port)), timeout=1.0):
            return True
    except OSError:
        return False


class WebotsRun:
    """One headless Webots run on a temporary copy of a world. See the module docstring."""

    def __init__(self, tag, world=None, world_text=None, edit=None, secs=0.0, telemetry=False, dashboard=None, overrides=None, env=None,
                 stage=None, protos=None, port=None, render=False, rc=None, autostart=True, realtime=False):
        self.rc = rc or run_config()
        rc = self.rc
        self.tag, self.secs, self.render, self.proc, self.log = tag, float(secs or 0), render, None, print
        self.realtime = bool(realtime)
        self.exe = webots_exe(rc)
        if self.exe is None:
            raise FileNotFoundError("Webots not found: set WEBOTS_EXE or webots_run.exe in config/robot.yaml")
        self.host = rc["host"]
        self.dir = tempfile.mkdtemp(prefix=f"wb_{tag}_")
        self.log_dir = os.path.join(self.dir, "logs")                           # the controller's RunLogger .jsonl files
        self.stdout_path = os.path.join(self.dir, "webots.log")
        src = world_path(world or rc["world"], rc)
        text = world_text
        if text is None:
            with open(src, encoding="utf-8") as fh:                              # read only: the original is never written
                text = fh.read()
        if edit:
            text = edit(text)
        os.makedirs(os.path.join(self.dir, "worlds"))
        shutil.copytree(find_protos(rc, protos), os.path.join(self.dir, "protos"))
        shutil.copytree(os.path.join(ROOT, "aprilTags"), os.path.join(self.dir, "aprilTags"))      # the world's tag textures are ../aprilTags/marker N.png
        self.world = os.path.join(self.dir, "worlds", "test.wbt")
        with open(self.world, "w", encoding="utf-8") as fh:
            fh.write(text)
        cd = os.path.join(self.dir, "controllers", "caterpillar_controller")
        os.makedirs(cd)
        with open(os.path.join(cd, "caterpillar_controller.py"), "w") as fh:         # runs the real controller of this checkout with ROOT pointing here
            fh.write("import os, sys\nPROJ = %r\nsrc = open(PROJ + '/controllers/caterpillar_controller/caterpillar_controller.py').read()\n"
                     "src = src.replace('os.path.abspath(os.path.join(os.path.dirname(__file__), \"..\", \"..\"))', repr(PROJ))\n"
                     "exec(compile(src, 'ctrl', 'exec'))\n" % ROOT)
        self.telemetry = bool(telemetry)
        self.telemetry_port = (int(rc["telemetry_port"]) or pick_free_port(self.host)) if self.telemetry else 0
        use_dash = rc["dashboard"] if dashboard is None else dashboard
        self.port = self.dashboard_port = (port or int(rc["dashboard_port"]) or pick_free_port(self.host)) if use_dash else 0
        ov = dict(overrides or {})
        self.env = dict(os.environ, CATERPILLAR_CONFIG_DIR=tempfile.mkdtemp(prefix="wb_cfg_", dir=self.dir),
                        CATERPILLAR_DATA_DIR=tempfile.mkdtemp(prefix="wb_data_", dir=self.dir), CATERPILLAR_LOG_DIR=self.log_dir,
                        CATERPILLAR_AUTOSTART="1" if autostart else "0", CATERPILLAR_STAGE=str(rc["stage"] if stage is None else stage))
        self.env[E.ENV_DASHBOARD] = "1" if use_dash else "0"
        if use_dash:
            self.env[E.ENV_PORT] = str(self.dashboard_port)
        if self.telemetry:
            self.env.update({E.ENV_TELEMETRY: "1", E.ENV_TELEMETRY_HOST: self.host, E.ENV_TELEMETRY_PORT: str(self.telemetry_port)})
        else:
            self.env[E.ENV_TELEMETRY] = "0"
        if self.secs:
            self.env[E.ENV_MAX_SIM_S] = f"{self.secs:g}"
        if ov:
            self.env[E.ENV_OVERRIDES] = json.dumps(ov)
        self.env.update({str(k): str(v) for k, v in (env or {}).items()})

    # ---- life cycle
    def command(self):
        flags = self.rc["flags_render"] if (self.render or os.environ.get("WEBOTS_RENDER")) else self.rc["flags"]
        if self.realtime:                                        # a live consumer (the ROS nodes) cannot follow --mode=fast
            flags = [f for f in flags if not f.startswith("--mode=")] + ["--mode=realtime"]
        return [self.exe] + list(flags) + [self.world]

    def start(self, ready=None, timeout=None):
        """Start Webots and wait until `ready()` is true (default: the telemetry port accepts a connection, else the dashboard port).
        Raises RuntimeError with the tail of the Webots log when Webots exits first or the time runs out; the run is stopped then."""
        rc = self.rc
        wait_for_memory(rc["min_available_mb"], rc["memory_wait_s"], log=self.log)
        for what, port in (("telemetry", self.telemetry_port), ("dashboard", self.dashboard_port)):
            if port and tcp_ready(self.host, port):                    # else the wait below would succeed on SOMEONE ELSE'S server (a rover, main_sim.py, another run)
                raise RuntimeError(f"{what} port {self.host}:{port} is already in use by another program: pick another one or use 0 (a free port)")
        timeout = float(rc["ready_timeout_s"] if timeout is None else timeout)
        if ready is None:
            port = self.telemetry_port or self.dashboard_port
            if not port:
                ready = lambda: True                                            # noqa: E731  (nothing to wait for)
            else:
                ready = lambda: tcp_ready(self.host, port)                      # noqa: E731
        kw = {} if os.name == "nt" else {"start_new_session": True}
        out = open(self.stdout_path, "w")
        self.proc = subprocess.Popen(self.command(), env=self.env, stdout=out, stderr=subprocess.STDOUT, **kw)
        out.close()
        t0 = time.time()
        while time.time() - t0 < timeout:
            if self.proc.poll() is not None:
                raise self._failure(f"Webots exited with code {self.proc.returncode} before it was ready")
            try:
                if ready():
                    self.started_s = time.time() - t0
                    return self
            except Exception:
                pass
            time.sleep(float(rc["poll_s"]))
        err = self._failure(f"Webots not ready after {timeout:.0f} s")
        self.stop()
        raise err

    def _failure(self, msg):
        tail = ""
        try:
            tail = open(self.stdout_path, errors="replace").read()[-600:]
        except OSError:
            pass
        return RuntimeError(msg + (": " + tail if tail else f" (webots.log is empty; controller logs: {self.log_dir})"))

    def alive(self):
        return self.proc is not None and self.proc.poll() is None

    def wait(self, timeout):
        """Wait for Webots to end by itself (CATERPILLAR_MAX_SIM_S). Returns the exit code, or None when still running after `timeout`."""
        t0 = time.time()
        while time.time() - t0 < timeout:
            if self.proc.poll() is not None:
                return self.proc.returncode
            time.sleep(float(self.rc["poll_s"]))
        return None

    def stop(self, cleanup=False):
        """Stop only the tree this object started; True when it is gone. cleanup=True also removes the temp folder."""
        gone = stop_process_tree(self.proc, float(self.rc["stop_timeout_s"]))
        if cleanup:
            self.cleanup()
        return gone

    def cleanup(self):
        shutil.rmtree(self.dir, ignore_errors=True)

    # ---- results
    def controller_problems(self):
        """Events of the controller's run log (logs/*.jsonl) that are errors: [(t, cat, msg)]. Empty = the controller logged no error."""
        bad = []
        for fn in sorted(glob.glob(os.path.join(self.log_dir, "*.jsonl"))):
            with open(fn, encoding="utf-8", errors="replace") as fh:
                for line in fh:
                    try:
                        ev = json.loads(line)
                    except ValueError:
                        continue
                    if ev.get("level") in ("ERROR", "CRITICAL") or "Traceback" in str(ev.get("trace", "")):
                        bad.append((ev.get("t"), ev.get("cat"), str(ev.get("msg"))[:200]))
        return bad

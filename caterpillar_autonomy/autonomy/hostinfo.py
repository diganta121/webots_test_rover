"""Which computer are we on (laptop / Jetson Orin Nano / other Linux), what can it do, and which settings suit it.

    info()          dict: os, arch, python, name (jetson | windows | linux | mac), jetson model, L4T / JetPack release,
                    cpu count, RAM GB, CUDA (only when torch is already imported or asked for), GPU name. Never raises.
    host_name()     'jetson' | 'windows' | 'linux' | 'mac'
    overlay(raw)    the `platforms.<name>` block of robot.yaml when `platform.auto` is true (load_config applies it after the
                    profile and BEFORE user_overrides.yaml, so the dashboard settings still win)

Named hostinfo (not platform) so it never shadows Python's own `platform` module.
"""
import os
import platform as _pf
import sys

_CACHE = {}


def _read(path):
    try:
        with open(path, "rb") as f:
            return f.read().decode("utf-8", "replace").replace("\x00", "").strip()
    except OSError:
        return ""


def jetson_model():
    """'NVIDIA Jetson Orin Nano Developer Kit' or '' (device tree on any Jetson / Tegra board)."""
    m = _read("/proc/device-tree/model")
    return m if ("jetson" in m.lower() or "tegra" in m.lower() or "orin" in m.lower()) else ""


def host_name():
    if "name" not in _CACHE:
        if sys.platform.startswith("win"):
            n = "windows"
        elif sys.platform == "darwin":
            n = "mac"
        elif jetson_model() or os.path.exists("/etc/nv_tegra_release"):
            n = "jetson"
        else:
            n = "linux"
        _CACHE["name"] = n
    return _CACHE["name"]


def _ram_gb():
    try:
        if sys.platform.startswith("win"):
            import ctypes

            class MS(ctypes.Structure):
                _fields_ = [("dwLength", ctypes.c_ulong), ("dwMemoryLoad", ctypes.c_ulong), ("ullTotalPhys", ctypes.c_ulonglong),
                            ("ullAvailPhys", ctypes.c_ulonglong), ("ullTotalPageFile", ctypes.c_ulonglong), ("ullAvailPageFile", ctypes.c_ulonglong),
                            ("ullTotalVirtual", ctypes.c_ulonglong), ("ullAvailVirtual", ctypes.c_ulonglong), ("ullExtendedVirtual", ctypes.c_ulonglong)]
            m = MS()
            m.dwLength = ctypes.sizeof(MS)
            ctypes.windll.kernel32.GlobalMemoryStatusEx(ctypes.byref(m))
            return round(m.ullTotalPhys / 2 ** 30, 1)
        for line in _read("/proc/meminfo").splitlines():
            if line.startswith("MemTotal:"):
                return round(int(line.split()[1]) / 2 ** 20, 1)
    except Exception:
        pass
    return None


def cuda_info(import_torch=False):
    """dict(torch, cuda, gpu, trt). Imports torch only when asked or when it is already imported (it takes seconds)."""
    out = dict(torch="", cuda=False, gpu="", trt=False)
    if import_torch or "torch" in sys.modules:
        try:
            import torch
            out["torch"] = str(torch.__version__)
            out["cuda"] = bool(torch.cuda.is_available())
            out["gpu"] = torch.cuda.get_device_name(0) if out["cuda"] else ""
        except Exception as e:
            out["torch"] = f"not usable: {type(e).__name__}"
    try:
        import importlib.util
        out["trt"] = importlib.util.find_spec("tensorrt") is not None
    except Exception:
        pass
    return out


def info(import_torch=False):
    """Never raises."""
    try:
        d = dict(name=host_name(), os=_pf.system(), release=_pf.release(), arch=_pf.machine(), python=_pf.python_version(),
                 cpus=os.cpu_count(), ram_gb=_ram_gb())
        if d["name"] == "jetson":
            d["jetson"] = jetson_model()
            d["l4t"] = _read("/etc/nv_tegra_release").split(",")[0][:60]
            d["power_mode"] = _read("/etc/nvpmodel.conf")[:0] or ""       # nvpmodel -q needs a shell; see JETSON.md
        d.update(cuda_info(import_torch))
        return d
    except Exception as e:
        return dict(name="unknown", error=repr(e))


def overlay(raw):
    """Settings for this computer from robot.yaml `platforms.<name>` (empty when platform.auto is false or nothing is set)."""
    p = raw.get("platform") or {}
    if not p.get("auto", True):
        return {}
    name = str(p.get("force") or host_name())
    return dict((raw.get("platforms") or {}).get(name) or {})

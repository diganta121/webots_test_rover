from pathlib import Path
import copy
import yaml

ROOT = Path(__file__).resolve().parents[1]


def load_config(path=None):
    p = Path(path) if path else ROOT / "config" / "robot.yaml"
    if not p.is_absolute():
        p = (Path.cwd() / p).resolve()
        if not p.exists():
            p = (ROOT / p.name).resolve()
    with p.open("r", encoding="utf-8") as f:
        cfg = yaml.safe_load(f) or {}
    validate_config(cfg)
    return cfg


def validate_config(cfg):
    required = ("mission", "camera", "control", "hardware", "physical_drive", "safety")
    missing = [k for k in required if k not in cfg]
    if missing:
        raise ValueError(f"Missing required config sections: {', '.join(missing)}")
    m = cfg["mission"]
    for k in ("start_tag_id", "excavation_tag_id", "dump_tag_id", "tag_size_m"):
        if k not in m:
            raise ValueError(f"mission.{k} is required")
    if float(m["tag_size_m"]) <= 0:
        raise ValueError("mission.tag_size_m must be > 0")
    pd = cfg["physical_drive"]
    if float(pd["wheel_diameter_m"]) <= 0 or float(pd["max_wheel_rpm"]) <= 0:
        raise ValueError("physical wheel diameter and RPM must be > 0")
    ch5 = cfg["hardware"].get("ch5", {})
    if int(ch5.get("stop_max", 1300)) >= int(ch5.get("auto_min", 1700)):
        raise ValueError("hardware.ch5.stop_max must be below auto_min")
    if float(cfg["safety"].get("host_watchdog_s", 0.35)) <= 0:
        raise ValueError("safety.host_watchdog_s must be > 0")
    return True


def deep_merge(base, overlay):
    out = copy.deepcopy(base)
    for key, value in (overlay or {}).items():
        if isinstance(value, dict) and isinstance(out.get(key), dict):
            out[key] = deep_merge(out[key], value)
        else:
            out[key] = copy.deepcopy(value)
    return out

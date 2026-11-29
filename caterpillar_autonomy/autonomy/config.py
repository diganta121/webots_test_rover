import copy
import os

import yaml

STAGE_FEATURES = {
    0: dict(camera=False, imu=False, encoders=False, ekf=False, lidar=False, mechanism=False, motion=False),
    1: dict(camera=True, imu=False, encoders=False, ekf=False, lidar=False, mechanism=False, motion=True),
    2: dict(camera=True, imu=True, encoders=False, ekf=False, lidar=False, mechanism=False, motion=True),
    3: dict(camera=True, imu=True, encoders=True, ekf=False, lidar=False, mechanism=False, motion=True),
    4: dict(camera=True, imu=True, encoders=True, ekf=True, lidar=False, mechanism=False, motion=True),
    5: dict(camera=True, imu=True, encoders=True, ekf=True, lidar=True, mechanism=False, motion=True),
    6: dict(camera=True, imu=True, encoders=True, ekf=True, lidar=True, mechanism=True, motion=True),
}

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))


def user_config_dir():
    """Where user_overrides.yaml lives (env CATERPILLAR_CONFIG_DIR lets tests keep it away from your real settings)."""
    return os.environ.get("CATERPILLAR_CONFIG_DIR") or os.path.join(ROOT, "config")


class Cfg(dict):
    """dict with attribute access (read only convenience)."""
    def __getattr__(self, k):
        try:
            v = self[k]
        except KeyError:
            raise AttributeError(k)
        return v


def _wrap(o):
    if isinstance(o, dict):
        return Cfg({k: _wrap(v) for k, v in o.items()})
    return o


def deep_merge(base, over):
    out = copy.deepcopy(base)
    for k, v in (over or {}).items():
        if isinstance(v, dict) and isinstance(out.get(k), dict):
            out[k] = deep_merge(out[k], v)
        else:
            out[k] = copy.deepcopy(v)
    return out


def load_config(path=None, stage=None, profile=None, overrides=None):
    path = path or os.path.join(ROOT, "config", "robot.yaml")
    with open(path, "r", encoding="utf-8") as f:
        raw = yaml.safe_load(f)
    prof = profile or raw.get("profile", "webots")
    raw = deep_merge(raw, raw.get("profiles", {}).get(prof, {}))
    raw.pop("profiles", None)
    raw["profile"] = prof
    if stage is not None:
        raw["stage"] = int(stage)
    uo = os.path.join(user_config_dir(), "user_overrides.yaml")   # written by the dashboard, one block per profile
    user = {}
    if os.path.exists(uo):
        with open(uo, "r", encoding="utf-8") as f:
            user = (yaml.safe_load(f) or {}).get(prof, {}) or {}
    if prof == "hardware":                                  # this computer (laptop / Jetson): platforms.<name>, BEFORE the user's settings
        from .hostinfo import host_name, overlay
        plat = deep_merge(deep_merge(dict(raw.get("platform") or {}), dict(user.get("platform") or {})),
                          dict((overrides or {}).get("platform") or {}))           # auto / force may be set in any layer
        raw = deep_merge(raw, overlay(dict(raw, platform=plat)))
        raw.setdefault("platform", {})["host"] = str(plat.get("force") or host_name())
    raw.pop("platforms", None)
    raw = deep_merge(raw, user)
    if os.environ.get("CATERPILLAR_DATA_DIR"):            # tests: keep away from your real data/ folder
        raw["memory"]["dir"] = os.environ["CATERPILLAR_DATA_DIR"]
    from .world import inject_world
    raw = deep_merge(raw, overrides or {})        # first: so world.flip_* and memory.* overrides reach the world builder
    inject_world(raw)
    raw = deep_merge(raw, overrides or {})        # again: explicit overrides (tests) win over the layout products
    feats = dict(STAGE_FEATURES[int(raw["stage"])])
    st = int(raw["stage"])
    feats["slam"] = bool(st >= 5 and raw["slam"]["enabled"])
    feats["depth"] = bool(raw["depth"]["enabled"])
    feats["yolo"] = bool(raw["yolo"]["enabled"])
    feats["vo"] = bool(raw["vo"]["enabled"])
    feats.update(raw.get("features") or {})
    raw["features"] = feats
    y = raw["yolo"]
    if y["backend"] == "auto":
        files = ([y["model"]] if y.get("rocks_enabled", True) else []) + [m.get("model") for m in (y.get("models") or {}).values()
                                                                          if isinstance(m, dict) and m.get("enabled", True)]
        have = any(f and os.path.exists(f if os.path.isabs(f) else os.path.join(ROOT, f)) for f in files)
        y["backend"] = "sim" if prof == "webots" else ("ultralytics" if have else "none")
    # YAML integer keys stay ints; make sure marker ids are ints
    raw["search"]["spin_cap_deg"] = min(float(raw["search"].get("spin_cap_deg", 720.0)), 720.0)     # HARD limit, whatever a file says
    raw["markers"] = {int(k): v for k, v in raw.get("markers", {}).items()}
    for m in raw["markers"].values():
        m.setdefault("sigma_m", 0.05)
    raw["mission"]["offsets"] = {int(k): v for k, v in raw["mission"]["offsets"].items()}
    return _wrap(raw)

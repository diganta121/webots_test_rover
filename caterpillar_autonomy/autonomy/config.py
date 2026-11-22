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
    uo = os.path.join(os.path.dirname(path), "user_overrides.yaml")   # written by the dashboard, one block per profile
    if os.path.exists(uo):
        with open(uo, "r", encoding="utf-8") as f:
            raw = deep_merge(raw, (yaml.safe_load(f) or {}).get(prof, {}))
    raw = deep_merge(raw, overrides or {})
    feats = dict(STAGE_FEATURES[int(raw["stage"])])
    feats.update(raw.get("features") or {})
    raw["features"] = feats
    # YAML integer keys stay ints; make sure marker ids are ints
    raw["markers"] = {int(k): v for k, v in raw.get("markers", {}).items()}
    raw["mission"]["offsets"] = {int(k): v for k, v in raw["mission"]["offsets"].items()}
    return _wrap(raw)

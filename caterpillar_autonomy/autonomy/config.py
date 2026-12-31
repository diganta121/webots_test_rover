import copy
import os

import yaml

from .runinfo import changes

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


def bot_name(profile="hardware"):
    """Another robot on the hardware profile (env CATERPILLAR_BOT, set by `--bot`): its block `bots.<name>` of robot.yaml, its own block in
    user_overrides.yaml. None = the rover. cfg["profile"] stays "hardware", so every rule for a real machine applies to it too."""
    return (os.environ.get("CATERPILLAR_BOT") or "").strip() or None if profile == "hardware" else None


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


def headless_overrides(ov, path=None):
    """main_real.py / main_sim.py --headless-rover: the overrides of robot.yaml's `headless_rover:` block (telemetry on, dashboard and its rendering
    off, the lowest-cost stream rates) UNDER the overrides the command line already made (`ov`): an explicit flag always wins. The block is
    plain data in robot.yaml, nothing is hardcoded here. It never changes telemetry.host: the LAN stays closed unless --telemetry-host says so."""
    path = path or os.path.join(ROOT, "config", "robot.yaml")
    with open(path, "r", encoding="utf-8") as f:
        block = (yaml.safe_load(f) or {}).get("headless_rover") or {}
    if (block.get("telemetry") or {}).get("host") is not None:
        raise ValueError("headless_rover.telemetry.host must not be set: use --telemetry-host")
    return deep_merge(block, ov)


def _sanitize_user(user, base, path=""):
    """Drop entries of user_overrides.yaml whose TYPE does not fit robot.yaml (a text where a number belongs, a list for a single value,
    a value for a whole section, NaN). Invariant 6: what the dashboard saved must never stop the rover from starting; before this a
    persisted garbage value made the core fault on every tick of every start (tools/fuzz_api.py). Returns (clean dict, [dropped])."""
    import math as _m
    out, dropped = {}, []
    if not isinstance(user, dict):
        return {}, [f"{path or '<root>'}: not a mapping"]
    for k, v in user.items():
        p = f"{path}.{k}" if path else str(k)
        b = base.get(k) if isinstance(base, dict) else None
        flex = p.startswith(("mission.roles.", "mission.tour", "mission.plan", "camera.source", "hardware.camera_index", "hardware.motor_port",
                             "hardware.lidar_port", "hardware.mechanism_port", "platform", "platforms", "markers", "features"))
        bad = None
        if isinstance(b, dict):
            if isinstance(v, dict):
                sub, d = _sanitize_user(v, b, p)
                out[k] = sub
                dropped += d
                continue
            if v is not None:
                bad = "a value for a whole section"
        elif isinstance(v, float) and not _m.isfinite(v):
            bad = "not a finite number"
        elif b is not None and not flex:
            if isinstance(b, bool) and not isinstance(v, (bool, int)):
                bad = "expected true / false"
            elif isinstance(b, (int, float)) and not isinstance(b, bool) and v is not None and (isinstance(v, (str, list, dict)) or isinstance(v, bool)):
                bad = "expected a number"
            elif isinstance(b, list) and not isinstance(v, list):
                bad = "expected a list"
            elif isinstance(b, str) and isinstance(v, (list, dict)):
                bad = "expected a text"
        if bad:
            dropped.append(f"{p} = {v!r}: {bad}")
        else:
            out[k] = v
    return out, dropped


def _arena_memory_dir(raw, overrides):
    """Each arena file keeps its own saved layout / learned tags / map: config/arena_2026.yaml -> <memory.dir>/arena_arena_2026.
    (A Setup layout saved for the old arena put tag 2 at the excavation wall; loading it over the 2026 file would be wrong.)
    The default arena keeps <memory.dir> itself (old data unchanged). An explicit memory.dir override wins; memory.per_arena: false = off."""
    m = raw.setdefault("memory", {})
    if ((overrides or {}).get("memory") or {}).get("dir") is not None or not m.get("per_arena", True):
        return
    af = str((raw.get("world") or {}).get("arena_file") or "config/arena.yaml")
    if os.path.isabs(af):
        try:
            af = os.path.relpath(af, ROOT)
        except ValueError:                          # another drive (Windows)
            pass
    af = af.replace("\\", "/")
    if af.startswith("./"):
        af = af[2:]
    if af == "config/arena.yaml":
        return
    stem = "".join(ch if ch.isalnum() or ch in "_-." else "_" for ch in os.path.splitext(os.path.basename(af))[0])
    m["dir"] = os.path.join(m.get("dir", "data"), "arena_" + stem)


def world_kind(cfg):
    """'arena' (the competition layout is a prior) or 'learned' (an unknown room: the map is learned). Anything else counts as arena."""
    k = str((cfg.get("world") or {}).get("kind", "arena")).lower()
    return "learned" if k == "learned" else "arena"


def apply_learned(raw):
    """world.kind: learned. The layout's walls, rocks and tag poles are NOT a prior, nothing compares the LiDAR with arena walls, no
    virtual walls; the map extent is world.learned.box, else the extent of the saved map, else lidar.grid_*. Called by load_config."""
    raw["slam"]["use_prior_map"] = False
    raw["arena_edge"]["virtual_walls"] = False
    raw["plausibility"]["lidar_walls"] = False
    raw["yolo"]["use_layout_prior"] = False
    box = (raw["world"].get("learned") or {}).get("box")
    src = "config"
    if box is not None:
        try:
            x0, y0, w, h = (float(v) for v in box)
            if w > 0 and h > 0:
                raw["lidar"]["grid_origin"], raw["lidar"]["grid_size_m"] = [x0, y0], [w, h]
                src = "world.learned.box"
        except (TypeError, ValueError):
            print("[config] world.learned.box ignored (needs [x0, y0, w, h] numbers)")
    else:
        from .memory import saved_grid_geometry
        g = saved_grid_geometry(raw["memory"]["dir"], raw["lidar"]["grid_res_m"])
        if g is not None:
            raw["lidar"]["grid_origin"], raw["lidar"]["grid_size_m"] = g
            src = "saved map"
    raw["_learned_extent"] = src


MOUNT_KEYS = {"x_m": 0.02, "y_m": 0.02, "z_m": 0.02, "pitch_deg": 0.5, "roll_deg": 0.5, "yaw_deg": 0.5}      # and how far two settings may differ


def one_mount(raw, user, over):
    """A RealSense is ONE device: colour (camera.*) and depth (depth.*) sit in the same place. Their mount comes from `realsense_mount`; what you set
    under depth.* replaces a value of the block, but not one you set in the block yourself, unless camera.* says the same (that is what the self-test
    writes: a fresh calibration wins). A camera.* value that says something else is NOT used. Returns
    the contradictions as warnings (health panel + console). Found on the recordings of 2026-12-12 / 12-16: camera 0.366 m / -10 deg, depth 0.67 m / 0."""
    block = raw.get("realsense_mount")
    if not isinstance(block, dict) or str((raw.get("camera") or {}).get("source")) != "realsense":
        return []
    mine = {s: set((user or {}).get(s) or {}) | set((over or {}).get(s) or {}) for s in ("realsense_mount", "depth", "camera")}
    out = []
    for k, tol in MOUNT_KEYS.items():
        b, d, c = (float((x or {}).get(k) or 0.0) for x in (block, raw["depth"], raw["camera"]))
        calibrated = k in mine["depth"] and k in mine["camera"] and abs(d - c) < 1e-6
        src, v = ("depth", d) if k in mine["depth"] and (calibrated or k not in mine["realsense_mount"]) else ("realsense_mount", b)
        for name, w in (("realsense_mount", b), ("depth", d), ("camera", c)):
            if k in mine[name] and abs(w - v) > tol:
                out.append(f"{name}.{k} = {w:g} contradicts {src}.{k} = {v:g}: the RealSense is one device, {v:g} is used for both. "
                           f"Measure it, set realsense_mount.{k} and delete {name}.{k}")
        block[k] = raw["depth"][k] = raw["camera"][k] = v
    if not block.get("x_verified") and "x_m" not in mine["depth"] and raw["depth"]["x_m"] > 0.0:
        raw["_config_notes"].append(f"realsense_mount.x_m = {raw['depth']['x_m']:g} is not measured: depth obstacles are taken as that much NEARER (depth.x_m 0) until you measure it and set "
                   "realsense_mount.x_verified: true")
        raw["depth"]["x_m"] = 0.0
    return out


def load_config(path=None, stage=None, profile=None, overrides=None):
    path = path or os.path.join(ROOT, "config", "robot.yaml")
    with open(path, "r", encoding="utf-8") as f:
        raw = yaml.safe_load(f)
    prof = profile or raw.get("profile", "webots")
    raw = deep_merge(raw, raw.get("profiles", {}).get(prof, {}))
    overlays = raw.pop("profiles", None) or {}
    bots, bot = raw.pop("bots", None) or {}, bot_name(prof)
    if bot:
        if bot not in bots:
            raise ValueError(f"unknown bot {bot!r} (--bot / CATERPILLAR_BOT): robot.yaml has {sorted(bots)}")
        raw = deep_merge(raw, bots[bot])
    raw["profile"], raw["bot"] = prof, bot or ""
    if stage is not None:
        raw["stage"] = int(stage)
    uo = os.path.join(user_config_dir(), "user_overrides.yaml")   # written by the dashboard, one block per profile
    user = {}
    if os.path.exists(uo):
        with open(uo, "r", encoding="utf-8") as f:
            user = (yaml.safe_load(f) or {}).get(bot or prof, {}) or {}
    if prof == "hardware":                                  # this computer (laptop / Jetson): platforms.<name>, BEFORE the user's settings
        from .hostinfo import host_name, overlay
        plat = deep_merge(deep_merge(dict(raw.get("platform") or {}), dict(user.get("platform") or {})),
                          dict((overrides or {}).get("platform") or {}))           # auto / force may be set in any layer
        raw = deep_merge(raw, overlay(dict(raw, platform=plat)))
        raw.setdefault("platform", {})["host"] = str(plat.get("force") or host_name())
    raw.pop("platforms", None)
    user, dropped = _sanitize_user(user, raw)
    if dropped:                                            # shown as config warnings (dashboard problems list + console), never fatal
        print("[config] user_overrides.yaml entries IGNORED (wrong type): " + "; ".join(dropped))
    changed = {"user": changes(raw, user)}                 # for the run log and the start-up lines (runinfo.py), nothing reads it to decide
    raw = deep_merge(raw, user)
    if stage is not None:                                  # an explicit stage (main_real.py --stage N) beats the stage the dashboard saved:
        raw["stage"] = int(stage)                          # before, `--stage 0` silently ran stage 6 when user_overrides.yaml said stage: 6
    raw["_config_warnings"] = ["user_overrides.yaml entry ignored: " + d for d in dropped]
    raw["_config_notes"] = []                              # true but not a fault: shown (preflight WARN, health panel), never a NO-GO
    if changed["user"] and os.path.getmtime(uo) < os.path.getmtime(path):     # 2026-12-25: old camera values won over the new ones without a word
        raw["_config_notes"].append(f"user_overrides.yaml is older than robot.yaml and changes {len(changed['user'])} setting(s): check that they are still meant")
    if os.environ.get("CATERPILLAR_DATA_DIR"):            # tests: keep away from your real data/ folder
        raw["memory"]["dir"] = os.environ["CATERPILLAR_DATA_DIR"]
    from .world import inject_world
    changed["code"] = changes(raw, overrides)
    raw["_changes"] = changed
    if os.environ.get("CATERPILLAR_NO_WALLS") == "1":    # --no-walls: a run by the competition rules, nothing may switch the walls on again
        overrides = deep_merge(overrides or {}, {"competition": {"no_walls": True}})
    raw = deep_merge(raw, overrides or {})        # first: so world.flip_* and memory.* overrides reach the world builder
    _arena_memory_dir(raw, overrides)
    inject_world(raw)
    # an arena file may carry mission defaults (arena_2026.yaml: roles + tour by map points); robot.yaml loses to them, your own
    # settings (user_overrides.yaml from the dashboard, code overrides) win
    am = getattr(raw.get("_world"), "L", {}).get("mission") or {}
    mine = set((user.get("mission") or {})) | set(((overrides or {}).get("mission") or {}))
    for k, v in am.items():
        if k not in mine:
            raw["mission"][k] = copy.deepcopy(v)
    raw = deep_merge(raw, overrides or {})        # again: explicit overrides (tests) win over the layout products
    clash = one_mount(raw, user, overrides)
    if clash:
        print("[config] CAMERA MOUNT: " + "; ".join(clash))
        raw["_config_warnings"] += clash
    if raw["_config_notes"]:
        print("[config] " + "; ".join(raw["_config_notes"]))
    if world_kind(raw) == "learned":
        apply_learned(raw)
    feats = dict(STAGE_FEATURES[int(raw["stage"])])
    st = int(raw["stage"])
    feats["slam"] = bool(st >= 5 and raw["slam"]["enabled"])
    feats["depth"] = bool(raw["depth"]["enabled"])
    feats["yolo"] = bool(raw["yolo"]["enabled"])
    feats["vo"] = bool(raw["vo"]["enabled"])
    feats["stvl"] = bool((raw.get("stvl") or {}).get("enabled"))      # shown as a switch in the dashboard; the core still needs depth or LiDAR to build it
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
    raw["_profile_overlays"] = overlays          # sections only one profile has (hardware.*): app.check_value allows them
    return _wrap(raw)

"""Seeded heightfield terrain shared by the kinematic simulator and the Webots world generator (PLAN_v7 W7, SIM-01 / SIM-02).

One generator, one seed -> the same ground in kinsim (`autonomy/sim/kinsim.py`, config `sim.terrain`) and in Webots
(`tools/make_terrain_world.py` samples `Terrain.height` into an ElevationGrid). Frames: the internal / world frame (x right, y up,
z up, metres). Heights are relative to the flat arena floor (z = 0).

    t = Terrain.from_config(cfg)          # None when sim.terrain.enabled is false (the default)
    t.height(x, y)                        # exact analytic height, vectorised (steps are real vertical faces)
    t.height_r(x, y)                      # bilinear from the cached raster (what the ray caster uses)
    t.normal(x, y), t.slope_deg(x, y)     # from the raster gradient
    t.raycast(O, D, t_min, t_max)         # first hit parameter t of rays O + t D with the ground (inf = none)
    t.truth_layers(limits, res)           # TRUTH for scoring: h, slope_deg, step_m, rough_m, reason (uint8), lethal (bool)

Feature list (`sim.terrain.features`, or a preset's list; positions in the internal frame; *_deg in degrees):
    {type: dunes,  amp, wavelength, yaw_deg, phase}            two crossed sine waves (amp = peak height)
    {type: noise,  amp, scale}                                 sum of random sinusoids (sand roughness), seeded
    {type: bump,   x, y, r, h}                                 cosine bump of radius r (h < 0 = dip)
    {type: hill,   x, y, yaw_deg, height, angle_deg, top_m, width_m, down_deg, side_deg}
                   truncated pyramid: up-slope `angle_deg` along yaw, flat top `top_m` long, down-slope `down_deg` (>= 89 = vertical
                   drop: a platform edge), sides `side_deg` (>= 89 = vertical). A long hill driven along its flank = a side slope.
    {type: step,   x, y, yaw_deg, length_m, width_m, height}   box with vertical faces (height < 0 = a pit with vertical walls)
    {type: crater, x, y, r, depth, rim_h}                      parabolic bowl (wall slope at the rim = atan(2 depth / r)) + rim
    {type: rock,   x, y, r, h}                                 not part of the heightfield: a cylinder standing on the ground
Features fade to 0 within `edge_fade_m` of the walls and inside `clear` discs (the start pose is always clear), so the tags and the
start stand on flat ground. Outside the arena the ground is `-sim.platform_h_m` (the hall floor below a raised arena) or 0.
"""
import copy
import math

import numpy as np

REASONS = {0: "ok", 1: "slope", 2: "side_slope", 3: "step", 4: "rough", 5: "drop", 6: "unknown", 7: "obstacle"}

DEFAULTS = {
    "enabled": False,
    "preset": "medium",            # flat | easy | medium | hard (see PRESETS); `features` (a list) replaces the preset's list
    "seed": 0,                     # the world identity: same seed + preset = same ground in kinsim and Webots
    "features": None,
    "extra_features": [],          # appended to the preset's list
    "raster_m": 0.02,              # raster for ray casting and truth layers
    "margin_m": 1.0,               # raster beyond the arena walls
    "edge_fade_m": 0.6,            # features fade to 0 near the walls (the tags stand on flat ground)
    "clear": [],                   # extra flat discs [{x, y, r}]; the start pose is added (r = clear_start_m)
    "clear_start_m": 0.7,
    "craters_from_layout": True,   # the layout's craters (sim.craters) become real bowls (depth = crater.depth or crater_depth_m)
    "crater_depth_m": 0.12,
    "depth": {                     # the simulated D435 depth stream (render_depth with terrain on)
        "hfov_deg": 87.0, "vfov_deg": 58.0, "width": 160, "height": 96,
        "noise": True, "noise_a": 0.002, "noise_b": 0.001,      # sigma(z) = a + b z^2 (metres)
        "gray": True,              # frame.aux["rs_gray"]: a sand-textured gray image registered to the depth (for VIO)
    },
    "imu": "body",                 # body = frame.imu is the BNO055-like body IMU (as before); realsense = frame.imu is the camera IMU
    "lidar_z_m": 0.13,             # LiDAR scan-plane height above the ground (Webots rosbot: 0.131) unless lidar.z_m is set
    "physical": {                  # what the rover can physically do (TRUTH events; not the planner's limits). Real-rover guesses:
        "max_step_up_m": 0.06,     #   a wheel climbs a step up to ~0.75 x wheel radius (0.08 m wheels); above: blocked (event step_blocked)
        "max_drop_m": 0.10,        #   a wheel dropping more than this in one move = fell off an edge (event fall)
        "max_climb_deg": 28.0,     #   uphill grip goes to zero at this pitch (sand); no event, the rover just stops making progress
        "tip_pitch_deg": 35.0,     #   |pitch| above this = tipped over (event tip_over, rover immobilised)
        "tip_roll_deg": 30.0,      #   |roll| above this = rolled over (event tip_over)
        "clearance_m": 0.10,       #   ground under the belly higher than this above the wheel plane = high-centred (event high_centered)
        "wheelbase_m": None,       #   None = 0.75 x robot.length_m
        "as_collision": True,      #   failure events also set KinSim.collided (run results report them like a collision)
        "immobilise": True,        #   tip_over leaves the rover unable to move
    },
}

# Presets: positions are for the 9 x 5 m rulebook arena (internal frame), jittered by the seed. Tags stand at x = 0.1 / 8.9 (flat
# margins). The middle band x 2.2 .. 7.4 holds the features; terrain_eval.SCENARIOS drives across them.
PRESETS = {
    "flat": [],
    "easy": [   # gentle 5-10 deg ramps, small bumps, dunes
        {"type": "dunes", "amp": 0.025, "wavelength": 1.8, "yaw_deg": 15},
        {"type": "noise", "amp": 0.004, "scale": 0.45},
        {"type": "hill", "x": 3.6, "y": 2.5, "yaw_deg": 0, "height": 0.12, "angle_deg": 6, "top_m": 0.8, "width_m": 1.6, "side_deg": 8},
        {"type": "hill", "x": 6.0, "y": 3.6, "yaw_deg": 90, "height": 0.15, "angle_deg": 10, "top_m": 0.4, "width_m": 1.2, "side_deg": 10},
        {"type": "bump", "x": 5.2, "y": 1.5, "r": 0.45, "h": 0.05},
        {"type": "bump", "x": 2.8, "y": 1.2, "r": 0.35, "h": 0.04},
        {"type": "bump", "x": 6.8, "y": 1.9, "r": 0.4, "h": -0.04},
        {"type": "rock", "x": 4.8, "y": 3.7, "r": 0.15, "h": 0.18},
    ],
    # easy2 (owner 2026-12-16): "easy" with the same difficulty but a different layout and sizes: wide low swell, a 45 deg cross hill,
    # longer dune wavelength, four rocks of different size. Zone points (7.9, 2.5) and (1.1, 0.75) and the start disc stay clear.
    "easy2": [
        {"type": "dunes", "amp": 0.020, "wavelength": 2.4, "yaw_deg": -20},
        {"type": "noise", "amp": 0.003, "scale": 0.60},
        {"type": "hill", "x": 4.2, "y": 1.8, "yaw_deg": 0, "height": 0.10, "angle_deg": 5, "top_m": 1.4, "width_m": 2.2, "side_deg": 6},
        {"type": "hill", "x": 6.2, "y": 3.2, "yaw_deg": 45, "height": 0.12, "angle_deg": 8, "top_m": 0.6, "width_m": 0.9, "side_deg": 8},
        {"type": "bump", "x": 3.2, "y": 3.1, "r": 0.50, "h": 0.05},
        {"type": "bump", "x": 5.6, "y": 1.0, "r": 0.30, "h": 0.04},
        {"type": "bump", "x": 7.1, "y": 3.9, "r": 0.40, "h": -0.05},
        {"type": "rock", "x": 3.4, "y": 2.0, "r": 0.12, "h": 0.15},
        {"type": "rock", "x": 5.0, "y": 2.9, "r": 0.18, "h": 0.20},
        {"type": "rock", "x": 6.8, "y": 1.4, "r": 0.10, "h": 0.12},
        {"type": "rock", "x": 2.6, "y": 3.7, "r": 0.14, "h": 0.16},
    ],
    # easy3 (owner 2026-12-16): "easy" with many small things: short dunes, a hill across the middle, five small bumps / dips, eight small rocks.
    "easy3": [
        {"type": "dunes", "amp": 0.030, "wavelength": 1.4, "yaw_deg": 40},
        {"type": "noise", "amp": 0.006, "scale": 0.35},
        {"type": "hill", "x": 4.8, "y": 3.0, "yaw_deg": 90, "height": 0.18, "angle_deg": 9, "top_m": 0.5, "width_m": 1.0, "side_deg": 9},
        {"type": "hill", "x": 3.2, "y": 1.6, "yaw_deg": 20, "height": 0.10, "angle_deg": 7, "top_m": 1.0, "width_m": 1.2, "side_deg": 7},
        {"type": "bump", "x": 2.4, "y": 2.2, "r": 0.28, "h": 0.04},
        {"type": "bump", "x": 5.9, "y": 1.7, "r": 0.25, "h": 0.04},
        {"type": "bump", "x": 6.6, "y": 3.6, "r": 0.30, "h": -0.04},
        {"type": "bump", "x": 4.0, "y": 4.1, "r": 0.26, "h": -0.03},
        {"type": "bump", "x": 7.2, "y": 0.9, "r": 0.28, "h": 0.04},
        {"type": "rock", "x": 2.2, "y": 2.9, "r": 0.09, "h": 0.12},
        {"type": "rock", "x": 3.0, "y": 3.5, "r": 0.11, "h": 0.14},
        {"type": "rock", "x": 3.9, "y": 0.9, "r": 0.08, "h": 0.10},
        {"type": "rock", "x": 4.4, "y": 2.2, "r": 0.10, "h": 0.12},
        {"type": "rock", "x": 5.5, "y": 3.9, "r": 0.09, "h": 0.11},
        {"type": "rock", "x": 6.1, "y": 2.3, "r": 0.12, "h": 0.14},
        {"type": "rock", "x": 6.6, "y": 1.0, "r": 0.08, "h": 0.10},
        {"type": "rock", "x": 7.2, "y": 3.3, "r": 0.10, "h": 0.12},
    ],
    "medium": [  # 15 deg ramp, 8 cm step, real craters, a side slope
        {"type": "dunes", "amp": 0.035, "wavelength": 1.6, "yaw_deg": 25},
        {"type": "noise", "amp": 0.005, "scale": 0.45},
        {"type": "hill", "x": 4.5, "y": 2.5, "yaw_deg": 0, "height": 0.25, "angle_deg": 15, "top_m": 0.6, "width_m": 1.4, "side_deg": 15},
        {"type": "step", "x": 3.0, "y": 1.3, "yaw_deg": 0, "length_m": 0.9, "width_m": 1.6, "height": 0.08},
        {"type": "hill", "x": 6.3, "y": 4.1, "yaw_deg": 0, "height": 0.30, "angle_deg": 12, "top_m": 1.2, "width_m": 0.2, "side_deg": 12},
        {"type": "crater", "x": 6.2, "y": 1.4, "r": 0.35, "depth": 0.12, "rim_h": 0.03},
        {"type": "crater", "x": 7.0, "y": 2.4, "r": 0.3, "depth": 0.10, "rim_h": 0.03},
        {"type": "crater", "x": 5.6, "y": 0.8, "r": 0.28, "depth": 0.10, "rim_h": 0.02},
        {"type": "bump", "x": 2.6, "y": 3.4, "r": 0.4, "h": 0.06},
        {"type": "rock", "x": 5.3, "y": 3.5, "r": 0.15, "h": 0.18},
        {"type": "rock", "x": 2.4, "y": 2.4, "r": 0.15, "h": 0.18},
    ],
    "hard": [   # 25-30 deg slopes, 20 cm step / drop, a raised platform edge, deep craters, steep side slope
        {"type": "dunes", "amp": 0.045, "wavelength": 1.4, "yaw_deg": 35},
        {"type": "noise", "amp": 0.007, "scale": 0.45},
        {"type": "hill", "x": 4.4, "y": 2.6, "yaw_deg": 0, "height": 0.40, "angle_deg": 30, "top_m": 0.5, "width_m": 1.2, "side_deg": 25},
        {"type": "hill", "x": 3.0, "y": 1.1, "yaw_deg": 0, "height": 0.20, "angle_deg": 12, "top_m": 1.0, "width_m": 1.4,
         "down_deg": 90, "side_deg": 90},                          # raised platform: gentle ramp up, then a 20 cm vertical drop-off edge
        {"type": "step", "x": 6.0, "y": 3.9, "yaw_deg": 0, "length_m": 1.0, "width_m": 1.6, "height": 0.20},
        {"type": "hill", "x": 2.8, "y": 3.7, "yaw_deg": 0, "height": 0.35, "angle_deg": 20, "top_m": 1.4, "width_m": 0.1, "side_deg": 20},
        {"type": "crater", "x": 6.3, "y": 1.5, "r": 0.4, "depth": 0.20, "rim_h": 0.04},
        {"type": "crater", "x": 7.1, "y": 2.6, "r": 0.35, "depth": 0.18, "rim_h": 0.04},
        {"type": "step", "x": 5.5, "y": 0.7, "yaw_deg": 0, "length_m": 0.5, "width_m": 0.5, "height": -0.15},
        {"type": "rock", "x": 5.3, "y": 2.6, "r": 0.15, "h": 0.18},
        {"type": "rock", "x": 3.8, "y": 4.0, "r": 0.18, "h": 0.2},
        {"type": "rock", "x": 7.6, "y": 3.6, "r": 0.15, "h": 0.18},
    ],
    # "real": what the owner expects in the real arena (2026-12-14): NO steep slopes, many tiny obstacles (smaller than the rover), and
    # craters 30 cm deep (cannot be recovered from: wall slope atan(2 * 0.30 / 0.30) = 63 deg). Use with acrylic walls and a high camera.
    "real": [
        {"type": "dunes", "amp": 0.012, "wavelength": 2.0, "yaw_deg": 15},
        {"type": "noise", "amp": 0.004, "scale": 0.45},
        {"type": "crater", "x": 3.0, "y": 1.6, "r": 0.30, "depth": 0.30, "rim_h": 0.03},
        {"type": "crater", "x": 4.6, "y": 3.5, "r": 0.35, "depth": 0.30, "rim_h": 0.03},
        {"type": "crater", "x": 5.8, "y": 1.2, "r": 0.28, "depth": 0.30, "rim_h": 0.03},
        {"type": "crater", "x": 6.9, "y": 2.9, "r": 0.32, "depth": 0.30, "rim_h": 0.03},
        {"type": "crater", "x": 2.6, "y": 3.2, "r": 0.25, "depth": 0.30, "rim_h": 0.02},
        {"type": "crater", "x": 7.3, "y": 1.0, "r": 0.27, "depth": 0.30, "rim_h": 0.02},
        {"type": "bump", "x": 3.9, "y": 2.4, "r": 0.20, "h": 0.04},
        {"type": "bump", "x": 5.3, "y": 2.2, "r": 0.18, "h": 0.03},
        {"type": "rock", "x": 2.5, "y": 2.3, "r": 0.07, "h": 0.10},
        {"type": "rock", "x": 3.5, "y": 0.9, "r": 0.06, "h": 0.08},
        {"type": "rock", "x": 3.7, "y": 3.9, "r": 0.09, "h": 0.12},
        {"type": "rock", "x": 4.3, "y": 1.7, "r": 0.06, "h": 0.08},
        {"type": "rock", "x": 4.9, "y": 4.1, "r": 0.08, "h": 0.10},
        {"type": "rock", "x": 5.1, "y": 2.9, "r": 0.07, "h": 0.09},
        {"type": "rock", "x": 5.6, "y": 0.6, "r": 0.06, "h": 0.08},
        {"type": "rock", "x": 6.3, "y": 2.0, "r": 0.09, "h": 0.12},
        {"type": "rock", "x": 6.4, "y": 3.9, "r": 0.07, "h": 0.10},
        {"type": "rock", "x": 7.0, "y": 4.2, "r": 0.06, "h": 0.08},
        {"type": "rock", "x": 7.5, "y": 2.0, "r": 0.08, "h": 0.10},
        {"type": "rock", "x": 2.9, "y": 4.3, "r": 0.07, "h": 0.09},
    ],
}

_JITTER ={"x": 0.08, "y": 0.08, "yaw_deg": 4.0}          # seed jitter of preset feature placements (m, deg)


def deep_merge(a, b):
    out = copy.deepcopy(a)
    for k, v in (b or {}).items():
        out[k] = deep_merge(out[k], v) if isinstance(v, dict) and isinstance(out.get(k), dict) else copy.deepcopy(v)
    return out


def terrain_cfg(cfg):
    """sim.terrain merged over DEFAULTS (works before the lead adds the yaml block)."""
    return deep_merge(DEFAULTS, ((cfg.get("sim") or {}).get("terrain") or {}))


def _arena(cfg):
    a = (cfg.get("sim") or {}).get("arena") or {"cx": 4.5, "cy": 2.5, "w": 9.0, "h": 5.0}
    return float(a["cx"]), float(a["cy"]), float(a["w"]), float(a["h"])


class Terrain:
    def __init__(self, features, arena=(4.5, 2.5, 9.0, 5.0), seed=0, raster_m=0.02, margin_m=1.0, edge_fade_m=0.6, clear=(),
                 outside_h=0.0, jitter=True):
        self.seed = int(seed)
        self.cx, self.cy, self.w, self.h = (float(v) for v in arena)
        self.x0, self.x1 = self.cx - self.w / 2, self.cx + self.w / 2
        self.y0, self.y1 = self.cy - self.h / 2, self.cy + self.h / 2
        self.res = float(raster_m)
        self.margin = float(margin_m)
        self.fade = float(edge_fade_m)
        self.clear = [dict(c) for c in clear]
        self.outside_h = float(outside_h)
        rng = np.random.default_rng(10007 + self.seed)
        self.features, self.rocks = [], []
        for f in features or []:
            f = dict(f)
            if jitter:
                for k, s in _JITTER.items():
                    if k in f:
                        f[k] = float(f[k]) + float(rng.uniform(-s, s))
            if f["type"] == "rock":
                self.rocks.append(dict(kind="rock", x=float(f["x"]), y=float(f["y"]), r=float(f["r"]), h=float(f.get("h", 0.18)),
                                       uid=f"t{len(self.rocks)}"))
                continue
            if f["type"] == "dunes":
                f.setdefault("phase", float(rng.uniform(0, 2 * math.pi)))
                f.setdefault("phase2", float(rng.uniform(0, 2 * math.pi)))
            if f["type"] == "noise":
                k = 12
                sc = float(f.get("scale", 0.3))
                ang = rng.uniform(0, 2 * math.pi, k)
                lam = sc * rng.uniform(0.6, 1.8, k)
                f["_kx"], f["_ky"] = np.cos(ang) * 2 * math.pi / lam, np.sin(ang) * 2 * math.pi / lam
                f["_ph"] = rng.uniform(0, 2 * math.pi, k)
                a = rng.uniform(0.5, 1.0, k)
                f["_a"] = a / np.sqrt(np.sum(a ** 2) / 2.0)                       # normalised: the noise RMS height = amp
            self.features.append(f)
        self._raster = None
        self._grad = None
        self.piles = []                                    # sand dumped during the run (autonomy/sim/pile.py): cones [dict(x, y, r, h)] on top of the ground

    def set_piles(self, piles):
        self.piles = [dict(p) for p in piles]
        self._raster = self._grad = None

    # ------------------------------------------------------------------ construction from the config
    @classmethod
    def from_config(cls, cfg, force=False):
        tc = terrain_cfg(cfg)
        if not (tc.get("enabled") or force):
            return None
        feats = tc["features"] if tc.get("features") is not None else PRESETS.get(str(tc.get("preset", "flat")), [])
        feats = [dict(f) for f in feats] + [dict(f) for f in (tc.get("extra_features") or [])]
        jitter = tc.get("features") is None
        if tc.get("craters_from_layout", True):
            for c in (cfg.get("sim") or {}).get("craters") or []:
                feats.append({"type": "crater", "x": c["x"], "y": c["y"], "r": c["r"], "depth": c.get("depth", tc["crater_depth_m"]),
                              "rim_h": 0.02, "_layout": True})
        clear = list(tc.get("clear") or [])
        sp = cfg.get("start_pose")
        if sp and tc.get("clear_start_m", 0) > 0:
            clear.append({"x": sp["x"], "y": sp["y"], "r": tc["clear_start_m"]})
        H = float((cfg.get("sim") or {}).get("platform_h_m", 0.0) or 0.0)
        t = cls(feats, _arena(cfg), tc.get("seed", 0), tc.get("raster_m", 0.02), tc.get("margin_m", 1.0), tc.get("edge_fade_m", 0.6),
                clear, outside_h=-H, jitter=jitter)
        t.cfg = tc
        return t

    # ------------------------------------------------------------------ exact height
    def _fmask(self, x, y):
        """1 inside the feature area, fading to 0 at the walls and in the clear discs (smoothstep)."""
        m = np.ones(np.broadcast(x, y).shape)
        if self.fade > 0:
            d = np.minimum(np.minimum(x - self.x0, self.x1 - x), np.minimum(y - self.y0, self.y1 - y))
            s = np.clip((d - 0.1) / self.fade, 0.0, 1.0)
            m = m * s * s * (3 - 2 * s)
        for c in self.clear:
            d = np.hypot(x - c["x"], y - c["y"])
            s = np.clip((d - c["r"]) / 0.4, 0.0, 1.0)
            m = m * s * s * (3 - 2 * s)
        return m

    @staticmethod
    def _local(f, x, y):
        a = math.radians(f.get("yaw_deg", 0.0))
        dx, dy = x - f["x"], y - f["y"]
        return dx * math.cos(a) + dy * math.sin(a), -dx * math.sin(a) + dy * math.cos(a)

    @staticmethod
    def _tan(deg):
        return np.inf if deg >= 89.0 else math.tan(math.radians(deg))

    def _feature(self, f, x, y):
        t = f["type"]
        if t == "dunes":
            a = math.radians(f.get("yaw_deg", 0.0))
            k = 2 * math.pi / float(f["wavelength"])
            u = x * math.cos(a) + y * math.sin(a)
            v = -x * math.sin(a) + y * math.cos(a)
            return float(f["amp"]) * (0.7 * np.sin(k * u + f["phase"]) + 0.3 * np.sin(0.63 * k * v + f["phase2"]))
        if t == "noise":
            ph = np.multiply.outer(x, f["_kx"]) + np.multiply.outer(y, f["_ky"]) + f["_ph"]
            return float(f["amp"]) * (np.sin(ph) @ f["_a"])
        if t == "bump":
            d = np.hypot(x - f["x"], y - f["y"])
            return np.where(d < f["r"], float(f["h"]) * 0.5 * (1 + np.cos(np.pi * np.minimum(d / f["r"], 1.0))), 0.0)
        if t == "crater":
            d = np.hypot(x - f["x"], y - f["y"])
            r, dep = float(f["r"]), float(f["depth"])
            bowl = np.where(d < r, -dep * (1 - (d / r) ** 2), 0.0)
            rim = float(f.get("rim_h", 0.0)) * np.exp(-((d - r) / (0.25 * r)) ** 2)
            return bowl + rim
        if t == "step":
            u, v = self._local(f, x, y)
            inside = (np.abs(u) <= f["length_m"] / 2) & (np.abs(v) <= f["width_m"] / 2)
            return np.where(inside, float(f["height"]), 0.0)
        if t == "hill":
            u, v = self._local(f, x, y)
            H = float(f["height"])
            top = float(f.get("top_m", 0.0)) / 2
            wid = float(f.get("width_m", 1.0)) / 2
            tu = self._tan(float(f["angle_deg"]))
            td = self._tan(float(f.get("down_deg", f["angle_deg"])))
            ts = self._tan(float(f.get("side_deg", f["angle_deg"])))
            with np.errstate(invalid="ignore"):
                pu = np.where(u < -top, H - (-top - u) * tu, np.where(u > top, H - (u - top) * td, H))
                pv = np.where(np.abs(v) > wid, H - (np.abs(v) - wid) * ts, H)
            p = np.minimum(pu, pv)
            p = np.where(np.isnan(p), 0.0, p)
            return np.clip(p, 0.0, H)
        raise ValueError(f"unknown terrain feature type {t!r}")

    def height(self, x, y):
        """Exact ground height at (x, y) (arrays or scalars, broadcast)."""
        x = np.asarray(x, np.float64)
        y = np.asarray(y, np.float64)
        h = np.zeros(np.broadcast(x, y).shape)
        for f in self.features:
            h = h + self._feature(f, x, y)
        h = h * self._fmask(x, y)
        for p in self.piles:
            h = h + p["h"] * np.maximum(0.0, 1.0 - np.hypot(x - p["x"], y - p["y"]) / p["r"])
        if self.outside_h != 0.0:
            out = (x < self.x0) | (x > self.x1) | (y < self.y0) | (y > self.y1)
            h = np.where(out, self.outside_h, h)
        return h if h.shape else float(h)

    # ------------------------------------------------------------------ raster (ray casting, truth layers)
    @property
    def raster(self):
        """(H float32 (ny, nx), gx0, gy0, res): heights at cell centres gx0 + i res, gy0 + j res."""
        if self._raster is None:
            r = self.res
            gx0, gy0 = self.x0 - self.margin, self.y0 - self.margin
            nx = int(round((self.w + 2 * self.margin) / r)) + 1
            ny = int(round((self.h + 2 * self.margin) / r)) + 1
            xs, ys = gx0 + np.arange(nx) * r, gy0 + np.arange(ny) * r
            H = np.empty((ny, nx), np.float32)
            for j0 in range(0, ny, 64):                        # in row blocks (the noise feature makes (n, 12) temporaries)
                X, Y = np.meshgrid(xs, ys[j0:j0 + 64])
                H[j0:j0 + 64] = self.height(X, Y)
            self._raster = (H, gx0, gy0, r)
            self.hmin, self.hmax = float(H.min()), float(H.max())
        return self._raster

    def height_r(self, x, y):
        """Bilinear height from the raster (what the ray caster sees)."""
        import cv2
        H, gx0, gy0, r = self.raster
        x = np.asarray(x, np.float32)
        y = np.asarray(y, np.float32)
        shp = np.broadcast(x, y).shape
        mx = ((np.broadcast_to(x, shp) - gx0) / r).astype(np.float32).reshape(1, -1)
        my = ((np.broadcast_to(y, shp) - gy0) / r).astype(np.float32).reshape(1, -1)
        out = _remap(H, mx, my)
        return out.reshape(shp) if shp else float(out[0, 0])

    def _gradients(self):
        if self._grad is None:
            H, gx0, gy0, r = self.raster
            gy, gx = np.gradient(H.astype(np.float64), r)
            self._grad = (gx.astype(np.float32), gy.astype(np.float32))
        return self._grad

    def normal(self, x, y):
        """Unit ground normal(s) (..., 3) from the raster gradient."""
        gx, gy = self._gradients()
        H, gx0, gy0, r = self.raster
        x = np.asarray(x, np.float32)
        y = np.asarray(y, np.float32)
        shp = np.broadcast(x, y).shape
        mx = ((np.broadcast_to(x, shp) - gx0) / r).astype(np.float32).reshape(1, -1)
        my = ((np.broadcast_to(y, shp) - gy0) / r).astype(np.float32).reshape(1, -1)
        a, b = _remap(gx, mx, my).ravel(), _remap(gy, mx, my).ravel()
        n = np.stack([-a, -b, np.ones_like(a)], -1)
        n /= np.linalg.norm(n, axis=-1, keepdims=True)
        return n.reshape(shp + (3,))

    def slope_deg(self, x, y):
        n = self.normal(x, y)
        return np.degrees(np.arccos(np.clip(n[..., 2], -1, 1)))

    def raycast(self, O, D, t_min=0.05, t_max=8.0, samples=80, refine=7):
        """First intersection parameter t of the rays O + t D (D: (N, 3), any length) with the raster ground; inf = no hit.
        Each ray is sampled `samples` times between t_min and where it leaves the height band of the whole map (below its lowest
        point: a sure hit) or t_max; the first sample below the ground is refined by `refine` bisection steps + a linear step.
        A bump thinner than the sample spacing along a grazing ray can be missed (spacing <= (t_max - t_min) / samples)."""
        H, gx0, gy0, r = self.raster
        O = np.asarray(O, np.float32)
        D = np.array(D, np.float32)
        D[np.abs(D[:, 2]) < 1e-7, 2] = -1e-7                 # exactly horizontal rays: a tiny fall (the t-of-height division below)
        n = len(D)
        out = np.full(n, np.inf, np.float32)
        zend = O[2] + D[:, 2] * t_max
        cand = np.nonzero(np.minimum(O[2], zend) <= self.hmax + 1e-3)[0]      # rays that stay above the highest point cannot hit
        if len(cand) == 0:
            return out
        Dc = D[cand]
        with np.errstate(divide="ignore", invalid="ignore"):
            tb = np.where(Dc[:, 2] < -1e-6, (self.hmin - 1e-3 - O[2]) / Dc[:, 2], t_max)
        thi = np.clip(tb, t_min, t_max).astype(np.float32)
        s = np.linspace(0.0, 1.0, int(samples), dtype=np.float32)
        for c0 in range(0, len(cand), 8192):                  # chunks keep the (N, S) temporaries small
            Dk = Dc[c0:c0 + 8192]
            T = np.multiply.outer(thi[c0:c0 + 8192] - t_min, s)
            T += t_min
            mx = np.multiply.outer(Dk[:, 0] / r, s)            # map coordinates, built in place (fewer passes over (N, S))
            mx *= (thi[c0:c0 + 8192] - t_min)[:, None]
            mx += ((O[0] + Dk[:, 0] * t_min - gx0) / r)[:, None]
            my = np.multiply.outer(Dk[:, 1] / r, s)
            my *= (thi[c0:c0 + 8192] - t_min)[:, None]
            my += ((O[1] + Dk[:, 1] * t_min - gy0) / r)[:, None]
            G = _remap(H, mx, my)
            G -= O[2]
            G /= Dk[:, 2:3]                                     # ground height -> the t where the ray is at that height
            # below ground  <=>  z(t) <= g  <=>  t >= tg for a falling ray, t <= tg for a rising one
            below = np.where((Dk[:, 2] < 0)[:, None], T >= G, T <= G) if (Dk[:, 2] >= 0).any() else (T >= G)
            k = np.argmax(below, 1)
            hit = below[np.arange(len(k)), k]
            idx = np.nonzero(hit)[0]
            if len(idx) == 0:
                continue
            k = k[idx]
            hi = T[idx, k]
            lo = np.where(k > 0, T[idx, np.maximum(k - 1, 0)], 0.0).astype(np.float32)
            Dh = Dk[idx]

            def f(tq):
                g = _remap(H, ((O[0] + Dh[:, 0] * tq - gx0) / r)[None, :], ((O[1] + Dh[:, 1] * tq - gy0) / r)[None, :])[0]
                return O[2] + Dh[:, 2] * tq - g
            for _ in range(refine):
                mid = 0.5 * (lo + hi)
                b = f(mid) <= 0
                hi = np.where(b, mid, hi)
                lo = np.where(b, lo, mid)
            fl, fh = f(lo), f(hi)
            with np.errstate(divide="ignore", invalid="ignore"):
                a = np.where(fl - fh > 1e-9, fl / (fl - fh), 1.0)
            out[cand[c0 + idx]] = lo + np.clip(a, 0.0, 1.0) * (hi - lo)
        return out

    # ------------------------------------------------------------------ truth layers (scoring)
    def truth_layers(self, limits=None, res=0.05, rocks=None, window_m=0.15):
        """TRUTH traversability for scoring. limits: max_slope_deg, max_step_m, max_drop_m, max_roughness_m (missing = physical).
        Returns dict(h, slope_deg, step_m, rough_m, reason (uint8, REASONS), lethal (bool), x0, y0, res, nx, ny): cell (j, i) is
        centred at (x0 + i res, y0 + j res). step_m = largest height jump to a neighbour cell; slope = plane over `window_m`."""
        import cv2
        ph = self.cfg.get("physical", DEFAULTS["physical"]) if hasattr(self, "cfg") else DEFAULTS["physical"]
        lim = dict(max_slope_deg=float(ph["max_climb_deg"]), max_step_m=float(ph["max_step_up_m"]), max_drop_m=float(ph["max_drop_m"]),
                   max_roughness_m=0.05)
        lim.update({k: float(v) for k, v in (limits or {}).items() if v is not None and k in lim})
        x0, y0 = self.x0, self.y0
        nx, ny = int(round(self.w / res)) + 1, int(round(self.h / res)) + 1
        X, Y = np.meshgrid(x0 + np.arange(nx) * res, y0 + np.arange(ny) * res)
        h = np.empty((ny, nx), np.float32)
        for j0 in range(0, ny, 64):
            h[j0:j0 + 64] = self.height(X[j0:j0 + 64], Y[j0:j0 + 64])
        k = max(1, int(round(window_m / res / 2)))
        hp = np.pad(h, k, mode="edge")
        gx = (hp[k:-k, 2 * k:] - hp[k:-k, :-2 * k]) / (2 * k * res)
        gy = (hp[2 * k:, k:-k] - hp[:-2 * k, k:-k]) / (2 * k * res)
        slope = np.degrees(np.arctan(np.hypot(gx, gy))).astype(np.float32)
        h1 = np.pad(h, 1, mode="edge")
        step = np.zeros_like(h)
        for dj in (-1, 0, 1):
            for di in (-1, 0, 1):
                if dj or di:
                    step = np.maximum(step, np.abs(h1[1 + dj:1 + dj + ny, 1 + di:1 + di + nx] - h))
        ks = 2 * k + 1
        mean = cv2.blur(h, (ks, ks), borderType=cv2.BORDER_REPLICATE)
        rough = np.sqrt(np.maximum(cv2.blur(h * h, (ks, ks), borderType=cv2.BORDER_REPLICATE) - mean * mean, 0)).astype(np.float32)
        reason = np.zeros(h.shape, np.uint8)
        reason[rough > lim["max_roughness_m"]] = 4
        reason[slope > lim["max_slope_deg"]] = 1
        reason[step > lim["max_step_m"]] = 3
        reason[step > lim["max_drop_m"]] = 5
        for o in (self.rocks if rocks is None else rocks):
            d = np.hypot(X - o["x"], Y - o["y"])
            reason[d <= o["r"]] = 7
        return dict(h=h, slope_deg=slope, step_m=step.astype(np.float32), rough_m=rough, reason=reason, lethal=reason > 0,
                    x0=x0, y0=y0, res=res, nx=nx, ny=ny, limits=lim)


def _remap(H, mx, my):
    """Bilinear lookup of H at fractional (col, row) maps (any 2D shape <= 32767 per side); outside = edge value."""
    import cv2
    mx = np.ascontiguousarray(mx, np.float32)
    my = np.ascontiguousarray(my, np.float32)
    if mx.ndim == 1:
        mx, my = mx[None, :], my[None, :]
    if mx.shape[1] > 32000:                                  # cv2.remap: map sides < SHRT_MAX
        n = mx.shape[1]
        return np.concatenate([_remap(H, mx[:, i:i + 32000], my[:, i:i + 32000]) for i in range(0, n, 32000)], 1)
    return cv2.remap(H, mx, my, cv2.INTER_LINEAR, borderMode=cv2.BORDER_REPLICATE)


def lookup(layers, x, y, key="lethal"):
    """Value of a truth layer at world points (nearest cell); outside = False / 0."""
    i = np.round((np.asarray(x) - layers["x0"]) / layers["res"]).astype(int)
    j = np.round((np.asarray(y) - layers["y0"]) / layers["res"]).astype(int)
    ok = (i >= 0) & (i < layers["nx"]) & (j >= 0) & (j < layers["ny"])
    a = layers[key]
    out = np.zeros(np.shape(i), a.dtype)
    out[ok] = a[j[ok], i[ok]]
    return out


# Named terrain worlds: the SAME overrides drive kinsim (tools/terrain_eval.py) and the Webots world generator
# (tools/make_terrain_world.py -> worlds/v7_terrain_<name>.wbt). The layout's rocks / craters are left out (the preset places its
# own); the flat start disc is FIXED at the layout start so a scenario that starts elsewhere still gets the same ground.
WORLDS = {"easy": ("easy", 1), "medium": ("medium", 2), "hard": ("hard", 3), "real": ("real", 4), "easy2": ("easy2", 5), "easy3": ("easy3", 6)}
LAYOUT_START = (0.9606, 4.1938)


def world_overrides(name, seed=None):
    """Config overrides of the named terrain world (preset, seed): {"sim": {...}} for load_config / run_mission."""
    preset, s0 = WORLDS.get(name, (name, 0))
    return {"sim": {"obstacles": [], "craters": [],
                    "terrain": {"enabled": True, "preset": preset, "seed": int(s0 if seed is None else seed), "clear_start_m": 0.0,
                                "clear": [{"x": LAYOUT_START[0], "y": LAYOUT_START[1], "r": 0.7}]}}}

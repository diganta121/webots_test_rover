"""Synthetic terrain scenes for the planner tests and tools/plan_debug_png.py (PLN-01 / PLN-02).

Every scene is a height function h(x, y) in WORLD metres on the occupancy-grid geometry of the hardware profile (origin -0.5, -0.5,
10 x 6 m, 5 cm cells = 200 x 120), plus a start / goal. ``build(scene, risk)`` returns (cfg, grid, trav, emap) with the trav lethal set
put into ``grid.terrain`` exactly as the core does (runtime.planner_mask -> grid.set_terrain)."""
import math

import numpy as np

import tests  # noqa: F401  (temp config / data dirs)
from autonomy.config import load_config
from autonomy.lidar_proc import OccupancyGrid
from autonomy.terrain.traversability import Traversability

T15 = math.tan(math.radians(15.0))


class FakeElevation:
    """Stand-in with the ElevationMap attributes of PLAN_v7.md W2."""

    def __init__(self, h, res, ox, oy, seen=None, std=0.005):
        self.h = np.asarray(h, np.float32)
        self.ny, self.nx = self.h.shape
        self.seen = np.ones(self.h.shape, bool) if seen is None else np.asarray(seen, bool)
        self.var = np.full(self.h.shape, std * std, np.float32)
        self.res, self.ox, self.oy = res, ox, oy
        self.rev = 1
        self.h[~self.seen] = np.nan


def cfg_grid(profile="hardware", mode="potential"):
    ov = {"sim": {"obstacles": [], "craters": []}, "lidar": dict(map_mode=mode), "slam": {"use_prior_map": False}}
    cfg = load_config(profile=profile, stage=5, overrides=ov)
    return cfg, OccupancyGrid(cfg)


def xy(grid):
    x = grid.ox + (np.arange(grid.nx) + 0.5) * grid.res
    y = grid.oy + (np.arange(grid.ny) + 0.5) * grid.res
    return np.meshgrid(x, y)


# ----------------------------------------------------------------------------- height functions (world x, y arrays -> h)
def flat(X, Y):
    return np.zeros_like(X)


def cone(cx, cy, r, slope_deg, top=None):
    """A cone hill of radius r and flank slope slope_deg (flat-topped at `top` if given)."""
    def f(X, Y):
        d = np.hypot(X - cx, Y - cy)
        h = np.maximum(r - d, 0.0) * math.tan(math.radians(slope_deg))
        return np.minimum(h, top) if top is not None else h
    return f


def side_strip(y0, y1, slope_deg):
    """Ground 0 below y0, a plane rising with y (gradient along +y) between y0 and y1, a plateau above y1."""
    def f(X, Y):
        return np.clip(Y - y0, 0.0, y1 - y0) * math.tan(math.radians(slope_deg))
    return f


def ridge(x0, slope_deg, rise=1.0, top=1.0):
    """A ridge across the whole map (along y): rises along +x over `rise` m, flat `top` m, falls over `rise` m."""
    def f(X, Y):
        t = math.tan(math.radians(slope_deg))
        up = np.clip(X - x0, 0.0, rise) * t
        dn = np.clip(X - (x0 + rise + top), 0.0, rise) * t
        return up - dn
    return f


def basin_with_ramp(cx, cy, R, depth, ramp_w, ramp_deg):
    """A sunken round basin (floor -depth, vertical walls) entered by ONE ramp from the west (-x side)."""
    L = depth / math.tan(math.radians(ramp_deg))

    def f(X, Y):
        h = np.where(np.hypot(X - cx, Y - cy) < R, -depth, 0.0)
        xr = cx - R + 0.3                                        # the ramp reaches the floor a little inside the rim
        on = (np.abs(Y - cy) < ramp_w / 2) & (X > xr - L) & (X < cx)
        hr = -np.clip((X - (xr - L)) / L, 0.0, 1.0) * depth      # 0 at the top end, -depth from xr on
        return np.where(on, hr, h)
    return f


def plateau(cx, cy, half, height):
    def f(X, Y):
        return np.where((np.abs(X - cx) < half) & (np.abs(Y - cy) < half), height, 0.0)
    return f


def rough_patch(cx, cy, hw, hh, amp=0.025, lam=0.4):
    def f(X, Y):
        inside = (np.abs(X - cx) < hw) & (np.abs(Y - cy) < hh)
        return np.where(inside, amp * np.sin(2 * np.pi * X / lam) * np.sin(2 * np.pi * Y / lam), 0.0)
    return f


def add(*fs):
    def f(X, Y):
        return sum(g(X, Y) for g in fs)
    return f


SCENES = {
    # name: (height fn, start, goal)
    "hill_steep": (cone(4.5, 2.5, 1.2, 25.0), (1.0, 2.5), (8.0, 2.5)),
    "hill_gentle": (cone(4.5, 2.5, 1.2, 8.0), (1.0, 2.5), (8.0, 2.5)),
    "ridge_15": (ridge(3.5, 15.0), (1.0, 2.5), (8.0, 2.5)),
    "side_strip_15": (side_strip(1.5, 3.5, 15.0), (1.0, 2.5), (8.0, 2.5)),
    "side_strip_15_headon": (side_strip(1.5, 3.5, 15.0), (4.5, 0.6), (4.5, 4.6)),
    "side_strip_8": (side_strip(1.5, 3.5, 8.0), (1.0, 2.5), (8.0, 2.5)),
    "basin_ramp": (basin_with_ramp(5.0, 2.5, 1.5, 0.25, 1.6, 10.0), (8.7, 2.5), (5.2, 2.5)),
    "plateau": (plateau(4.5, 2.5, 1.0, 0.3), (1.0, 2.5), (4.5, 2.5)),
    "rough": (add(rough_patch(4.5, 2.5, 1.0, 1.6), plateau(4.5, 2.5, 0.15, 0.3)), (1.0, 2.5), (8.0, 2.5)),   # + a lethal box
}


def build(scene, risk=0.3, profile="hardware", mode="potential", limits=None, put_in_grid=True):
    fn, start, goal = SCENES[scene] if isinstance(scene, str) else scene
    cfg, grid = cfg_grid(profile, mode)
    X, Y = xy(grid)
    emap = FakeElevation(fn(X, Y), grid.res, grid.ox, grid.oy)
    trav = Traversability(cfg)
    trav.update(emap, limits, risk)
    if put_in_grid:
        grid.set_terrain(trav.lethal)
    return cfg, grid, trav, emap, start, goal

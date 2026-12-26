"""Ground classes of the floor map: what KIND of ground is each cell (planner, speed, 3D view).

Input: the fused floor heights (elevation.ElevationMap) and their analysis (traversability.Traversability). Output: one code per cell.

  0 UNKNOWN   never seen
  1 SMOOTH    shown as "easy"
  2 ROUGH     "medium": drivable, slower: slope from rough_slope_deg, or uneven from rough_rms_m
  3 HARSH     "hard": drivable only when needed: slope from harsh_slope_deg, uneven from harsh_rms_m, or height difference above harsh_height_m under the
              rover's footprint together with a slope from rough_slope_deg (owner's rule, 2026-12-24)
  4 OBSTACLE  a SHARP edge or a thing standing on the ground higher than terrain.limits.max_step_m. Much lower than harsh_height_m on purpose: rocks
              only 10-14 cm high stopped the rover (chassis underside 6.5 cm)
  5 CRATER    a hole: the ground rises more than crater_depth_m in EVERY direction; marked out to its edge (crater_edge_m)
  6 STEEP     a slope above terrain.limits.max_slope_deg

4, 5 and 6 are impassable. Thresholds: `terrain.classes` and `terrain.limits` in config/robot.yaml.
"""
import functools

import cv2
import numpy as np

from . import traversability as T

UNKNOWN, SMOOTH, ROUGH, HARSH, OBSTACLE, CRATER, STEEP = range(7)
NAMES = ("unknown", "easy", "medium", "hard", "obstacle", "crater", "too steep")       # what the operator sees
IMPASSABLE = (OBSTACLE, CRATER, STEEP)
COLORS = np.array([[92, 98, 106], [84, 160, 92], [236, 200, 64], [236, 124, 36], [200, 40, 52], [122, 74, 176], [200, 40, 52]], np.uint8)   # too steep: red like an obstacle
DEFAULTS = {"rough_slope_deg": 8.0, "harsh_slope_deg": 14.0, "rough_rms_m": 0.012, "harsh_rms_m": 0.022, "harsh_height_m": 0.15, "footprint_m": 0.5,
            "min_cells": 3, "edge_looks": 2, "crater_grow_m": 0.1, "edge_only_m": 0.075, "ledge_m": 0.0, "crater_depth_m": 0.065, "crater_reach_m": 0.6, "crater_edge_m": 0.03}


def params(cfg_terrain=None):
    return {**DEFAULTS, **((cfg_terrain or {}).get("classes") or {})}


def relief(emap, footprint_m):
    """Highest minus lowest seen height within the rover's footprint around each cell (m)."""
    seen = np.asarray(emap.seen, bool)
    h = np.asarray(emap.h, np.float32)
    k = max(1, int(round(footprint_m / float(emap.res)))) | 1
    ker = np.ones((k, k), np.uint8)
    hi = cv2.dilate(np.where(seen, h, -1e3).astype(np.float32), ker)
    lo = cv2.erode(np.where(seen, h, 1e3).astype(np.float32), ker)
    return np.where(seen, hi - lo, 0.0).astype(np.float32)


def hole_depth(emap, use, reach_m):
    """How deep each cell lies in a HOLE: the lowest of the highest points met in eight directions within reach_m, minus its own height (m).
    The foot of a hill, a valley and the strip along a wall have at least one open side, so they give about 0; a crater rises all round.
    Only cells in `use` count as ground (no walls, no rocks); fewer than six directions with seen ground = unknown = 0."""
    none = np.float32(-1e9)
    h0 = np.asarray(emap.h, np.float32)
    h = np.where(use, h0, none)
    n = max(1, int(round(reach_m / float(emap.res))))
    low, dirs = np.full(h.shape, np.inf, np.float32), np.zeros(h.shape, np.int8)
    for ker, at in _rays8(n):
        top = cv2.dilate(h, ker, anchor=at, borderType=cv2.BORDER_CONSTANT, borderValue=float(none))      # the highest ground met in this direction
        ok = top > none
        dirs += ok.view(np.int8)
        low = np.minimum(low, np.where(ok, top, np.float32(np.inf)))
    d = low - h0
    return np.where((dirs >= 6) & np.isfinite(d), np.maximum(d, 0.0), 0.0).astype(np.float32)


@functools.lru_cache(maxsize=8)
def _rays8(n):
    """hole_depth: (kernel, anchor) per direction; the kernel holds the cells 1..n steps away on one side (diagonals: the same length in metres)."""
    out = []
    for dy, dx in ((0, 1), (0, -1), (1, 0), (-1, 0), (1, 1), (1, -1), (-1, 1), (-1, -1)):
        m = n if dy == 0 or dx == 0 else max(1, int(round(n / 1.414)))
        ker = np.zeros((m + 1 if dy else 1, m + 1 if dx else 1), np.uint8)
        ay, ax = (0 if dy >= 0 else m), (0 if dx >= 0 else m)
        for k in range(1, m + 1):
            ker[ay + dy * k, ax + dx * k] = 1
        out.append((ker, (ax, ay)))
    return out


def _grow(core, allowed, steps):
    """`core` spread through connected `allowed` cells, at most `steps` cells far (a hole is all of its sloping sides, not only its deep middle)."""
    if not core.any():
        return core
    out, may, ker = core.astype(np.uint8), (core | allowed).astype(np.uint8), np.ones((3, 3), np.uint8)
    n = cv2.countNonZero(out)
    for _ in range(steps):
        out = cv2.bitwise_and(cv2.dilate(out, ker), may)
        m = cv2.countNonZero(out)
        if m == n:
            break
        n = m
    return out.astype(bool)


def ledge(h, seen):
    """Largest height difference over TWO cells (10 cm) that each cell lies in (m). A step seldom falls on the border of two cells: 7.8 cm were 5.1 + 3 cm in the
    map, "medium" ground by the jump between neighbours alone, and the route led over it (Webots medium 2026-12-26)."""
    H = np.where(np.asarray(seen, bool), np.asarray(h, np.float32), np.nan)
    ny, nx = H.shape
    out = np.zeros(H.shape, np.float32)
    for dy, dx, n in ((0, 2, 2), (2, 0, 2), (1, 1, 1), (1, -1, 1)):            # a diagonal neighbour is 7 cm away
        x0 = max(-dx, 0)
        w = nx - abs(dx)
        d = np.nan_to_num(np.abs(H[dy:, x0 + dx:x0 + dx + w] - H[:ny - dy, x0:x0 + w]))
        for k in range(n + 1):                                                  # both ends and the cell between them
            y, x = dy * k // n, x0 + dx * k // n
            q = out[y:y + ny - dy, x:x + w]
            np.maximum(q, d, out=q)
    return out


def _drop_specks(mask, n):
    """Remove blobs smaller than n cells (single noisy cells)."""
    if n <= 1 or not mask.any():
        return mask
    _, lab = cv2.connectedComponents(mask.astype(np.uint8), connectivity=8)
    return mask & (np.bincount(lab.reshape(-1)) >= n)[lab]


def classify(emap, trav, cfg_terrain=None):
    """uint8 (ny, nx) of the codes above, on the grid of `emap`. `trav` must have been updated from the same map."""
    p = params(cfg_terrain)
    seen = np.asarray(emap.seen, bool)
    out = np.full(seen.shape, UNKNOWN, np.uint8)
    if trav is None or np.shape(trav.known) != seen.shape:
        return out
    known = np.asarray(trav.known, bool) & seen
    deg = np.degrees(T.no_nan(trav.slope))
    rms = T.no_nan(trav.roughness)
    out[known] = SMOOTH
    out[known & ((deg >= p["rough_slope_deg"]) | (rms >= p["rough_rms_m"]))] = ROUGH
    tall = relief(emap, p["footprint_m"]) >= p["harsh_height_m"]
    out[known & ((deg >= p["harsh_slope_deg"]) | (rms >= p["harsh_rms_m"]) | (tall & (deg >= p["rough_slope_deg"])))] = HARSH
    L = trav.limits
    steep = trav.reason_is(T.SLOPE, known & (deg > float(L["max_slope_deg"])))
    out[_drop_specks(steep, p["min_cells"])] = STEEP
    up, down = np.asarray(trav.above), np.asarray(trav.below)
    # walls and things standing on the ground are no rim; the sharp edge of a hole itself is
    sharp = known & (up > float(L["max_step_m"])) & (up > down)
    ground = known & ~sharp
    depth = hole_depth(emap, ground, p["crater_reach_m"])
    crater = _drop_specks(ground & (depth > p["crater_depth_m"]), p["min_cells"])
    crater = _grow(crater, ground & (depth > p["crater_edge_m"]), int(round(p["crater_reach_m"] / float(emap.res))))      # the whole hole
    jump = np.asarray(trav.step)
    # an edge with something standing up beside it counts from max_step_m; a bare edge (nothing rises there: two passes of the map that do not quite
    # agree) only from edge_only_m. Bare edges of 5.6-5.9 cm on a smooth hillside closed the only way (2026-12-24)
    rises = cv2.dilate((known & (up > 0.5 * float(L["max_step_m"]))).astype(np.uint8), np.ones((3, 3), np.uint8)).astype(bool)
    step = known & (jump > float(L["max_step_m"])) & (rises | (jump > p["edge_only_m"]))
    seam = None
    if getattr(emap, "edge_n", None) is not None and emap.edge_n.shape == seen.shape:         # steps no single picture has shown: two visits disagree
        seam = ~cv2.dilate((emap.edge_n >= int(p["edge_looks"])).astype(np.uint8), np.ones((3, 3), np.uint8)).astype(bool)
        step &= ~seam
    out[known & (jump > float(L["max_step_m"])) & ~step] = HARSH
    # a sharp edge belongs to the thing it bounds: the rim of a hole is crater, everything else that is sharp is an obstacle
    near_hole = cv2.dilate(crater.astype(np.uint8), np.ones((3, 3), np.uint8)).astype(bool)
    crater |= step & near_hole & (down > up)                # a sheer inner wall belongs to its hole
    obst = known & ~crater & (step | trav.reason_is(T.OBSTACLE, known & (up > float(L["max_step_m"]))))
    if seam is not None:
        obst &= ~seam
    out[_drop_specks(obst, p["min_cells"])] = OBSTACLE
    crater = _drop_specks(crater, p["min_cells"])
    k = int(round(float(p["crater_grow_m"]) / float(emap.res)))
    if k > 0 and crater.any():                              # the outer rim slopes too gently to count as hole, but a wheel on it slides in (medium 2026-12-25)
        crater = cv2.dilate(crater.astype(np.uint8), cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (2 * k + 1, 2 * k + 1))).astype(bool) & (out != OBSTACLE)
    out[crater] = CRATER
    if float(p["ledge_m"]) > 0.0 and seam is not None:
        thing = cv2.dilate(np.isin(out, (OBSTACLE, CRATER)).astype(np.uint8), np.ones((5, 5), np.uint8)).astype(bool)      # its foot is no step of its own
        out[_drop_specks(known & ~seam & ~thing & (ledge(emap.h, seen) > float(p["ledge_m"])), p["min_cells"])] = STEEP
    return out


def summary(cls, res):
    """Area per class in m2 (for the status line and the viewer's legend)."""
    n = np.bincount(np.asarray(cls).ravel(), minlength=len(NAMES))
    return {NAMES[i]: round(float(n[i]) * res * res, 2) for i in range(1, len(NAMES))}

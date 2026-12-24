"""Traversability of a 2.5D elevation map: how bad is each ground cell, and WHY.

Input: an elevation map with the ElevationMap attributes of PLAN_v7.md W2 (``h`` mean height, ``var``, ``seen``, ``res``,
``ox``, ``oy``, ``nx``, ``ny``, ``rev``; arrays are (ny, nx), row = y, cell centre = origin + (i + 0.5) * res, the same
convention as ``lidar_proc.OccupancyGrid``). Output layers (all (ny, nx)):

  cost       float32 0..1   soft cost (1.0 = lethal); scaled by the risk slider
  lethal     bool           a HARD limit is exceeded (never relaxed by the risk slider)
  reason     uint8          REASONS code: why the cell is lethal, or the dominant soft cost (0 = ok)
  slope      float32 rad    steepest slope of the plane fitted over the footprint window (nan where it cannot be fitted)
  gx, gy     float32        that plane's gradient dh/dx, dh/dy (world axes) -> slope_along(heading)
  roughness  float32 m      RMS residual of that plane fit
  step       float32 m      largest height jump to a 4-neighbour (a sharp edge: box side, ledge, hole wall)
  above      float32 m      height above the local ground (positive obstacle: rock, box)
  below      float32 m      depth below the local ground (negative obstacle: hole, crater)

SEMANTICS (important for the planner): lethal / step / obstacle / drop mark the HAZARD cells themselves, like the hits of
the occupancy grid; the planner must inflate the lethal mask by the rover radius exactly as it inflates occupancy (put it
into the obstacle evidence BEFORE inflation, like ``OccupancyGrid.blind``). Slope and roughness are properties of the ground
around the cell (a plane fitted over the rover-footprint window ``window_m``).

HOW EACH HAZARD IS FOUND (all vectorised: box sums / morphology with OpenCV, no Python loop over cells):

  ground     morphology of the height map with a disc of ``ground_win_m``: open-then-close (stones removed, then the dips between
             them filled) is the reference for bumps, close-then-open for holes. Both remove features narrower than the disc and
             keep ramps (a monotone profile survives an opening / closing exactly) and plateaus.
  obstacle   h - ground > max_step + allow   (allow = r_disc * tan(local mean |slope|, capped at max_slope): an opening lowers a
             ridge / dune crest by r * tan(slope); a box top has zero slope and its sides are step cells, excluded from the mean)
  drop       ground - h > max_drop + allow   (a hole / crater narrower than the disc)
  step       4-neighbour |dh| > max_step     (axis neighbours only: a 25 deg ramp at 5 cm cells is 2.3 cm per cell; a straight
             edge in any direction always has an axis neighbour across it)
  slope      least-squares plane over the window, fitted only on known cells that are not obstacle / drop / step cells
  roughness  RMS residual of that plane
  unknown    not seen, or height std above ``max_std_m``; policy ``unknown``: lethal | cost | allowed_near_known
  shadow     unknown cells that are likely DROPS hidden from the camera (occlusion shadow behind a lip / inside a hole), lethal
             'drop' whatever the unknown policy: (1) within 2 cells of a known step / drop cell; (2) inside an unseen gap
             (<= shadow_gap_m, along x or y) whose two known ends do not line up: one end extrapolated across the gap with the
             mean of the fitted gradients at both ends misses the other by > max_drop + shadow_gap_tol * gap (a down-ledge seen from above: its foot is
             hidden); (3) an unseen blob ENCLOSED by seen ground with shadow_min_area_m2 <= area <= shadow_max_area_m2 (the
             bottom of a hole the camera looks over); a small blob touching (1) / (2) is shadow as a whole. Cells the wheels
             have been on (``driven``, from SafeMemory) are never unknown / shadow.

PITCH VS SIDE SLOPE (the cell has no heading): with the steepest slope theta of the cell, the BEST heading is along the fall
line (roll 0, pitch theta) when max_slope_deg >= max_side_slope_deg (across it otherwise: pitch 0, roll theta). The cell is
LETHAL 'slope' only when even that best heading exceeds its limit: theta > max(max_slope_deg, max_side_slope_deg). Cells with
min(...) < theta <= max(...) are NOT lethal but direction-restricted: reason 'side_slope' (soft cost), and the planner must
check each step with ``slope_along(heading)`` (pitch along the heading, roll across it) against both limits. We do NOT allow
diagonal headings that keep both components under their limits while the total tilt exceeds both (tan^2 p + tan^2 r =
tan^2 theta): the total tilt is what the IMU tilt_stop sees.

RISK (0 = cautious .. 1 = only the hard limits): each soft term is t = clip(value / limit, 0, 1) ** (1 + 2 * risk), the soft
cost is max(t) + 0.2 * (sum(t) - max(t)), capped at 0.95, times (1 - 0.7 * risk). Risk bends and scales SOFT costs only;
the hard limits never move.
"""
from __future__ import annotations

import math

import cv2
import numpy as np

REASONS = {0: "ok", 1: "slope", 2: "side_slope", 3: "step", 4: "rough", 5: "drop", 6: "unknown", 7: "obstacle"}
OK, SLOPE, SIDE_SLOPE, STEP, ROUGH, DROP, UNKNOWN, OBSTACLE = range(8)
UNKNOWN_POLICIES = ("lethal", "cost", "allowed_near_known")

# Rover geometry behind the defaults (hardware profile of config/robot.yaml, 2026-12-01):
#   wheels 160 mm diameter -> r = 0.08 m (NOTE: robot.yaml hardware says wheel_radius_m: 0.80, which is 10x the 160 mm in its own
#   comment; a typo the lead should fix: encoders / kinsim use it), length 0.50, width 0.45, track 0.60 (all CALIBRATE);
#   ground clearance NOT in the config: guessed 0.10 m (CALIBRATE: measure the lowest point of the chassis / dump bin);
#   imu.tilt_warn_deg 12 (slows to 0.7), imu.tilt_stop_deg 25 (holds the rover); depth.obstacle_min_h 0.06 (old 2D band).
GEOMETRY_GUESS = {"wheel_radius_m": 0.08, "ground_clearance_m": 0.10}

DEFAULTS = {
    "limits": {
        # HARD limits: a cell beyond any of these is lethal at every risk setting.
        "max_slope_deg": 18.0,       # climbing / descending head-on. tilt_stop 25 - 7 deg margin: ~5 deg of transient pitch from
                                     # sinkage / bumps on sand + ~2 deg map slope error. Loose sand traction also ends near 15-20 deg
                                     # for small skid-steer rovers. CALIBRATE: drive a measured ramp, watch slip and pitch.
        "max_side_slope_deg": 12.0,  # across the slope (roll). = imu.tilt_warn_deg: a skid steer slides sideways downhill on sand long
                                     # before it rolls (static rollover ~45 deg for a 0.45 m wide body with the CoG guessed at 0.2 m),
                                     # and roll cannot be corrected with the throttle. CALIBRATE.
        "max_step_m": 0.05,          # min(0.6 * wheel radius 0.08 = 0.048 (a wheel climbs a sharp edge of ~half its radius on sand),
                                     # ground clearance 0.10 / 2 (guess, CALIBRATE)) and below the old 2D depth band 0.06 so terrain
                                     # lethal stays a superset of the old depth obstacles on flat ground. Applies up AND down.
        "max_roughness_m": 0.03,     # RMS of the ground about its plane under the footprint: 3 cm RMS ~ 10 cm peak-to-valley = the
                                     # guessed clearance (high-centering). CALIBRATE with the clearance.
        "max_drop_m": 0.085,          # depth of a hole / crater below the local ground: a wheel (r 0.08) that drops deeper than its radius
                                     # cannot roll out and the body sits on the rim. Sharp-walled holes are also caught by max_step.
        "unknown": "cost",           # lethal | cost | allowed_near_known. 'cost': the global planner may route through unseen ground (it
                                     # must, to explore) at unknown_cost; occlusion shadows behind a lip are lethal drops anyway; the
                                     # LOCAL map (safety) should use 'allowed_near_known' or 'lethal'.
    },
    "risk": 0.3,                     # 0 cautious .. 1 only the hard limits (soft costs bend and shrink; hard limits never move)
    "window_m": 0.45,                # plane-fit window (slope, roughness): about the rover width / wheel base
    "ground_win_m": 0.5,             # objects / holes narrower than this are obstacles / drops above / below the local ground;
                                     # wider ones are plateaus / basins whose edges are steps or slopes
    "min_fit_frac": 0.3,             # a plane needs this fraction of the window known (else slope / roughness are unknown: nan)
    "max_std_m": 0.05,               # a cell whose height std (sqrt var) is above this counts as unknown
    "unknown_cost": 0.6,             # soft cost of an unknown cell (policy cost / allowed_near_known)
    "near_known_m": 0.3,             # allowed_near_known: unknown within this of a known non-lethal cell = cost, farther = lethal
    "shadow_gap_m": 1.5,             # an unseen gap up to this long whose two known ends do not line up = a hidden drop / step
    "shadow_gap_tol": 0.02,          # ... allowed mismatch: max_drop + this * gap length (m per m: curvature over the gap)
    "shadow_min_area_m2": 0.02,      # an unseen blob ENCLOSED by seen ground, between these areas, is a likely hole (a 0.4 m hole
    "shadow_max_area_m2": 0.3,       # whose bottom the camera cannot see); smaller = sensor dropouts, larger = unexplored ground
}


def _odd(n):
    n = max(int(round(n)), 1)
    return n if n % 2 else n + 1


def no_nan(a):
    """a with 0 for nan (np.nan_to_num(a, nan=0.0) for arrays without inf, several times faster)."""
    return np.where(np.isnan(a), a.dtype.type(0), a)


def _disc(k):
    return cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (k, k))


def merged(cfg_terrain=None, limits=None, risk=None):
    """DEFAULTS <- cfg['terrain'] <- explicit limits / risk. Returns (params, limits, risk)."""
    p = {k: v for k, v in DEFAULTS.items() if k != "limits"}
    lim = dict(DEFAULTS["limits"])
    ct = dict(cfg_terrain or {})
    lim.update(ct.pop("limits", None) or {})
    p.update({k: v for k, v in ct.items() if k in p})
    if limits:
        lim.update(limits)
    r = p["risk"] if risk is None else risk
    r = min(max(float(r), 0.0), 1.0)
    if lim.get("unknown") not in UNKNOWN_POLICIES:
        lim["unknown"] = "cost"
    return p, lim, r


def derive_limits(cfg):
    """The default hard limits re-derived from a loaded config (robot geometry + imu tilt levels + the old depth band), with the
    reasoning as text. Used by tests / the docs to check DEFAULTS against robot.yaml; the module itself uses DEFAULTS."""
    rb, im, dp = cfg.get("robot", {}), cfg.get("imu", {}), cfg.get("depth", {})
    r_w = float(rb.get("wheel_radius_m", GEOMETRY_GUESS["wheel_radius_m"]))
    why = []
    if r_w > 0.3:                       # 0.80 in the hardware profile: 160 mm wheels => 0.08
        why.append(f"wheel_radius_m {r_w} is implausible for 160 mm wheels: using {GEOMETRY_GUESS['wheel_radius_m']}")
        r_w = GEOMETRY_GUESS["wheel_radius_m"]
    clear = float(rb.get("ground_clearance_m", GEOMETRY_GUESS["ground_clearance_m"]))
    band = float(dp.get("obstacle_min_h", 0.06))
    step = round(min(0.6 * r_w, 0.5 * clear, band - 0.01), 2)          # whole cm
    why.append(f"max_step = min(0.6 * r_wheel {0.6 * r_w:.3f}, clearance/2 {0.5 * clear:.3f}, depth band - 1 cm {band - 0.01:.3f})")
    stop, warn = float(im.get("tilt_stop_deg", 25.0)), float(im.get("tilt_warn_deg", 12.0))
    out = dict(max_slope_deg=stop - 7.0, max_side_slope_deg=warn, max_step_m=round(step, 3),
               max_roughness_m=round(clear / 3.0, 3), max_drop_m=round(r_w, 3), unknown="cost")
    why.append(f"max_slope = tilt_stop {stop} - 7; max_side_slope = tilt_warn {warn}; roughness = clearance/3; drop = r_wheel")
    return out, why


class Traversability:
    """``update(emap, limits, risk)`` computes all layers; it is skipped (cached) when the map revision, limits and risk did not
    change. ``rev`` is bumped on every recompute (cache key for the planner / dashboard)."""

    def __init__(self, cfg=None, log=None):
        self.cfg_terrain = (cfg or {}).get("terrain", {}) if isinstance(cfg, dict) or hasattr(cfg, "get") else {}
        self.log = log
        self.rev = 0
        self.ms = 0.0
        self._key = None
        self.shape = (0, 0)
        self.res = self.ox = self.oy = None
        self.limits, self.risk = merged(self.cfg_terrain)[1:]
        z = np.zeros((0, 0), np.float32)
        self._cost, self._cost_in = z, None      # cost: computed when it is asked for (only the terrain planner reads it)
        self.slope = self.gx = self.gy = self.roughness = self.step = self.above = self.below = z
        self.lethal = self.known = self.shadow = np.zeros((0, 0), bool)
        self._reason, self._soft_in = np.zeros((0, 0), np.uint8), None      # reason: see _compute(seen_only)

    @property
    def cost(self):
        if self._cost_in is not None:
            (T, unknown, lethal, unknown_cost, risk), self._cost_in = self._cost_in, None
            g = 1.0 + 2.0 * risk
            Tg = np.stack(T) ** g
            tmax = Tg.max(axis=0)
            soft = np.minimum(tmax + 0.2 * (Tg.sum(axis=0) - tmax), 0.95)
            soft = np.where(unknown, unknown_cost ** g, soft)
            soft *= (1.0 - 0.7 * risk)
            self._cost = np.where(lethal, 1.0, soft).astype(np.float32)
        return self._cost

    @cost.setter
    def cost(self, v):
        self._cost, self._cost_in = v, None

    @property
    def reason(self):
        if self._soft_in is not None:
            soft = self._soft_reason(slice(None))[1].reshape(self._reason.shape)
            self._reason, self._soft_in = np.where(self.lethal, self._reason, soft).astype(np.uint8), None
        return self._reason

    @reason.setter
    def reason(self, v):
        self._reason, self._soft_in = v, None

    def reason_is(self, code, mask):
        """mask & (reason == code), looking only at the cells of `mask` when the reasons of the whole map have not been asked for."""
        if self._soft_in is None:
            return mask & (self.reason == code)
        out = mask & self.lethal & (self._reason == code)
        i = np.flatnonzero(mask & ~self.lethal)
        if len(i):
            out.reshape(-1)[i] = self._soft_reason(i)[1] == code
        return out

    def _soft_reason(self, i):
        """(soft terms 0..1 in the order SLOPE, STEP, ROUGH, DROP, OBSTACLE; code of the dominant one) of the cells i (flat index or slice)."""
        known, unknown, side_c, var, sl, step, rough, below, above, s_lim, max_step, max_rough, max_drop = (
            a.reshape(-1)[i] if isinstance(a, np.ndarray) else a for a in self._soft_in)
        # minus a 3-sigma noise floor from the map variance: sensor noise is not a cost; hard limits use raw values
        nf = 3.0 * np.sqrt(no_nan(var)) if var is not None else 0.0
        terms = ((SLOPE, sl / s_lim), (STEP, (step - 1.41 * nf) / max_step), (ROUGH, (no_nan(rough) - nf / 3.0) / max_rough),
                 (DROP, (below - nf) / max_drop), (OBSTACLE, (above - nf) / max_step))
        T = [np.clip(np.where(known, v, 0.0), 0.0, 1.0).astype(np.float32) for _, v in terms]
        top, dom = T[0], np.full(T[0].shape, SLOPE, np.uint8)         # the largest term and its code (the first one of equals)
        for (code, _), term in zip(terms[1:], T[1:]):
            np.putmask(dom, term > top, code)
            top = np.maximum(top, term)
        soft = np.where(top >= 0.5, dom, np.uint8(OK))
        soft[side_c] = SIDE_SLOPE
        soft[unknown] = UNKNOWN
        return T, soft

    # the result as a plain dict: the worker process (runtime.judge_map) hands it over like this
    RESULT = ("shape", "res", "ox", "oy", "limits", "risk", "ms", "cost", "known", "shadow", "lethal", "reason", "slope", "gx", "gy", "roughness", "step", "above",
              "below", "ground")

    def export(self):
        return {k: getattr(self, k) for k in self.RESULT}

    def install(self, d):
        """Take over a result computed elsewhere (export() of the worker's object); counts as an update."""
        for k in self.RESULT:
            setattr(self, k, d[k])
        self._key = None
        self.rev += 1

    # ------------------------------------------------------------------ main
    def update(self, emap, limits=None, risk=None, driven=None, seen_only=False):
        """driven: optional bool (ny, nx) of cells the rover's wheels have been on (SafeMemory.proven > 0): never unknown /
        shadow (a cell the rover drove over is not a hidden hole: this keeps its start spot, never seen by the camera, usable).
        seen_only: only the SEEN cells are judged (the safety stop asks for nothing else): no hidden drops, no policy for unseen ground, no cost."""
        import time
        p, L, risk = merged(self.cfg_terrain, limits, risk)
        key = None                                    # seen_only: the crop round the rover is a new map every time
        if not seen_only:
            key = (id(emap), getattr(emap, "rev", None), tuple(sorted((k, str(v)) for k, v in L.items())), risk,
                   tuple(sorted((k, str(v)) for k, v in p.items())),
                   None if driven is None else hash(np.asarray(driven, bool).tobytes()))
            if key == self._key and getattr(emap, "rev", None) is not None:
                return False
        t0 = time.perf_counter()
        self._compute(emap, p, L, risk, driven, seen_only)
        self._key = key
        self.limits, self.risk = L, risk
        self.rev += 1
        self.ms = (time.perf_counter() - t0) * 1000.0
        return True

    @staticmethod
    def _gap(known, h, g, res, gap_cells, max_drop, tol, tan_cap):
        """Unknown cells inside a row gap (<= gap_cells) whose two known ends do not line up: the height at one end, extrapolated
        across the gap with the mean of the two fitted gradients, misses the other end by more than max_drop + tol * gap length."""
        r, n = known.shape
        ar = np.arange(n, dtype=np.int32)
        prev = np.maximum.accumulate(np.where(known, ar, -1), axis=1)
        nxt = np.minimum.accumulate(np.where(known, ar, n)[:, ::-1], axis=1)[:, ::-1]
        valid = ~known & (prev >= 0) & (nxt < n) & ((nxt - prev - 1) <= gap_cells)
        if not valid.any():
            return valid
        rows, cols = np.nonzero(valid)                        # only the cells inside such a gap
        pc, qc = prev[rows, cols], nxt[rows, cols]
        gp, gq = (np.clip(no_nan(g[rows, i]), -tan_cap, tan_cap) for i in (pc, qc))
        d = (qc - pc) * res
        mis = np.abs(h[rows, qc] - h[rows, pc] - 0.5 * (gp + gq) * d)          # trapezoid: a kink inside the gap (flat -> ramp) lines up exactly
        valid[rows, cols] = mis > max_drop + tol * d
        return valid

    def _shadow(self, known, fill, gx, gy, lipcells, p, res, max_drop, tan_cap, obst=None):
        """Unknown cells that are likely DROPS hidden from the camera (see the module doc).
        ``obst`` = bumps standing on the ground (rocks, from the opening): the unseen ground behind a bump is an occlusion shadow,
        not a hidden drop, so a bump and the ground touching it are neither a lip nor an end of a gap (its far side is ground level)."""
        unknown = ~known
        if obst is not None and obst.any():
            near_bump = cv2.dilate(obst.astype(np.uint8), np.ones((3, 3), np.uint8)).astype(bool)
            lipcells = lipcells & ~near_bump
            known_g = known & ~obst
        else:
            known_g = known
        lip = cv2.dilate(lipcells.astype(np.uint8), np.ones((5, 5), np.uint8)).astype(bool)
        gc = int(p["shadow_gap_m"] / res)
        tol = float(p["shadow_gap_tol"])
        gap = self._gap(known_g, fill, gx, res, gc, max_drop, tol, tan_cap)
        gap |= self._gap(known_g.T, fill.T, gy.T, res, gc, max_drop, tol, tan_cap).T
        sh = unknown & (lip | gap)
        nlab, lab, stats, _ = cv2.connectedComponentsWithStats(unknown.astype(np.uint8), connectivity=4)
        if nlab > 1:
            area = stats[:, cv2.CC_STAT_AREA].astype(float) * res * res
            x0, y0 = stats[:, cv2.CC_STAT_LEFT], stats[:, cv2.CC_STAT_TOP]
            x1, y1 = x0 + stats[:, cv2.CC_STAT_WIDTH], y0 + stats[:, cv2.CC_STAT_HEIGHT]
            ny, nx = known.shape
            inner = (x0 > 0) & (y0 > 0) & (x1 < nx) & (y1 < ny)
            small = area <= float(p["shadow_max_area_m2"])
            enclosed = inner & small & (area >= float(p["shadow_min_area_m2"]))
            touched = np.zeros(nlab, bool)
            touched[np.unique(lab[sh])] = True
            pick = (enclosed | (touched & small))
            pick[0] = False
            sh |= pick[lab]
        return sh

    def _compute(self, emap, p, L, risk, driven=None, seen_only=False):
        res = float(emap.res)
        self.res, self.ox, self.oy = res, float(emap.ox), float(emap.oy)
        h = np.asarray(emap.h, np.float32)
        ny, nx = h.shape
        self.shape = (ny, nx)
        known = np.asarray(emap.seen, bool) & np.isfinite(h)
        var = getattr(emap, "var", None)
        if var is not None and p["max_std_m"]:
            v = np.asarray(var, np.float32)
            known &= ~(np.isfinite(v) & (v > float(p["max_std_m"]) ** 2))
        max_step, max_drop = float(L["max_step_m"]), float(L["max_drop_m"])
        max_rough = float(L["max_roughness_m"])
        s_lim, side_lim = math.radians(float(L["max_slope_deg"])), math.radians(float(L["max_side_slope_deg"]))
        tan_cap = math.tan(max(s_lim, side_lim))
        if res * math.tan(s_lim) > 0.6 * max_step and self.log:
            self.log(f"terrain: cell {res} m too coarse for max_step {max_step} m at max_slope (ramps may read as steps)", "WARN")

        kf = _odd(max(p["ground_win_m"], p["window_m"]) / res) + 2           # fill window
        w0 = known.astype(np.float32)
        hk = np.where(known, h, 0.0).astype(np.float32)
        # ---- fill unknown with the local mean of known heights (only used as a neutral value for morphology / shadow)
        num = cv2.boxFilter(hk, -1, (kf, kf), normalize=False, borderType=cv2.BORDER_CONSTANT)
        den = cv2.boxFilter(w0, -1, (kf, kf), normalize=False, borderType=cv2.BORDER_CONSTANT)
        fill = np.where(known, h, np.where(den > 0, num / np.maximum(den, 1e-6), 0.0)).astype(np.float32)
        if (den == 0).any() and known.any():
            v = h[known]
            mid = np.partition(v, ((len(v) - 1) // 2, len(v) // 2))
            fill[(den == 0) & ~known] = float(0.5 * (mid[(len(v) - 1) // 2] + mid[len(v) // 2]))        # the median

        # ---- step: 4-neighbour jumps between known cells
        step = np.zeros((ny, nx), np.float32)
        for dy, dx in ((0, 1), (1, 0)):
            a = fill[dy:, dx:] - fill[:ny - dy, :nx - dx]
            both = known[dy:, dx:] & known[:ny - dy, :nx - dx]
            d = np.where(both, np.abs(a), 0.0)
            step[dy:, dx:] = np.maximum(step[dy:, dx:], d)
            step[:ny - dy, :nx - dx] = np.maximum(step[:ny - dy, :nx - dx], d)
        step_c = known & (step > max_step)

        # ---- local mean |slope| at the ground-window scale: the allowance for the morphological ground (an opening lowers a smooth
        #      crest by up to r * tan(slope)). Heights are smoothed over the ground window by a normalised convolution that leaves out
        #      cells near steps (a box side is not a slope), so a dune flank counts and gravel / noise at 0.1-0.2 m scale does not.
        kg = _odd(p["ground_win_m"] / res)
        okg = known & ~cv2.dilate(step_c.astype(np.uint8), np.ones((7, 7), np.uint8)).astype(bool)
        wk = okg.astype(np.float32)
        bw = cv2.blur(wk, (kg, kg), borderType=cv2.BORDER_REPLICATE)
        sm = cv2.blur(fill * wk, (kg, kg), borderType=cv2.BORDER_REPLICATE) / np.maximum(bw, 1e-6)
        gxc = np.zeros((ny, nx), np.float32)
        gyc = np.zeros((ny, nx), np.float32)
        gxc[:, 2:-2] = (sm[:, 4:] - sm[:, :-4]) / (4 * res)
        gyc[2:-2, :] = (sm[4:, :] - sm[:-4, :]) / (4 * res)
        gm = np.hypot(gxc, gyc)
        okg &= bw > 0.3
        sg = cv2.boxFilter(np.where(okg, gm, 0).astype(np.float32), -1, (kg, kg), normalize=False, borderType=cv2.BORDER_CONSTANT)
        ng = cv2.boxFilter(okg.astype(np.float32), -1, (kg, kg), normalize=False, borderType=cv2.BORDER_CONSTANT)
        mean_slope = np.where(ng > 0, sg / np.maximum(ng, 1e-6), 0.0)
        r_disc = 0.5 * kg * res
        allow = (r_disc * np.minimum(mean_slope, tan_cap)).astype(np.float32)

        # ---- ground: opening (removes bumps) then closing (fills holes) with a disc
        se = _disc(kg)
        pad = kg + 1                                  # pad the INPUT once: cv2 would re-pad the eroded image and lower a rising border
        fp = cv2.copyMakeBorder(fill, pad, pad, pad, pad, cv2.BORDER_REPLICATE)
        op = cv2.morphologyEx(fp, cv2.MORPH_OPEN, se, borderType=cv2.BORDER_REPLICATE)
        cl = cv2.morphologyEx(fp, cv2.MORPH_CLOSE, se, borderType=cv2.BORDER_REPLICATE)
        # bumps are measured against open-then-close (the stones removed, then the dips between them filled: the level the wheels
        # roll on, not the bottom of the dips), holes against close-then-open (holes filled, then the bumps beside them removed)
        g_up = cv2.morphologyEx(op, cv2.MORPH_CLOSE, se, borderType=cv2.BORDER_REPLICATE)[pad:-pad, pad:-pad]
        g_dn = cv2.morphologyEx(cl, cv2.MORPH_OPEN, se, borderType=cv2.BORDER_REPLICATE)[pad:-pad, pad:-pad]
        above = np.where(known, np.maximum(fill - g_up, 0.0), 0.0).astype(np.float32)
        below = np.where(known, np.maximum(g_dn - fill, 0.0), 0.0).astype(np.float32)
        ground = (0.5 * (g_up + g_dn)).astype(np.float32)                                         # for display only
        obst_c = known & (above > max_step + allow)
        drop_c = known & (below > max_drop + allow)

        # ---- plane fit over the window on clean cells (box sums of moments, closed-form 2x2 solve)
        kw = _odd(p["window_m"] / res)
        clean = known & ~obst_c & ~drop_c          # step cells stay in: they are AT ground level on one side or the other
        w = clean.astype(np.float64)
        X = np.arange(nx, dtype=np.float64)[None, :]
        Y = np.arange(ny, dtype=np.float64)[:, None]
        wX, wY = w * X, w * Y
        Z = np.where(clean, h, 0.0).astype(np.float64)

        def bs(a):
            return cv2.boxFilter(np.ascontiguousarray(a), cv2.CV_64F, (kw, kw), normalize=False, borderType=cv2.BORDER_CONSTANT)

        n = bs(w)
        sx, sy, sz = bs(wX), bs(wY), bs(Z)
        sxx, syy, sxy = bs(wX * X), bs(wY * Y), bs(wX * Y)
        sxz, syz, szz = bs(X * Z), bs(Y * Z), bs(Z * Z)
        nn = np.maximum(n, 1e-9)
        Sxx, Syy, Sxy = sxx - sx * sx / nn, syy - sy * sy / nn, sxy - sx * sy / nn
        Sxz, Syz, Szz = sxz - sx * sz / nn, syz - sy * sz / nn, szz - sz * sz / nn
        det = Sxx * Syy - Sxy * Sxy
        fit_ok = (n >= max(4.0, p["min_fit_frac"] * kw * kw)) & (det > 1e-6 * np.maximum(Sxx * Syy, 1e-12))
        sdet = np.where(fit_ok, det, 1.0)
        b = np.where(fit_ok, (Syy * Sxz - Sxy * Syz) / sdet, np.nan)          # dz per cell along x
        c = np.where(fit_ok, (Sxx * Syz - Sxy * Sxz) / sdet, np.nan)
        rss = np.maximum(Szz - b * Sxz - c * Syz, 0.0)
        rough = np.where(fit_ok, np.sqrt(rss / np.maximum(n - 3.0, 1.0)), np.nan)
        gx, gy = (b / res).astype(np.float32), (c / res).astype(np.float32)
        slope = np.arctan(np.hypot(gx, gy)).astype(np.float32)

        # ---- unknown and shadow (likely drops hidden behind a lip)
        unknown = ~known
        hazard = step_c | drop_c | obst_c
        drv = np.zeros((ny, nx), bool) if driven is None else (np.asarray(driven, bool) & unknown)
        shadow = np.zeros((ny, nx), bool) if seen_only else unknown & ~drv & self._shadow(known | drv, fill, gx, gy, step_c | drop_c, p, res, max_drop, tan_cap, obst_c & known)
        unknown = unknown & ~drv                    # ground the wheels have been on is not unknown (its height: the local fill)

        # ---- hard limits
        sl = no_nan(slope)
        best_lim = max(s_lim, side_lim)
        slope_c = known & fit_ok & (sl > best_lim)
        side_c = known & fit_ok & (sl > min(s_lim, side_lim)) & ~slope_c
        rough_c = known & fit_ok & (no_nan(rough) > max_rough)
        pol = L["unknown"]
        if seen_only:
            unk_leth = np.zeros((ny, nx), bool)
        elif pol == "lethal":
            unk_leth = unknown.copy()
        elif pol == "allowed_near_known":
            ok_known = (known & ~hazard).astype(np.uint8)
            kn = _odd(2 * p["near_known_m"] / res)
            unk_leth = unknown & ~cv2.dilate(ok_known, _disc(kn)).astype(bool)
        else:
            unk_leth = np.zeros((ny, nx), bool)

        reason = np.zeros((ny, nx), np.uint8)
        lethal = np.zeros((ny, nx), bool)
        # lowest priority first; later assignments win
        for mask, code in ((unk_leth, UNKNOWN), (rough_c, ROUGH), (slope_c, SLOPE), (step_c, STEP), (drop_c | shadow, DROP),
                           (obst_c, OBSTACLE)):
            reason[mask] = code
            lethal |= mask
        # a slope / roughness verdict inside a step's reach is caused by the step (the plane straddles two levels): say so
        near_edge = cv2.dilate((step_c | obst_c | drop_c).astype(np.uint8), np.ones((kw, kw), np.uint8)).astype(bool)
        reason[(slope_c | rough_c) & near_edge & ~(step_c | obst_c | drop_c | shadow)] = STEP

        # ---- soft costs: which one dominates (reason of the cells that are not lethal), how much (cost, on demand)
        self.known, self.shadow = known, shadow
        self.lethal, self._reason = lethal, reason
        self._soft_in = (known, unknown, side_c, None if var is None else np.asarray(var, np.float32), sl, step, rough, below, above, s_lim, max_step,
                         max_rough, max_drop)
        self._cost, self._cost_in = np.zeros((0, 0), np.float32), None
        if not seen_only:                       # var is the live map's: the terms are taken now
            T, soft = self._soft_reason(slice(None))
            self.reason = np.where(lethal, reason, soft.reshape(ny, nx)).astype(np.uint8)
            self._cost_in = ([v.reshape(ny, nx) for v in T], unknown, lethal, float(p["unknown_cost"]), risk)
        self.slope, self.gx, self.gy = slope, gx, gy
        self.roughness = rough.astype(np.float32)
        self.step, self.above, self.below = step, above, below
        self.ground = ground

    # ------------------------------------------------------------------ queries
    def slope_along(self, heading, ix=None, iy=None):
        """(pitch, roll) in radians for a rover heading (world yaw, CCW from +x) on the fitted plane of the cell(s).
        pitch > 0 = nose UP (climbing), roll > 0 = LEFT side up. ``heading`` may be a scalar or an array broadcastable to the
        selected cells; without ix / iy the whole grid is returned. nan where no plane could be fitted."""
        gx, gy = (self.gx, self.gy) if ix is None else (self.gx[iy, ix], self.gy[iy, ix])
        ch, sh = np.cos(heading), np.sin(heading)
        along = gx * ch + gy * sh
        across = -gx * sh + gy * ch
        return np.arctan(along), np.arctan(across)

    def heading_ok(self, heading, ix, iy, limits=None):
        """True where a rover at cell (ix, iy) heading ``heading`` keeps |pitch| <= max_slope and |roll| <= max_side_slope (and
        the cell is not lethal). Unknown plane (nan) counts as level."""
        L = dict(self.limits, **(limits or {}))
        p, r = self.slope_along(heading, ix, iy)
        ok = (np.nan_to_num(np.abs(p)) <= math.radians(L["max_slope_deg"])) & \
             (np.nan_to_num(np.abs(r)) <= math.radians(L["max_side_slope_deg"]))
        return ok & ~self.lethal[iy, ix]

    def cell(self, x, y):
        return int((x - self.ox) // self.res), int((y - self.oy) // self.res)

    def explain(self, x, y):
        """Hover read-out for the dashboard: the layers at a world point."""
        ix, iy = self.cell(x, y)
        ny, nx = self.shape
        if not (0 <= ix < nx and 0 <= iy < ny):
            return None

        def f(a, nd=3):
            v = float(a[iy, ix])
            return None if not math.isfinite(v) else round(v, nd)
        return dict(ix=ix, iy=iy, known=bool(self.known[iy, ix]), lethal=bool(self.lethal[iy, ix]),
                    reason=REASONS[int(self.reason[iy, ix])], cost=f(self.cost),
                    slope_deg=None if f(self.slope) is None else round(math.degrees(float(self.slope[iy, ix])), 1),
                    roughness_m=f(self.roughness), step_m=f(self.step), above_m=f(self.above), below_m=f(self.below))

    def summary(self):
        """Cell counts per reason (lethal and soft) and the last compute time."""
        out = {"ms": round(self.ms, 2), "rev": self.rev, "risk": self.risk, "lethal": int(self.lethal.sum())}
        for code, name in REASONS.items():
            out[name] = int(((self.reason == code) & self.lethal).sum())
            out[name + "_soft"] = int(((self.reason == code) & ~self.lethal).sum())
        return out

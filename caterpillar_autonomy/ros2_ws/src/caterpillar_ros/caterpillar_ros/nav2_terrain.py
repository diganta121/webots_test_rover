"""Pure conversions from the global elevation/traversability map to Nav2 messages."""
import math

import numpy as np


def terrain_costs(terrain):
    """Return signed OccupancyGrid values (ny, nx): traversable 0..99, lethal 100.

    Before the first depth update, publish the configured unknown cost so Nav2's static layer can
    configure. Later updates use the traversability layer's own unknown policy and soft costs.
    """
    emap = terrain.emap
    shape = (int(emap.ny), int(emap.nx))
    trav = getattr(terrain, "trav", None)
    costs = getattr(trav, "cost", None)
    lethal = getattr(trav, "lethal", None)
    if costs is not None and np.shape(costs) == shape and np.size(costs):
        soft = np.nan_to_num(np.asarray(costs, dtype=np.float32), nan=1.0, posinf=1.0, neginf=0.0)
        out = np.rint(np.clip(soft, 0.0, 1.0) * 99.0).astype(np.int8)
        if lethal is not None and np.shape(lethal) == shape:
            out[np.asarray(lethal, dtype=bool)] = 100
        return out
    unknown = float(getattr(terrain, "tc", {}).get("unknown_cost", 0.6))
    return np.full(shape, int(round(np.clip(unknown, 0.0, 1.0) * 99.0)), dtype=np.int8)


def terrain_reasons(terrain):
    """Return the per-cell traversability reason code (0..7) for diagnostics.

    Codes follow autonomy.terrain.traversability.REASONS: ok, slope, side_slope,
    step, rough, drop, unknown, obstacle. Before the first terrain update, cells
    are unknown (6).
    """
    emap = terrain.emap
    shape = (int(emap.ny), int(emap.nx))
    trav = getattr(terrain, "trav", None)
    reasons = getattr(trav, "reason", None)
    if reasons is not None and np.shape(reasons) == shape:
        return np.asarray(reasons, dtype=np.int8).copy()
    return np.full(shape, 6, dtype=np.int8)


def elevation_points(emap, stride=2):
    """Map-frame XYZ samples of seen elevation cells, downsampled by an integer stride."""
    step = max(1, int(stride))
    rows = np.arange(0, int(emap.ny), step)
    cols = np.arange(0, int(emap.nx), step)
    yy, xx = np.meshgrid(rows, cols, indexing="ij")
    keep = np.asarray(emap.seen)[yy, xx] & np.isfinite(np.asarray(emap.h)[yy, xx])
    if not np.any(keep):
        return np.empty((0, 3), dtype=np.float32)
    x = float(emap.ox) + (xx[keep] + 0.5) * float(emap.res)
    y = float(emap.oy) + (yy[keep] + 0.5) * float(emap.res)
    z = np.asarray(emap.h, dtype=np.float32)[yy[keep], xx[keep]]
    return np.column_stack((x, y, z)).astype(np.float32)


def mask_blind_sectors(ranges, sectors_deg, angle_min=-math.pi, angle_increment=None):
    """Set unobserved laser-frame beams to NaN so Nav2 neither marks nor ray-clears them.

    Each interval is [start, end] in degrees, counter-clockwise from the laser +x axis. Wrapped
    intervals such as [140, -140] are supported. `inf_is_valid` must remain false in costmaps.
    """
    out = np.asarray(ranges, dtype=np.float32).copy()
    if angle_increment is None:
        angle_increment = 2.0 * math.pi / max(len(out), 1)
    angles = float(angle_min) + np.arange(len(out), dtype=np.float64) * float(angle_increment)
    angles = (angles + math.pi) % (2.0 * math.pi) - math.pi
    for interval in sectors_deg:
        if not isinstance(interval, (list, tuple)) or len(interval) != 2:
            continue
        lo, hi = [math.radians(float(v)) for v in interval]
        lo = (lo + math.pi) % (2.0 * math.pi) - math.pi
        hi = (hi + math.pi) % (2.0 * math.pi) - math.pi
        mask = (angles >= lo) & (angles <= hi) if lo <= hi else (angles >= lo) | (angles <= hi)
        out[mask] = np.nan
    return out

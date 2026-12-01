"""Pseudo-LiDAR scan from a gravity-aligned cloud: the nearest point ABOVE THE LOCAL GROUND per azimuth bin (robot frame).

Unlike depth.DepthProcessor's band (height above the flat floor z = 0 at fixed extrinsics), the ground here is the terrain itself:
a grey OPENING (min filter, then max filter) of the lowest point per cell. An opening keeps every ramp / slope exactly (monotone
surfaces are unchanged) and removes bumps narrower than the window (rocks, boxes): those stand out above the ground and become
scan points. A wide flat platform stays ground; its front face (the step edge) becomes scan points.
The ground comes from an elevation map crop in the ROBOT frame when given (LocalMap.crop(odo) or ElevationMap.local(pose, half)),
filled in from the cloud itself where the map has nothing, else from the cloud alone; never seen = flat floor z = 0.

Output: LidarScan(t, xy (N, 2) robot frame) of hits, usable exactly like a LiDAR scan / depth.DepthResult.scan:
core._range_update(scan.xy, t, (cloud.origin[0], cloud.origin[1]), ...). with_free=True also returns the far end of the SEEN floor
in every bin without a hit (free-space evidence only where the floor was actually seen; the grid must not clear those as hits).
"""
from __future__ import annotations

import copy
import math

import cv2
import numpy as np

from ..types import LidarScan
from . import terrain_cfg
from .cloud import height_sigma

BIG = 1.0e3


def _opening(lo, seen, k):
    """Grey opening of `lo` over a k x k window, ignoring unseen cells (they neither lower nor raise anything). Returns nan where
    nothing is known. The array is padded by k unseen cells first: a window may stick out of the data (and of the array) and still
    count, so a slope that rises up to the edge of the data keeps its true height there (a flat window cut at the array border
    would under-read it by slope * k/2)."""
    if k <= 1:
        return np.where(seen, lo, np.nan).astype(np.float32)
    ker = np.ones((k, k), np.uint8)
    a = np.pad(np.where(seen, lo, BIG).astype(np.float32), k, constant_values=BIG)
    er = cv2.erode(a, ker, borderType=cv2.BORDER_CONSTANT, borderValue=BIG)
    er = np.where(er >= BIG * 0.5, -BIG, er).astype(np.float32)
    op = cv2.dilate(er, ker, borderType=cv2.BORDER_CONSTANT, borderValue=-BIG)[k:-k, k:-k]
    return np.where(seen & (op > -BIG * 0.5), op, np.nan).astype(np.float32)


def ground_from_cloud(pts, res=0.10, window_m=0.7, max_range=4.0, sig=None):
    """Robot-frame ground model from the cloud: per cell the mean of its LOWEST points (within 3 sigma + 1 cm of the cell minimum,
    so many noisy points do not drag it down like a plain minimum would), then opened. Returns (G (ny, nx) nan=unknown, ox, oy, res)."""
    ox, oy = -1.0, -max_range
    nx, ny = int(math.ceil((max_range + 1.0) / res)), int(math.ceil(2 * max_range / res))
    ix = np.floor((pts[:, 0] - ox) / res).astype(np.int64)
    iy = np.floor((pts[:, 1] - oy) / res).astype(np.int64)
    ok = (ix >= 0) & (ix < nx) & (iy >= 0) & (iy < ny)
    lin = iy[ok] * nx + ix[ok]
    z = pts[ok, 2]
    lo = np.full(nx * ny, np.inf, np.float32)
    np.minimum.at(lo, lin, z)
    tol = 0.01 + (3.0 * sig[ok] if sig is not None else 0.0)
    low = z <= lo[lin] + tol
    cnt = np.bincount(lin[low], minlength=nx * ny)
    sm = np.bincount(lin[low], weights=z[low], minlength=nx * ny)
    seen = cnt > 0
    g = np.where(seen, sm / np.maximum(cnt, 1), 0.0).reshape(ny, nx)
    k = max(int(round(window_m / res)) | 1, 1)
    return _opening(g, seen.reshape(ny, nx), k), ox, oy, res


def _sample(G, ox, oy, res, x, y):
    ny, nx = G.shape
    ix = np.floor((x - ox) / res).astype(np.int64)
    iy = np.floor((y - oy) / res).astype(np.int64)
    ok = (ix >= 0) & (ix < nx) & (iy >= 0) & (iy < ny)
    out = np.full(len(x), np.nan, np.float32)
    out[ok] = G[iy[ok], ix[ok]]
    return out


def point_sigma(cloud, cfg=None):
    """Height noise of every point (m): the D435 model a + b z^2 of terrain.noise, vertical part (cloud.height_sigma)."""
    nz = terrain_cfg(cfg)["noise"]
    return height_sigma(cloud, float(nz["a"]), float(nz["b"]))


def ground_heights(cloud, ground=None, cfg=None, sig=None):
    """Local ground height under every cloud point (robot frame, relative to the robot's ground contact; 0 where unknown)."""
    sc = terrain_cfg(cfg)["scan"]
    P = cloud.pts
    sig = point_sigma(cloud, cfg) if sig is None else sig
    G, ox, oy, res = ground_from_cloud(P, float(sc["ground_res_m"]), float(sc["ground_window_m"]), float(sc["max_range_m"]), sig)
    g = _sample(G, ox, oy, res, P[:, 0], P[:, 1])
    if ground is not None:
        k = max(int(round(float(sc["ground_window_m"]) / ground.res)) | 1, 1)
        zr = float(getattr(ground, "z_ref", 0.0) or 0.0)
        Gm = _opening(ground.h - np.float32(zr), ground.seen, k)
        gm = _sample(Gm, ground.ox, ground.oy, ground.res, P[:, 0], P[:, 1])
        g = np.where(np.isfinite(gm), gm, g)
    return np.where(np.isfinite(g), g, 0.0).astype(np.float32)


def cloud_to_scan(c, ground=None, band=None, az_bin_deg=None, fov_deg=None, max_range=None, with_free=False, cfg=None):
    """Gravity-aligned robot-frame Cloud -> LidarScan of the nearest point per azimuth bin whose height above the LOCAL ground is
    inside `band` (m). Azimuth / range are measured from the camera (cloud.origin). ground = robot-frame elevation crop or None.
    fov_deg limits the bins to +-fov/2 around the camera's forward direction (None = all). with_free=True -> (scan, free_xy)."""
    sc = terrain_cfg(cfg)["scan"]
    band = tuple(sc["band"]) if band is None else band
    az_bin = float(sc["az_bin_deg"] if az_bin_deg is None else az_bin_deg)
    max_range = float(sc["max_range_m"] if max_range is None else max_range)
    empty = LidarScan(c.t, np.zeros((0, 2)), 0, None, c.t)
    if len(c.pts) == 0:
        return (empty, np.zeros((0, 2))) if with_free else empty
    mp = int(sc.get("max_points", 0) or 0)
    if mp and len(c.pts) > mp:                                    # regular subsample (keeps the image order: every k-th pixel)
        k = int(math.ceil(len(c.pts) / mp))
        c = copy.copy(c)
        c.pts, c.rng = c.pts[::k], c.rng[::k]
    P = c.pts
    ox, oy = float(c.origin[0]), float(c.origin[1])
    dx, dy = P[:, 0] - ox, P[:, 1] - oy
    d = np.hypot(dx, dy)
    az = np.arctan2(dy, dx)
    near = d < max_range
    if fov_deg is not None:
        near &= np.abs(az) <= math.radians(float(fov_deg)) / 2.0
    sig = point_sigma(c, cfg)
    above = P[:, 2] - ground_heights(c, ground, cfg, sig)
    b = np.round(np.degrees(az) / az_bin).astype(np.int64)
    lo_thr = band[0] + float(sc["sigma_k"]) * sig                # far points are noisy: a floor point must not become a hit
    hit = near & (above > lo_thr) & (above < band[1])
    xy = np.zeros((0, 2))
    hit_bins = np.zeros(0, np.int64)
    kth = max(int(sc["min_pts"]), 1)
    if hit.any():
        hb, hd = b[hit], d[hit]
        o = np.lexsort((hd, hb))
        hbo = hb[o]
        start = np.concatenate([[True], hbo[1:] != hbo[:-1]])
        grp = np.cumsum(start) - 1
        rank = np.arange(len(o)) - np.nonzero(start)[0][grp]
        pick = rank == kth - 1                                   # the k-th nearest hit per bin (one stray pixel is not a wall)
        idx = np.nonzero(hit)[0][o[pick]]
        xy = P[idx, :2].astype(np.float64)
        hit_bins = b[idx]
    nb = int(round(360.0 / az_bin)) + 2
    bi = b + nb // 2                                              # bin index >= 0
    n_bins = int(np.count_nonzero(np.bincount(bi[near], minlength=nb))) if near.any() else 0
    scan = LidarScan(c.t, xy, n_bins, None, c.t)
    if not with_free:
        return scan
    flo = near & (np.abs(above) <= lo_thr)                       # seen ground
    free = np.zeros((0, 2))
    if flo.any():
        fi = np.nonzero(flo)[0]
        far = np.full(nb, -1.0)
        np.maximum.at(far, bi[fi], d[fi])                         # farthest seen ground point per bin
        win = np.full(nb, -1, np.int64)
        is_far = d[fi] >= far[bi[fi]]
        win[bi[fi[is_far]]] = fi[is_far]
        if len(hit_bins):
            win[hit_bins + nb // 2] = -1                          # bins with a hit: the grid clears up to the hit anyway
        idx = win[win >= 0]
        free = P[idx, :2].astype(np.float64)
    return scan, free

"""3D terrain layer (v7): depth image -> point cloud -> gravity alignment -> 2.5D elevation map (world) + local map (robot,
odometry only, for safety) + pseudo-LiDAR scan (depth SLAM).

Modules (mapper): cloud.py, elevation.py, scan.py, synth.py (synthetic heightfield renderer for tests / tools).
Config: `terrain:` in robot.yaml, merged OVER `DEFAULTS` below by `terrain_cfg(cfg)`, so the code works before the yaml block exists.
"""
DEFAULTS = {
    "res_m": 0.05,                 # elevation cell size (same as lidar.grid_res_m by default -> cells line up with the 2D grid)
    "voxel_m": 0.0,                # cloud voxel downsample (0 = off: the elevation map and the scan bin per cell anyway; 0.03 costs ~4 ms)
    "stride": 2,                   # pixel stride on the depth image before anything else (848x480 -> 424x240)
    "min_range_m": 0.3,            # z-depth limits of the cloud (the D435 sees nothing closer than ~0.3 m)
    "max_range_m": 4.0,            # far points are noisy (sigma ~ b z^2) and a pitch error of 1 deg is 7 cm at 4 m
    "noise": {"a": 0.001, "b": 0.0055},  # depth sigma(z) = a + b z^2 (m) ALONG THE RAY; measured on the D435i 2026-12-01 (v7data/hw/
                                         # noise.json: plane RMS 1.9 mm at 0.5 m, 35 mm at 2.5 m). Height sigma = that * |ray_z|
    "att_sigma_deg": 0.3,          # attitude error -> height error grows with horizontal distance
    "attitude": {
        "max_age_s": 0.5,          # cam_gravity / BNO055 older than this is not used
        "disagree_deg": 3.0,       # sources that differ more than this are reported (the core logs an event)
        "plane": True,             # fall back to a RANSAC floor plane on the near rows when no IMU attitude
        "plane_max_deg": 20.0,     # a plane tilted more than this is not believed (wall, box face)
        "plane_rng": [0.4, 2.0],   # near rows only (forward distance, m)
    },
    "fuse": {
        "gate": 3.0,               # Mahalanobis gate (sigma); higher -> replace at once (obstacle appeared), lower -> after low_frames
        "low_frames": 2,           # consecutive frames that read clearly LOWER before the cell is replaced (obstacle left)
        "low_every_s": 0.25,       # ... counted at most this often
        "confirm_range_m": 2.0,    # ground measured from this near counts as known; farther away it costs but never closes a way
        "edge_min_m": 0.045,       # a height difference between neighbouring cells of ONE picture from here is a real step
        "split_m": 0.04,           # a cell whose points spread more than split_m + 3 sigma holds an edge: its measurement is the top
        "min_pts_new": 2,          # a cell never seen before needs this many points in one frame (a lone noisy pixel is ignored)
        "n_cap": 4,                # points in one cell are correlated (spatial filter): at most n_cap count as independent
        "var_min": 1.0e-5,         # floor of the cell variance (m^2): (3 mm)^2, a cell never becomes infinitely sure
        "q_per_s": 0.0,            # process noise (m^2/s): lets an old cell follow new readings; 0 = off
        "z_match": True,           # find the robot's ground height (world z) by matching the new frame against the map
        "z_match_min_cells": 40,
        "z_match_every_m": 0.03,   # match only after driving this far: standing still brings nothing new
        "z_match_range_m": 2.5,    # ... against map cells this near (a tilt error grows with the distance)
        "z_match_agree": 0.5,      # this share of the floor cells within 3 cm of one offset = the rover height was wrong, the map is right
        "z_match_max_slope": 0.6,  # map cells steeper than this (tan) are walls or edges, not floor
        "z_match_sigma_m": 0.01,   # one match is at best this good
        "tilt_sigma_deg": 0.25,    # tilt error of a picture while the rover stands or rolls smoothly; the match corrects it, gravity is the prior
        "tilt_lag_s": 0.06,        # ... plus tilt rate x this: attitude and picture are not from the same instant (rocking over a stone)
        "tilt_max_err_m": 0.05,    # points whose height the tilt error could move by more than this (far away while rocking) are not used
        "speck_m": 0.04,           # a lone cell this far off all its neighbours is levelled before the ground is judged
        "z_drift_m": 0.2,          # height uncertainty after 1 m driven by pitch alone (grows with the root of the distance; a body 1.5 m long pitches unlike the ground under its middle)
    },
    "clear": {
        "every": 3,                # ray clearing every N frames (reduced rate)
        "rays": 800,               # at most this many rays per clearing pass
        "margin_m": 0.05,          # a ray must pass this far (+ 3 sigma of the cell) BELOW the stored top to lower it
    },
    "local": {
        "half_m": 3.0,             # local (robot-centric, odometry frame) map: square of +-half_m, scrolls with the robot
        "keep_s": 10.0,            # cells not seen for this long are forgotten (odometry drift ~ cm over this time)
        "res_m": 0.05,
        "tilt_doubt_k": 1.0,       # safety judge: a step / hole within what the rocking of the rover could fake is not a thing (0 = off, the plain judge)
        "tilt_doubt_max_m": 0.03,  # ... the doubt of one cell never exceeds this
        "tilt_doubt_seam_s": 0.05, # ... and only between cells measured by different pictures
        "tilt_doubt_lag_s": 0.12,  # attitude and picture may be this far apart in time
    },
    "scan": {
        "band": [0.06, 0.5],       # pseudo-scan: points this high above the LOCAL ground are obstacles (like depth.obstacle_min/max_h)
        "az_bin_deg": 1.0,
        "sigma_k": 2.5,            # a hit must be band[0] + sigma_k * sigma(z) above the ground (noise grows ~ z^2)
        "max_points": 30000,       # the scan uses at most this many cloud points (every k-th): ~4 ms instead of ~10 ms at 71k
        "min_pts": 2,              # the k-th nearest hit per bin is the return (one stray pixel is not an obstacle)
        "max_range_m": 4.0,        # terrain.scan_max_m in PLAN_v7 W3
        "ground_res_m": 0.10,      # ground model from the cloud itself (when no elevation map is given)
        "ground_window_m": 0.7,    # grey opening window: bumps narrower than this are obstacles, ramps stay ground
    },
}


def _merge(base, over):
    out = {k: _merge(v, None) if isinstance(v, dict) else (list(v) if isinstance(v, list) else v) for k, v in base.items()}      # an own copy
    for k, v in (over or {}).items():
        if isinstance(v, dict) and isinstance(out.get(k), dict):
            out[k] = _merge(out[k], v)
        else:
            out[k] = v
    return out


def terrain_cfg(cfg=None):
    """`cfg["terrain"]` merged over DEFAULTS (works with cfg None / without the block)."""
    t = None
    if cfg is not None:
        try:
            t = cfg.get("terrain", None)
        except AttributeError:
            t = None
    return _merge(DEFAULTS, dict(t) if t else {})

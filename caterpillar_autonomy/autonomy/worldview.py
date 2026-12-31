"""The map data of the dashboard's canvas views (GET /api/world), built in two steps so the ground station can do the heavy one.

  world_extras(core)           rover side, cheap (a few hundred numbers): what only the rover knows (learned obstacles, learned markers, breadcrumbs,
                               SLAM path, search spots, route, goal, the coverage grid), in the INTERNAL frame (x right, y up) as plain JSON data.
  world_view(wm, c, extras)    the display-frame dict the page draws (y down): the Setup layout from `wm` (WorldMap), the occupancy cells, the blind
                               cells and the scan thinned out from `c` (anything with ekf, trail, last_scan, grid, status: the rover's core or the
                               ground station's mirror) and the extras.

App.world_json = world_view(wm, core, world_extras(core)); the ground station gets `extras` and the layout on the `world` telemetry channel
(autonomy/telemetry.py) and calls the same world_view, so both answer /api/world identically (tests/test_gui_split.py)."""
import base64
import math

import numpy as np

from .mathutil import Pose2D


def world_extras(c):
    """Rover side. Small and cheap; everything is internal-frame numbers (JSON)."""
    ex = {}
    rt = c.mission.route
    ex["route"] = dict(name=rt["name"], i=rt["i"], wps=rt["wps"]) if rt else None
    ex["learned"] = [dict(kind=o["kind"], x=o["x"], y=o["y"], r=o["r"], hits=o["hits"], src=o["src"]) for o in c.obstacles.confirmed() if o["src"] != "layout"]
    ex["target"] = None
    if c.nav.tr.valid and c.ekf.initialised and c.mission.running:
        sx, sy = Pose2D(*c.ekf.x).to_world(c.nav.tr.S)
        ex["target"] = [float(sx), float(sy)]
    ex["slam_path"] = [[float(p[0]), float(p[1])] for p in c.slam.trajectory()[-200:]] if c.slam else None
    ex["crumbs"] = [[float(p[0]), float(p[1])] for p in c.crumbs[-150:]]
    ex["markers_learned"] = [dict(id=m["id"], x=m["x"], y=m["y"], normal_yaw=m["normal_yaw"], n=m["n"], sigma_m=m["sigma_m"], confirmed=m["confirmed"],
                                  views=[[v["x"], v["y"]] for v in m["views"]]) for m in c.markers_mem.as_list()]
    ex["spots"] = [[float(p[0]), float(p[1])] for p in c.nav.spots]
    pl = c.planner.last
    ex["search_goal"] = None
    if pl and "x" in pl and c.nav.node() == "GOTO_SPOT":
        ex["search_goal"] = dict(x=pl["x"], y=pl["y"], kind=pl.get("kind"))
    cov = c.coverage
    sub = np.ascontiguousarray(cov.seen[::2, ::2])
    from .zone_points import zone_points        # local import: zone_points imports the mission
    ex["zone_points"] = zone_points(c.cfg)
    ex["seen"] = dict(res=cov.res * 2, x0=cov.x0, y0=cov.y0, shape=list(sub.shape), bits=base64.b64encode(np.packbits(sub.ravel()).tobytes()).decode("ascii"))
    return ex


def world_view(w, c, ex):
    """`w` = WorldMap (layout + display transforms), `c` = the core or the ground station's mirror of it, `ex` = world_extras()."""
    d = w.display_json()
    H = w.H
    e = c.ekf
    if e.initialised:
        x, y = w.i2d(e.x[0], e.x[1])
        d["robot"] = dict(x=x, y=y, heading_deg=w.display_heading_from_yaw(e.x[2]), std=e.pos_std)
    tr = c.status.get("truth")
    if tr:
        x, y = w.i2d(tr[0], tr[1])
        d["truth"] = dict(x=x, y=y, heading_deg=w.display_heading_from_yaw(tr[2]))
    d["trail"] = [list(w.i2d(*p)) for p in c.trail[-300:]]
    d["zone_points"] = {k: dict(p, y=H - p["y"]) for k, p in (ex.get("zone_points") or {}).items()}
    rt = ex.get("route")
    d["route_active"] = dict(rt) if rt else None
    if c.last_scan is not None and e.initialised and len(c.last_scan.xy):
        pts = c.last_scan.xy[:: max(1, len(c.last_scan.xy) // 300)]
        cs, sn = math.cos(e.x[2]), math.sin(e.x[2])
        d["scan"] = [[round(e.x[0] + cs * p[0] - sn * p[1], 3), round(H - (e.x[1] + sn * p[0] + cs * p[1]), 3)] for p in pts]
    g = c.grid
    if g is not None:
        for key, mask, cap in (("grid", g.L > g.thresh, 2500), ("blind", g.blind, 1500)):
            iy, ix = np.nonzero(mask)
            if len(ix) > cap:
                sel = np.linspace(0, len(ix) - 1, cap).astype(int)
                iy, ix = iy[sel], ix[sel]
            d[key] = [[round(g.ox + (a + 0.5) * g.res, 3), round(H - (g.oy + (b + 0.5) * g.res), 3)] for a, b in zip(ix, iy)]
    d["learned"] = [dict(kind=o["kind"], x=o["x"], y=H - o["y"], r=o["r"], hits=o["hits"], src=o["src"]) for o in ex.get("learned", [])]
    if ex.get("target") is not None:
        d["target"] = dict(x=ex["target"][0], y=H - ex["target"][1])
    if ex.get("slam_path") is not None:
        d["slam_path"] = [[round(p[0], 3), round(H - p[1], 3)] for p in ex["slam_path"]]
    d["crumbs"] = [[round(p[0], 3), round(H - p[1], 3)] for p in ex.get("crumbs", [])]
    d["markers_learned"] = [dict(id=m["id"], x=m["x"], y=H - m["y"], facing_deg=w.display_heading_from_yaw(m["normal_yaw"]), n=m["n"],
                                 sigma_m=m["sigma_m"], confirmed=m["confirmed"], views=[[v[0], H - v[1]] for v in m["views"]])
                          for m in ex.get("markers_learned", [])]
    d["search_spots"] = [[round(p[0], 3), round(H - p[1], 3)] for p in ex.get("spots", [])]
    sg = ex.get("search_goal")
    if sg:
        d["search_goal"] = dict(x=sg["x"], y=H - sg["y"], kind=sg.get("kind"))
    sn_ = ex.get("seen")
    if sn_:
        ny, nx = sn_["shape"]
        bits = np.unpackbits(np.frombuffer(base64.b64decode(sn_["bits"]), np.uint8))[:ny * nx].reshape(ny, nx).astype(bool)
        iy, ix = np.nonzero(bits)
        res = sn_["res"]                                     # the cell size of the thinned-out grid (2 x the coverage cell)
        d["seen"] = dict(res=res, cells=[[round(sn_["x0"] + (a + 0.5) * res, 2), round(H - (sn_["y0"] + (b + 0.5) * res), 2)] for a, b in zip(ix, iy)])
    return d

"""The course fence (competition.keep_in, robot.yaml; test bot only, 2026-12-27: it drove out of its course in the room and went on).

The box is the arena of the layout grown by slack_m. Three things use it, all only when it is enabled:
  planners    cells outside the box are lethal in the core's grid (lidar_proc.OccupancyGrid.fence): our A*, and Nav2 through the published map
  safety      while the rover is believed beyond the box, no translation that leads farther out (safety.keep_out); it only ever stops
  mission     believed outside: stop and look for the tags again (recovery.find_start); still outside with a fresh fix: drive back in,
              through a lane opened in the fence from the rover to the nearest point inside
It is the rover's own position against a drawn size: no sensing. Off with competition.no_walls. Frames: internal (x right, y up)."""
import math

import numpy as np

from .arena_edge import arena_rect, walls_allowed

BACK_M = 0.25          # "back inside" = this far within the box: no flicker at the edge
LANE_M = 0.3           # half width of the lane opened for the way back


def keep_in_cfg(cfg):
    return (cfg.get("competition") or {}).get("keep_in") or {}


def fence_box(cfg):
    """(x0, x1, y0, y1) or None."""
    c = keep_in_cfg(cfg)
    r = arena_rect(cfg) if c.get("enabled", False) and walls_allowed(cfg) else None      # off under --no-walls: nothing reads the arena size
    if r is None:
        return None
    s = float(c.get("slack_m", 0.3))
    return r[0] - s, r[1] + s, r[2] - s, r[3] + s


def outside(box, x, y):
    return box is not None and not (box[0] <= x <= box[1] and box[2] <= y <= box[3])


def goal_problem(cfg):
    """'' or why the zone mission must not start: a goal of it lies outside the box."""
    box = fence_box(cfg)
    if box is None:
        return ""
    from .mission import zone_waypoints               # local import: mission imports recovery, which the core imports with this module
    for name, w in zone_waypoints(cfg, int(cfg["mission"].get("cycles_total", 1))).items():
        if outside(box, w["x"], w["y"]):
            return f"the goal {name} ({w['x']:.2f}, {w['y']:.2f}) is outside the course: check mission.zones and the layout flips"
    return ""


class KeepIn:
    def __init__(self, cfg):
        self.box = fence_box(cfg)
        self.reset()

    def reset(self):
        self.phase = "in"              # in | refind | return
        self._mask_key, self._mask = None, None

    def update(self, pose, running):
        """pose: (x, y, yaw) or None while unknown. Returns "refind" / "return" when that begins now, else ""."""
        if pose is None or not running:
            return ""
        x, y = pose[0], pose[1]
        b = self.box
        if self.phase != "in" and b[0] + BACK_M <= x <= b[1] - BACK_M and b[2] + BACK_M <= y <= b[3] - BACK_M:
            self.phase = "in"
            return ""
        if not outside(b, x, y):
            return ""
        if self.phase == "in":
            self.phase = "refind"
            return "refind"
        if self.phase == "refind":
            self.phase = "return"
            return "return"
        return ""

    def way_out(self, pose):
        """Robot-frame unit vector pointing farther out of the box, or None inside (or pose unknown)."""
        if pose is None or not outside(self.box, pose[0], pose[1]):
            return None
        b = self.box
        ox = pose[0] - min(max(pose[0], b[0]), b[1])
        oy = pose[1] - min(max(pose[1], b[2]), b[3])
        n = math.hypot(ox, oy)
        c, s = math.cos(pose[2]), math.sin(pose[2])
        return (c * ox + s * oy) / n, (-s * ox + c * oy) / n

    def mask(self, grid, pose):
        """bool (ny, nx): the fenced cells of this grid."""
        lane = None
        if pose is not None and self.phase == "return":
            lane = (round(pose[0], 1), round(pose[1], 1))
        key = (grid.nx, grid.ny, grid.ox, grid.oy, grid.res, lane)
        if key != self._mask_key:
            b = self.box
            x = grid.ox + (np.arange(grid.nx) + 0.5) * grid.res
            y = grid.oy + (np.arange(grid.ny) + 0.5) * grid.res
            X, Y = np.meshgrid(x, y)
            m = (X < b[0]) | (X > b[1]) | (Y < b[2]) | (Y > b[3])
            if lane is not None:
                tx = min(max(lane[0], b[0] + BACK_M), b[1] - BACK_M)
                ty = min(max(lane[1], b[2] + BACK_M), b[3] - BACK_M)
                dx, dy = tx - lane[0], ty - lane[1]
                s = np.clip(((X - lane[0]) * dx + (Y - lane[1]) * dy) / max(dx * dx + dy * dy, 1e-9), 0.0, 1.0)
                m &= np.hypot(X - lane[0] - s * dx, Y - lane[1] - s * dy) > LANE_M
            self._mask_key, self._mask = key, m
        return self._mask

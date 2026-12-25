"""The arena edge when the sensors cannot be trusted to see it (competition: clear ACRYLIC walls on a RAISED platform, people outside).

Why (owner, 2026): the walls are clear acrylic sheets. A LiDAR beam mostly passes through clear acrylic (it reflects only near grazing
incidence), so the 2D LiDAR may not see the wall at all, and it does see the PEOPLE standing behind it. The arena floor is a raised
platform, so beyond the wall the floor drops away: a depth camera sees that drop (depth.edge_*, autonomy/depth.py). A wall bump is
-50 points.

Three pieces, all switchable in `arena_edge.*`:
  virtual walls   the layout walls, placed from the pose estimate, are fed to the safety supervisor as obstacle points (a safety
                  'extra' like the depth camera). Shifted inward by wall_margin_m + sigma_k x pose std (capped), so an uncertain pose
                  stops earlier. Used only while the pose std is below max_std_m (a lost pose must not invent walls in the middle of
                  the arena), and only from stage 4 (core: f["ekf"], a trusted pose filter). This does NOT replace sensing: it adds a stop that works even when nothing sees the wall.
  outside filter  LiDAR points (walls: acrylic) and camera detections (always: the camera sees over any wall) that lie beyond the
                  walls + outside_margin_m + sigma_k x pose std are people / furniture outside the arena: not mapped, not landmarks,
                  not scan-matched, not YOLO obstacles. The safety corridor still gets the RAW scan (conservative: something beyond the
                  wall that is closer than the stop distance means the wall is that close too).
  people          a person (arena_edge.people_labels) detected within people_band_m INSIDE the walls is outside too. Nobody stands in
                  the arena during a run, and on a raised platform a spectator's feet are hidden by (or below) the rim, so the floor
                  projection puts them AT the wall line (simulated: 0.4-1.3 m outside -> 0.0-0.3 m inside; the head is above the view
                  of a camera 0.2 m up, so a known height cannot fix the range; a range-from-height rule was tried and REMOVED:
                  it can only move things farther away, and a crouching / half-hidden person inside would be pushed off).
                  The raw LiDAR / depth still stop for anyone inside.
  walls: acrylic  also turns off the 'LiDAR sees the arena walls' plausibility check (it would always say 'pose doubtful').

THE COMPETITION RULE (docs/NO_WALLS.md): walls may not be used for mapping, navigation or collision avoidance. `walls_allowed(cfg)` is the one place
that decides (competition.no_walls); everything that knows where the walls are asks it, or gets None from `ArenaEdge.rect()`. All of the above is then
off. tools/no_wall_proof.py shows it, tests/test_no_walls.py fails when any code reads the wall positions with the switch on.
"""
import math

import numpy as np


def _comp(cfg):
    return cfg.get("competition") or {}


def walls_allowed(cfg):
    """May the rover use the arena walls (known place or seen line) for its position, its map, its route or a stop? competition.no_walls: true = no.
    A config without the key is judged by its profile: never on the real rover."""
    return not bool(_comp(cfg).get("no_walls", cfg.get("profile") == "hardware"))


def arena_rect(cfg):
    """(x0, x1, y0, y1) of the arena drawing, internal frame, or None without one. Raw data: callers ask walls_allowed / keep_in_box first."""
    a = (cfg.get("sim") or {}).get("arena")
    if not a:
        return None
    return a["cx"] - a["w"] / 2, a["cx"] + a["w"] / 2, a["cy"] - a["h"] / 2, a["cy"] + a["h"] / 2


def keep_in_box(cfg):
    """(x0, x1, y0, y1) for the ROUTE PLANNER when competition.keep_in_box is on, else None. The rover's own position against the drawn arena size:
    no sensing, no stop. Off until the judges say that this is allowed."""
    return arena_rect(cfg) if _comp(cfg).get("keep_in_box", False) else None


def box_marks(cfg):
    """The soft boundary as places that cost more, [(x, y, r, weight)] for terrain.route (Route.marks): dearer near the edge, never closed."""
    b = keep_in_box(cfg)
    if b is None:
        return []
    r = float(_comp(cfg).get("box_margin_m", 0.4))
    nx, ny = max(int(math.ceil((b[1] - b[0]) / r)), 1), max(int(math.ceil((b[3] - b[2]) / r)), 1)
    xs, ys = np.linspace(b[0], b[1], nx + 1), np.linspace(b[2], b[3], ny + 1)
    return [(float(x), y, r, 1.0) for x in xs for y in b[2:]] + [(x, float(y), r, 1.0) for x in b[:2] for y in ys[1:-1]]


def search_cfg(cfg):
    """What the search planner (explore.CoverageMap) takes as its area: the arena when walls or the box may be used, else simply the extent of the map
    grid (0.5 m beyond the arena in our settings: it is no protection against a wall)."""
    if walls_allowed(cfg) or keep_in_box(cfg) is not None:
        return cfg
    (x0, y0), (w, h) = cfg["lidar"]["grid_origin"], cfg["lidar"]["grid_size_m"]
    return {"sim": {"arena": dict(cx=x0 + w / 2.0, cy=y0 + h / 2.0, w=w, h=h)}}


class ArenaEdge:
    def __init__(self, cfg):
        self.cfg = cfg
        self.give = [0.0, 0.0, 0.0, 0.0]      # how far each virtual wall (x0, x1, y0, y1) was moved out of the rover's body, see give_way()
        self.over = 0.0                       # how far the body is beyond the layout walls now (0 = inside)

    def give_way(self, pose, pos_std):
        """The rover cannot stand inside a wall. When the position estimate says so, the estimate (or the arena file) is wrong, and the virtual wall
        only holds the rover there for ever: 2026-12-22, all 360 stops of one run, with the camera seeing 1.5 m free. So a wall the body
        is in is moved to just outside the body (safety margin + 1 cm): driving further out stays stopped, turning and leaving are possible.
        It moves only when the body is in it, so driving never pushes it outward, and it is back in place once the rover is clear of it."""
        r = self.rect()
        if r is None or not self.c.get("virtual_walls", True) or pos_std > float(self.c.get("max_std_m", 0.6)):
            self.give, self.over, self.inside = [0.0] * 4, 0.0, False
            return
        rb = self.cfg["robot"]
        hl, hw = rb["length_m"] / 2.0, rb["width_m"] / 2.0
        c, s = abs(math.cos(pose[2])), abs(math.sin(pose[2]))
        ex, ey = hl * c + hw * s, hl * s + hw * c                         # half extents of the body along the walls
        d = float(self.c.get("wall_margin_m", 0.0)) + self._shift(pos_std)
        m = float(self.cfg["safety"]["margin_m"]) + 0.01
        room = (pose[0] - ex - r[0], r[1] - pose[0] - ex, pose[1] - ey - r[2], r[3] - pose[1] - ey)     # body to layout wall; < 0 = in it
        self.over = max(0.0, -min(room))
        self.inside = self.over > 0.0 or (getattr(self, "inside", False) and any(self.give))      # until the rover is clear of that wall again
        for i, q in enumerate(room):
            q -= d
            if q >= m:
                self.give[i] = 0.0
            elif q + self.give[i] < 0.0:
                self.give[i] = m - q
            else:                                                     # position corrected, or driving back in: the wall follows, it never stays outside
                self.give[i] = min(self.give[i], max(0.0, m - q))

    @property
    def c(self):
        return self.cfg.get("arena_edge") or {}

    def rect(self):
        """The arena walls, or None: no layout, or the competition rule is on. None switches off everything in this class and its users."""
        return arena_rect(self.cfg) if walls_allowed(self.cfg) else None

    @property
    def acrylic(self):
        return str(self.c.get("walls", "solid")).lower() == "acrylic"

    def _shift(self, pos_std):
        c = self.c
        return min(float(c.get("sigma_k", 1.0)) * float(pos_std), float(c.get("max_shift_m", 0.15)))

    # ---------------------------------------------------------------- outside filter
    def outside_world(self, wx, wy, pos_std, band=0.0):
        """Boolean mask: world points clearly OUTSIDE the arena (beyond walls + margin + uncertainty). band > 0 also counts the strip
        that far INSIDE the walls as outside (people: see people_band_m)."""
        r = self.rect()
        if r is None:
            return np.zeros(np.shape(wx), bool)
        m = float(self.c.get("outside_margin_m", 0.3)) + float(self.c.get("sigma_k", 1.0)) * 2.0 * float(pos_std)
        if band > 0:
            m = -float(band)
        wx, wy = np.asarray(wx, float), np.asarray(wy, float)
        return (wx < r[0] - m) | (wx > r[1] + m) | (wy < r[2] - m) | (wy > r[3] + m)

    def inside_robot(self, xy, pose, pos_std, band=0.0):
        """Robot-frame points -> mask of the ones NOT clearly outside the arena (keep these)."""
        if xy is None or len(xy) == 0:
            return np.ones(0 if xy is None else len(xy), bool)
        c, s = math.cos(pose[2]), math.sin(pose[2])
        wx = pose[0] + c * xy[:, 0] - s * xy[:, 1]
        wy = pose[1] + s * xy[:, 0] + c * xy[:, 1]
        return ~self.outside_world(wx, wy, pos_std, band)

    # ---------------------------------------------------------------- virtual walls
    def fence_points(self, pose, pos_std, reach=3.0, step=0.02, half_len=None, give=(0.0, 0.0, 0.0, 0.0)):
        """The layout walls near the robot as (N, 2) robot-frame points, moved INTO the arena by wall_margin_m + the pose uncertainty.
        Empty when switched off, without a layout, or when the pose is too uncertain.
        half_len: the safety corridor only counts points BEYOND the bumper (a LiDAR sees the robot's own body), so a virtual wall that
        is already at or behind the bumper (the pose moved, or the inward shift) would never stop it: such points ahead of / behind the
        centre are moved to just beyond the front / rear bumper ('the wall is right here'). Found by tests/test_arena_edge.py."""
        c = self.c
        r = self.rect()
        if r is None or not c.get("virtual_walls", True) or pos_std > float(c.get("max_std_m", 0.6)):
            return np.zeros((0, 2))
        d = float(c.get("wall_margin_m", 0.0)) + self._shift(pos_std)
        x0, x1, y0, y1 = r[0] + d - give[0], r[1] - d + give[1], r[2] + d - give[2], r[3] - d + give[3]
        if x1 <= x0 or y1 <= y0:
            return np.zeros((0, 2))
        px, py = float(pose[0]), float(pose[1])
        segs = []
        for (ax, ay, bx, by) in ((x0, y0, x1, y0), (x1, y0, x1, y1), (x1, y1, x0, y1), (x0, y1, x0, y0)):
            # the part of this wall within `reach` of the robot
            vx, vy = bx - ax, by - ay
            L = math.hypot(vx, vy)
            ux, uy = vx / L, vy / L
            s0 = (px - ax) * ux + (py - ay) * uy
            dist = abs((px - ax) * uy - (py - ay) * ux)
            if dist > reach:
                continue
            half = math.sqrt(max(reach * reach - dist * dist, 0.0))
            lo, hi = max(0.0, s0 - half), min(L, s0 + half)
            if hi <= lo:
                continue
            s = np.arange(lo, hi + 1e-9, step)
            segs.append(np.stack([ax + ux * s, ay + uy * s], 1))
        if not segs:
            return np.zeros((0, 2))
        w = np.vstack(segs)
        cy, sy = math.cos(pose[2]), math.sin(pose[2])
        dx, dy = w[:, 0] - px, w[:, 1] - py
        out = np.stack([cy * dx + sy * dy, -sy * dx + cy * dy], 1)
        if half_len is not None and len(out):
            x = out[:, 0]
            inside = np.abs(x) <= half_len
            out[:, 0] = np.where(inside & (x > 0), half_len + 0.005, np.where(inside & (x < 0), -half_len - 0.005, x))
        return out

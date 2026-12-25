"""3-D mesh generation (v8 MAP): elevation map -> heightfield mesh, voxel set -> surface mesh, occupancy grid -> extruded mesh; binary PLY and
OBJ writers. Pure numpy (no open3d / trimesh), so it runs on the Jetson too, and none of it touches the control loop: the dashboard builds
meshes on a worker thread from SNAPSHOTS of the maps (terrain/mesh_service.py) and `tools/export_mesh.py` builds them offline.

Frame: world x / y, z up (metres), the same as the maps. A mesh is
    v  (N, 3) float32 vertices     f  (M, 3) int32 triangles (counter-clockwise seen from outside)
    n  (N, 3) float32 unit normals c  (N, 3) uint8 colours

heightfield_mesh(emap)   one vertex per measured cell centre (x, y, mean height), two triangles per 2x2 block of measured cells, vertex normals
                         from the area-weighted face normals, colours from height / slope / uncertainty. Unmeasured cells are holes, never
                         invented. `max_cells` thins big maps (every k-th cell) so a 9 x 5 m map at 5 cm (18,000 cells) stays complete.
voxel_mesh(centres, res) the SURFACE of a voxel set: only the faces of a voxel whose neighbour is empty, flat-shaded (4 own vertices per
                         face, the face normal), colour by height. max_faces bounds the size (about: evenly thinned per direction).
grid_mesh(grid)          the learned 2-D occupancy map extruded to `height_m` (walls and furniture as boxes): what the garage map looks like.
"""
import io
import math
import struct
import time
from dataclasses import dataclass, field

import numpy as np


@dataclass
class Mesh:
    v: np.ndarray = field(default_factory=lambda: np.zeros((0, 3), np.float32))
    f: np.ndarray = field(default_factory=lambda: np.zeros((0, 3), np.int32))
    n: np.ndarray = field(default_factory=lambda: np.zeros((0, 3), np.float32))
    c: np.ndarray = field(default_factory=lambda: np.zeros((0, 3), np.uint8))
    info: dict = field(default_factory=dict)

    @property
    def empty(self):
        return len(self.f) == 0

    def bounds(self):
        if len(self.v) == 0:
            return None
        return self.v.min(0).tolist(), self.v.max(0).tolist()

    def area(self):
        if self.empty:
            return 0.0
        a, b, c = (self.v[self.f[:, k]].astype(np.float64) for k in range(3))
        return float(0.5 * np.linalg.norm(np.cross(b - a, c - a), axis=1).sum())


# ----------------------------------------------------------------------------- colours
_RAMP = np.array([[0.19, 0.30, 0.65], [0.15, 0.62, 0.72], [0.30, 0.75, 0.40], [0.93, 0.85, 0.30], [0.88, 0.40, 0.20], [0.70, 0.12, 0.15]])


def ramp(t):
    """Scalars in [0, 1] -> uint8 RGB (blue - teal - green - yellow - orange - red)."""
    t = np.clip(np.nan_to_num(np.asarray(t, np.float64)), 0.0, 1.0) * (len(_RAMP) - 1)
    i = np.minimum(t.astype(int), len(_RAMP) - 2)
    f = (t - i)[..., None]
    return np.clip((_RAMP[i] * (1 - f) + _RAMP[i + 1] * f) * 255.0, 0, 255).astype(np.uint8)


def _norm01(x, lo=None, hi=None):
    lo = float(np.min(x)) if lo is None else lo
    hi = float(np.max(x)) if hi is None else hi
    return (np.asarray(x, np.float64) - lo) / max(hi - lo, 1e-6)


# ----------------------------------------------------------------------------- heightfield
def _vertex_normals(v, f):
    """Area-weighted vertex normals from the triangles (bincount per component: no Python loop)."""
    if len(f) == 0:
        return np.zeros((len(v), 3), np.float32)
    a, b, c = (v[f[:, k]].astype(np.float64) for k in range(3))
    fn = np.cross(b - a, c - a)                                   # length = 2 x area: the weighting
    n = np.zeros((len(v), 3), np.float64)
    for k in range(3):
        for j in range(3):
            n[:, j] += np.bincount(f[:, k], weights=fn[:, j], minlength=len(v))
    ln = np.maximum(np.linalg.norm(n, axis=1, keepdims=True), 1e-12)
    out = n / ln
    out[(ln[:, 0] <= 1e-12)] = (0.0, 0.0, 1.0)
    return out.astype(np.float32)


def fill_gaps(emap, max_gap_m=0.35):
    """(h, seen, filled): unseen floor cells enclosed closely by seen ones get the mean height of the seen cells around them, so that the floor is
    one surface. `filled` marks them: they are drawn, never used for driving."""
    import cv2
    seen = np.asarray(emap.seen, bool)
    k = max(1, int(round(max_gap_m / 2.0 / float(emap.res))))
    ker = np.ones((2 * k + 1, 2 * k + 1), np.uint8)
    closed = cv2.morphologyEx(np.pad(seen.astype(np.uint8), k), cv2.MORPH_CLOSE, ker)[k:-k, k:-k].astype(bool)
    h, have = np.where(seen, np.asarray(emap.h, np.float32), 0.0).astype(np.float32), seen.astype(np.float32)
    todo = closed & ~seen
    for _ in range(2 * k + 1):
        if not todo.any():
            break
        n = cv2.boxFilter(have, -1, (3, 3), normalize=False, borderType=cv2.BORDER_CONSTANT)
        z = cv2.boxFilter(h * have, -1, (3, 3), normalize=False, borderType=cv2.BORDER_CONSTANT)
        new = todo & (n > 0)
        h[new], have[new] = z[new] / n[new], 1.0
        todo &= ~new
    return h, have > 0, (have > 0) & ~seen


def route_strip(path, height_at, rgb, width=0.10, lift=0.05):
    """A flat ribbon along a route (N, 2) in metres, lying `lift` above the floor: (vertices, faces, normals, colours)."""
    P = np.asarray(path, float)
    if len(P) < 2:
        return None
    L = np.concatenate([[0.0], np.cumsum(np.hypot(*np.diff(P, axis=0).T))])
    t = np.linspace(0.0, L[-1], max(2, int(L[-1] / 0.05) + 1))
    x, y = np.interp(t, L, P[:, 0]), np.interp(t, L, P[:, 1])
    dx, dy = np.gradient(x), np.gradient(y)
    n = np.maximum(np.hypot(dx, dy), 1e-9)
    ox, oy = -dy / n * width / 2, dx / n * width / 2
    z = np.array([height_at(a, b) for a, b in zip(x, y)]) + lift
    v = np.concatenate([np.column_stack([x + ox, y + oy, z]), np.column_stack([x - ox, y - oy, z])]).astype(np.float32)
    m, i = len(x), np.arange(len(x) - 1)
    f = np.concatenate([np.column_stack([i, i + m, i + 1]), np.column_stack([i + 1, i + m, i + m + 1])]).astype(np.int32)
    return v, f, np.tile(np.array([0, 0, 1], np.float32), (2 * m, 1)), np.tile(np.array(rgb, np.uint8), (2 * m, 1))


DISPLAY_H_MIN_M, DISPLAY_H_MAX_M = -0.35, 0.25            # the picture only: arena walls and noise spikes are cut here so hills, rocks and craters stay readable
STEEP_RGB = (150, 20, 110)                                  # too steep: dark magenta, not the obstacle red (the map class colour is the same red)
ROVER_RGB = (255, 0, 200)
WALL_BAND_M, WALL_DISPLAY_H_M = 0.65, 0.18             # obstacle cells in this strip along the map edge (the map has a 0.5 m margin round the arena) are the arena walls: drawn as one flat low rim (display only)
ROVER_NOSE_RGB = (255, 200, 245)                            # the arrow on the roof


def rover_box(pose, length, width, height_at, lift=0.02, h=0.22):
    """A box for the rover at pose (x, y, yaw) with a light nose wedge at the front: (vertices, faces, normals, colours). Flat-shaded (own vertices and
    a true normal per face), so the sides are darker than the top and the heading reads."""
    x, y, yaw = pose
    c, s = math.cos(yaw), math.sin(yaw)
    z0 = height_at(x, y) + lift
    L, W = length / 2.0, width / 2.0

    def pt(a, b, z):
        return [x + a * c - b * s, y + a * s + b * c, z]
    corners = [(-L, -W), (L, -W), (L, W), (-L, W)]
    v, f, nrm, col = [], [], [], []
    top, nose = np.array(ROVER_RGB, np.float64), np.array(ROVER_NOSE_RGB, np.float64)
    side_dirs = [(0.0, -1.0), (1.0, 0.0), (0.0, 1.0), (-1.0, 0.0)]       # outward direction of each side in the robot frame
    for k in range(4):
        a, b = corners[k], corners[(k + 1) % 4]
        i = len(v)
        v += [pt(*a, z0), pt(*b, z0), pt(*b, z0 + h), pt(*a, z0 + h)]
        f += [[i, i + 1, i + 2], [i, i + 2, i + 3]]
        dx, dy = side_dirs[k]
        nrm += [[dx * c - dy * s, dx * s + dy * c, 0.0]] * 4
        col += [top * 0.8] * 4
    i = len(v)
    v += [pt(a, b, z0 + h) for a, b in corners]
    f += [[i, i + 1, i + 2], [i, i + 2, i + 3]]
    nrm += [[0.0, 0.0, 1.0]] * 4
    col += [top] * 4
    i = len(v)                                               # nose: a wedge lying on the roof, pointing forward, so the heading reads
    v += [pt(L * 0.2, -W * 0.7, z0 + h + 0.005), pt(L * 0.2, W * 0.7, z0 + h + 0.005), pt(L * 1.15, 0.0, z0 + h + 0.005)]
    f += [[i, i + 1, i + 2]]
    nrm += [[0.0, 0.0, 1.0]] * 3
    col += [nose] * 3
    return (np.array(v, np.float32), np.array(f, np.int32), np.array(nrm, np.float32), np.clip(np.array(col), 0, 255).astype(np.uint8))


LANE_RGB = (0, 190, 175)


def terrain_mesh(emap, cls, routes=(), z_scale=1.0, rover=None, meta=None, lane=None):
    """The floor as ONE surface, coloured by difficulty (classes.COLORS); routes: [(path, rgb)] drawn as ribbons on it;
    rover: (x, y, yaw, length_m, width_m) drawn as a box with a nose."""
    from types import SimpleNamespace
    from . import classes as K
    h, have, filled = fill_gaps(emap)
    h = np.clip(h, DISPLAY_H_MIN_M, DISPLAY_H_MAX_M)
    band = np.zeros(h.shape, bool)
    nb = max(1, int(round(WALL_BAND_M / float(emap.res))))
    band[:nb, :] = band[-nb:, :] = band[:, :nb] = band[:, -nb:] = True
    h = np.where(band & have & (np.asarray(cls) == K.OBSTACLE), np.float32(WALL_DISPLAY_H_M), h).astype(np.float32)
    m = heightfield_mesh(SimpleNamespace(h=h, seen=have, var=np.zeros_like(h), res=emap.res, ox=emap.ox, oy=emap.oy), color="flat", max_cells=10 ** 9,
                         z_scale=z_scale)
    if m.empty:
        return m
    ix = np.clip(((m.v[:, 0] - emap.ox) / emap.res).astype(int), 0, h.shape[1] - 1)
    iy = np.clip(((m.v[:, 1] - emap.oy) / emap.res).astype(int), 0, h.shape[0] - 1)
    c = np.where(filled, K.UNKNOWN, cls)
    pal = K.COLORS.copy()
    pal[K.STEEP] = STEEP_RGB
    m.c = pal[c[iy, ix]]
    if lane is not None and lane.shape == h.shape:                # driven before: tinted
        on = lane[iy, ix]
        m.c[on] = (0.45 * m.c[on] + 0.55 * np.array(LANE_RGB)).astype(np.uint8)

    def height_at(x, y):
        i, j = int((x - emap.ox) / emap.res), int((y - emap.oy) / emap.res)
        w = h[max(0, j - 2):j + 3, max(0, i - 2):i + 3]
        s = have[max(0, j - 2):j + 3, max(0, i - 2):i + 3]
        return float(w[s].max()) * z_scale if s.any() else 0.0

    for path, rgb in routes:
        r = route_strip(path, height_at, rgb) if path is not None else None
        if r is not None:
            n0 = len(m.v)
            m.v, m.n, m.c = np.concatenate([m.v, r[0]]), np.concatenate([m.n, r[2]]), np.concatenate([m.c, r[3]])
            m.f = np.concatenate([m.f, r[1] + n0])
    if rover is not None:
        r = rover_box(tuple(float(q) for q in rover[:3]), float(rover[3]), float(rover[4]), height_at)
        n0 = len(m.v)
        m.v, m.n, m.c = np.concatenate([m.v, r[0]]), np.concatenate([m.n, r[2]]), np.concatenate([m.c, r[3]])
        m.f = np.concatenate([m.f, r[1] + n0])
    m.info.update(meta or {})
    m.info.update(kind="terrain", area_m2=K.summary(c, float(emap.res)), filled_m2=round(float(filled.sum()) * float(emap.res) ** 2, 2), z_scale=z_scale)
    return m


def heightfield_mesh(emap, color="height", max_cells=250000, z_scale=1.0, hmin=None, hmax=None):
    """Mesh of an ElevationMap (autonomy/terrain/elevation.py): cells with `seen`, height `h` (m). color: height | slope | sigma | flat."""
    t0 = time.perf_counter()
    seen = np.asarray(emap.seen, bool)
    k = 1
    while (seen.shape[0] // k) * (seen.shape[1] // k) > max_cells:
        k += 1
    h = np.asarray(emap.h, np.float64)[::k, ::k]
    seen = seen[::k, ::k]
    var = np.asarray(emap.var, np.float64)[::k, ::k]
    ny, nx = seen.shape
    res = float(emap.res) * k
    ids = np.full((ny, nx), -1, np.int64)
    quad = seen[:-1, :-1] & seen[:-1, 1:] & seen[1:, :-1] & seen[1:, 1:]
    use = np.zeros_like(seen)
    use[:-1, :-1] |= quad
    use[:-1, 1:] |= quad
    use[1:, :-1] |= quad
    use[1:, 1:] |= quad
    iy, ix = np.nonzero(use)
    ids[iy, ix] = np.arange(len(iy))
    if len(iy) == 0:
        return Mesh(info=dict(kind="heightfield", ms=0.0, cells=0))
    v = np.empty((len(iy), 3), np.float32)
    v[:, 0] = emap.ox + (ix * k + 0.5 * k) * float(emap.res)
    v[:, 1] = emap.oy + (iy * k + 0.5 * k) * float(emap.res)
    v[:, 2] = h[iy, ix] * float(z_scale)
    qy, qx = np.nonzero(quad)
    a, b, c, d = ids[qy, qx], ids[qy, qx + 1], ids[qy + 1, qx], ids[qy + 1, qx + 1]
    # counter-clockwise seen from +z: (a, b, d) and (a, d, c)   (a = (x, y), b = (x + 1, y), c = (x, y + 1), d = (x + 1, y + 1))
    f = np.concatenate([np.stack([a, b, d], 1), np.stack([a, d, c], 1)]).astype(np.int32)
    n = _vertex_normals(v, f)
    if color == "slope":
        col = ramp(_norm01(np.degrees(np.arccos(np.clip(n[:, 2], -1, 1))), 0.0, 45.0))
    elif color == "sigma":
        s = np.sqrt(np.where(np.isfinite(var[iy, ix]), var[iy, ix], 0.0))
        col = ramp(_norm01(s, 0.0, 0.05))
    elif color == "flat":
        col = np.full((len(v), 3), 170, np.uint8)
    else:
        col = ramp(_norm01(v[:, 2], hmin, hmax))
    return Mesh(v, f, n, col, info=dict(kind="heightfield", ms=round((time.perf_counter() - t0) * 1e3, 2), cells=int(len(v)), step=k,
                                        res_m=res, hmin=float(v[:, 2].min()), hmax=float(v[:, 2].max())))


# ----------------------------------------------------------------------------- voxel surface
_DIRS = np.array([[1, 0, 0], [-1, 0, 0], [0, 1, 0], [0, -1, 0], [0, 0, 1], [0, 0, -1]], np.int64)


def _face_corners(d):
    """Four corners (unit cube, counter-clockwise seen from outside) of the face towards direction d."""
    ax = int(np.argmax(np.abs(d)))
    s = 1 if d[ax] > 0 else 0
    u, w = [a for a in range(3) if a != ax]
    pts = []
    for (cu, cw) in ((0, 0), (1, 0), (1, 1), (0, 1)):
        p = [0, 0, 0]
        p[ax], p[u], p[w] = s, cu, cw
        pts.append(p)
    pts = np.array(pts, np.float64)
    e1, e2 = pts[1] - pts[0], pts[2] - pts[1]
    if np.dot(np.cross(e1, e2), d) < 0:                            # wrong winding for this axis: flip
        pts = pts[::-1]
    return pts


def voxel_mesh(centres, res, max_faces=400000, hmin=None, hmax=None):
    """Surface mesh of voxels given by their centres (N, 3) at edge `res`. Only faces whose neighbour voxel is empty."""
    t0 = time.perf_counter()
    if len(centres) == 0:
        return Mesh(info=dict(kind="voxels", ms=0.0, voxels=0))
    q = np.floor(np.asarray(centres, np.float64) / res).astype(np.int64)
    B = 1 << 20
    pk = lambda a: ((a[:, 0] + B) << 42) | ((a[:, 1] + B) << 21) | (a[:, 2] + B)       # noqa: E731
    keys = np.unique(pk(q))
    ix, iy, iz = ((keys >> 42) & ((1 << 21) - 1)) - B, ((keys >> 21) & ((1 << 21) - 1)) - B, (keys & ((1 << 21) - 1)) - B
    q = np.stack([ix, iy, iz], 1)
    exposed = []
    for d in _DIRS:                                                            # pass 1: which faces are on the surface
        nb = pk(q + d)
        pos = np.minimum(np.searchsorted(keys, nb), len(keys) - 1)
        exposed.append(keys[pos] != nb)
    total = int(sum(int(e.sum()) for e in exposed))
    stride = max(int(math.ceil(total * 2 / max(int(max_faces), 2))), 1)        # too big: keep every stride-th face of each direction (even thinning)
    verts, normals, faces, cols = [], [], [], []
    nv = 0
    for d, ex in zip(_DIRS, exposed):
        qq = q[ex][::stride]
        if len(qq) == 0:
            continue
        corners = _face_corners(d)
        P = (qq[:, None, :] + corners[None, :, :]) * res                       # (m, 4, 3)
        m = len(qq)
        verts.append(P.reshape(-1, 3))
        normals.append(np.repeat(d[None, :].astype(np.float32), m * 4, 0))
        base = nv + np.arange(m)[:, None] * 4
        faces.append(np.concatenate([base + [0, 1, 2], base + [0, 2, 3]]))
        cols.append(np.repeat((qq[:, 2] + 0.5) * res, 4))
        nv += m * 4
    v = np.concatenate(verts).astype(np.float32)
    n = np.concatenate(normals).astype(np.float32)
    f = np.concatenate(faces).astype(np.int32)
    z = np.concatenate(cols)
    info = dict(kind="voxels", voxels=int(len(keys)), faces_total=int(total * 2), truncated=stride > 1)
    c = ramp(_norm01(z, hmin, hmax))
    info["ms"] = round((time.perf_counter() - t0) * 1e3, 2)
    return Mesh(v, f, n, c, info=info)


def grid_mesh(grid, height_m=0.5, thresh=None, include=("learned", "prior", "blind", "terrain", "stvl")):
    """The occupancy grid's obstacle cells extruded to height_m (boxes on the floor). include picks the layers."""
    t0 = time.perf_counter()
    thr = float(grid.thresh if thresh is None else thresh)
    occ = np.zeros((grid.ny, grid.nx), bool)
    if "learned" in include:
        occ |= grid.L > thr
    for name in ("prior", "blind", "terrain", "stvl"):
        if name in include and getattr(grid, name, None) is not None:
            occ |= np.asarray(getattr(grid, name), bool)
    iy, ix = np.nonzero(occ)
    if len(ix) == 0:
        return Mesh(info=dict(kind="map", ms=0.0, cells=0))
    layers = max(int(round(float(height_m) / grid.res)), 1)
    cx = grid.ox + (ix + 0.5) * grid.res
    cy = grid.oy + (iy + 0.5) * grid.res
    pts = np.concatenate([np.stack([cx, cy, np.full(len(cx), (k + 0.5) * grid.res)], 1) for k in range(layers)])
    m = voxel_mesh(pts, grid.res, hmin=0.0, hmax=float(height_m))
    m.info.update(kind="map", cells=int(len(ix)), height_m=float(height_m), ms=round((time.perf_counter() - t0) * 1e3, 2))
    return m


# ----------------------------------------------------------------------------- writers / reader
_PLY_FACE = np.dtype([("n", "u1"), ("a", "<i4"), ("b", "<i4"), ("c", "<i4")])


def ply_bytes(mesh, comment="caterpillar mesh"):
    """Binary little-endian PLY: float x y z, float nx ny nz, uchar red green blue; triangles as `uchar 3, int a b c`."""
    head = ("ply\nformat binary_little_endian 1.0\ncomment %s\nelement vertex %d\n"
            "property float x\nproperty float y\nproperty float z\n"
            "property float nx\nproperty float ny\nproperty float nz\n"
            "property uchar red\nproperty uchar green\nproperty uchar blue\n"
            "element face %d\nproperty list uchar int vertex_indices\nend_header\n" % (comment, len(mesh.v), len(mesh.f))).encode("ascii")
    vd = np.dtype([("p", "<f4", 3), ("n", "<f4", 3), ("c", "u1", 3)])
    va = np.empty(len(mesh.v), vd)
    va["p"], va["n"], va["c"] = mesh.v, mesh.n if len(mesh.n) == len(mesh.v) else 0.0, mesh.c if len(mesh.c) == len(mesh.v) else 200
    fa = np.empty(len(mesh.f), _PLY_FACE)
    fa["n"] = 3
    fa["a"], fa["b"], fa["c"] = mesh.f[:, 0], mesh.f[:, 1], mesh.f[:, 2]
    return head + va.tobytes() + fa.tobytes()


def write_ply(mesh, path, comment="caterpillar mesh"):
    data = ply_bytes(mesh, comment)
    with open(path, "wb") as fh:
        fh.write(data)
    return len(data)


def read_ply(data):
    """Parse the PLY written by ply_bytes (tests, tools). Returns a Mesh. Raises ValueError for anything else."""
    end = data.find(b"end_header\n")
    if end < 0 or not data.startswith(b"ply\nformat binary_little_endian"):
        raise ValueError("not a binary little-endian PLY written by ply_bytes")
    head = data[:end].decode("ascii").split("\n")
    nv = int([ln for ln in head if ln.startswith("element vertex")][0].split()[2])
    nf = int([ln for ln in head if ln.startswith("element face")][0].split()[2])
    off = end + len(b"end_header\n")
    vd = np.dtype([("p", "<f4", 3), ("n", "<f4", 3), ("c", "u1", 3)])
    va = np.frombuffer(data, vd, nv, off)
    off += nv * vd.itemsize
    fa = np.frombuffer(data, _PLY_FACE, nf, off)
    if len(data) != off + nf * _PLY_FACE.itemsize:
        raise ValueError("PLY size does not match its header")
    f = np.stack([fa["a"], fa["b"], fa["c"]], 1).astype(np.int32)
    return Mesh(va["p"].copy(), f, va["n"].copy(), va["c"].copy())


def obj_text(mesh, comment="caterpillar mesh"):
    """Wavefront OBJ with per-vertex colours (`v x y z r g b`, 0..1), normals (`vn`) and `f a//a b//b c//c` (1-based)."""
    out = io.StringIO()
    out.write("# %s\n" % comment)
    if len(mesh.v):
        vc = np.concatenate([mesh.v.astype(np.float64), mesh.c.astype(np.float64) / 255.0], 1)
        np.savetxt(out, vc, fmt="v %.5f %.5f %.5f %.3f %.3f %.3f")
        np.savetxt(out, mesh.n.astype(np.float64), fmt="vn %.4f %.4f %.4f")
    if len(mesh.f):
        f1 = mesh.f.astype(np.int64) + 1
        np.savetxt(out, np.stack([f1[:, 0], f1[:, 0], f1[:, 1], f1[:, 1], f1[:, 2], f1[:, 2]], 1), fmt="f %d//%d %d//%d %d//%d")
    return out.getvalue()


def write_obj(mesh, path, comment="caterpillar mesh"):
    txt = obj_text(mesh, comment)
    with open(path, "w", encoding="ascii") as fh:
        fh.write(txt)
    return len(txt)

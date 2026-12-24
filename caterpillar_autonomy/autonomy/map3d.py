"""Persistent 3D map (docs/PLAN_MAP3D.md, task 1): obstacle voxels built from the depth camera, kept in the arena frame, saved per arena and
loaded again after a restart. Tunables: `map3d:` in config/robot.yaml.

How it works, in short
  * INPUT is depth only: DepthResult.points (x, y, height above the local ground, ground level) in the robot frame. Nothing is read from sim.* or
    from the layout's obstacles.
  * OPEN TILES: every tile_m of travel or tile_deg of turning a new tile starts. A tile holds the voxels (world frame at the time they were seen)
    that were added during that stretch and the odometry distance of it. A tag / wall fix ("anchor") corrects the pose; the open tiles are then
    moved by that correction, the more the later they were seen (blended over the distance since the previous anchor), and COMMITTED to the store.
    Nothing is ever redrawn, so a pose correction moves the map instead of deleting it.
  * STORE: sparse voxels (sorted int64 key = ix, iy, iz at res_m) with frames seen, sessions seen, last session, wall time, sigma. Confidence =
    min(1, frames / confirm_frames) x session_decay^(sessions since seen) x 0.5^(age_h / half_life_h); below min_conf the voxel is deleted.
  * RE-OBSERVATION: a stored voxel whose column is seen as bare ground in forget_frames frames (within free_range_m) is deleted; new voxels within
    clamp(2 sigma, 0.15, 0.5) m of an older one replace it (same rock, better position). A cell hidden behind something is not "free" (no ground
    point there).
  * USE: a soft cost layer for the planner (cost_layer), a speed cap for the safety supervisor (slow_points) and optional stop points from voxels
    seen in THIS run (stop_points). Live sensors stay the only hard blockers; a finite cost always leaves a route.
  * FILE: <memory dir>/map3d.npz, written to a temporary file on a thread, then os.replace; the previous session's file is kept once as
    map3d.prev.npz. A corrupt, truncated, wrong-version or wrong-arena file is ignored (the map starts empty).
The control tick never writes a file and nothing here raises into the core (the core wraps every call and switches the map off on an exception).
"""
import collections
import json
import math
import os
import shutil
import threading
import time

import numpy as np

VERSION = 1
_B = 1 << 20
_MASK = (1 << 21) - 1
FIELDS = (("keys", "i8"), ("n", "u2"), ("sess", "u2"), ("last", "u4"), ("wall", "f8"), ("sigma", "f4"), ("miss", "u1"))


def pack(ix, iy, iz):
    """(ix, iy, iz) integer arrays or ints -> sorted-friendly int64 key (x major, then y, then z)."""
    return ((np.asarray(ix, np.int64) + _B) << 42) | ((np.asarray(iy, np.int64) + _B) << 21) | (np.asarray(iz, np.int64) + _B)


def unpack(k):
    k = np.asarray(k, np.int64)
    return ((k >> 42) & _MASK) - _B, ((k >> 21) & _MASK) - _B, (k & _MASK) - _B


def column(ix, iy):
    """Column key of (ix, iy) (any cell size)."""
    return ((np.asarray(ix, np.int64) + _B) << 21) | (np.asarray(iy, np.int64) + _B)


def _wrap(a):
    return math.atan2(math.sin(a), math.cos(a))


def _compose(a, b):
    c, s = math.cos(a[2]), math.sin(a[2])
    return (a[0] + c * b[0] - s * b[1], a[1] + s * b[0] + c * b[1], _wrap(a[2] + b[2]))


def _inv(a):
    c, s = math.cos(a[2]), math.sin(a[2])
    return (-(c * a[0] + s * a[1]), -(-s * a[0] + c * a[1]), _wrap(-a[2]))


def _empty():
    return {k: np.zeros(0, np.dtype(t)) for k, t in FIELDS}


class _Tile:
    """One stretch of travel: voxel key -> frames seen (world frame as seen), mean odometry distance, the sigma claimed meanwhile."""
    __slots__ = ("cnt", "odo", "dist0", "dsum", "n", "sigma")

    def __init__(self, odo, dist, sigma):
        self.cnt = collections.Counter()
        self.odo, self.dist0, self.dsum, self.n, self.sigma = tuple(odo), float(dist), 0.0, 0, float(sigma)

    def arrays(self):
        if not self.cnt:
            return np.zeros(0, np.int64), np.zeros(0, np.int64)
        return np.fromiter(self.cnt.keys(), np.int64, len(self.cnt)), np.fromiter(self.cnt.values(), np.int64, len(self.cnt))


class Map3D:
    def __init__(self, cfg, log=None):
        self.c = cfg["map3d"]
        self.log = log
        self.res = float(self.c["res_m"])
        self.clock = time.time                          # wall clock (tests replace it); a clock that goes backwards counts as age 0
        self.rev = 0
        self.session = 1                                # this run; a loaded file made it saved session + 1
        self.S = _empty()
        self.gl = {}                                    # ground layer: cell key -> [z mean, n]
        self.open = []
        self.from_file = 0
        self.dropped = 0                                # frames refused by the trust gate (counted by the core) / spin / range
        self.anchors = 0
        self.dropped_tiles = 0
        self.skipped_spin = 0
        self.add_ms = 0.0
        self.demoted = False
        self.last_error = ""
        self._block_t = None
        self._anchor_dist = None
        self._last_add_t = -1e9
        self._last_odo, self._last_t = None, 0.0        # last frame offered (any rate): spin test
        self._last_world = self._last_odo_add = None    # world / odometry pose of the last accepted frame (T_last of the correction)
        self._wlock = threading.Lock()
        self._wthread = None
        self._saved_rev, self._saved_wall, self._first_saved = -1, None, False
        self._bak_ok, self._backed_up = True, False
        self._stat_rev, self._stat = -1, (0, 0)

    # ------------------------------------------------------------------ helpers
    def _log(self, msg, level="INFO"):
        if self.log is not None:
            try:
                self.log(msg, level, "depth")
            except Exception:                           # noqa: BLE001
                pass

    def _bump(self):
        self.rev += 1

    def note_dropped(self):
        self.dropped += 1

    def _conf(self, S, now):
        c = self.c
        age_h = np.maximum(0.0, (now - S["wall"]) / 3600.0)
        behind = np.maximum(0, self.session - S["last"].astype(np.int64))
        base = np.minimum(1.0, S["n"].astype(np.float64) / max(1.0, float(c["confirm_frames"])))
        return base * float(c["session_decay"]) ** behind * 0.5 ** (age_h / max(1e-6, float(c["half_life_h"])))

    def confidence(self, now_wall=None):
        """Confidence (0..1) of every stored voxel, in key order."""
        return self._conf(self.S, self.clock() if now_wall is None else now_wall)

    def _prune(self, now=None):
        S, c = self.S, self.c
        if not len(S["keys"]):
            return 0
        cf = self._conf(S, self.clock() if now is None else now)
        keep = cf >= float(c["min_conf"])
        cap = int(c["max_voxels"])
        if keep.sum() > cap:
            thr = np.sort(cf[keep])[-cap]
            keep &= cf >= thr
        gone = int((~keep).sum())
        if gone:
            self.S = {k: v[keep] for k, v in S.items()}
            self._bump()
        return gone

    prune = _prune

    def _open_voxels(self):
        tiles = [t for t in self.open if t.cnt]
        if not tiles:
            return np.zeros(0, np.int64), np.zeros(0, np.int64), np.zeros(0, np.float32)
        arr = [t.arrays() for t in tiles]
        return (np.concatenate([a[0] for a in arr]), np.concatenate([a[1] for a in arr]),
                np.concatenate([np.full(len(a[0]), t.sigma, np.float32) for a, t in zip(arr, tiles)]))

    # ------------------------------------------------------------------ building
    def add_points(self, points, odo_pose, world_pose, pos_std, dist, t):
        """DepthResult.points = (x, y, above, level) -> add(). Ground = points within ground_tol_m of the local ground."""
        P = np.asarray(points, np.float64).reshape(-1, 4)
        fl = np.abs(P[:, 2]) <= float(self.c["ground_tol_m"])
        return self.add(P[~fl][:, :3], P[fl][:, [0, 1, 3]], odo_pose, world_pose, pos_std, dist, t)

    def add(self, pts, ground, odo_pose, world_pose, pos_std, dist, t):
        """One depth frame. pts (N,3) robot frame x, y, height above the local ground; ground (M,3) x, y, floor z. odo_pose / world_pose =
        (x, y, yaw) at the capture time (odometry frame / arena frame), dist = odometry path length so far. Returns the voxels added."""
        t0 = time.perf_counter()
        c = self.c
        prev, prev_t = self._last_odo, self._last_t
        self._last_odo, self._last_t = tuple(odo_pose), t
        if prev is not None and 0.0 < t - prev_t < 1.0 and abs(_wrap(odo_pose[2] - prev[2])) / (t - prev_t) > float(c["max_wz_rad_s"]):
            self.skipped_spin += 1                      # turning fast: the picture is blurred in time against the pose
            return 0
        if 0.0 <= t - self._last_add_t < 1.0 / max(1e-3, float(c["hz"])):
            return 0
        self._last_add_t = t
        if self._anchor_dist is None:
            self._anchor_dist = float(dist)
        tile = self._tile_for(odo_pose, dist, pos_std)
        cw, sw = math.cos(world_pose[2]), math.sin(world_pose[2])
        res = self.res
        n_new, ocell = 0, np.zeros(0, np.int64)
        P = np.asarray(pts, np.float64).reshape(-1, 3)
        if len(P):
            r = np.hypot(P[:, 0], P[:, 1])
            m = (P[:, 2] >= float(c["min_h_m"])) & (P[:, 2] <= float(c["max_h_m"])) & (r <= float(c["max_range_m"]))
            P = P[m]
        if len(P):
            wx = world_pose[0] + cw * P[:, 0] - sw * P[:, 1]
            wy = world_pose[1] + sw * P[:, 0] + cw * P[:, 1]
            keys = pack(np.floor(wx / res), np.floor(wy / res), np.floor(P[:, 2] / res))
            fc = float(c["free_cell_m"])
            # min_pts counts a whole free_cell_m column, not one voxel: the 3-5 points of a small rock land in different voxels, and counting
            # per voxel lost rocks seen in 55 frames (2026-12-24). confirm_frames still filters single-frame noise.
            ocell, inv, cnt = np.unique(column(np.floor(wx / fc), np.floor(wy / fc)), return_inverse=True, return_counts=True)
            uk = np.unique(keys[cnt[inv] >= int(c["min_pts"])])
            if len(uk):
                tile.cnt.update(uk.tolist())
                n_new = len(uk)
                self._seen_again(uk)
        tile.dsum += float(dist)
        tile.n += 1
        tile.sigma = float(pos_std)
        self._last_world, self._last_odo_add = tuple(world_pose), tuple(odo_pose)
        if ground is not None and len(ground):
            self._ground(np.asarray(ground, np.float64).reshape(-1, 3), world_pose, ocell)
        if n_new:
            self._bump()
        far = float(c["commit_after_m"])
        if self.open and dist - self.open[0].dist0 > far and len(self.open) > 1:         # a very long run without any fix: commit the oldest tiles as they are
            old = [tl for tl in self.open if dist - tl.dist0 > far]
            self.open = [tl for tl in self.open if tl not in old]
            for tl in old:
                self._commit_tile(tl, 0.0, 0.0)
        self.add_ms = 0.9 * self.add_ms + 0.1 * (time.perf_counter() - t0) * 1000.0
        return n_new

    def _tile_for(self, odo, dist, sigma):
        c = self.c
        if self.open:
            t = self.open[-1]
            if dist - t.dist0 < float(c["tile_m"]) and abs(_wrap(odo[2] - t.odo[2])) < math.radians(float(c["tile_deg"])):
                return t
        t = _Tile(odo, dist, sigma)
        self.open.append(t)
        return t

    def _seen_again(self, uk):
        """Stored voxels seen again in this frame: their 'bare ground' count starts over."""
        k = self.S["keys"]
        if not len(k):
            return
        pos = np.minimum(np.searchsorted(k, uk), len(k) - 1)
        self.S["miss"][pos[k[pos] == uk]] = 0

    def _near(self, x, y, R):
        """Indices of stored voxels within R of (x, y) (sorted keys are x major: a slice, then the circle)."""
        k = self.S["keys"]
        if not len(k):
            return np.zeros(0, np.int64)
        ix0, ix1 = int(math.floor((x - R) / self.res)), int(math.floor((x + R) / self.res))
        lo = np.searchsorted(k, int(pack(ix0, -_B, -_B)))
        hi = np.searchsorted(k, int(pack(ix1 + 1, -_B, -_B)))
        idx = np.arange(lo, hi)
        if not len(idx):
            return idx
        ix, iy, _ = unpack(k[idx])
        d = np.hypot((ix + 0.5) * self.res - x, (iy + 0.5) * self.res - y)
        return idx[d <= R]

    def _ground(self, G, wp, ocell):
        """Ground points: the dense ground layer, and the evidence for forgetting (bare ground seen where something was stored)."""
        c = self.c
        r = np.hypot(G[:, 0], G[:, 1])
        G = G[r <= float(c["max_range_m"])]
        if len(G) > 4000:
            G = G[:: int(math.ceil(len(G) / 4000.0))]
        if not len(G):
            return
        cw, sw = math.cos(wp[2]), math.sin(wp[2])
        gx = wp[0] + cw * G[:, 0] - sw * G[:, 1]
        gy = wp[1] + sw * G[:, 0] + cw * G[:, 1]
        gres = float(c["ground_res_m"])
        gk = column(np.floor(gx / gres), np.floor(gy / gres))
        uk, inv = np.unique(gk, return_inverse=True)
        zs = np.bincount(inv, weights=G[:, 2], minlength=len(uk)) / np.maximum(1, np.bincount(inv, minlength=len(uk)))
        if len(self.gl) < int(c["max_ground_cells"]):
            for k, z in zip(uk.tolist(), zs.tolist()):
                e = self.gl.get(k)
                if e is None:
                    self.gl[k] = [z, 1]
                else:
                    e[1] = min(e[1] + 1, 20)
                    e[0] += (z - e[0]) / e[1]
        if not len(self.S["keys"]):
            return
        R = float(c["free_range_m"])
        near = np.hypot(G[:, 0], G[:, 1]) <= R
        if not near.any():
            return
        fc = float(c["free_cell_m"])
        free = np.setdiff1d(np.unique(column(np.floor(gx[near] / fc), np.floor(gy[near] / fc))), ocell)      # a cell with something raised is not free
        idx = self._near(wp[0], wp[1], R)
        if not len(idx):
            return
        ix, iy, _ = unpack(self.S["keys"][idx])
        cell = column(np.floor((ix + 0.5) * self.res / fc), np.floor((iy + 0.5) * self.res / fc))
        occ = np.isin(cell, ocell)
        self.S["miss"][idx[occ]] = 0
        fr = np.isin(cell, free) & ~occ
        if fr.any():
            i = idx[fr]
            self.S["miss"][i] = np.minimum(255, self.S["miss"][i].astype(np.int64) + 1).astype(np.uint8)
            gone = self.S["miss"] >= int(c["forget_frames"])
            if gone.any():
                self.S = {k: v[~gone] for k, v in self.S.items()}
                self._bump()

    # ------------------------------------------------------------------ anchors
    def anchor(self, odo_pose, world_pose, pos_std, dist, t):
        """An accepted tag / wall fix: the world pose is now `world_pose` while the odometry says `odo_pose`. The open tiles are moved by the
        correction (blended by the distance travelled since the previous anchor) and committed. Returns the tiles committed."""
        self.anchors += 1
        tiles, self.open = self.open, []
        d0 = self._anchor_dist if self._anchor_dist is not None else float(dist)
        self._anchor_dist = float(dist)
        if not tiles or self._last_world is None:
            return 0
        t_last = _compose(self._last_world, _inv(self._last_odo_add))
        t_new = _compose(tuple(world_pose), _inv(tuple(odo_pose)))
        corr = _compose(t_new, _inv(t_last))
        p_pre = _compose(t_last, tuple(odo_pose))
        jump = math.hypot(world_pose[0] - p_pre[0], world_pose[1] - p_pre[1])
        if jump > float(self.c["anchor_max_jump_m"]):                          # the old position was nonsense: do not carry that data into the map
            self.dropped_tiles += len(tiles)
            self._log(f"3D map: pose jumped {jump:.2f} m at a fix, {len(tiles)} open tile(s) dropped", "WARN")
            self._bump()
            return 0
        span = float(dist) - d0
        k_sig = float(self.c["blend_sigma_k"])
        still = jump < 1e-4 and abs(corr[2]) < 1e-5
        for tl in tiles:
            w = 1.0 if span < 0.05 else min(1.0, max(0.0, (tl.dsum / max(tl.n, 1) - d0) / span))     # no travel since the last anchor: all of it
            self._commit_tile(tl, w, k_sig * w * jump, None if still else (p_pre, world_pose, corr[2]), pos_std)
        return len(tiles)

    def _commit_tile(self, tl, w, extra_sigma, move=None, pos_std=None):
        keys, cnt = tl.arrays()
        if not len(keys):
            return
        sigma = max(float(tl.sigma if pos_std is None else pos_std), 0.02) + float(extra_sigma)
        if move is not None and w > 0.0:
            p_pre, p_post, dyaw = move
            ix, iy, iz = unpack(keys)
            x, y = (ix + 0.5) * self.res - p_pre[0], (iy + 0.5) * self.res - p_pre[1]
            th = w * dyaw
            c, s = math.cos(th), math.sin(th)
            nx = p_pre[0] + w * (p_post[0] - p_pre[0]) + c * x - s * y
            ny = p_pre[1] + w * (p_post[1] - p_pre[1]) + s * x + c * y
            nk = pack(np.floor(nx / self.res), np.floor(ny / self.res), iz)
            order = np.argsort(nk)
            nk, cnt = nk[order], cnt[order]
            keep = np.concatenate([[True], nk[1:] != nk[:-1]])
            # voxels that fall into the same new cell: frames add up
            grp = np.cumsum(keep) - 1
            cnt = np.bincount(grp, weights=cnt).astype(np.int64)
            keys = nk[keep]
        self.S = self._merge(self.S, keys, cnt, sigma, True)
        self._prune()
        self._bump()

    def restart(self, commit):
        """The position is lost or the rover was carried: commit (or drop) the open tiles, keep the store."""
        tiles, self.open = self.open, []
        if commit:
            for tl in tiles:
                self._commit_tile(tl, 0.0, 0.0)
        elif tiles:
            self.dropped_tiles += len(tiles)
            self._bump()
        self._anchor_dist = None
        self._last_world = self._last_odo_add = self._last_odo = None

    def clear(self):
        """The operator only (arena reset)."""
        with self._wlock:                                # a write in progress finishes first, so it cannot bring the old map back
            self.S, self.gl, self.open = _empty(), {}, []
            self.from_file = 0
            self._anchor_dist = None
            self._last_world = self._last_odo_add = None
            self.demoted = False
            self._first_saved = False
            self._saved_rev = -1
            self._bump()

    # ------------------------------------------------------------------ merge into the store
    def _merge(self, S, keys, cnt, sigma, replace):
        session, wall = self.session, self.clock()
        order = np.argsort(keys)
        keys, cnt = np.asarray(keys, np.int64)[order], np.asarray(cnt, np.int64)[order]
        S = {k: v.copy() for k, v in S.items()}
        nS = len(S["keys"])
        if nS:
            pos = np.minimum(np.searchsorted(S["keys"], keys), nS - 1)
            hit = S["keys"][pos] == keys
            i = pos[hit]
            S["n"][i] = np.minimum(65535, S["n"][i].astype(np.int64) + cnt[hit]).astype(np.uint16)
            fresh = S["last"][i] != session
            S["sess"][i] = np.minimum(65535, S["sess"][i].astype(np.int64) + fresh).astype(np.uint16)
            S["last"][i], S["wall"][i], S["miss"][i] = session, wall, 0
            S["sigma"][i] = np.minimum(S["sigma"][i], sigma)
            nk, nc = keys[~hit], cnt[~hit]
        else:
            nk, nc = keys, cnt
        if replace and len(nk) and nS:
            kill = self._replaced(S, nk, sigma)
            if kill.any():
                S = {k: v[~kill] for k, v in S.items()}
        new = dict(keys=nk, n=np.minimum(nc, 65535).astype("u2"), sess=np.ones(len(nk), "u2"), last=np.full(len(nk), session, "u4"),
                   wall=np.full(len(nk), wall, "f8"), sigma=np.full(len(nk), sigma, "f4"), miss=np.zeros(len(nk), "u1"))
        out = {k: np.concatenate([S[k], new[k]]) for k, _ in FIELDS}
        o = np.argsort(out["keys"], kind="stable")
        return {k: v[o] for k, v in out.items()}

    def _replaced(self, S, nk, sigma):
        """Old voxels (earlier sessions) that a new, unmatched voxel is close to: the same thing seen again, a little elsewhere."""
        kill = np.zeros(len(S["keys"]), bool)
        old = np.flatnonzero(S["last"] < self.session)
        if not len(old):
            return kill
        nix, niy, _ = unpack(nk)
        nc = np.unique(column(nix, niy))
        cx, cy = (nc >> 21) - _B, (nc & _MASK) - _B
        nx, ny = (cx + 0.5) * self.res, (cy + 0.5) * self.res
        ix, iy, _ = unpack(S["keys"][old])
        ox, oy = (ix + 0.5) * self.res, (iy + 0.5) * self.res
        pad = 0.55
        inb = (ox > nx.min() - pad) & (ox < nx.max() + pad) & (oy > ny.min() - pad) & (oy < ny.max() + pad)
        old, ox, oy = old[inb], ox[inb], oy[inb]
        if not len(old):
            return kill
        mind = np.full(len(old), np.inf)
        step = max(1, 4_000_000 // max(len(nx), 1))
        for a in range(0, len(old), step):
            d = np.hypot(ox[a:a + step, None] - nx[None, :], oy[a:a + step, None] - ny[None, :])
            mind[a:a + step] = d.min(axis=1)
        r = np.clip(2.0 * np.maximum(S["sigma"][old].astype(np.float64), sigma), 0.15, 0.5)
        kill[old[mind <= r]] = True
        return kill

    # ------------------------------------------------------------------ use
    def voxel_centres(self):
        """(N, 3) centres of the stored voxels and the open tiles (viewers)."""
        k = self.S["keys"]
        ok, _, _ = self._open_voxels()
        if len(ok):
            k = np.concatenate([k, ok])
        if not len(k):
            return np.zeros((0, 3))
        ix, iy, iz = unpack(k)
        return (np.stack([ix, iy, iz], 1) + 0.5) * self.res

    def cost_layer(self, grid, now_wall=None):
        """float32 (ny, nx), 0..1 per grid cell: the confidence of what is remembered there, widened by the position sigma (at most 0.5 m)."""
        now = self.clock() if now_wall is None else now_wall
        S = self.S
        cf_all = self._conf(S, now)
        ok = cf_all >= float(self.c["min_conf"])
        k, cf, sg = S["keys"][ok], cf_all[ok], S["sigma"][ok].astype(np.float64)
        ok_k, ok_n, ok_s = self._open_voxels()
        if len(ok_k):
            k = np.concatenate([k, ok_k])
            cf = np.concatenate([cf, np.minimum(1.0, ok_n / max(1.0, float(self.c["confirm_frames"])))])
            sg = np.concatenate([sg, ok_s.astype(np.float64)])
        layer = np.zeros((grid.ny, grid.nx), np.float32)
        if not len(k):
            return layer
        ix, iy, _ = unpack(k)
        gx = np.floor(((ix + 0.5) * self.res - grid.ox) / grid.res).astype(np.int64)
        gy = np.floor(((iy + 0.5) * self.res - grid.oy) / grid.res).astype(np.int64)
        ins = (gx >= 0) & (gx < grid.nx) & (gy >= 0) & (gy < grid.ny)
        if not ins.any():
            return layer
        np.maximum.at(layer, (gy[ins], gx[ins]), cf[ins].astype(np.float32))
        rad = float(np.clip(np.median(sg[ins]), 0.0, 0.5))
        cells = int(math.ceil(rad / grid.res))
        if cells > 0:
            import cv2
            layer = cv2.dilate(layer, cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (2 * cells + 1, 2 * cells + 1)))
        return layer

    def _robot_frame(self, wx, wy, pose):
        dx, dy = wx - pose[0], wy - pose[1]
        c, s = math.cos(pose[2]), math.sin(pose[2])
        return np.stack([c * dx + s * dy, -s * dx + c * dy], 1)

    def _columns(self, k, pose, cap):
        ix, iy, _ = unpack(k)
        col, first = np.unique(column(ix, iy), return_index=True)
        ix, iy = ix[first], iy[first]
        if len(ix) > cap:
            sel = np.linspace(0, len(ix) - 1, cap).astype(np.int64)
            ix, iy = ix[sel], iy[sel]
        return self._robot_frame((ix + 0.5) * self.res, (iy + 0.5) * self.res, pose)

    def slow_points(self, pose, now_wall=None):
        """(N,2) robot frame: remembered voxels of EARLIER runs (not seen again in this one) within safety.slow_radius_m."""
        R = float(self.c["safety"]["slow_radius_m"])
        idx = self._near(pose[0], pose[1], R)
        if not len(idx):
            return np.zeros((0, 2))
        S = self.S
        old = S["last"][idx] < self.session
        if not old.any():
            return np.zeros((0, 2))
        idx = idx[old]
        cf = self._conf({k: v[idx] for k, v in S.items()}, self.clock() if now_wall is None else now_wall)
        idx = idx[cf >= float(self.c["min_conf"])]
        return self._columns(S["keys"][idx], pose, 400) if len(idx) else np.zeros((0, 2))

    def stop_points(self, pose, odo_pose=None):
        """(N,2) robot frame: voxels seen in THIS run (confirmed) within safety.stop_radius_m. Empty unless safety.stop, and after challenge()
        demoted them. (The open tiles are held in the arena frame, so odo_pose is not needed; it stays in the signature of the plan.)"""
        sc = self.c["safety"]
        if self.demoted or not sc.get("stop", False):
            return np.zeros((0, 2))
        R = float(sc["stop_radius_m"])
        conf_n = int(self.c["confirm_frames"])
        ks = []
        idx = self._near(pose[0], pose[1], R)
        if len(idx):
            S = self.S
            m = (S["last"][idx] == self.session) & (S["n"][idx] >= conf_n)
            ks.append(S["keys"][idx[m]])
        ok, on, _ = self._open_voxels()
        if len(ok):
            ks.append(ok[on >= conf_n])
        k = np.concatenate(ks) if ks else np.zeros(0, np.int64)
        if not len(k):
            return np.zeros((0, 2))
        ix, iy, _ = unpack(k)
        p = self._robot_frame((ix + 0.5) * self.res, (iy + 0.5) * self.res, pose)
        p = p[np.hypot(p[:, 0], p[:, 1]) <= R]
        return self._columns(k, pose, 400) if len(p) else np.zeros((0, 2))

    def challenge(self, t, info):
        """info = safety.info. When only this map holds the rover for challenge_s, its stop points become soft for the rest of the run."""
        if self.demoted:
            return
        if info.get("blocked") and info.get("source") == "map3d":
            if self._block_t is None:
                self._block_t = t
            elif t - self._block_t >= float(self.c["safety"]["challenge_s"]):
                self.demoted = True
                self._log("3D map: remembered voxels alone held the rover; they only slow it for the rest of this run", "WARN")
        else:
            self._block_t = None

    # ------------------------------------------------------------------ status
    def status(self):
        if self._stat_rev != self.rev:
            ok = self._open_voxels()[0]
            self._stat = (int((self.S["last"] == self.session).sum()) + len(ok), len(ok))
            self._stat_rev = self.rev
        return dict(enabled=True, voxels=int(len(self.S["keys"]) + self._stat[1]), stored=int(len(self.S["keys"])), from_file=int(self.from_file),
                    this_run=int(self._stat[0]), session=int(self.session), open_tiles=len(self.open), dropped=int(self.dropped),
                    dropped_tiles=int(self.dropped_tiles), anchors=int(self.anchors), ground_cells=len(self.gl), ms=round(self.add_ms, 2),
                    saved_age_s=None if self._saved_wall is None else round(max(0.0, self.clock() - self._saved_wall), 1),
                    demoted=bool(self.demoted), error=self.last_error, rev=int(self.rev))

    # ------------------------------------------------------------------ file
    @staticmethod
    def _sig_json(sig):
        return json.loads(json.dumps(sig, sort_keys=True))

    def _sig_ok(self, a, b):
        a, b = self._sig_json(a), self._sig_json(b)
        if a.get("arena") != b.get("arena"):
            return False
        ta, tb = a.get("tags") or {}, b.get("tags") or {}
        if set(ta) != set(tb):
            return False
        tol = float(self.c["sig_tag_tol_m"])
        return all(math.hypot(ta[i][0] - tb[i][0], ta[i][1] - tb[i][1]) <= tol for i in ta)

    def load(self, path, sig):
        """Read the saved map. True when it was loaded. Never raises; a bad file (corrupt, truncated, another version, another arena) is ignored."""
        try:
            with self._wlock:                            # a write of the same file in progress finishes first
                res, why = self._read(path, sig)
                self._bak_ok = why != "corrupt"           # never copy a broken file over a good previous copy (also when that copy was loaded instead)
                if res is None and why == "corrupt":
                    prev = self.prev_path(path)
                    if os.path.exists(prev):
                        res, why2 = self._read(prev, sig)
                        if res is not None:
                            self._log("3D map: the saved file was unreadable, the previous session's copy is used", "WARN")
                if res is None:
                    if why not in ("missing", ""):
                        self._log(f"3D map file ignored: {why}", "WARN")
                    return False
                S, gl, session = res
                self.S, self.gl, self.session = S, gl, session + 1
                self.open = []
                self.from_file = len(S["keys"])
                self._prune()
                self._saved_rev = -1
                self._bump()
                self._log(f"3D map loaded: {len(self.S['keys'])} voxels from {self.from_file} saved (session {self.session})", "INFO")
                return True
        except Exception as e:                           # noqa: BLE001
            self.S, self.gl = _empty(), {}
            self._log(f"3D map file ignored ({e!r})", "WARN")
            return False

    @staticmethod
    def prev_path(path):
        root, ext = os.path.splitext(path)
        return root + ".prev" + ext

    def _read(self, path, sig):
        if not os.path.exists(path):
            return None, "missing"
        try:
            with np.load(path, allow_pickle=False) as z:
                if int(z["version"]) != VERSION:
                    return None, f"version {int(z['version'])} (this code reads {VERSION})"
                if abs(float(z["res"]) - self.res) > 1e-9:
                    return None, "another voxel size"
                if not self._sig_ok(json.loads(str(z["sig"])), sig):
                    return None, "another arena (size, flips or tag positions changed)"
                S = {k: np.asarray(z[k]).astype(np.dtype(t)) for k, t in FIELDS if k != "miss"}
                session = int(z["session"])
                gk, gz, gn = np.asarray(z["gkeys"], np.int64), np.asarray(z["gz"], np.float64), np.asarray(z["gn"], np.int64)
        except Exception as e:                           # noqa: BLE001 (BadZipFile, EOFError, KeyError, ValueError ...)
            return None, "corrupt"
        n = len(S["keys"])
        if any(len(v) != n for v in S.values()) or len(gk) != len(gz) or len(gk) != len(gn) or session < 0:
            return None, "corrupt"
        if not (np.isfinite(S["wall"]).all() and np.isfinite(S["sigma"]).all() and np.isfinite(gz).all()):
            return None, "corrupt"
        S["miss"] = np.zeros(n, np.uint8)
        o = np.argsort(S["keys"], kind="stable")
        S = {k: v[o] for k, v in S.items()}
        if n and (np.diff(S["keys"]) == 0).any():
            return None, "corrupt"
        gl = {int(k): [float(z_), int(n_)] for k, z_, n_ in zip(gk, gz, gn)}
        return (S, gl, session), ""

    def save(self, path, sig, wait=False):
        """Write the map on a thread (wait=True: here, before returning: shutdown / rebuild). Only the references are taken in the caller: the
        store arrays are never changed in place (except `miss`, which is not saved). Never raises. Returns whether a write was started."""
        try:
            nothing = not len(self.S["keys"]) and not any(t.cnt for t in self.open)
            if nothing and not os.path.exists(path):
                return False
            if self.rev == self._saved_rev and self._first_saved:
                return False
            if not wait and self._wthread is not None and self._wthread.is_alive():
                return False                               # the last write is still running: the next autosave takes it
            snap = dict(S=dict(self.S), tiles=[(t.arrays(), t.sigma) for t in self.open if t.cnt], gl=dict(self.gl), rev=self.rev,
                        session=self.session)
            self._saved_rev, self._first_saved = snap["rev"], True
            if wait:
                self._write(path, sig, snap)
            else:
                self._wthread = threading.Thread(target=self._write, args=(path, sig, snap), daemon=True, name="map3d-save")
                self._wthread.start()
            return True
        except Exception as e:                             # noqa: BLE001
            self.last_error = repr(e)
            self._log(f"3D map save failed: {e!r}", "WARN")
            return False

    def _write(self, path, sig, snap):
        tmp = path + ".tmp"
        try:
            with self._wlock:
                S = snap["S"]
                for (k, n), sg in snap["tiles"]:
                    S = self._merge(S, k, n, max(sg, 0.02), False)
                gk = np.fromiter(snap["gl"].keys(), np.int64, len(snap["gl"]))
                gv = np.array(list(snap["gl"].values()), np.float64).reshape(-1, 2)
                os.makedirs(os.path.dirname(path) or ".", exist_ok=True)
                with open(tmp, "wb") as f:
                    np.savez_compressed(f, version=np.int64(VERSION), res=np.float64(self.res), session=np.int64(snap["session"]),
                                        sig=np.array(json.dumps(sig, sort_keys=True)), keys=S["keys"], n=S["n"], sess=S["sess"], last=S["last"],
                                        wall=S["wall"], sigma=S["sigma"], gkeys=gk, gz=gv[:, 0], gn=gv[:, 1].astype(np.int64))
                if not self._backed_up and self._bak_ok and os.path.exists(path):
                    prev = self.prev_path(path)
                    shutil.copy2(path, prev + ".tmp")        # one previous copy: the file as the last session left it
                    os.replace(prev + ".tmp", prev)
                self._backed_up = True
                os.replace(tmp, path)
                self._saved_wall = self.clock()
                self.last_error = ""
        except Exception as e:                             # noqa: BLE001
            self.last_error = repr(e)
            self._saved_rev = -1
            self._log(f"3D map save failed: {e!r}", "WARN")
            try:
                os.remove(tmp)
            except OSError:
                pass

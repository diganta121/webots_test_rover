"""Nav2 says "collision ahead" and nothing else. This names the layer and the cell: the footprint is moved along the arc being driven, as Nav2's Regulated Pure Pursuit
does, over what each layer of the local costmap was given. For the log only, nothing here moves or stops the rover. Pure numpy, no ROS."""
import math

import numpy as np

RING_M = 6.0            # farther than obstacle_max_range (5 m: never marked), the rays towards it clear up to raytrace_max_range (config/nav2_explorer.yaml)


def clearing_ring(n=720, z=0.2):
    """(n, 3) points far away in every direction. Nav2's ObstacleLayer clears only along rays to points it is given: a hazard that is gone stayed lethal for ever
    (measured with nav2_costmap_2d, 2026-12-26). 0.5 deg apart: 2.5 cm at the corner of the 4 m window."""
    a = np.arange(n) * 2.0 * math.pi / n
    return np.column_stack([RING_M * np.cos(a), RING_M * np.sin(a), np.full(n, z)]).astype(np.float32)


def outline(hl, hw, step=0.025):
    u, v = np.arange(-hl, hl + 1e-6, step), np.arange(-hw, hw + 1e-6, step)
    return np.vstack([np.column_stack([u, np.full(len(u), s * hw)]) for s in (1, -1)] + [np.column_stack([np.full(len(v), s * hl), v]) for s in (1, -1)])


def first_hits(layers, v, w, hl, hw, horizon_s=1.0, res=0.05, dt=0.05):
    """layers: {name: (n, 2) lethal points, robot frame}. -> [(seconds ahead, name, x, y)], the first cell each layer has on the outline, nearest first."""
    box, out = outline(hl, hw), []
    for name, p in layers.items():
        p = np.asarray(p, float).reshape(-1, 2)
        p = p[np.hypot(p[:, 0], p[:, 1]) < hypot_reach(v, hl, hw, horizon_s, res)]
        if not len(p):
            continue
        x = y = a = 0.0
        for k in range(int(round(horizon_s / dt)) + 1):
            c, s = math.cos(a), math.sin(a)
            q = np.column_stack([x + c * box[:, 0] - s * box[:, 1], y + s * box[:, 0] + c * box[:, 1]])
            d = np.abs(p[:, None] - q[None]).max(axis=2).min(axis=1)              # half a cell in x and y
            i = int(np.argmin(d))
            if d[i] <= 0.5 * res + 1e-9:
                out.append((k * dt, name, float(p[i, 0]), float(p[i, 1])))
                break
            x, y, a = x + v * dt * c, y + v * dt * s, a + w * dt
    return sorted(out)


def hypot_reach(v, hl, hw, horizon_s, res):
    return math.hypot(hl, hw) + abs(v) * horizon_s + 2.0 * res


def text(hits, v, w):
    """One line for the log."""
    how = f"v {v:.2f} w {w:+.2f}"
    if not hits:
        return f"no layer of ours on the arc ({how})"
    return "; ".join(f"{n} at ({x:+.2f}, {y:+.2f}) in {t:.2f} s" for t, n, x, y in hits) + f" ({how})"

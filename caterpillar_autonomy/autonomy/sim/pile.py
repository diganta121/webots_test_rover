"""The sand a dump leaves behind, SIMULATORS ONLY (config sim.pile, off by default): a cone where the bucket really opened (true pose + arm.dump.x_m / y_m).

Without it dumps 2 and 3 are too easy: on the rover the depth camera sees the pile of the dump before. Dumps that overlap become one higher and wider cone
of the same shape (the volumes add up). The size of one bucket is a GUESS until a real dump was measured. The rover is never told anything about it.
Kinematic simulator: the cones are part of the ground (autonomy/sim/terrain.py: Terrain.piles). Webots: a cone placed by the supervisor (adapters/webots_io.py),
seen by the cameras, without a collision body: sand does not stop a wheel; tools/berm_score.py says how near the rover came (pile_clear_m).
"""
import math

DEFAULTS = dict(enabled=False, h_m=0.15, r_m=0.30)


def pile_cfg(cfg):
    return {**DEFAULTS, **((cfg.get("sim") or {}).get("pile") or {})}


def add(piles, x, y, h, r):
    """One more bucket at (x, y): a new list of cones [dict(x, y, r, h)]. It joins every pile it overlaps: same slope, volumes added, centre weighted by volume."""
    new, rest = dict(x=float(x), y=float(y), r=float(r), h=float(h)), []
    for p in piles:
        if math.hypot(p["x"] - new["x"], p["y"] - new["y"]) >= max(p["r"], new["r"]):
            rest.append(p)
            continue
        a, b = p["r"] ** 2 * p["h"], new["r"] ** 2 * new["h"]
        k = ((a + b) / b) ** (1.0 / 3.0)
        new = dict(x=(a * p["x"] + b * new["x"]) / (a + b), y=(a * p["y"] + b * new["y"]) / (a + b), r=new["r"] * k, h=new["h"] * k)
    return rest + [new]


class DumpWatch:
    """Call after every simulator step: adds a pile when the simulated mechanism has finished a DUMP. `piles` = the cones so far."""

    def __init__(self, cfg):
        self.cfg, self.piles, self._seen = cfg, [], None

    def update(self, mech, pose):
        """mech: SimMechanism (seq, action, result); pose: the TRUE (x, y, yaw). True when a pile was added."""
        c = pile_cfg(self.cfg)
        if not c["enabled"] or mech is None or pose is None or mech.action != "DUMP" or mech.result != "DONE" or mech.seq == self._seen:
            return False
        self._seen = mech.seq
        from ..zone_run import bucket_xy
        d = self.cfg["arm"]["dump"]
        x, y = bucket_xy(pose, float(d["x_m"]), float(d["y_m"]))
        self.piles = add(self.piles, x, y, float(c["h_m"]), float(c["r_m"]))
        return True


def cone_node(i, p, sunk=0.1):
    """Webots text of pile i. The cone reaches `sunk` m below the floor (same slope), so it has no gap where the ground is uneven."""
    H = p["h"] + sunk
    return (f'DEF SAND_PILE_{i} Solid {{ translation {p["x"]:.4f} {p["y"]:.4f} {p["h"] - H / 2:.4f} name "sand_pile_{i}" children [ Shape {{ appearance PBRAppearance {{ '
            f'baseColor 0.55 0.47 0.36 roughness 1 metalness 0 }} geometry Cone {{ bottomRadius {p["r"] * H / p["h"]:.4f} height {H:.4f} subdivision 48 }} }} ] }}')

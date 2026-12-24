"""Drift self-tuning of the pose filter: PROPOSES ekf.q_ds_rel, ekf.q_th_rel, ekf.noise_scale.<kind> and odometry.drift_rel.<source>.

Idea. Between two tag fixes the rover drives on odometry only. Each source's own dead-reckoning track (core.tracks / core.track_dist) is
compared with what the two tag fixes say the rover moved (the fixes are the reference, their noise is subtracted): that gives the drift per
metre of every source (-> odometry.drift_rel). The filter's own position just BEFORE each fix is compared with the fix: the mean of
error^2 / claimed variance (a normalised innovation squared, NIS) is 1 when pos_std tells the truth; above nis_high the filter is too
confident (noise values are proposed UP), below nis_low too cautious (DOWN). Nothing is applied: `Report.proposals` is {config path: value}
in the same shape as AutoTuner.pending; the operator applies it (dashboard / user_overrides) on purpose. Everything is in the `ekf_tune:`
block of config/robot.yaml.

Limits (UNVERIFIED on the rover): a tag fix is itself noisy (its sigma is subtracted, not removed); the heading evidence is the size of the
filter's heading correction at a fix, which is a LOWER bound of its heading error; drift_rel is the honest-noise input of the filter, so
after applying it the q_* proposals must be re-measured (run again).

Pure analysis (`analyse`) works on plain dicts so it is testable without a core; `DriftCollector` fills them from a running core.
"""
import math

import numpy as np

from .mathutil import wrap

SIGMA_FLOOR = 1e-4                                  # numerical guard only (m)


class DriftCollector:
    """Watches a core from outside (no change to the core): records one entry per accepted tag fix. Call `observe(core)` after every core.step."""

    def __init__(self, min_interval_m, run=0):
        self.run = run
        self.min_interval_m = float(min_interval_m)
        self.fixes = []
        self._pe = None                              # the pose_error object that is wrapped
        self._pending = []
        self._pre = None                             # (x, y, yaw, P) of the filter at the end of the previous observe = before any fix of this step
        self._ref = {}                               # per-source distance at the last accepted fix

    def _wrap(self, core):
        pe = core.pose_error
        if pe is self._pe:
            return
        self._pe, orig = pe, pe.tag_fix                # the core replaces pose_error on a reset: wrap the new one

        def spy(x, y, sigma, rng=0.0, pose=None):
            self._pending.append((float(x), float(y), float(sigma), float(rng)))
            return orig(x, y, sigma, rng, pose)
        pe.tag_fix = spy

    @staticmethod
    def _dist(core):
        return {k: float(v) for k, v in core.track_dist.items() if core.track_seen.get(k)}

    def observe(self, core, t=0.0):
        self._wrap(core)
        e = core.ekf
        if self._pending and self._pre is not None and e.initialised:
            fx, fy, sigma, rng = self._pending[0]
            dist = self._dist(core)
            moved = max([dist[k] - self._ref.get(k, 0.0) for k in dist] or [0.0])
            if not self.fixes or moved >= self.min_interval_m:
                self.fixes.append(dict(
                    t=float(t), run=self.run, fx=fx, fy=fy, sigma=sigma, rng=rng,
                    tracks={k: tuple(float(c) for c in core.tracks[k][:3]) for k in dist}, dist=dist,
                    pre=self._pre[:3], pre_var=self._pre[3], post_yaw=float(e.x[2]),
                    truth=tuple(float(c) for c in core.tracks["truth"][:2]) if core.track_seen.get("truth") else None))
                self._ref = dist
        self._pending = []
        if e.initialised:
            self._pre = (float(e.x[0]), float(e.x[1]), float(e.x[2]), (float(e.P[0, 0]), float(e.P[1, 1]), float(e.P[2, 2])))


# ---------------------------------------------------------------------------------------------------------------- analysis
def _pairs(fixes):
    """Consecutive fixes of ONE run (entries carry `run`; several simulated seeds are analysed together but never paired across runs)."""
    return [(a, b) for a, b in zip(fixes, fixes[1:]) if a.get("run", 0) == b.get("run", 0)]


def _rot(dx, dy, a):
    c, s = math.cos(a), math.sin(a)
    return c * dx - s * dy, s * dx + c * dy


def source_drift(fixes, src, tune):
    """Intervals between consecutive accepted fixes for one source: n, distance, rms error, drift per metre (measured), evidence rows."""
    rows = []
    for a, b in _pairs(fixes):
        if src not in a["tracks"] or src not in b["tracks"]:
            continue
        d = b["dist"][src] - a["dist"][src]
        if d < float(tune["min_interval_m"]):
            continue
        ta, tb = a["tracks"][src], b["tracks"][src]
        dx, dy = _rot(tb[0] - ta[0], tb[1] - ta[1], wrap(a["post_yaw"] - ta[2]))   # the track's heading error up to the last fix is not drift of THIS leg
        err = math.hypot(dx - (b["fx"] - a["fx"]), dy - (b["fy"] - a["fy"]))
        noise2 = 2.0 * (a["sigma"] ** 2 + b["sigma"] ** 2)                            # fix noise on both axes of both fixes
        rows.append((d, err, max(err * err - noise2, 0.0)))
    n = len(rows)
    dist = sum(r[0] for r in rows)
    out = dict(n=n, distance_m=round(dist, 2), rms_err_m=round(math.sqrt(sum(r[1] ** 2 for r in rows) / n), 3) if n else None, rel=None)
    if n and dist > 0:
        out["rel"] = math.sqrt(sum(r[2] for r in rows) / sum(r[0] ** 2 for r in rows))   # error ~ rel * distance of each interval
    return out


def filter_consistency(fixes):
    """Filter position / heading before each fix against the fix: mean NIS (1.0 = honest), n, the distance driven over the intervals."""
    pos_err2, pos_var, yaw_err2, yaw_var, n = 0.0, 0.0, 0.0, 0.0, 0
    for a, b in _pairs(fixes):
        err2 = (b["pre"][0] - b["fx"]) ** 2 + (b["pre"][1] - b["fy"]) ** 2
        var = b["pre_var"][0] + b["pre_var"][1] + 2.0 * b["sigma"] ** 2
        pos_err2 += max(err2, 0.0)
        pos_var += max(var, SIGMA_FLOOR ** 2)
        yaw_err2 += wrap(b["post_yaw"] - b["pre"][2]) ** 2                              # how far the fix had to pull the heading
        yaw_var += max(b["pre_var"][2], SIGMA_FLOOR ** 2)
        n += 1
    dist = 0.0
    for a, b in _pairs(fixes):
        k = max(set(a["dist"]) & set(b["dist"]), key=lambda s: b["dist"][s] - a["dist"][s], default=None)
        dist += (b["dist"][k] - a["dist"][k]) if k else 0.0
    return dict(n=n, distance_m=round(dist, 2), nis_pos=pos_err2 / pos_var if n and pos_var > 0 else None,
                nis_yaw=yaw_err2 / yaw_var if n and yaw_var > 0 else None)


def _clamp(v, lo_hi):
    return min(max(v, lo_hi[0]), lo_hi[1])


def _noise_factor(nis, tune):
    """Variance factor to apply for a measured NIS; 1.0 inside the dead band. A noise STD scales with sqrt of it."""
    if nis is None or tune["nis_low"] <= nis <= tune["nis_high"]:
        return 1.0
    return _clamp(nis, (1.0 / tune["max_step"], tune["max_step"]))


class Report:
    def __init__(self):
        self.enough = False
        self.messages = []          # why "not enough data" / why nothing is proposed
        self.filter = {}
        self.sources = {}
        self.rows = []              # (path, current, proposed, evidence text)
        self.proposals = {}         # path -> value, like AutoTuner.pending

    def text(self):
        out = ["# EKF / UKF drift self-tuning (PROPOSALS only, nothing applied; UNVERIFIED on the rover)", ""]
        f = self.filter
        out.append(f"Filter: {f.get('n', 0)} fix intervals, {f.get('distance_m', 0)} m driven; NIS position "
                   f"{_fmt(f.get('nis_pos'))}, heading {_fmt(f.get('nis_yaw'))} (1.0 = pos_std tells the truth, above = too confident).")
        for k, s in self.sources.items():
            out.append(f"Source {k}: {s['n']} intervals, {s['distance_m']} m, rms error {_fmt(s['rms_err_m'])} m, measured drift {_fmt(s['rel'], 3)} m per m.")
        out.append("")
        if not self.enough:
            out.append("NOT ENOUGH DATA: " + "; ".join(self.messages or ["no tag fixes recorded"]) + ". No values proposed.")
        for m in (self.messages if self.enough else []):
            out.append("Note: " + m)
        if self.rows:
            out += ["", "| setting | current | proposed | evidence |", "|---|---|---|---|"]
            out += [f"| `{p}` | {c} | {n} | {e} |" for p, c, n, e in self.rows]
            out += ["", "Apply the odometry.drift_rel rows first, run again, then judge the q_* rows (drift_rel changes the claimed pos_std).",
                    "ekf.noise_scale.<kind> scales the same process noise as q_ds_rel / q_th_rel: take ONE of the two, not both."]
        elif self.enough:
            out.append("Nothing to change: the filter claims what it really gets (inside the dead band).")
        return "\n".join(out) + "\n"


def _fmt(v, nd=2):
    return "n/a" if v is None else f"{v:.{nd}f}"


def analyse(fixes, cfg):
    """fixes: DriftCollector.fixes (or the same dicts built by hand). cfg: the whole config (needs ekf, odometry, ekf_tune)."""
    tune, ekf, odo = cfg["ekf_tune"], cfg["ekf"], cfg["odometry"]
    rep = Report()
    rep.filter = filter_consistency(fixes)
    min_n, min_d = int(tune["min_fixes"]), float(tune["min_distance_m"])
    from .ukf import filter_kind
    kind = filter_kind(cfg)

    # --- drift per source (-> odometry.drift_rel.<src>)
    cur_rel = odo.get("drift_rel", {}) or {}
    for src in tune["sources"]:
        s = source_drift(fixes, src, tune)
        if s["n"] == 0:
            continue
        rep.sources[src] = s
        if s["n"] < min_n or s["distance_m"] < min_d:
            rep.messages.append(f"source {src}: {s['n']} intervals / {s['distance_m']} m (need {min_n} / {min_d:g} m)")
            continue
        rep.enough = True
        cur, meas = float(cur_rel.get(src, 0.0)), round(s["rel"], 3)
        if abs(meas - cur) > float(tune["rel_tol"]) * max(cur, float(tune["drift_floor"])):
            rep.proposals[f"odometry.drift_rel.{src}"] = meas
            rep.rows.append((f"odometry.drift_rel.{src}", cur, meas, f"{s['n']} intervals, {s['distance_m']} m, rms error {s['rms_err_m']} m"))

    # --- the filter's claimed error against the fixes (-> ekf.q_ds_rel, ekf.q_th_rel, ekf.noise_scale.<kind>)
    f = rep.filter
    if f["n"] < min_n or f["distance_m"] < min_d:
        rep.messages.append(f"filter: {f['n']} intervals / {f['distance_m']} m (need {min_n} / {min_d:g} m)")
    else:
        rep.enough = True
        ev = f"{f['n']} fixes, {f['distance_m']} m"
        fp = _noise_factor(f["nis_pos"], tune)
        if fp != 1.0:
            cur = float(ekf["q_ds_rel"])
            new = round(_clamp(cur * math.sqrt(fp), tune["q_bounds"]), 4)
            rep.proposals["ekf.q_ds_rel"] = new
            rep.rows.append(("ekf.q_ds_rel", cur, new, f"{ev}, NIS position {f['nis_pos']:.2f}"))
            cs = float((ekf.get("noise_scale") or {}).get(kind, 1.0))
            ns = round(_clamp(cs * fp, tune["scale_bounds"]), 3)
            rep.proposals[f"ekf.noise_scale.{kind}"] = ns
            rep.rows.append((f"ekf.noise_scale.{kind}", cs, ns, f"alternative to the q_* rows; NIS position {f['nis_pos']:.2f}"))
        fy = _noise_factor(f["nis_yaw"], tune)
        if fy != 1.0:
            cur = float(ekf["q_th_rel"])
            new = round(_clamp(cur * math.sqrt(fy), tune["q_bounds"]), 4)
            rep.proposals["ekf.q_th_rel"] = new
            rep.rows.append(("ekf.q_th_rel", cur, new, f"{ev}, NIS heading {f['nis_yaw']:.2f} (a lower bound: only the correction the fix made)"))
    return rep

"""The judge of the automatic check (autocheck.py) on what was already driven: a run log (logs/*.jsonl) or a recording (recordings/<name>/).
Read only. The rover did not make the check's own moves there, so pieces of the run are used where it was told ONLY to turn or ONLY to drive forward
and the same tag was in view all the time. What a log does not hold (raw encoder counts, IMU samples) is said, not guessed."""
import json
import math
import os

import numpy as np

from . import autocheck as ac
from .config import load_config

MAX_GAP_S = 0.7
LAG_S = 0.35                                                            # a command counts after this time (ramps, motors, picture delay)


def _rows(path):
    """-> (world dict, [row]); row = dict(t, v, w, tags {id: (range, bearing deg)}, imu, fit, vo, pic)."""
    world, rows = {}, []
    with open(path, encoding="utf-8") as f:
        for ln in f:
            try:
                d = json.loads(ln)
            except ValueError:
                continue
            if "world" in d:
                world = d["world"]
            s = d.get("sample")
            if not s:
                continue
            i = s.get("imu") or {}
            rows.append(dict(t=float(s["t"]), v=float(s["cmd"]["v"]), w=float(s["cmd"]["w"]), imu=bool(i.get("valid")),
                             tags={g["id"]: (float(g["range"]), float(g["bearing"]), g.get("t_img")) for g in s.get("tags") or []},
                             fit=(s.get("depth") or {}).get("fit"), manual=bool(s.get("manual")), cfg=None, pic=None))
    return world, rows


def _rec_rows(path):
    """The same rows from a recording: tags are detected again and the picture motion is measured. -> (world, rows, cfg)."""
    from .depth import DepthProcessor
    from .recorder import RecordingReader
    from .vision import CameraModel, TagDetector
    rd = RecordingReader(path)
    cfg = load_config(profile="hardware")
    for sec in ("camera", "depth", "vision", "hardware", "encoders"):
        cfg[sec].update({k: v for k, v in (rd.meta["cfg"].get(sec) or {}).items() if not isinstance(v, dict)})
    cam = det = pic = None
    dp, rows, n_depth, fit, imu, enc = DepthProcessor(cfg), [], 0, None, False, None
    for fr, rec in rd:
        imu = imu or fr.imu is not None or bool(fr.imu_batch)
        enc = (fr.aux.get("enc") or {}).get("raw", enc)
        if fr.depth is not None and fr.depth_new:
            n_depth += 1
            fit = dp.fit_floor(fr.depth) if n_depth % 10 == 1 else None
        if fr.image is None or not fr.image_new:
            continue
        if cam is None:
            k = fr.aux.get("cam_intr")
            cam = CameraModel.from_config(cfg)
            if k:
                cam = CameraModel.from_fov(int(k[0]), int(k[1]), 2.0 * math.atan(0.5 * k[0] / k[2]))
                cam.cx, cam.cy, cam.rev = float(k[4]), float(k[5]), cam.rev + 1
            det, pic = TagDetector(cfg, cam), ac.PictureMotion(cam.hfov)
        pic.add(fr.image)
        obs = det.observe(fr.image, fr.t)
        rows.append(dict(t=float(fr.t), v=float(rec["cmd"]["v"]), w=float(rec["cmd"]["w"]), imu=imu, manual=fr.manual, fit=fit, cfg=cfg,
                         tags={o.id: (o.range_m, math.degrees(o.bearing), fr.t) for o in obs}, pic=(pic.deg, pic.zoom, pic.pairs)))
        fit = None
    return {}, rows, cfg, enc


def _kind(rows, i):
    """'left' | 'right' | 'forward' when the command was only that for LAG_S before row i, else None."""
    def one(r):
        if r["manual"]:
            return None
        if abs(r["v"]) < 0.02 and abs(r["w"]) > 0.08:
            return "left" if r["w"] > 0 else "right"
        return "forward" if r["v"] > 0.05 and abs(r["w"]) < 0.06 else None
    k, j = one(rows[i]), i
    while k and j > 0 and rows[i]["t"] - rows[j]["t"] < LAG_S:
        j -= 1
        if one(rows[j]) != k:
            return None
    return k


def collect(rows, min_pairs=3):
    """The pieces with one clear command -> {'left' | 'right' | 'forward': move as judge() wants it}."""
    acc = {}
    for i in range(1, len(rows)):
        a, b = rows[i - 1], rows[i]
        k = _kind(rows, i)
        same = [t for t in a["tags"] if t in b["tags"] and a["tags"][t][2] != b["tags"][t][2]]
        if not k or b["t"] - a["t"] > MAX_GAP_S or not same:
            continue
        t = min(same, key=lambda q: a["tags"][q][0])
        (ra, ba, _), (rb, bb, _) = a["tags"][t], b["tags"][t]
        if abs(ba - bb) > 40.0 * (b["t"] - a["t"]) + 5.0 or abs(ra - rb) > 1.0 * (b["t"] - a["t"]) + 0.3:
            continue                                                    # a jump no rover can make: a bad detection
        pa, pb = ((r * math.cos(math.radians(x)), r * math.sin(math.radians(x))) for r, x in ((ra, ba), (rb, bb)))
        turn, move = _motion(pa, pb, k == "forward")
        m = acc.setdefault(k, dict(turn=0.0, move=0.0, n=0, secs=0.0, cmd_m=0.0, pic_deg=0.0, pic_zoom=0.0, pic_pairs=0, enc=None))
        m["turn"] += turn
        m["move"] += move
        m["n"] += 1
        m["secs"] += b["t"] - a["t"]
        m["cmd_m"] += b["v"] * (b["t"] - a["t"])
        if a["pic"] and b["pic"]:
            m["pic_deg"] += b["pic"][0] - a["pic"][0]
            m["pic_zoom"] += b["pic"][1] - a["pic"][1]
            m["pic_pairs"] += b["pic"][2] - a["pic"][2]
    return {k: m for k, m in acc.items() if m["n"] >= min_pairs}


def picture_only(rows):
    """Turn of the whole picture while it was told only to turn: {'left' | 'right': dict(deg, secs)}. Recordings only (a log has no pictures)."""
    acc = {}
    for i in range(1, len(rows)):
        a, b, k = rows[i - 1], rows[i], _kind(rows, i)
        if k in ("left", "right") and a["pic"] and b["pic"] and b["pic"][2] > a["pic"][2] and b["t"] - a["t"] <= MAX_GAP_S:
            x = acc.setdefault(k, dict(deg=0.0, secs=0.0))
            x["deg"] += b["pic"][0] - a["pic"][0]
            x["secs"] += b["t"] - a["t"]
    return acc


def _motion(pa, pb, driving):
    from .autocheck_run import tag_motion
    return tag_motion(pa, pb, driving)


def report(path):
    """-> lines of text for one log or recording."""
    enc, cfg = None, None
    if os.path.isdir(path):
        world, rows, cfg, enc = _rec_rows(path)
    else:
        world, rows = _rows(path)
    if not rows:
        return ["nothing recorded"]
    out, lim = [], ac.DEFAULTS
    seen = sum(bool(r["tags"]) for r in rows)
    mv = collect(rows)
    out.append(f"{len(rows)} rows, {rows[-1]['t'] - rows[0]['t']:.0f} s, a tag in view in {seen}")
    for k, m in mv.items():
        out.append(f"told {k}: {m['n']} pieces, {m['secs']:.1f} s: turned {m['turn']:+.0f} deg, moved {100 * m['move']:+.0f} cm"
                   + (f"; whole picture {m['pic_deg']:+.0f} deg, zoom {m['pic_zoom']:+.2f}" if m["pic_pairs"] else ""))
    for k, x in picture_only(rows).items():
        out.append(f"told {k}, by the picture alone (with or without a tag): {x['secs']:.1f} s, turned {x['deg']:+.0f} deg")
    L, R, F = (ac.response(mv.get(k), lim) if mv.get(k) else "" for k in ("left", "right", "forward"))
    turned = L if L in ("L", "R") else {"L": "R", "R": "L"}.get(R, "")
    if L in ("L", "R") and R in ("L", "R") and L == R:
        out.append("not measured: Motor directions: left and right gave the same turn")
    elif turned and F in ("F", "B"):
        fx, txt = ac.solve_wiring(turned, F, dict((cfg or {}).get("hardware") or {}))
        out.append(f"{'WRONG' if fx else 'right'}: Motor directions: {txt or 'as commanded'}"
                   + ("" if not fx else f" -> {', '.join(f'{k} = {v}' for k, v in fx.items())}" if cfg else f" -> flip {', '.join(fx)} (the settings of that day are not in the log)")
                   + ("" if L and R else " (only one turn direction was seen)"))
    else:
        out.append("not measured: Motor directions: needs a tag in view while it was told only to turn, and while it was told only to drive forward")
    imu_on = (world.get("features") or {}).get("imu", True)
    ok = sum(r["imu"] for r in rows)
    out.append("off: IMU" if not imu_on else f"{'right' if ok > 0.5 * len(rows) else 'WRONG'}: IMU: data in {ok} of {len(rows)} rows")
    f = [r["fit"] for r in rows if r["fit"]]
    good = [x for x in f if x.get("rms", 0.0) <= lim["floor_rms_m"]]
    if len(good) < 5:
        out.append("not measured: Camera angle: no floor fits")
    else:
        p, z = np.array([x["pitch_deg"] for x in good]), np.array([x["z_m"] for x in good])
        was_p = cfg["depth"]["pitch_deg"] if cfg else float(np.median([x["pitch_deg"] - x["dpitch_deg"] for x in good]))
        was_z = cfg["depth"]["z_m"] if cfg else float(np.median([x["z_m"] - x["dz_m"] for x in good]))
        mp, mz = float(np.median(p)), float(np.median(z))
        mad = float(np.median(np.abs(p - mp)))
        bad = abs(mp - was_p) > lim["pitch_tol_deg"]
        out.append(f"{'WRONG' if bad and mad < 1.5 else 'not measured' if mad >= 1.5 else 'right'}: Camera angle: floor {mz:.2f} m, {mp:+.1f} deg (+-{mad:.1f}, {len(good)} fits); set {was_z:.2f} m, {was_p:+.1f} deg"
                   + (f" -> depth.pitch_deg = {mp:.1f}, camera.pitch_deg = {mp:.1f}" if bad and mad < 1.5 else ""))
    m = mv.get("forward")
    if m and m["cmd_m"] > 0.3 and m["move"] > 0:
        out.append(f"Speed: {m['move'] / m['cmd_m']:.1f} x as commanded ({m['move']:.2f} m for {m['cmd_m']:.2f} m)")
    out.append("not in the file: raw encoder counts" if enc is None else f"last raw encoder counts: {enc}")
    return out

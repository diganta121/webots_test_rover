"""Prompts and robust parsing of the answers. The horizontal position is asked as a PERCENT of the image width (0 = left
edge, 100 = right edge): every model family understands it, unlike box coordinates (Qwen2.5-VL answers in pixels of the
image it saw, Qwen3-VL in 0..1000, others in 0..1). Bearing from the position goes through the pinhole model
(`bearing_from_xfrac`), + = left, like the rest of the stack."""
import math
import re

MARKER_PROMPT = (
    "You are the camera of a small rover in an indoor test arena. Somewhere there may be a MARKER: a square black-and-white "
    "AprilTag board (looks like a large QR code, black squares on white) on a post. Rocks are grey cylinders, the floor is "
    "tiled, the walls are grey. Look at this image carefully.\n"
    "Answer ONLY with JSON: {\"marker\": true or false, \"x_percent\": horizontal position of the marker's centre in percent "
    "of the image width (0 = left edge, 100 = right edge, null if no marker), \"confidence\": 0.0 to 1.0}."
)

# Grounding form: Qwen-VL models are trained to answer "bbox_2d" boxes (Qwen2.5-VL in pixels of the image it got, Qwen3-VL in 0..1000).
# The asked-for percent position (MARKER_PROMPT) came back as 50 for almost every frame in the probe; boxes locate far better.
MARKER_BOX_PROMPT = (
    "Locate the AprilTag marker in this image: a square black-and-white board with a QR-code-like pattern, on a post. It may be small "
    "or far away. Grey cylinders are rocks, not markers. If there is a marker, answer ONLY with JSON {\"marker\": true, \"bbox_2d\": "
    "[x1, y1, x2, y2], \"confidence\": 0.0 to 1.0}. If there is none, answer ONLY {\"marker\": false}."
)

# Hybrid: the detection wording of MARKER_PROMPT (high recall) + a grounding box for the position. "Locate ..." (MARKER_BOX_PROMPT)
# made qwen2.5vl say "none" for 60 % of the visible tags; the percent position was mostly a flat 50.
MARKER_HYBRID_PROMPT = (
    "You are the camera of a small rover in an indoor test arena. Somewhere there may be a MARKER: a square black-and-white "
    "AprilTag board (looks like a large QR code, black squares on white) on a post. It may be small or far away. Rocks are grey "
    "cylinders, the floor is tiled, the walls are grey. Look at this image carefully.\n"
    "Answer ONLY with JSON: {\"marker\": true or false, \"bbox_2d\": [x1, y1, x2, y2] of the marker or null, \"confidence\": 0.0 to 1.0}."
)

HAZARD_PROMPT = (
    "You are the camera of a small rover. Is the way straight ahead (the lower middle of the image, the next 2 metres) free to "
    "drive? Obstacles are rocks, walls, holes / craters, people, boxes. Answer ONLY with JSON: {\"free\": true or false, "
    "\"obstacle\": short name or null, \"x_percent\": where it is (0 = left, 100 = right) or null, \"near\": true if it is "
    "closer than about 1 metre}."
)

NARRATE_PROMPT = "Describe in one short sentence what this rover camera sees (objects, obstacles, markers, walls)."

DRIVE_PROMPT = (
    "You drive a small rover using ONLY this camera image. Goal: {goal}. Your last actions: {history}.\n"
    "Choose ONE action: \"left\" (turn left 30 degrees), \"right\" (turn right 30 degrees), \"forward\" (drive 0.5 m), "
    "\"forward_far\" (drive 1.5 m, only if the way is clearly free), \"done\" (the goal is reached: the marker fills about a "
    "third of the image width, straight ahead).\n"
    "Answer ONLY with JSON: {{\"see_marker\": true or false, \"x_percent\": marker position 0-100 or null, \"action\": one of the "
    "actions, \"why\": a few words}}."
)

ACTIONS = ("left", "right", "forward", "forward_far", "done")


def bearing_from_xfrac(xf, hfov_rad):
    """xf 0..1 from the left edge -> bearing (rad, + = left) through the pinhole model."""
    return math.atan((0.5 - xf) * 2.0 * math.tan(hfov_rad / 2.0))


def _num(v):
    if v is None or isinstance(v, bool):
        return None
    try:
        return float(v)
    except (TypeError, ValueError):
        m = re.search(r"-?\d+(\.\d+)?", str(v))
        return float(m.group()) if m else None


def _truthy(v):
    if isinstance(v, bool):
        return v
    if isinstance(v, (int, float)):
        return v > 0
    return str(v).strip().lower() in ("true", "yes", "y", "1", "visible", "present")


def xfrac_from(d, w=None, coords="auto"):
    """Horizontal centre (0..1) from a box [x1,y1,x2,y2] (coords: 'pixels' of width w, 'norm1000', or 'auto' = guess), else x_percent."""
    for k in ("bbox_2d", "box", "bbox"):
        b = d.get(k)
        if isinstance(b, list) and len(b) == 1 and isinstance(b[0], list):
            b = b[0]
        if isinstance(b, (list, tuple)) and len(b) == 4 and all(_num(v) is not None for v in b):
            cx = (float(b[0]) + float(b[2])) / 2.0
            mx = max(float(b[0]), float(b[2]))
            if coords == "pixels" and w:
                scale = float(w)
            elif coords == "norm1000":
                scale = 1000.0
            else:
                scale = 1.0 if mx <= 1.0 else (1000.0 if (w is None or mx > w) else float(w))
            return min(max(cx / scale, 0.0), 1.0)
    x = _num(d.get("x_percent", d.get("x")))
    if x is not None:
        return min(max(x / 100.0 if x > 1.0 else x, 0.0), 1.0)
    pos = str(d.get("position", d.get("where", ""))).lower()
    return {"left": 0.2, "center": 0.5, "centre": 0.5, "middle": 0.5, "right": 0.8}.get(pos)


def parse_marker(ans, w, h, hfov_deg, coords="auto"):
    """Answer -> dict(seen, xfrac, bearing_deg, box, conf). Unparseable text: a 'yes' near 'marker' counts as seen without a bearing."""
    out = dict(seen=False, xfrac=None, bearing_deg=None, box=None, conf=0.0)
    d = ans.data if isinstance(ans.data, dict) else None
    if d is None and ans.text:
        t = ans.text.lower()
        out["seen"] = bool(re.search(r"\b(yes|true)\b", t)) and "marker" in t and "no marker" not in t
        return out
    if d is None:
        return out
    if "boxes" in d:                                                         # Florence-2 grounding
        bs = d.get("boxes") or []
        if bs:
            b = max(bs, key=lambda b: (b[2] - b[0]) * (b[3] - b[1]))
            out.update(seen=True, box=b, xfrac=(b[0] + b[2]) / 2.0 / w, conf=0.5)
    else:
        out["seen"] = _truthy(d.get("marker", d.get("marker_visible", d.get("see_marker", False))))
        c = _num(d.get("confidence"))
        out["conf"] = min(max(c if c is not None else (0.6 if out["seen"] else 0.0), 0.0), 1.0)
        if out["seen"]:
            out["xfrac"] = xfrac_from(d, w, coords)
            for k in ("bbox_2d", "box"):
                if isinstance(d.get(k), list):
                    out["box"] = d[k]
    if out["xfrac"] is not None:
        out["bearing_deg"] = round(math.degrees(bearing_from_xfrac(out["xfrac"], math.radians(hfov_deg))), 1)
    return out


def parse_hazard(ans):
    d = ans.data if isinstance(ans.data, dict) else {}
    free = d.get("free")
    return dict(free=None if free is None else _truthy(free), obstacle=d.get("obstacle"), xfrac=xfrac_from(d) if d else None,
                near=_truthy(d.get("near", False)))


def parse_drive(ans):
    d = ans.data if isinstance(ans.data, dict) else {}
    a = str(d.get("action", "")).strip().lower().replace(" ", "_")
    if a not in ACTIONS:
        a = next((x for x in ACTIONS if x in (ans.text or "").lower()), "left")       # unparseable: keep looking around
    return dict(action=a, see=_truthy(d.get("see_marker", False)), xfrac=xfrac_from(d) if d else None, why=str(d.get("why", ""))[:80])

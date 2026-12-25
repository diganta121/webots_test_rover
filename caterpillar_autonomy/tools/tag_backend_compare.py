"""pupil_apriltags vs OpenCV ArUco (AprilTag 36h11) on synthetic tags: detection rate and range error vs distance, angle, blur, noise.

    python tools/tag_backend_compare.py [--out docs/TAG_BACKEND_COMPARE.md]

Synthetic images (a rendered tag warped by the camera model): NOT real sand, glare or lenses. UNVERIFIED on the rover; use `tools/vision_accuracy.py`
on real photos for the decision. Settings come from config/robot.yaml (vision.*); only `vision.backend` is switched.
"""
import argparse
import math
import os
import sys

import numpy as np

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), ".."))
import tests  # noqa: F401,E402
from autonomy.config import load_config  # noqa: E402
import cv2  # noqa: E402
from autonomy.vision import CameraModel, TagDetector  # noqa: E402


def render(cam, size_m, dist_m, yaw_deg, blur, noise, rng, px):
    """Tag of side size_m, centred, dist_m ahead, turned yaw_deg about its vertical axis, on a grey background."""
    tag = cv2.aruco.generateImageMarker(cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_APRILTAG_36h11), 0, px)
    tag = cv2.copyMakeBorder(tag, px // 8, px // 8, px // 8, px // 8, cv2.BORDER_CONSTANT, value=255)     # quiet zone
    h = size_m / 2.0 * (tag.shape[0] / px)
    th = math.radians(yaw_deg)
    pts = []
    for sx, sy in ((-1, 1), (1, 1), (1, -1), (-1, -1)):
        x, y = sx * h * math.cos(th), sy * h
        z = dist_m + sx * h * math.sin(th)
        pts.append((cam.cx + cam.fx * x / z, cam.cy + cam.fy * (-y) / z))
    src = np.float32([[0, 0], [tag.shape[1], 0], [tag.shape[1], tag.shape[0]], [0, tag.shape[0]]])
    M = cv2.getPerspectiveTransform(src, np.float32(pts))
    img = np.full((cam.height, cam.width), 128, np.uint8)
    img = cv2.warpPerspective(tag, M, (cam.width, cam.height), dst=img, borderMode=cv2.BORDER_TRANSPARENT)
    if blur > 0:
        img = cv2.GaussianBlur(img, (0, 0), blur)
    if noise > 0:
        img = np.clip(img.astype(np.float32) + rng.normal(0, noise, img.shape), 0, 255).astype(np.uint8)
    return cv2.cvtColor(img, cv2.COLOR_GRAY2BGR)


def run(backend, cases, n, size_m):
    ov = {"vision": {"backend": backend, "fallback_passes": [], "tag_size_m": size_m}}
    cfg = load_config(profile="webots", stage=1, overrides=ov)
    TC = cfg["tag_compare"]
    cam = CameraModel(TC["width"], TC["height"], TC["focal_px"], TC["focal_px"], TC["width"] // 2, TC["height"] // 2)
    det = TagDetector(cfg, cam)
    out = {}
    for (d, yaw, blur, noise) in cases:
        rng = np.random.default_rng(TC["noise_seed"])
        hit, err = 0, []
        for _ in range(n):
            obs = det.observe(render(cam, size_m, d, yaw, blur, noise, rng, TC["render_px"]), 0.0, want_id=0, allow_fallback=False)
            o = next((x for x in obs if x.id == 0), None)
            if o is not None:
                hit += 1
                err.append(abs(o.range_m - d))
        out[(d, yaw, blur, noise)] = (hit / n, float(np.mean(err)) if err else float("nan"), det.backend)
    return out


def main():
    TC = load_config(profile="webots")["tag_compare"]
    ap = argparse.ArgumentParser()
    ap.add_argument("--n", type=int, default=TC["images_per_row"])
    ap.add_argument("--size", type=float, default=TC["size_m"])
    ap.add_argument("--out", default=None)
    a = ap.parse_args()
    cases = [(d, y, b, nz) for d in TC["distances_m"] for (y, b, nz) in TC["variants"]]
    res = {b: run(b, cases, a.n, a.size) for b in ("pupil_apriltags", "aruco")}
    lines = [f"# pupil_apriltags vs OpenCV ArUco on synthetic tags ({a.size} m tag, 1280x720, {a.n} images per row; UNVERIFIED on real images)", "",
             "| distance m | tag turned deg | blur px | noise | pupil: found / range err m | aruco: found / range err m |", "|---|---|---|---|---|---|"]
    for c in cases:
        p, r = res["pupil_apriltags"][c], res["aruco"][c]
        lines.append(f"| {c[0]:g} | {c[1]} | {c[2]:g} | {c[3]} | {p[0] * 100:.0f} % / {p[1]:.3f} | {r[0] * 100:.0f} % / {r[1]:.3f} |")
    lines += ["", f"backends actually used: {sorted({v[2] for v in res['pupil_apriltags'].values()})} and {sorted({v[2] for v in res['aruco'].values()})}"]
    text = "\n".join(lines) + "\n"
    print(text)
    if a.out:
        open(a.out, "w", encoding="utf-8").write(text)


if __name__ == "__main__":
    main()

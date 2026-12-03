"""Camera check overlay (dashboard 'check overlay'): what the camera MODEL says, drawn on the live image, so a wrong field of view,
pitch or height is visible at once.

  * detected tag outline (the corners the detector found) with its range and bearing as the model computes them
  * a ground grid: lines 0.5 m apart on the floor in front of the rover (forward lines labelled every metre, sideways lines +-0.5 / 1.0 m),
    projected with THE camera model and the mount (camera.hfov_rad / calibration, x_m, y_m, z_m, pitch_deg, yaw_deg).
    Put tape marks on the floor at known distances: when the grid lines do not sit on the tape, the model is wrong (a grid that is too
    close to the horizon = camera.pitch_deg, lines too spread / compressed = camera.hfov_rad or camera.z_m).
"""
import math

import cv2
import numpy as np

from .vision import ground_to_pixel

GRID_FWD = [0.5 * i for i in range(1, 11)]          # 0.5 .. 5 m
GRID_LAT = [-1.5, -1.0, -0.5, 0.0, 0.5, 1.0, 1.5]


def draw_overlay(out, cam, cc, tags, k=1.0, tgt=None):
    """Draw on `out` (BGR, scaled by k from camera pixels). cam = CameraModel, cc = cfg camera dict, tags = status['tags']."""
    h, w = out.shape[:2]

    def pt(f, l):
        p = ground_to_pixel(cam, cc, f, l)
        return None if p is None else (p[0] * k, p[1] * k)

    def line(a, b, col, th=1):
        if a is None or b is None:
            return
        if max(abs(a[0]), abs(a[1]), abs(b[0]), abs(b[1])) > 4000:
            return
        cv2.line(out, (int(a[0]), int(a[1])), (int(b[0]), int(b[1])), col, th, cv2.LINE_AA)
    col_f, col_l = (60, 200, 255), (200, 160, 60)
    for f in GRID_FWD:                                                 # lines across the view
        a, b = pt(f, GRID_LAT[0]), pt(f, GRID_LAT[-1])
        major = abs(f - round(f)) < 1e-6
        line(a, b, col_f, 2 if major else 1)
        if major and a is not None and b is not None:
            m = ((a[0] + b[0]) / 2.0, (a[1] + b[1]) / 2.0)
            if 0 <= m[1] < h:
                cv2.putText(out, f"{f:.0f} m", (int(min(max(m[0], 2), w - 40)), int(m[1]) - 3), cv2.FONT_HERSHEY_SIMPLEX, 0.4, col_f, 1, cv2.LINE_AA)
    for l in GRID_LAT:                                                 # lines going away from the rover
        prev = None
        for f in [0.3] + GRID_FWD:
            p = pt(f, l)
            line(prev, p, col_l, 2 if l == 0.0 else 1)
            prev = p
    for t in tags or []:
        cor = t.get("corners") or []
        col = (0, 255, 0) if t["id"] == tgt else (0, 200, 255)
        if len(cor) == 4:
            pts = np.array([[c[0] * k, c[1] * k] for c in cor], np.int32)
            cv2.polylines(out, [pts], True, col, 2, cv2.LINE_AA)
            x, y = int(pts[:, 0].min()), int(max(pts[:, 1].min() - 6, 12))
        else:
            x, y = int(t["px"][0] * k - 30), int(t["px"][1] * k - 20)
        cv2.putText(out, f"ID{t['id']} {t['range']} m {t['bearing']:+.1f} deg" + (f"  {t['size_px']:.0f} px" if t.get("size_px") else ""), (max(x, 2), y),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.5, col, 2, cv2.LINE_AA)
    cv2.putText(out, f"model: hfov {math.degrees(cam.hfov):.1f} deg  z {cc['z_m']:.2f} m  pitch {cc['pitch_deg']:+.1f} deg  ({cam.note[:28]})", (6, h - 8),
                cv2.FONT_HERSHEY_SIMPLEX, 0.42, (255, 255, 255), 1, cv2.LINE_AA)
    return out

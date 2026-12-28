#!/usr/bin/env python3
"""Camera intrinsics from a printed chessboard -> config/camera_calibration.yaml
  python tools/calibrate_camera.py --camera 0 --cols 9 --rows 6 --square-m 0.025
SPACE captures a view when the board is found (15+ varied views), ENTER finishes, ESC aborts.
Then set  camera.calibration_file: config/camera_calibration.yaml  in config/robot.yaml.
`calibrate(images, ...)` can also be used on saved image files.
"""
import argparse
import os
import sys

import cv2
import numpy as np
import yaml


def calibrate(gray_images, cols, rows, square_m):
    objp = np.zeros((cols * rows, 3), np.float32)
    objp[:, :2] = np.mgrid[0:cols, 0:rows].T.reshape(-1, 2) * square_m
    obj, img = [], []
    size = None
    for g in gray_images:
        size = g.shape[::-1]
        ok, c = cv2.findChessboardCorners(g, (cols, rows), None)
        if ok:
            c = cv2.cornerSubPix(g, c, (11, 11), (-1, -1), (cv2.TERM_CRITERIA_EPS + cv2.TERM_CRITERIA_MAX_ITER, 30, 0.001))
            obj.append(objp)
            img.append(c)
    if len(obj) < 6:
        raise RuntimeError(f"only {len(obj)} usable views (need 12+ varied ones)")
    rms, K, dist, _, _ = cv2.calibrateCamera(obj, img, size, None, None)
    return dict(width=int(size[0]), height=int(size[1]), fx=float(K[0, 0]), fy=float(K[1, 1]), cx=float(K[0, 2]), cy=float(K[1, 2]),
                dist=[float(x) for x in dist.ravel()[:5]], rms_px=float(rms), views=len(obj), square_m=square_m)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--camera", type=int, default=0)
    ap.add_argument("--cols", type=int, default=9, help="inner corners across")
    ap.add_argument("--rows", type=int, default=6, help="inner corners down")
    ap.add_argument("--square-m", type=float, required=True, help="MEASURE the printed square edge")
    ap.add_argument("--out", default=os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), "config", "camera_calibration.yaml"))
    ap.add_argument("--width", type=int, default=640), ap.add_argument("--height", type=int, default=480)
    a = ap.parse_args()
    # V4L2 + MJPG on Linux: OpenCV's default GStreamer backend failed to start on the USB video grabber
    cap = cv2.VideoCapture(a.camera, cv2.CAP_V4L2 if sys.platform.startswith("linux") else cv2.CAP_ANY)
    cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*"MJPG"))
    cap.set(cv2.CAP_PROP_FRAME_WIDTH, a.width), cap.set(cv2.CAP_PROP_FRAME_HEIGHT, a.height)
    shots = []
    while True:
        ok, f = cap.read()
        if not ok:
            sys.exit(f"no picture from camera {a.camera} ({len(shots)} views captured): wrong --camera number, or another program holds it")
        g = cv2.cvtColor(f, cv2.COLOR_BGR2GRAY)
        found, c = cv2.findChessboardCorners(g, (a.cols, a.rows), None)
        vis = f.copy()
        if found:
            cv2.drawChessboardCorners(vis, (a.cols, a.rows), c, found)
        cv2.putText(vis, f"views {len(shots)}  SPACE=capture ENTER=done ESC=abort", (8, 22), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 255, 0) if found else (0, 0, 255), 2)
        cv2.imshow("calibrate", vis)
        k = cv2.waitKey(30) & 0xFF
        if k == 27:
            return
        if k == 32 and found:
            shots.append(g)
        if k == 13 and len(shots) >= 12:
            break
    # keep the views: a high rms can then be examined (blurred views, lens model) without capturing again
    views = os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), "recordings", os.path.splitext(os.path.basename(a.out))[0])
    os.makedirs(views, exist_ok=True)
    for i, g in enumerate(shots):
        cv2.imwrite(os.path.join(views, f"{i:03d}.png"), g)
    print(f"views saved in {views}")
    res = calibrate(shots, a.cols, a.rows, a.square_m)
    with open(a.out, "w") as fh:
        yaml.safe_dump(res, fh)
    print(f"saved {a.out}: rms {res['rms_px']:.2f} px over {res['views']} views (good is < 0.6)")


if __name__ == "__main__":
    main()

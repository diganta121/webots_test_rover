#!/usr/bin/env python3
"""Calibration LAB in headless Webots: a chessboard set and a tag PATTERN at known positions, the robot teleported to known poses,
the raw camera frames + the true pose captured, then every camera calibration is compared with the TRUTH of the world.

    python tools/calib_lab.py --case clean                  # the world's camera as it is (truth: profiles.webots.camera of config/robot.yaml, as in the world)
    python tools/calib_lab.py --case lens_tilt              # + radial lens distortion, camera pitched 6 deg further down and yawed 3 deg
    python tools/calib_lab.py --case all --out calib_lab_out

What it measures (CALIB_LAB.md has the reasoning and the numbers):
  A  chessboard intrinsics, offline (cv2.calibrateCamera on the captured views)  vs the true fx / cx / cy of the Webots camera
  B  the SELF-TEST step cam_intrinsics run through the dashboard API while the robot is teleported in front of the boards
     (the code path the rover uses; never run in a simulator before: CLAUDE.md "cam_intrinsics was not verified")
  C  the camera MOUNT (x, y, z, pitch, yaw, roll) from the tag pattern (autonomy/extrinsics.py) with the uncalibrated (hfov) model
     and with the chessboard model                                                 vs the mount written into the world
  D  tag position accuracy of the REAL TagDetector over the image (centre vs edge), uncalibrated vs calibrated
The world file is never edited (temp copy, tools/webots_calib_check.Webots); config/ and data/ are not touched (temp dirs).
"""
import argparse
import json
import math
import os
import sys
import tempfile
import threading
import time
import urllib.request

os.environ.setdefault("CATERPILLAR_CONFIG_DIR", tempfile.mkdtemp(prefix="lab_cfg_"))
os.environ.setdefault("CATERPILLAR_DATA_DIR", tempfile.mkdtemp(prefix="lab_data_"))
ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, ROOT)
sys.path.insert(0, os.path.join(ROOT, "tools"))

import cv2  # noqa: E402
import numpy as np  # noqa: E402

from autonomy.config import load_config  # noqa: E402
from autonomy.extrinsics import solve_mount, to_robot_frame  # noqa: E402

CHESS = dict(cols=9, rows=6, square_m=0.03)                  # inner corners 9 x 6 = 10 x 7 squares, 0.30 x 0.21 m
CAM = load_config(profile="webots")["camera"]                # tools/cad_rover.py writes these numbers into the worlds (CAMERA_SLOT), so they are the truth
TRUE_MOUNT = {k: float(CAM[k]) for k in ("x_m", "y_m", "z_m")}
# the board and tag heights below were chosen for a level camera 0.199 m up; LIFT puts them at the same place in the picture of today's camera, 0.9 m ahead
LIFT = TRUE_MOUNT["z_m"] - 0.199 - 0.9 * math.tan(math.radians(CAM["pitch_deg"]))
CASES = {
    "clean": dict(fov=CAM["hfov_rad"], lens=None, pitch_deg=CAM["pitch_deg"], yaw_deg=0.0),
    "lens_tilt": dict(fov=CAM["hfov_rad"], lens=(-0.22, 0.06), pitch_deg=CAM["pitch_deg"] + 6.0, yaw_deg=3.0),
}
# the lab: west of x = 4.6 the floor is cleared of rocks / craters; boards and tags face WEST (normal_yaw = pi)
WALL_X = 4.6
BOARDS = [dict(name="chessA", y=0.8, z=0.20, tilt=0.0, roll=0.0), dict(name="chessB", y=1.9, z=0.30, tilt=28.0, roll=0.0),
          dict(name="chessC", y=3.0, z=0.12, tilt=-22.0, roll=12.0)]
# second wall at x = 1.0 facing EAST (robot looks west): a HIGH and a LOW board, so the views also cover the top and the bottom of the
# image (first run: without them cy came out 16 px off with a distorted lens -> pitch 1.2 deg off)
WEST_X = 1.0
BOARDS_W = [dict(name="chessHigh", y=1.2, z=0.42, tilt=-18.0, roll=-10.0), dict(name="chessLow", y=2.6, z=0.06, tilt=40.0, roll=8.0)]
# (first version: at 0.45-0.8 m these were outside the +-23 deg vertical view and gave no views at all)


def robot_at(x, y, yaw):
    """Robot pose that puts the camera LENS at (x, y): the lens is not at the robot's centre."""
    c, s = math.cos(yaw), math.sin(yaw)
    return x - c * TRUE_MOUNT["x_m"] + s * TRUE_MOUNT["y_m"], y - s * TRUE_MOUNT["x_m"] - c * TRUE_MOUNT["y_m"], yaw


MOUNT_POSE = robot_at(WALL_X - 1.7, 3.9, 0.0)      # where the cam_mount self-test is run (robot facing the tag pattern)
TAG = 0.16
PATTERN = [dict(id=10 + k, x=WALL_X, y=3.9 + dy, z=z + LIFT, normal_yaw=math.pi, tilt_deg=0.0, size_m=TAG)
           for k, (dy, z) in enumerate([(-0.45, 0.14), (0.0, 0.14), (0.45, 0.14), (-0.45, 0.48), (0.0, 0.48), (0.45, 0.48)])]
PATTERN += [dict(id=16 + k, x=WALL_X - 0.55, y=3.9 + dy, z=0.07 + LIFT, normal_yaw=math.pi, tilt_deg=45.0, size_m=TAG)
            for k, dy in enumerate([-0.35, 0.0, 0.35])]


# ------------------------------------------------------------------------------------------------ world
def textures(folder):
    os.makedirs(folder, exist_ok=True)
    sq = 60
    cols, rows = CHESS["cols"] + 1, CHESS["rows"] + 1
    side = (cols + 2) * sq                                    # square texture: the board + a white margin, centred
    img = np.full((side, side), 255, np.uint8)
    y0 = (side - rows * sq) // 2
    for r in range(rows):
        for c in range(cols):
            if (r + c) % 2 == 0:
                img[y0 + r * sq:y0 + (r + 1) * sq, sq + c * sq:sq + (c + 1) * sq] = 0
    cv2.imwrite(os.path.join(folder, "chess.png"), img)
    d = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_APRILTAG_36h11)
    for t in PATTERN:
        m = cv2.aruco.generateImageMarker(d, t["id"], 400)       # 8 cells incl. the black border = size_m
        cell = 400 // 8
        cv2.imwrite(os.path.join(folder, f"tag{t['id']}.png"), cv2.copyMakeBorder(m, cell, cell, cell, cell, cv2.BORDER_CONSTANT, value=255))
    return (cols + 2) * CHESS["square_m"]                       # plane side of the board texture (metres)


def panel(name, url, x, y, z, normal_yaw, tilt_deg, side, roll_deg=0.0):
    """A textured square plane facing normal_yaw (tilted back by tilt_deg, rotated in its plane by roll_deg), like make_world.flat_node."""
    return f'''Solid {{
  translation {x:.4f} {y:.4f} {z:.4f}
  rotation 0 0 1 {normal_yaw:.6f}
  children [ Pose {{ rotation 0 1 0 {-math.radians(tilt_deg):.6f} children [ Pose {{ rotation 1 0 0 {math.radians(roll_deg):.6f} children [
    Pose {{ rotation 0.577351 0.577351 0.577349 2.0944 children [ Shape {{ appearance PBRAppearance {{ baseColor 1 1 1 roughness 0.7 metalness 0
      baseColorMap ImageTexture {{ url [ "../lab/{url}" ] }} }} geometry Plane {{ size {side:.4f} {side:.4f} }} }} ] }} ] }} ] }}
  ]
  name "{name}"
}}
'''


def lab_world(text, case):
    from make_world import match_brace
    import re
    for m in list(re.finditer(r"(DEF marker_\d+ (AdvertisingBoard|Solid)|Solid) \{", text))[::-1]:
        end = match_brace(text, m.start())
        body = text[m.start():end]
        if m.group(0).startswith("DEF marker_") or re.search(r'name "(rock_|crater_)', body):
            text = text[:m.start()] + text[end:].lstrip("\n")
    side = (CHESS["cols"] + 3) * CHESS["square_m"]
    for b in BOARDS:
        text += panel(b["name"], "chess.png", WALL_X, b["y"], b["z"] + LIFT, math.pi, b["tilt"], side, b["roll"])
    for b in BOARDS_W:
        text += panel(b["name"], "chess.png", WEST_X, b["y"], b["z"] + LIFT, 0.0, b["tilt"], side, b["roll"])
    for t in PATTERN:
        text += panel(f"tag{t['id']}", f"tag{t['id']}.png", t["x"], t["y"], t["z"], t["normal_yaw"], t["tilt_deg"], TAG * 10 / 8)
    i = text.index('name "camera rgb"')
    j = text.index("}", i)
    block = text[i - 120:j]
    block = re.sub(r"fieldOfView [0-9.]+", f"fieldOfView {case['fov']}", block, count=1)
    from autonomy.extrinsics import R_from_ypr, R0
    slot = R_from_ypr(0.0, math.radians(CAM["pitch_deg"])) @ R0.T                              # the world's CAMERA_SLOT is already pitched
    R = slot.T @ R_from_ypr(math.radians(case["yaw_deg"]), math.radians(case["pitch_deg"])) @ R0.T     # Webots camera: x forward (FLU), like the robot
    rv, _ = cv2.Rodrigues(R)
    ang = float(np.linalg.norm(rv))
    ax = (rv.ravel() / ang) if ang > 1e-9 else np.array([0, 0, 1.0])
    extra = f"\n              rotation {ax[0]:.6f} {ax[1]:.6f} {ax[2]:.6f} {ang:.6f}"
    if case["lens"]:
        extra += f"\n              lens Lens {{ radialCoefficients {case['lens'][0]} {case['lens'][1]} }}"
    block = block.replace('name "camera rgb"', 'name "camera rgb"' + extra, 1)
    return text[:i - 120] + block + text[j:]


# ------------------------------------------------------------------------------------------------ capture
def board_poses():
    out = []
    for b in BOARDS:
        for d in (0.55, 0.75, 0.95):
            for dyaw in (-17.0, 0.0, 17.0):
                for lat in ((-0.12, 0.12) if d < 0.9 else (0.0,)):
                    yaw = math.pi + math.pi + math.radians(dyaw)          # facing EAST (the boards face west) + a yaw offset
                    out.append((b["name"], *robot_at(WALL_X - d, b["y"] + lat, math.atan2(math.sin(yaw), math.cos(yaw)))))
    for b in BOARDS_W:
        for d in (0.8, 0.95, 1.1):
            for dyaw in (-18.0, 0.0, 18.0):
                out.append((b["name"], *robot_at(WEST_X + d, b["y"], math.atan2(math.sin(math.pi + math.radians(dyaw)), math.cos(math.pi + math.radians(dyaw))))))
    return out


def pattern_poses():
    return [("pattern", *robot_at(WALL_X - d, 3.9 + lat, math.radians(dy))) for d in (1.3, 1.7, 2.2) for lat, dy in ((0.0, 0.0), (0.3, -8.0), (-0.3, 8.0))]


def grab(wb):
    raw = urllib.request.urlopen(f"http://127.0.0.1:{wb.port}/frame_raw.png", timeout=20).read()
    return cv2.imdecode(np.frombuffer(raw, np.uint8), cv2.IMREAD_COLOR)


def capture(wb, poses, settle=1.2):
    shots = []
    for name, x, y, yaw in poses:
        wb.cmd("teleport", dict(x=x, y=y, yaw=yaw))
        time.sleep(settle)
        st = wb.state()
        img = grab(wb)
        shots.append(dict(name=name, cmd=(x, y, yaw), truth=tuple(st.get("truth") or (x, y, yaw)), img=img))
    return shots


# ------------------------------------------------------------------------------------------------ analysis
def chess_calib(shots):
    cols, rows, sq = CHESS["cols"], CHESS["rows"], CHESS["square_m"]
    objp = np.zeros((cols * rows, 3), np.float32)
    objp[:, :2] = np.mgrid[0:cols, 0:rows].T.reshape(-1, 2) * sq
    obj, pts, size = [], [], None
    for s in shots:
        g = cv2.cvtColor(s["img"], cv2.COLOR_BGR2GRAY)
        size = g.shape[::-1]
        ok, c = cv2.findChessboardCorners(g, (cols, rows), cv2.CALIB_CB_ADAPTIVE_THRESH + cv2.CALIB_CB_NORMALIZE_IMAGE)
        if ok:
            c = cv2.cornerSubPix(g, c, (7, 7), (-1, -1), (cv2.TERM_CRITERIA_EPS + cv2.TERM_CRITERIA_MAX_ITER, 30, 0.001))
            obj.append(objp)
            pts.append(c)
    if len(obj) < 6:
        return dict(views=len(obj), error="too few chessboard views")
    rms, K, dist, _, _ = cv2.calibrateCamera(obj, pts, size, None, None)
    return dict(views=len(obj), of=len(shots), rms_px=float(rms), fx=float(K[0, 0]), fy=float(K[1, 1]), cx=float(K[0, 2]), cy=float(K[1, 2]),
                dist=[float(x) for x in dist.ravel()[:5]], width=size[0], height=size[1])


def aruco_corners(img):
    d = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_APRILTAG_36h11)
    p = cv2.aruco.DetectorParameters()
    p.cornerRefinementMethod = cv2.aruco.CORNER_REFINE_SUBPIX
    corners, ids, _ = cv2.aruco.ArucoDetector(d, p).detectMarkers(cv2.cvtColor(img, cv2.COLOR_BGR2GRAY))
    return {} if ids is None else {int(i): c.reshape(4, 2) for c, i in zip(corners, ids.ravel())}


def mount_from_pattern(shots, cam):
    sols = []
    for s in shots:
        det = aruco_corners(s["img"])
        pat = to_robot_frame(PATTERN, s["truth"])
        r = solve_mount(det, pat, cam)
        if r:
            sols.append(r)
    if not sols:
        return dict(frames=0)
    med = {k: float(np.median([r[k] for r in sols])) for k in ("x_m", "y_m", "z_m", "pitch_deg", "yaw_deg", "roll_deg", "rms_px")}
    med.update(frames=len(sols), tags_mean=float(np.mean([r["tags"] for r in sols])), pitch_sd=float(np.std([r["pitch_deg"] for r in sols])),
               yaw_sd=float(np.std([r["yaw_deg"] for r in sols])), corner_order=sols[0]["corner_order"])
    return med


def tag_accuracy(shots, cam, case, cam_cfg_over):
    """The REAL TagDetector (pupil_apriltags + the project's pose code) on the pattern frames: tag centre in the robot frame vs truth."""
    from autonomy.vision import TagDetector
    cfg = load_config(profile="webots", stage=1, overrides={"camera": dict(cam_cfg_over), "vision": {"tag_size_m": TAG, "min_decision_margin": 8.0}})
    cam = cam if not cam_cfg_over else cam                  # intrinsics come from `cam`; the mount (pitch / yaw / z / x / y) from cam_cfg_over
    det = TagDetector(cfg, cam)
    rows = []
    for s in shots:
        pat = {t["id"]: t for t in to_robot_frame(PATTERN, s["truth"])}
        obs = det.observe(s["img"], 0.0)
        for o in obs:
            t = pat.get(o.id)
            if t is None or t["tilt_deg"] != 0.0:
                continue
            ex = math.hypot(o.p_robot[0] - t["x"], o.p_robot[1] - t["y"])
            col = abs(o.center_px[0] - cam.width / 2) / (cam.width / 2)
            rows.append((col, ex, o.range_m, math.hypot(t["x"], t["y"])))
    if not rows:
        return dict(n=0)
    a = np.array(rows)
    centre, edge = a[a[:, 0] < 0.4], a[a[:, 0] >= 0.6]
    f = lambda v: round(float(np.median(v)) * 100, 1) if len(v) else None     # noqa: E731
    return dict(n=len(a), err_cm_median=f(a[:, 1]), err_cm_p90=round(float(np.percentile(a[:, 1], 90)) * 100, 1),
                centre_err_cm=f(centre[:, 1]) if len(centre) else None, edge_err_cm=f(edge[:, 1]) if len(edge) else None,
                range_err_pct=round(float(np.median((a[:, 2] - a[:, 3]) / a[:, 3])) * 100, 1))


def run_selftest_intrinsics(wb, poses):
    """B: the real self-test step through the API, with a thread teleporting the robot through the board poses meanwhile."""
    stop = threading.Event()

    def mover():
        k = 0
        while not stop.is_set():
            _, x, y, yaw = poses[k % len(poses)]
            try:
                wb.cmd("teleport", dict(x=x, y=y, yaw=yaw))
            except Exception:
                pass
            k += 1
            stop.wait(1.0)

    def answer(text, options):
        if "ACROSS" in text:
            return CHESS["cols"]
        if "DOWN" in text:
            return CHESS["rows"]
        if "millimetres" in text:
            return CHESS["square_m"] * 1000
        return "Start" if "Start" in options else options[0]
    th = threading.Thread(target=mover, daemon=True)
    th.start()
    try:
        step, fixes = wb.run_step("cam_intrinsics", answer, timeout=400)
    finally:
        stop.set()
    return dict(status=step["status"], msg=step["msg"], data=step.get("data"), fixes=fixes)


def run_selftest_mount(wb):
    """E: the cam_mount self-test step through the API, robot teleported to MOUNT_POSE; calib_pattern was given as an override."""
    wb.cmd("teleport", dict(x=MOUNT_POSE[0], y=MOUNT_POSE[1], yaw=MOUNT_POSE[2]))
    time.sleep(1.5)
    truth = wb.state().get("truth")
    step, fixes = wb.run_step("cam_mount", lambda text, opts: "Start" if "Start" in opts else opts[0], timeout=120)
    return dict(status=step["status"], msg=step["msg"], fixes=fixes, truth_pose=truth)


def lab_pattern_override():
    """calib_pattern (robot frame) for the robot standing at MOUNT_POSE: what a user would measure with a tape."""
    tags = []
    for t in to_robot_frame(PATTERN, MOUNT_POSE):
        tags.append(dict(id=t["id"], x=round(t["x"], 4), y=round(t["y"], 4), z=t["z"], size_m=t["size_m"], tilt_deg=t["tilt_deg"],
                         normal_yaw_deg=math.degrees(t["normal_yaw"])))
    return {"tags": tags, "board": None}


def model_from(res, w, h):
    from autonomy.vision import CameraModel
    return CameraModel(w, h, res["fx"], res["fy"], res["cx"], res["cy"], res["dist"])


def run_case(name, out, port):
    from webots_calib_check import Webots
    from autonomy.vision import CameraModel
    case = CASES[name]
    lab_dir = tempfile.mkdtemp(prefix="lab_tex_")
    textures(lab_dir)
    wb = Webots(f"lab_{name}", edit=lambda t: lab_world(t, case), port=port, stage=1,
                overrides={"memory": {"autosave": False}, "calib_pattern": lab_pattern_override()})
    import shutil
    shutil.copytree(lab_dir, os.path.join(wb.dir, "lab"))
    res = dict(case=name, truth=dict(case, **TRUE_MOUNT))
    W, H = 640, 480
    fx_true = (W / 2) / math.tan(case["fov"] / 2)
    res["truth"].update(fx=round(fx_true, 2), cx=W / 2, cy=H / 2)
    try:
        wb.start()
        time.sleep(3.0)
        bp, pp = board_poses(), pattern_poses()
        t0 = time.time()
        boards = capture(wb, bp)
        pats = capture(wb, pp)
        res["capture_s"] = round(time.time() - t0, 1)
        os.makedirs(out, exist_ok=True)
        for k, s in enumerate(boards[:3] + pats[:2]):
            cv2.imwrite(os.path.join(out, f"{name}_{k}_{s['name']}.png"), s["img"])
        res["A_chess_offline"] = chess_calib(boards)
        hf = CameraModel.from_fov(W, H, CAM["hfov_rad"])               # what the config says (no distortion)
        true_mount = {"pitch_deg": case["pitch_deg"], "yaw_deg": case["yaw_deg"], "z_m": TRUE_MOUNT["z_m"], "y_m": TRUE_MOUNT["y_m"], "x_m": TRUE_MOUNT["x_m"]}
        res["C_mount_uncalibrated"] = cu = mount_from_pattern(pats, hf)
        res["D_tags_config_mount_hfov"] = tag_accuracy(pats, hf, case, {})                # what the rover would do before calibrating
        res["D_tags_true_mount_hfov"] = tag_accuracy(pats, hf, case, true_mount)           # isolates the lens / intrinsics part
        if cu.get("frames"):
            res["D_tags_measured_mount_hfov"] = tag_accuracy(pats, hf, case, {k: cu[k] for k in ("pitch_deg", "yaw_deg", "z_m", "x_m", "y_m")})
        if "fx" in res["A_chess_offline"]:
            cm = model_from(res["A_chess_offline"], W, H)
            res["C_mount_chess_model"] = cc = mount_from_pattern(pats, cm)
            res["D_tags_true_mount_chess"] = tag_accuracy(pats, cm, case, true_mount)
            if cc.get("frames"):
                res["D_tags_measured_mount_chess"] = tag_accuracy(pats, cm, case, {k: cc[k] for k in ("pitch_deg", "yaw_deg", "z_m", "x_m", "y_m")})
        try:
            res["E_selftest_cam_mount"] = run_selftest_mount(wb)
        except Exception as e:
            res["E_selftest_cam_mount"] = dict(error=repr(e))
        try:
            res["B_selftest_cam_intrinsics"] = run_selftest_intrinsics(wb, bp)
        except Exception as e:
            res["B_selftest_cam_intrinsics"] = dict(error=repr(e))
    finally:
        wb.stop()
    return res


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--case", default="all", choices=["all"] + list(CASES))
    ap.add_argument("--out", default="calib_lab_out")
    ap.add_argument("--port", type=int, default=8795)
    a = ap.parse_args()
    allres = []
    for name in (list(CASES) if a.case == "all" else [a.case]):
        r = run_case(name, a.out, a.port)
        allres.append(r)
        print(json.dumps(r, indent=1, default=str), flush=True)
    with open(os.path.join(a.out, "calib_lab.json"), "w") as fh:
        json.dump(allres, fh, indent=1, default=str)


if __name__ == "__main__":
    main()

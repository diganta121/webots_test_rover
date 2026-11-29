#!/usr/bin/env python3
"""Calibration accuracy in the KINEMATIC simulator: a known error is injected (sim.* settings), the self-test step / tuner experiment runs on the
full App, and the recovered value is compared with the truth. For the calibrations Webots cannot do (no serial link, no chessboard, no IMU mount).

    python tools/sim_calib_check.py [--out report]  [--cases cam_focal cam_yaw ...]

Never touches your config / data (temp folders).
"""
import argparse
import json
import math
import os
import re
import sys
import tempfile

os.environ.setdefault("CATERPILLAR_CONFIG_DIR", tempfile.mkdtemp(prefix="simcal_cfg_"))
os.environ.setdefault("CATERPILLAR_DATA_DIR", tempfile.mkdtemp(prefix="simcal_data_"))
sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

import numpy as np  # noqa: E402

from autonomy.mathutil import wrap  # noqa: E402
from autonomy.sim.kinsim import rot_zyx  # noqa: E402
from tests.apprun import SimApp  # noqa: E402
from tests.harness import front_of_cfg  # noqa: E402

N0 = {"marker_noise_m": 0.0, "marker_noise_deg": 0.0}


def run_step(sa, sid, answers=None, secs=200):
    stt = sa.app.selftest
    stt.auto_answer = answers or (lambda text, opts: opts[0])
    stt.run(sid)
    sa.wait_thread(lambda: stt.worker, secs)
    return stt.step(sid), stt


def row(case, injected, truth, got, tol, ok, status, msg, ran="simulator"):
    return dict(case=case, injected=injected, truth=truth, recovered=got, tolerance=tol, **{"pass": bool(ok)}, status=status, msg=msg[:200], ran=ran)


def c_cam_focal():
    out = []
    for true_h in (0.80, 1.30):
        sa = SimApp(stage=2, speed=40, start=front_of_cfg(1, 2.0), overrides={"sim": dict(N0, camera_true={"hfov_rad": true_h})}).start()
        try:
            sa.wait_sim(1.0)

            def ans(text, opts):
                m = re.search(r"Distance (\d) of 3", text)
                if m:
                    d = {1: 2.0, 2: 3.0, 3: 4.0}[int(m.group(1))]
                    p = front_of_cfg(1, d)
                    sa.sim.x, sa.sim.y, sa.sim.yaw = p["x"], p["y"], p["yaw"]
                    sa.wait_sim(0.4)
                    return str(d)
                return "Skip" if ("PRINTED" in text or "Optional 4th" in text) else opts[0]
            s, stt = run_step(sa, "cam_focal", ans)
            got = stt.fixes.get("camera.hfov_rad")
            out.append(row("cam_focal", f"rendered hfov {true_h}, config 1.04", true_h, got, "2 %", got and abs(got / true_h - 1) < 0.02, s["status"], s["msg"]))
        finally:
            sa.stop()
    return out


def c_camera():
    sa = SimApp(stage=2, speed=40, start=front_of_cfg(1, 2.0), overrides={"sim": dict(N0, camera_true={"hfov_rad": 0.80})}).start()
    try:
        sa.wait_sim(1.0)
        s, stt = run_step(sa, "camera", lambda text, opts: "2.0" if "Optional range" in text else ("Fix the focal length" if "Which?" in text else opts[0]))
        got = stt.fixes.get("camera.hfov_rad")
        return [row("camera (tag scale)", "rendered hfov 0.80, config 1.04", 0.80, got, "proposes the focal fix (5 %)", got and abs(got / 0.8 - 1) < 0.05 and "vision.tag_size_m" not in stt.fixes, s["status"], s["msg"])]
    finally:
        sa.stop()


def c_cam_yaw():
    sa = SimApp(stage=2, speed=40, start=front_of_cfg(1, 2.5), overrides={"sim": dict(N0, camera_true={"yaw_deg": 4.0})}).start()
    try:
        sa.wait_sim(1.0)
        s, stt = run_step(sa, "cam_yaw", lambda text, opts: "1" if "tag id" in text else opts[0])
        got = stt.fixes.get("camera.yaw_deg")
        return [row("cam_yaw", "camera rotated 4 deg", 4.0, got, "+-0.7 deg", got is not None and abs(got - 4.0) <= 0.7, s["status"], s["msg"])]
    finally:
        sa.stop()


def c_cam_lidar():
    sa = SimApp(stage=5, speed=25, start=front_of_cfg(1, 2.0), overrides={"lidar": {"yaw_deg": 5.0}, "sim": N0}).start()
    try:
        sa.wait_sim(1.5)
        s, stt = run_step(sa, "cam_lidar")
        got = stt.fixes.get("lidar.yaw_deg")
        # the simulator renders the LiDAR with the CONFIGURED yaw too, so the 'truth' here is the camera/LiDAR disagreement: step reports -5
        d = (s.get("data") or {}).get("bearing_diff_deg")
        return [row("cam_lidar", "lidar.yaw_deg 5 deg off", -5.0, d, "+-1 deg", d is not None and abs(d + 5.0) <= 1.0, s["status"], s["msg"])]
    finally:
        sa.stop()


def c_imu_mount():
    sa = SimApp(stage=2, speed=25, overrides={"sim": {"imu_mount_deg": [90, 0, 180]}}).start()
    try:
        sa.wait_sim(1.0)
        s, stt = run_step(sa, "imu_mount")
        R = np.array(stt.fixes.get("imu.mount_matrix", np.eye(3)))
        Rt = rot_zyx(math.radians(90), 0, math.radians(180))
        err = math.degrees(math.acos(max(-1, min(1, (np.trace(R @ Rt.T) - 1) / 2))))
        return [row("imu_mount / imu_axes / gyro axes", "IMU rotated [90, 0, 180] deg", "R_true", f"error {err:.1f} deg", "< 5 deg (known flaky 8-10 deg)", err < 5.0, s["status"], s["msg"])]
    finally:
        sa.stop()


def c_gyro():
    sa = SimApp(stage=2, speed=25, overrides={"sim": {"gyro_units": "deg"}}).start()
    try:
        sa.wait_sim(1.0)
        s, stt = run_step(sa, "gyro_scale")
        got = stt.fixes.get("imu.gyro_scale")
        return [row("gyro_scale", "firmware sends deg/s", 0.017453, got, "2 %", got and abs(got / 0.017453 - 1) < 0.02, s["status"], s["msg"])]
    finally:
        sa.stop()


def c_drift():
    sa = SimApp(stage=2, speed=40, overrides={"sim": {"imu_drift_rad_s": math.radians(3.0 / 60.0)}}).start()      # 3 deg/min
    try:
        sa.wait_sim(1.0)
        s, stt = run_step(sa, "imu_drift")
        meas = (s.get("data") or {}).get("drift_deg_min")
        return [row("imu_drift", "gyro drift 3.0 deg/min", 3.0, meas, "+-0.5 deg/min", meas is not None and abs(meas - 3.0) < 0.5, s["status"], s["msg"])]
    finally:
        sa.stop()


def c_turn_check():
    out = []
    sa = SimApp(stage=2, speed=40, overrides={"sim": {"turn_sign": -1}}).start()
    try:
        sa.wait_sim(1.0)
        s, stt = run_step(sa, "turn_check")
        out.append(row("turn_check (direction)", "sides wired the other way (turn_sign -1)", "invert_turn", "hardware.invert_turn" if "hardware.invert_turn" in stt.fixes else None,
                       "proposes invert_turn, stops < 40 deg", "hardware.invert_turn" in stt.fixes and abs((s.get("data") or {}).get("left", {}).get("measured_deg", 99)) < 40, s["status"], s["msg"]))
    finally:
        sa.stop()
    for scale in (0.5, 2.0):
        sa = SimApp(stage=2, speed=40, start=front_of_cfg(1, 2.5), overrides={"sim": dict(N0, imu_yaw_scale=scale)}).start()
        try:
            sa.wait_sim(1.0)
            s, stt = run_step(sa, "turn_check")
            got = stt.fixes.get("imu.yaw_scale")
            out.append(row("turn_check (size)", f"IMU heading reads x{scale}", 1.0 / scale, got, "25 %", got and abs(got * scale - 1.0) < 0.25, s["status"], s["msg"]))
        finally:
            sa.stop()
    return out


def c_vo_scale():
    sa = SimApp(stage=3, speed=40, start=front_of_cfg(1, 4.0), overrides={"vo": {"enabled": True}, "camera": {"pitch_deg": 12.0, "z_m": 0.35},
                                                                          "sim": dict(N0, floor_texture=True, camera_true={"z_m": 0.30})}).start()
    try:
        sa.wait_sim(2.0)
        stt = sa.app.selftest
        s, stt = run_step(sa, "vo_scale", lambda text, opts: "Skip" if "Skip" in opts else opts[0])
        z = stt.fixes.get("camera.z_m")
        return [row("vo_scale", "camera height 0.30 m, config 0.35", 0.30, z, "flags camera.z_m, moves toward 0.30", z is not None and 0.29 <= z < 0.345 and "camera.z_m" in s["msg"], s["status"],
                    s["msg"] + "  (the simulated VO reads ~10 % short, so the size of the correction is partial)")]
    finally:
        sa.stop()


def c_cmd_model():
    """Tuner 'cmd_model' against the TRUE gains measured from the simulator's own motion."""
    sa = SimApp(stage=3, speed=40, start=front_of_cfg(0, 3.0), overrides={"mission": {"tour": [0]}, "sim": N0}).start()
    try:
        t = sa.app.tuner
        t.auto_answer = "Ready"
        sim, adv = sa.sim, sa.io.advance
        box = dict(path=0.0, rot=0.0, last=None, cmd_path=0.0, cmd_rot=0.0)

        def advance(dt):
            adv(dt)
            if box["last"] is not None:
                box["path"] += math.hypot(sim.x - box["last"][0], sim.y - box["last"][1])
                box["rot"] += abs(wrap(sim.yaw - box["last"][2]))
            box["last"] = (sim.x, sim.y, sim.yaw)
            box["cmd_path"] += abs(sa.core.v_prev) * dt
            box["cmd_rot"] += abs(sa.core.w_prev) * dt
        sa.io.advance = advance
        sa.wait_sim(0.5)
        t.run(["cmd_model"])
        sa.wait_thread(lambda: t.thread, 300)
        r = t.results["cmd_model"]
        vg, wg = t.pending.get("cmd_model.v_gain"), t.pending.get("cmd_model.w_gain")
        g = (sim.gain_l + sim.gain_r) / 2.0                      # the simulated wheels' real gain (random per run) and the skid-steer yaw loss
        tv = sim.slip_factor * g
        tw = sim.cfg["sim"]["turn_slip"] * g
        return [row("cmd_model v_gain", "wheel gains / slip of the simulated rover", round(tv, 3), vg, "10 %", vg and abs(vg / tv - 1) < 0.10, r["status"], r["msg"]),
                row("cmd_model w_gain", "turn slip 0.88", round(tw, 3), wg, "10 %", wg and abs(wg / tw - 1) < 0.10, r["status"], r["msg"])]
    finally:
        sa.stop()


def c_latency():
    sa = SimApp(stage=2, speed=40, start=front_of_cfg(0, 2.5), overrides={"mission": {"tour": [0]}, "sim": dict(N0, camera_delay_s=0.10, camera_hz=20.0)}).start()
    try:
        t = sa.app.tuner
        t.auto_answer = "Ready"
        sa.wait_sim(0.5)
        t.run(["latency"])
        sa.wait_thread(lambda: t.thread, 300)
        r = t.results["latency"]
        got = t.pending.get("camera.latency_s")
        return [row("latency (camera)", "camera frames arrive 100 ms late", 0.10, got, "+-0.03 s", got is not None and abs(got - 0.10) <= 0.03, r["status"], r["msg"])]
    finally:
        sa.stop()


CASES = dict(cam_focal=c_cam_focal, camera=c_camera, cam_yaw=c_cam_yaw, cam_lidar=c_cam_lidar, imu_mount=c_imu_mount, gyro_scale=c_gyro, imu_drift=c_drift,
             turn_check=c_turn_check, vo_scale=c_vo_scale, cmd_model=c_cmd_model, latency=c_latency)


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--cases", nargs="*", default=list(CASES))
    ap.add_argument("--out", default=os.path.join(tempfile.gettempdir(), "sim_calib_report"))
    a = ap.parse_args()
    res = []
    for name in a.cases:
        try:
            r = CASES[name]()
        except Exception as e:
            r = [row(name, "", "", "", "", False, "error", repr(e))]
        for x in r:
            print(("PASS " if x["pass"] else "FAIL ") + x["case"], "| injected:", x["injected"], "| truth:", x["truth"], "| got:", x["recovered"], "|", x["msg"][:120], flush=True)
        res += r
    with open(a.out + ".json", "w") as fh:
        json.dump(res, fh, indent=1)
    rows = ["| calibration | injected error | truth | recovered | tolerance | result | ran in |", "|---|---|---|---|---|---|---|"]
    for x in res:
        rows.append(f"| {x['case']} | {x['injected']} | {x['truth']} | {x['recovered']} | {x['tolerance']} | {'PASS' if x['pass'] else 'FAIL'} | {x['ran']} |")
    open(a.out + ".md", "w").write("\n".join(rows) + "\n")
    print("written", a.out)


if __name__ == "__main__":
    main()

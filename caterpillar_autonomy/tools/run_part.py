#!/usr/bin/env python3
"""Run ONE part of the system on its own, with the dashboard (and a short console read-out).

    python tools/run_part.py lidar            LiDAR only: scan view, rate, bandwidth          (dashboard: Dashboard tab)
    python tools/run_part.py imu              BNO055 only: attitude 3D, graphs, calibration     (Sensors tab)
    python tools/run_part.py camera           camera + AprilTags (+ YOLO with --yolo)          (Vision tab)
    python tools/run_part.py depth            RealSense depth: obstacles / craters / floor fit  (Vision tab)
    python tools/run_part.py map              LiDAR + IMU + SLAM mapping, drive by hand with the pad; map is saved (Setup tab)
    python tools/run_part.py calibrate        everything connected, motion allowed, opens the Self-test
    python tools/run_part.py pattern square   drive a pattern and compare odometry sources (Tools tab)
    python tools/run_part.py tune             auto-tuner (Tools tab); answers prompts in this console too
    python tools/run_part.py motors           motor board only: drive pad, left/right fixes, ramps

Add --sim to run the same part on the kinematic simulator (no hardware), e.g.  python tools/run_part.py map --sim
Ports: --motor-port COM7 --lidar COM8 | tcp://192.168.4.1:8888 --camera 1 (or choose in the Connections tab).
Nothing drives on its own except 'pattern' and 'tune' (after you confirm) - CH5 manual and E-STOP always win.
"""
import argparse
import os
import sys
import threading
import time

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, ROOT)
from autonomy.app import App  # noqa: E402
from autonomy.config import load_config  # noqa: E402

NONE = dict(camera=False, imu=False, encoders=False, ekf=False, lidar=False, mechanism=False, motion=False, slam=False)
PARTS = {
    #           features on                                     devices to connect             dashboard tab
    "lidar":    (dict(lidar=True),                                {"sensor"},                    "dash"),
    "imu":      (dict(imu=True),                                  {"sensor"},                    "sens"),
    "camera":   (dict(camera=True),                               {"camera"},                    "vis"),
    "depth":    (dict(camera=True, depth=True),                   {"camera"},                    "vis"),
    "map":      (dict(lidar=True, imu=True, ekf=True, slam=True, motion=True), {"sensor", "motor"}, "setup"),
    "motors":   (dict(motion=True),                               {"motor"},                     "dash"),
    "calibrate": (None,                                           None,                          "selftest"),
    "pattern":  (dict(imu=True, encoders=True, ekf=True, lidar=True, slam=True, camera=True, motion=True), None, "tools"),
    "tune":     (dict(imu=True, encoders=True, ekf=True, camera=True, motion=True), None, "tools"),
}


def console(app, part, stop):
    """Short status line + answer prompts from the console."""
    last = 0
    while not stop.is_set():
        time.sleep(0.2)
        for obj in (app.selftest, app.tuner):
            pr = obj.prompt
            if pr:
                print(f"\n>>> {pr['text']}\n    options: {pr['options']}  (type the option, Enter = first)", flush=True)
                try:
                    a = input("> ").strip()
                except EOFError:
                    return
                obj.answer(a if a in pr["options"] or pr.get("number") else pr["options"][0])
        if time.time() - last < 1.0:
            continue
        last = time.time()
        s = app.core.status
        im, li, h = s.get("imu") or {}, s.get("lidar") or {}, app.health
        bits = [f"t={s.get('t')}", f"loop={s.get('fps')}Hz"]
        if part in ("lidar", "map"):
            bits += [f"scan pts={li.get('pts')}", f"front={li.get('front')}", f"scans/s={(h.get('lidar') or {}).get('scan_hz')}"]
        if part in ("imu", "map", "pattern", "tune"):
            bits += [f"roll={im.get('roll')}", f"pitch={im.get('pitch')}", f"yaw={None if im.get('world') is None else round(im['world'] * 57.3)}",
                     f"cal={im.get('cal')}", f"v={im.get('v')}"]
        if part in ("camera", "depth"):
            bits += [f"tags={[(t['id'], t['range']) for t in s.get('tags', [])]}", f"cam={s.get('cam_fps')}fps"]
            if s.get("depth"):
                bits += [f"depth min={s['depth'].get('min_range')}", f"craters={s['depth'].get('craters')}"]
        if part == "map":
            p = s.get("pose") or {}
            bits += [f"pose=({p.get('x')},{p.get('y')})", f"slam={(s.get('slam') or {}).get('score')}"]
        if part == "pattern" and app.pattern.state.get("result"):
            print("\npattern result:")
            for k, v in app.pattern.state["result"]["sources"].items():
                print(f"  {k:6s} closure {v['closure_m']:.3f} m  end {v['end']}  path {v['path_m']} m" + (f"  err vs truth {v.get('err_vs_truth_m')}" if 'err_vs_truth_m' in v else ""))
            app.pattern.state["result"] = None
        print("  ".join(str(b) for b in bits), flush=True)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("part", choices=sorted(PARTS))
    ap.add_argument("arg", nargs="?", default=None, help="pattern name (square, out_and_back, figure8, spin, straight)")
    ap.add_argument("--sim", action="store_true", help="use the kinematic simulator instead of hardware")
    ap.add_argument("--motor-port"), ap.add_argument("--lidar"), ap.add_argument("--camera", type=int)
    ap.add_argument("--camera-source", choices=["webcam", "realsense"])
    ap.add_argument("--yolo", action="store_true")
    ap.add_argument("--port", type=int, default=None, help="dashboard port")
    a = ap.parse_args()
    feats, devices, tab = PARTS[a.part]
    ov = {"dashboard": {"enabled": True}, "hardware": {}}
    if a.port:
        ov["dashboard"]["port"] = a.port
    if feats is not None:
        f = dict(NONE)
        f.update({k: v for k, v in feats.items() if k in NONE})
        ov["features"] = f
        for k in ("depth", "yolo", "vo"):
            ov[k] = {"enabled": bool(feats.get(k))}
    if a.yolo:
        ov["yolo"] = {"enabled": True}
        ov.setdefault("features", {})["camera"] = True
    if a.motor_port:
        ov["hardware"]["motor_port"] = a.motor_port
    if a.lidar:
        ov["hardware"]["lidar_port"] = a.lidar
    if a.camera is not None:
        ov["hardware"]["camera_index"] = a.camera
    if a.camera_source:
        ov["camera"] = {"source": a.camera_source}
    if a.part in ("pattern", "tune", "map", "calibrate") or a.sim:
        stage = 6 if a.part == "calibrate" else 5
    else:
        stage = 0
    if a.sim:
        from autonomy.sim.kinsim import SimIO
        cfg = load_config(profile="webots", stage=stage, overrides=ov)
        io = SimIO(cfg)
        app = App(cfg, io, profile="webots", overrides=ov)
    else:
        from adapters.hardware import HardwareIO
        cfg = load_config(profile="hardware", stage=stage, overrides=ov)
        io = HardwareIO(cfg)
        io.only = devices
        io.connect()
        for p in io.problems:
            print("[warn]", p)
        app = App(cfg, io, profile="hardware", overrides=ov)
    app.start_dashboard()
    dc = cfg["dashboard"]
    print(f"[run_part] {a.part}: open http://127.0.0.1:{dc['port']}/#{tab}   (Ctrl+C to quit)", flush=True)
    stop = threading.Event()
    threading.Thread(target=console, args=(app, a.part, stop), daemon=True).start()
    if a.part == "pattern":
        def go():
            time.sleep(2.0)
            app.pattern.start(a.arg or "square")
        threading.Thread(target=go, daemon=True).start()
    if a.part == "calibrate":
        threading.Thread(target=lambda: (time.sleep(1.0), app.selftest.run("all")), daemon=True).start()
    try:
        if a.sim:
            dt = 0.05
            while True:
                t0 = time.time()
                io.advance(dt)
                app.tick()
                time.sleep(max(0.0, dt - (time.time() - t0)))
        else:
            app.run_forever(20.0)
    except KeyboardInterrupt:
        pass
    finally:
        stop.set()
        app.shutdown()


if __name__ == "__main__":
    main()

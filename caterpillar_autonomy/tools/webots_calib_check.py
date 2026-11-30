#!/usr/bin/env python3
"""Calibration accuracy checks in Webots (headless): a known error is put in a TEMPORARY copy of the world, Webots runs without a window, the
self-test steps are driven through the dashboard HTTP API, and the recovered value is compared with the truth.

    python tools/webots_calib_check.py                         # all cases, writes webots_calib_report.json / .md next to this file's repo (or --out)
    python tools/webots_calib_check.py --cases cam_focal cam_yaw --keep
    python tools/webots_calib_check.py --all-steps             # run EVERY self-test step once in Webots and list pass / skipped / why

Never touches your worlds/*.wbt (a copy goes to a temp folder), your config/user_overrides.yaml or data/ (temp folders through
CATERPILLAR_CONFIG_DIR / CATERPILLAR_DATA_DIR), and uses its own dashboard port (CATERPILLAR_PORT).
Webots: C:/Program Files/Webots/msys64/mingw64/bin/webots.exe --batch --mode=fast --no-rendering --stdout --stderr <world>.
The Rosbot proto is not in this repo: it is looked for in ../protos, ../webots-sim*/protos (or --protos).
"""
import argparse
import glob
import json
import math
import os
import re
import shutil
import subprocess
import sys
import tempfile
import time
import urllib.request

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, ROOT)
WEBOTS = os.environ.get("WEBOTS_EXE", "C:/Program Files/Webots/msys64/mingw64/bin/webots.exe")


def find_protos(arg=None):
    cands = [arg] if arg else [os.path.join(ROOT, "protos")] + sorted(glob.glob(os.path.join(os.path.dirname(ROOT), "webots-sim*", "protos")), reverse=True)
    for c in cands:
        if c and os.path.exists(os.path.join(c, "Rosbot.proto")):
            return c
    raise SystemExit("Rosbot.proto not found: pass --protos <folder>")


class Webots:
    """One headless Webots run with a modified world copy. The temp folder holds worlds/, protos/ and a tiny controller that runs the real one."""

    def __init__(self, tag, edit=None, overrides=None, port=8791, protos=None, stage=6, flat_tags=False):
        self.dir = tempfile.mkdtemp(prefix=f"wbcal_{tag}_")
        self.port, self.proc = port, None
        os.makedirs(os.path.join(self.dir, "worlds"))
        shutil.copytree(find_protos(protos), os.path.join(self.dir, "protos"))
        shutil.copytree(os.path.join(ROOT, "aprilTags"), os.path.join(self.dir, "aprilTags"))             # the world's tag textures are ../aprilTags/marker N.png
        text = open(os.path.join(ROOT, "worlds", "lunar_arena.wbt"), encoding="utf-8").read()      # read only: the original is never written
        if flat_tags:                                                   # flat printed tags instead of the recessed AdvertisingBoard (make_world.py)
            from make_world import replace_markers
            from autonomy.config import load_config
            text = replace_markers(text, load_config(profile="webots", overrides=overrides), "flat")
        if edit:
            text = edit(text)
        self.world = os.path.join(self.dir, "worlds", "test.wbt")
        open(self.world, "w", encoding="utf-8").write(text)
        cd = os.path.join(self.dir, "controllers", "caterpillar_controller")
        os.makedirs(cd)
        with open(os.path.join(cd, "caterpillar_controller.py"), "w") as fh:
            fh.write("import os, sys\nPROJ = %r\nsrc = open(PROJ + '/controllers/caterpillar_controller/caterpillar_controller.py').read()\n"
                     "src = src.replace('os.path.abspath(os.path.join(os.path.dirname(__file__), \"..\", \"..\"))', repr(PROJ))\n"
                     "exec(compile(src, 'ctrl', 'exec'))\n" % ROOT)
        self.env = dict(os.environ, CATERPILLAR_CONFIG_DIR=tempfile.mkdtemp(prefix="wbcal_cfg_"), CATERPILLAR_DATA_DIR=tempfile.mkdtemp(prefix="wbcal_data_"),
                        CATERPILLAR_AUTOSTART="0", CATERPILLAR_PORT=str(port), CATERPILLAR_STAGE=str(stage),
                        CATERPILLAR_OVERRIDES=json.dumps(dict({"vision": {"min_decision_margin": 8.0}}, **(overrides or {}))))   # the headless render is dim (tag margin ~24 vs the gate 25)

    def start(self, timeout=120):
        flags = ["--batch", "--mode=fast", "--stdout", "--stderr"] + ([] if os.environ.get("WEBOTS_RENDER") else ["--no-rendering"]) + (["--minimize"] if os.environ.get("WEBOTS_RENDER") else [])
        self.proc = subprocess.Popen([WEBOTS] + flags + [self.world], env=self.env,
                                     stdout=open(os.path.join(self.dir, "webots.log"), "w"), stderr=subprocess.STDOUT)
        t0 = time.time()
        while time.time() - t0 < timeout:
            try:
                self.state()
                return self
            except Exception:
                time.sleep(1.0)
        raise RuntimeError("Webots did not come up: " + open(os.path.join(self.dir, "webots.log")).read()[-600:])

    def stop(self):
        if self.proc is not None:
            subprocess.run(["taskkill", "/PID", str(self.proc.pid), "/T", "/F"], capture_output=True)       # only the process tree this tool started
            self.proc = None

    # ---- dashboard API
    def get(self, path):
        return json.loads(urllib.request.urlopen(f"http://127.0.0.1:{self.port}{path}", timeout=20).read())

    def post(self, path, body):
        req = urllib.request.Request(f"http://127.0.0.1:{self.port}{path}", data=json.dumps(body).encode(), headers={"Content-Type": "application/json"})
        return json.loads(urllib.request.urlopen(req, timeout=20).read())

    def state(self):
        return self.get("/api/state")

    def cmd(self, name, arg=None):
        return self.post("/api/cmd", {"name": name, "arg": arg})

    def run_step(self, sid, answerer, timeout=240):
        """Run one self-test step through the API, answering its prompts with answerer(text, options). Returns (step dict, pending fixes)."""
        self.post("/api/selftest", {"action": "run", "step": sid})
        t0, last = time.time(), None
        while time.time() - t0 < timeout:
            st = self.state()["selftest"]
            pr = st["prompt"]
            if pr and pr["text"] != last:
                last = pr["text"]
                ans = answerer(pr["text"], pr["options"])
                self.post("/api/selftest", {"action": "answer", "value": ans})
            elif not st["busy"] and not pr:
                step = next(s for s in st["steps"] if s["id"] == sid)
                return step, st["fixes"]
            time.sleep(0.25)
        raise TimeoutError(sid)


def tag_pose(tid=1):
    from autonomy.config import load_config
    m = load_config(profile="webots")["markers"][tid]
    return m["x"], m["y"], m["normal_yaw"]


def place_in_front(wb, tid, dist, yaw_err=0.0):
    x, y, n = tag_pose(tid)
    wb.cmd("teleport", dict(x=x + dist * math.cos(n), y=y + dist * math.sin(n), yaw=n + math.pi + yaw_err))
    time.sleep(1.5)


def set_camera(text, fov=None, yaw_deg=None):
    """Edit the 'camera rgb' node of the world text."""
    i = text.index('name "camera rgb"')
    j = text.index("}", i)
    block = text[i - 120:j]
    if fov is not None:
        block = re.sub(r"fieldOfView [0-9.]+", f"fieldOfView {fov}", block, count=1)
    if yaw_deg is not None:
        block = block.replace('name "camera rgb"', f'name "camera rgb"\n              rotation 0 0 1 {math.radians(yaw_deg):.6f}', 1)
    return text[:i - 120] + block + text[j:]


# ---------------------------------------------------------------------------------------------- cases
def case_cam_focal(args):
    wb = Webots("focal", lambda t: set_camera(t, fov=0.80), port=args.port, protos=args.protos).start()
    try:
        wb.cmd("overlay", False)
        dists = iter([1.5, 2.25, 3.0])      # tag at least ~100 px wide: far points of a dim render under-measure the tag

        def ans(text, opts):
            if "Distance" in text and "of 3" in text:
                d = next(dists)
                tx, ty, n = tag_pose(1)
                place_in_front(wb, 1, d)
                cw = wb.state()["health"]["camera"].get("world")       # 'tape' distance: from the LENS to the tag plane, along the tag normal
                lens = (cw[0] - tx) * math.cos(n) + (cw[1] - ty) * math.sin(n) if cw else d
                return str(round(lens, 3))
            if "Measure the PRINTED tag" in text or "Optional 4th" in text:
                return "Skip"
            return opts[0]
        step, fixes = wb.run_step("cam_focal", ans)
        got = fixes.get("camera.hfov_rad")
        res = dict(case="cam_focal", injected="Webots camera fieldOfView 0.80; config camera.hfov_rad 1.04", truth=0.80, recovered=got,
                   error_pct=None if got is None else round(100 * (got / 0.80 - 1), 2), tolerance="2 %", status=step["status"], msg=step["msg"])
        res["pass"] = got is not None and abs(got / 0.80 - 1) < 0.02
        out = [res]
        dists2 = iter([])
        place_in_front(wb, 1, 2.0)

        def ans2(text, opts):
            if "Optional range check" in text:
                return "1.76"                     # tape from the lens to the board plane: 2.0 m from the robot origin minus the 0.24 m the fit above found
            if "Which?" in text:
                return "Fix the focal length"
            return opts[0]
        wb.post("/api/selftest", {"action": "cancel"})
        step2, fixes2 = wb.run_step("camera", ans2)
        g2 = fixes2.get("camera.hfov_rad")
        out.append(dict(case="camera (tag scale)", injected="same world", truth=0.80, recovered=g2, error_pct=None if g2 is None else round(100 * (g2 / 0.80 - 1), 2),
                        tolerance="proposes the focal-length fix (single distance: 5 %)", status=step2["status"], msg=step2["msg"],
                        **{"pass": g2 is not None and abs(g2 / 0.80 - 1) < 0.05 and "vision.tag_size_m" not in fixes2}))
        return out
    finally:
        wb.stop()


def case_cam_yaw(args):
    wb = Webots("camyaw", lambda t: set_camera(t, yaw_deg=4.0), port=args.port, protos=args.protos).start()
    try:
        place_in_front(wb, 1, 2.5)

        def ans(text, opts):
            if "tag id" in text:
                return "1"
            return opts[0]
        step, fixes = wb.run_step("cam_yaw", ans)
        got = fixes.get("camera.yaw_deg")
        return [dict(case="cam_yaw", injected="Webots camera rotated 4 deg (CCW) on the rover", truth=4.0, recovered=got, error_pct=None if got is None else round(got - 4.0, 2),
                     tolerance="+-0.7 deg", status=step["status"], msg=step["msg"], **{"pass": got is not None and abs(got - 4.0) <= 0.7})]
    finally:
        wb.stop()


def case_turn_check(args):
    wb = Webots("turn", None, port=args.port, protos=args.protos).start()
    try:
        place_in_front(wb, 1, 2.5)
        step, fixes = wb.run_step("turn_check", lambda text, opts: opts[0])
        d = step.get("data") or {}
        L = (d.get("left") or {}).get("measured_deg")
        R = (d.get("right") or {}).get("measured_deg")
        ok = L is not None and R is not None and abs(L - 90) < 10 and abs(R + 90) < 10 and "hardware.invert_turn" not in fixes
        return [dict(case="turn_check", injected="none (normal rover): left 90 then right 90", truth="+90 / -90 deg", recovered=f"{L} / {R}", error_pct=None,
                     tolerance="+-10 deg, no wrong-direction fix", status=step["status"], msg=step["msg"], **{"pass": ok})]
    finally:
        wb.stop()


def case_all_steps(args):
    wb = Webots("all", None, port=args.port, protos=args.protos).start()
    try:
        place_in_front(wb, 1, 2.5)
        res = []
        for sid in ("links", "rc", "bandwidth", "lidar_rate", "lidar_axes", "imu", "imu_board", "imu_cal", "imu_mount", "imu_axes", "gyro_scale", "imu_drift", "camera",
                    "cam_focal", "cam_intrinsics", "cam_yaw", "cam_lidar", "depth_floor", "yolo_cal", "vo_check", "vo_scale", "motors", "turn_check", "turn_cal", "watchdog", "mechanism"):
            try:
                step, _ = wb.run_step(sid, lambda text, opts: "Skip" if "Skip" in opts else opts[0], timeout=60)
                res.append(dict(case=f"step {sid}", status=step["status"], msg=step["msg"][:160], **{"pass": None}))
            except TimeoutError:
                wb.post("/api/selftest", {"action": "cancel"})
                res.append(dict(case=f"step {sid}", status="timeout", msg="did not finish in 60 s", **{"pass": None}))
        return res
    finally:
        wb.stop()


CASES = dict(cam_focal=case_cam_focal, cam_yaw=case_cam_yaw, turn_check=case_turn_check)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--cases", nargs="*", default=list(CASES))
    ap.add_argument("--all-steps", action="store_true")
    ap.add_argument("--port", type=int, default=8791)
    ap.add_argument("--protos", default=None)
    ap.add_argument("--out", default=os.path.join(tempfile.gettempdir(), "webots_calib_report"))
    a = ap.parse_args()
    results = []
    for name in (["all_steps"] if a.all_steps else a.cases):
        print(f"== {name}", flush=True)
        try:
            r = (case_all_steps if name == "all_steps" else CASES[name])(a)
        except Exception as e:
            r = [dict(case=name, status="error", msg=repr(e), **{"pass": False})]
        for x in r:
            print("  ", {k: v for k, v in x.items() if k != "msg"}, "\n     ", x.get("msg"), flush=True)
        results += r
    with open(a.out + ".json", "w") as fh:
        json.dump(results, fh, indent=1)
    rows = ["| case | injected | truth | recovered | error | tolerance | result |", "|---|---|---|---|---|---|---|"]
    for x in results:
        rows.append(f"| {x['case']} | {x.get('injected', '')} | {x.get('truth', '')} | {x.get('recovered', '')} | {x.get('error_pct', '')} | {x.get('tolerance', '')} | "
                    f"{'PASS' if x.get('pass') else ('FAIL' if x.get('pass') is False else x.get('status'))} |")
    with open(a.out + ".md", "w") as fh:
        fh.write("\n".join(rows) + "\n")
    print("written", a.out + ".json / .md")


if __name__ == "__main__":
    main()

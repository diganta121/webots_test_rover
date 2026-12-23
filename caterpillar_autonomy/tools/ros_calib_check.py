"""Run the self-test / calibration steps through the website of the ROS brain node, in Webots only, playing the operator.

    bash tools/ros_calib_check.sh                       # starts Webots + ROS, runs every step, stops both
    python tools/ros_calib_check.py --steps depth_floor cam_focal vo_scale      # a Webots + ROS run that is already open

The rover starts on the axis of corner tag 0 (4 m of floor without a rock), not in front of a rock: the earlier start (5.6, 2.5) had rock_15
0.4 m ahead, so the safety stop held the rover, the three focal-length distances were all 3.05 m and the depth camera saw no floor.
'Tape' distances come from the simulator truth and the camera position in profiles.webots of config/robot.yaml, which is also
the world's. Nothing is saved ('Save fixes' is never pressed)."""
import argparse
import json
import math
import os
import re
import sys
import tempfile
import time
import urllib.request

os.environ.setdefault("CATERPILLAR_CONFIG_DIR", tempfile.mkdtemp(prefix="ros_calib_cfg_"))      # the world knows nothing of your own settings
sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
from autonomy.config import load_config  # noqa: E402

TAG = 0                                                # its board and the way it faces, as in worlds/lunar_arena.wbt
TAG_X, TAG_Y, TAG_N = 0.10, 4.90, -math.pi / 4
FACE_M = 0.24                                          # Webots draws boards thinner than 0.1 m 0.6 m thick: the tag face is this far in front
START_M, FOCAL_M, VO_START_M = 3.0, (3.0, 2.4, 1.8), 2.6      # lens to tag face; VO drives 1.5 m. Going back out further than that, a rock beside the way stops the 0.51 m wide rover
_C = load_config(profile="webots")
CAM, DEPTH = _C["camera"], _C["depth"]                  # tools/cad_rover.py writes the same numbers into the world
TRUE_HFOV = CAM["hfov_rad"]
HFOV_TOL, FLOOR_Z_TOL, FLOOR_PITCH_TOL = 0.03, 0.02, 1.0
FIRST = ["links", "depth_floor", "cam_yaw", "filter_cal", "cam_lidar", "camera", "depth_tag", "imu", "imu_drift", "gyro_scale", "vo_check", "cam_focal", "vo_scale"]       # cam_focal drives in to 1.8 m, vo_scale starts from there
MUST_PASS = ("depth_floor", "cam_focal", "vo_scale")


def start_pose(dist=START_M, face=FACE_M):
    s = dist + face + CAM["x_m"]                          # the lens is ahead of the rover's centre
    return TAG_X + s * math.cos(TAG_N), TAG_Y + s * math.sin(TAG_N), math.atan2(-math.sin(TAG_N), -math.cos(TAG_N))


def place_robot(text, pose):
    """The world file text with the rover at pose (x, y, yaw)."""
    out, n = re.subn(r"(Robot \{\s*\n)\s*translation \S+ \S+ (\S+)\n\s*rotation [^\n]*\n",
                     lambda m: f"{m[1]}  translation {pose[0]:.4f} {pose[1]:.4f} {m[2]}\n  rotation 0 0 1 {pose[2]:.5f}\n", text, count=1)
    if n != 1:
        raise ValueError("no Robot translation / rotation found in the world file")
    return out


class Blocked(Exception):
    """The rover did not move although it was told to: the measurement would be worthless."""


class Operator:
    def __init__(self, base="http://127.0.0.1:8765", face=FACE_M):
        self.base, self.face_m = base, face

    def get(self, p):
        return json.loads(urllib.request.urlopen(self.base + p, timeout=20).read())

    def post(self, p, body):
        rq = urllib.request.Request(self.base + p, data=json.dumps(body).encode(), headers={"Content-Type": "application/json"})
        return json.loads(urllib.request.urlopen(rq, timeout=20).read())

    def truth(self):
        return self.get("/api/state")["truth"][:3]

    def dist(self, yaw=None):
        """Camera lens to the tag face, along the tag's normal; yaw = as if the rover stood in that direction."""
        x, y, th = self.truth()
        th = th if yaw is None else yaw
        x, y = x + CAM["x_m"] * math.cos(th) - CAM["y_m"] * math.sin(th), y + CAM["x_m"] * math.sin(th) + CAM["y_m"] * math.cos(th)
        return (x - TAG_X) * math.cos(TAG_N) + (y - TAG_Y) * math.sin(TAG_N) - self.face_m

    def drive(self, v, w, sec):
        self.post("/api/cmd", {"name": "drive", "arg": {"v": v, "w": w, "sec": sec}})
        time.sleep(sec + 0.8)

    def face(self, away=False):
        for _ in range(40):
            x, y, th = self.truth()
            e = math.atan2(TAG_Y - y, TAG_X - x) - th + (math.pi if away else 0.0)
            e = math.atan2(math.sin(e), math.cos(e))
            if abs(e) < 0.03:
                return
            self.drive(0.0, math.copysign(0.4, e), min(1.5, max(0.2, abs(e) / 0.5)))
        raise Blocked("the rover does not turn towards the tag")

    def go_to(self, want, tol=0.04):
        """Closed loop on the true distance to the tag; raises Blocked instead of letting a step measure from the same place again."""
        still, to_tag = 0, TAG_N + math.pi                     # the measurement is taken facing the tag, also while the rover drives away from it
        for _ in range(80):
            d = self.dist(to_tag)
            away = d < want - tol                             # further out: turn round and drive forward, the safety filter stops a reverse after 0.5 m
            self.face(away)
            if abs(d - want) <= tol:
                time.sleep(0.8)
                return
            self.drive(0.12, 0.0, min(2.0, max(0.25, abs(d - want) / 0.12)))
            still = still + 1 if abs(self.dist(to_tag) - d) < 0.01 else 0
            if still >= 4:
                break
        raise Blocked(f"the rover stays {self.dist(to_tag):.2f} m from the tag, {want:.2f} m was asked (safety stop? look at the events on the website)")

    def answer(self, sid, text, options):
        if sid == "imu_axes":
            self.drive(0.0, 0.5, 3.0)
            return "Done"
        if sid == "cam_focal":
            m = re.search(r"Distance (\d) of 3", text)
            if m:
                self.go_to(FOCAL_M[int(m[1]) - 1])
                return f"{self.dist():.3f}"
            if "PRINTED" in text:
                return f"{float(re.search(r'config says ([0-9.]+) m', text)[1]):.4f}"        # the simulated tag is what the config says
        if (sid == "camera" and "range check" in text) or (sid == "depth_tag" and "tape" in text):
            return f"{self.dist():.3f}"
        if sid == "cam_yaw":
            return str(TAG)
        return next((o for o in ("Skip", "Keep", "Neither") if o in options), options[0] if options else "")      # never lets a step change a guess

    def run_step(self, sid, limit=180.0):
        t0, last, asked = time.time(), None, []
        r = dict(step=sid, status="fail", msg="", asked=asked, fixes={}, data={})
        try:
            if sid in ("camera", "depth_tag", "filter_cal", "cam_yaw", "depth_floor", "vo_check"):
                self.go_to(START_M, 0.1)
            elif sid == "vo_scale":
                self.go_to(VO_START_M)
            self.post("/api/selftest", {"action": "run", "step": sid})
            time.sleep(0.6)
            while time.time() - t0 < limit:
                st = self.get("/api/state")["selftest"]
                pr = st["prompt"]
                if pr and pr["text"] != last:
                    last = pr["text"]
                    a = self.answer(sid, last, pr["options"] or [])
                    asked.append((last[:120], a))
                    self.post("/api/selftest", {"action": "answer", "value": a})
                elif not st["busy"] and not pr:
                    s = next(x for x in st["steps"] if x["id"] == sid)
                    r.update(status=s["status"], msg=s["msg"], fixes=st["fixes"], data=s.get("data") or {})
                    break
                time.sleep(0.25)
            else:
                self.post("/api/selftest", {"action": "cancel"})
                r.update(status="timeout", msg=f"did not finish in {limit:.0f} s")
        except Blocked as e:
            self.post("/api/selftest", {"action": "cancel"})
            r.update(status="blocked", msg=str(e))
            time.sleep(1.0)
        r.update(secs=round(time.time() - t0, 1), truth=self.truth())
        return r


def verdict(results, need=MUST_PASS):
    """List of reasons why this run does NOT confirm the calibrations; empty = confirmed. A 'pass' is checked against the world file."""
    bad, by = [], {r["step"]: r for r in results}
    for r in results:
        if r["status"] in ("fail", "blocked", "timeout"):
            bad.append(f"{r['step']}: {r['status']}: {r['msg'][:160]}")
    for sid in need:
        if sid not in by:
            bad.append(f"{sid}: not run")
        elif by[sid]["status"] != "pass" and not any(b.startswith(sid + ":") for b in bad):
            bad.append(f"{sid}: {by[sid]['status']}, must pass: {by[sid]['msg'][:160]}")
    f = by.get("cam_focal")
    if f and f["status"] == "pass":
        h = f["fixes"].get("camera.hfov_rad")
        if h is None or abs(h / TRUE_HFOV - 1.0) > HFOV_TOL:
            bad.append(f"cam_focal: passed with hfov {h} rad, the world has {TRUE_HFOV} (+-{HFOV_TOL * 100:.0f} %)")
    f = by.get("depth_floor")
    if f and f["status"] == "pass":
        for key, tol in (("z_m", FLOOR_Z_TOL), ("pitch_deg", FLOOR_PITCH_TOL)):
            v = f["fixes"].get("depth." + key)
            if v is not None and abs(v - DEPTH[key]) > tol:
                bad.append(f"depth_floor: passed with depth.{key} {v}, the world has {DEPTH[key]} (+-{tol})")
    return bad


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--steps", nargs="*", default=None, help="default: every step the website lists")
    ap.add_argument("--json", default=None, help="write the results here")
    ap.add_argument("--make-world", nargs=2, metavar=("IN", "OUT"), help="only write a copy of the world with the rover at the calibration start")
    ap.add_argument("--print-start", action="store_true", help="only print the start pose as config overrides (JSON)")
    a = ap.parse_args()
    x, y, yaw = start_pose()
    if a.make_world:
        with open(a.make_world[0], encoding="utf-8") as f:
            text = place_robot(f.read(), (x, y, yaw))
        with open(a.make_world[1], "w", encoding="utf-8") as f:
            f.write(text)
        return 0
    if a.print_start:
        print(json.dumps({"yolo": {"enabled": False}, "vo": {"enabled": True},
                          "start_pose": {"x": round(x, 4), "y": round(y, 4), "yaw": round(yaw, 5), "sigma_m": 0.1, "sigma_yaw": 0.05}}))
        return 0
    op = Operator()
    st = op.get("/api/state")
    if st["profile"] != "webots":
        print("refusing: this is not a Webots run")
        return 2
    have = [s["id"] for s in st["selftest"]["steps"]]
    steps = a.steps or [s for s in FIRST if s in have] + [s for s in have if s not in FIRST]
    res = []
    for sid in steps:
        r = op.run_step(sid)
        res.append(r)
        print(f"{r['status']:8} {sid:15} {r['secs']:5}s  {[round(v, 2) for v in r['truth']]} {str(r['msg'])[:300]}", flush=True)
    if a.json:
        with open(a.json, "w", encoding="utf-8") as f:
            json.dump(res, f, indent=1, default=str)
    bad = verdict(res)
    print("CONFIRMED" if not bad else "NOT CONFIRMED\n  " + "\n  ".join(bad), flush=True)
    return 1 if bad else 0


if __name__ == "__main__":
    sys.exit(main())

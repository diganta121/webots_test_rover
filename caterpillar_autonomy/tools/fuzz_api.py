#!/usr/bin/env python3
"""Break-it harness for the dashboard API surface: every command / world op / setting with garbage arguments, on a running App
(kinematic simulator). Checks: (1) the call never takes the App down (an exception is fine if the HTTP layer turns it into an error
reply), (2) the control loop keeps ticking and the core does not fault afterwards, (3) the settings written to user_overrides.yaml
still let the NEXT start build (invariant 6: persistence must never stop the rover from starting).

    python tools/fuzz_api.py [--n 400]
"""
import argparse
import json
import os
import random
import sys
import tempfile
import traceback

os.environ["CATERPILLAR_CONFIG_DIR"] = tempfile.mkdtemp(prefix="fapi_cfg_")
os.environ["CATERPILLAR_DATA_DIR"] = tempfile.mkdtemp(prefix="fapi_data_")
ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, ROOT)

GARBAGE = [None, "", "x", "nan", "-1", -1, 0, 1, 1e309, float("nan"), -1e9, 1e9, True, [], {}, [1, 2], {"a": 1}, "p:nope", "w:", "../x",
           "0" * 500, {"x": "a", "y": None}]
CMDS = ["stop", "estop", "clear_estop", "retry", "drive", "set_stage", "set_tour", "set_role", "set_mode", "feature", "reset_pose", "record",
        "world", "memory", "sensor", "camera_setup", "drive_route", "teleport", "overlay", "set_hz", "set_cmd_hz", "collect_kg", "nope"]
OPS = ["set_marker", "del_marker", "set_start", "set_task", "add_waypoint", "set_waypoint", "del_waypoint", "set_route", "del_route",
       "add_obstacle", "move_obstacle", "del_obstacle", "flip", "apply_start", "capture_marker", "arena", "bogus"]


def rand_arg(rs):
    if rs.random() < 0.5:
        return rs.choice(GARBAGE)
    keys = ["id", "x", "y", "facing_deg", "name", "wps", "kind", "r", "uid", "h", "v", "file", "role", "value", "stage", "on", "what",
            "heading_deg", "sigma_m", "size_m", "center_z", "yaw", "hz", "path"]
    return {k: rs.choice(GARBAGE + [0.5, 2, "a"]) for k in rs.sample(keys, rs.randint(1, 5))}


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--n", type=int, default=400)
    ap.add_argument("--seed", type=int, default=3)
    a = ap.parse_args()
    from tests.apprun import SimApp
    from autonomy.app import PARAMS, TOGGLES
    from autonomy.config import load_config
    rs = random.Random(a.seed)
    sa = SimApp(stage=5)
    app = sa.app
    paths = [p[0] for p in PARAMS] + [t[0] for t in TOGGLES] + ["safety.link_timeout_s", "camera", "robot.wheel_radius_m", "lidar", "markers",
                                                              "search.spin_cap_deg", "safety", "mission.tour", "x.y.z", "", "runtime.control_hz"]
    findings = []
    for k in range(a.n):
        kind = rs.choice(["cmd", "world", "param"])
        try:
            if kind == "cmd":
                name, arg = rs.choice(CMDS), rand_arg(rs)
                call = f"command({name!r}, {arg!r})"
                if name == "world" and isinstance(arg, dict):
                    arg["op"] = rs.choice(OPS)
                app.command(name, arg)
            elif kind == "world":
                arg = rand_arg(rs)
                arg = arg if isinstance(arg, dict) else {}
                arg["op"] = rs.choice(OPS)
                call = f"world_edit({arg!r})"
                app.world_edit(arg)
            else:
                p, v = rs.choice(paths), rs.choice(GARBAGE + [0.5, 3, 100])
                call = f"set_param({p!r}, {v!r})"
                app.set_param(p, v)
        except Exception as e:                       # the HTTP layer answers 500 / 400: acceptable, but note the kind
            findings.append(dict(k=k, kind="raised", call=call[:160], err=f"{type(e).__name__}: {e}"[:160]))
        # does the core still run?
        try:
            for _ in range(3):
                sa.io.advance(0.05)
                app.tick()
        except Exception as e:
            findings.append(dict(k=k, kind="TICK BROKE", call=call[:160], err=traceback.format_exc()[-300:]))
            break
        st = app.core.mission.state
        if st == "FAULT" and ("xception" in (app.core.mission.reason or "")):
            findings.append(dict(k=k, kind="CORE EXCEPTION", call=call[:160], err=app.core.mission.reason[:200]))
            app.command("retry")
        # can the NEXT start still build with what was persisted?
        if kind == "param":
            try:
                load_config(profile="webots", stage=5)
            except Exception as e:
                findings.append(dict(k=k, kind="NEXT START BROKEN", call=call[:160], err=f"{type(e).__name__}: {e}"[:200]))
                break
    import collections
    c = collections.Counter((f["kind"], f["err"].split(":")[0]) for f in findings)
    print(json.dumps(findings[:80], indent=1))
    print(c.most_common())


if __name__ == "__main__":
    main()

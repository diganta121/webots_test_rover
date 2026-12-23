#!/usr/bin/env python3
"""The automatic check in Webots (headless, in a temporary copy of the world), driven through the dashboard API like a person would.

    python tools/autocheck_webots.py                                       # healthy rover: must propose nothing
    python tools/autocheck_webots.py --wrong imu.yaw_sign=-1 --expect imu.yaw_sign
    python tools/autocheck_webots.py --wrong camera.pitch_deg=9 --expect camera.pitch_deg

--wrong starts the rover with a wrong setting (= the fault). The Webots rover has no motor board: mixed-up motors and raw encoder counts are tested
in the fast simulator (tools/autocheck_eval.py). Exit code 0 = as expected."""
import argparse
import os
import sys

import yaml

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, ROOT)
sys.path.insert(0, os.path.join(ROOT, "tools"))
from autocheck_eval import lines  # noqa: E402
from autonomy.app import set_path  # noqa: E402
from webots_calib_check import Webots, place_in_front  # noqa: E402


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("--wrong", nargs="*", default=[], metavar="path=value")
    p.add_argument("--expect", nargs="*", default=[], metavar="path", help="settings that must be proposed, and nothing else")
    p.add_argument("--tag", type=int, default=1)
    p.add_argument("--dist", type=float, default=2.0)
    p.add_argument("--port", type=int, default=8791)
    p.add_argument("--protos", default=None)
    a = p.parse_args()
    ov = {"depth": {"enabled": True}, "vo": {"enabled": True}}
    for x in a.wrong:
        k, v = x.split("=", 1)
        set_path(ov, k, yaml.safe_load(v))
    wb = Webots("autocheck", overrides=ov, port=a.port, protos=a.protos).start()
    try:
        place_in_front(wb, a.tag, a.dist)
        seen = []

        def answer(text, opts):
            seen.append(text)
            print("asked:", text[:300], "->", opts[0], flush=True)
            return opts[0]
        step, fixes = wb.run_step("auto_check", answer)
        print(f"{step['status']} after {step['dur_s']} s: {step['msg']}\n{lines(step['data'].get('verdicts') or [])}\nproposed and kept: {fixes}")
        ok = set(fixes) == set(a.expect) and "Motor directions" in step["data"]["runs"][-1] and step["data"]["runs"][-1]["Motor directions"] == "ok"
        print("AS EXPECTED" if ok else f"NOT as expected (wanted {a.expect})")
        return 0 if ok else 1
    finally:
        wb.stop()


if __name__ == "__main__":
    sys.exit(main())

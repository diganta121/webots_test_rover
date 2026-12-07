"""A telemetry client that subscribes to the map-layer channels (path, obstacles, stvl, terrain) and prints what it measured: message sizes,
rates, and the voxel layer over time (count, age range). Used for the numbers in TELEMETRY.md / ROS_BRIDGE.md. Needs a rover or simulator
streaming (python tools/garage_stream.py). Not used by the rover.

  python tools/layers_probe.py --port 8770 --secs 120 --csv stvl_run.csv
"""
import argparse
import json
import os
import socket
import sys
import time
import zlib

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
from autonomy.telemetry import pack_json, read_frame  # noqa: E402


def probe(host, port, secs, channels, csv_path=None, quiet=False):
    """Read for `secs` wall seconds. Returns dict(channels={ch: dict(msgs, rate_hz, mean_bytes, max_bytes)}, stvl=[rows]). Sizes = the frame body
    as sent (JSON text or header + payload), no 4-byte length prefix."""
    s = socket.create_connection((host, port), timeout=10)
    s.sendall(pack_json(dict(cmd="subscribe", channels=list(channels))))
    stats, rows, pose = {}, [], None
    t0 = time.time()
    f = open(csv_path, "w", encoding="utf-8") if csv_path else None
    if f:
        f.write("wall_s,sim_t,n,total,age_min,age_max,age_mean,rover_x,rover_y\n")
    try:
        while time.time() - t0 < secs:
            h, p = read_frame(s)
            ch = h["ch"]
            size = len(json.dumps(h, separators=(",", ":"))) + (len(p) if p else 0)
            st = stats.setdefault(ch, dict(msgs=0, bytes=0, max_bytes=0))
            st["msgs"] += 1
            st["bytes"] += size
            st["max_bytes"] = max(st["max_bytes"], size)
            if ch == "state":
                pose = (h["st"].get("pose") or {})
            elif ch == "stvl":
                a = np.frombuffer(zlib.decompress(p), np.float32).reshape(-1, 4)
                age = a[:, 3]
                row = dict(wall_s=round(time.time() - t0, 2), sim_t=round(h["t_now"], 2), n=int(h["n"]), total=int(h["total"]),
                           age_min=round(float(age.min()), 2) if len(age) else None, age_max=round(float(age.max()), 2) if len(age) else None,
                           age_mean=round(float(age.mean()), 2) if len(age) else None, decay_s=h["decay_s"],
                           rover_x=pose.get("x") if pose else None, rover_y=pose.get("y") if pose else None, raw_bytes=int(len(a) * 16))
                rows.append(row)
                if f:
                    f.write(",".join(str(row[k]) for k in ("wall_s", "sim_t", "n", "total", "age_min", "age_max", "age_mean", "rover_x", "rover_y")) + "\n")
    except (ConnectionError, OSError):                                   # the rover / simulator ended: report what was read
        pass
    finally:
        s.close()
        if f:
            f.close()
    dur = time.time() - t0
    out = {ch: dict(msgs=v["msgs"], rate_hz=round(v["msgs"] / dur, 2), mean_bytes=v["bytes"] // max(v["msgs"], 1), max_bytes=v["max_bytes"])
           for ch, v in stats.items()}
    return dict(secs=round(dur, 1), channels=out, stvl=rows)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--host", default="127.0.0.1")
    ap.add_argument("--port", type=int, default=8770)
    ap.add_argument("--secs", type=float, default=60.0)
    ap.add_argument("--channels", default="state,path,obstacles,stvl,terrain")
    ap.add_argument("--csv", default=None, help="write the voxel layer's count / age per stvl message here")
    a = ap.parse_args()
    r = probe(a.host, a.port, a.secs, a.channels.split(","), a.csv)
    print(json.dumps(dict(secs=r["secs"], channels=r["channels"]), indent=1))
    rows = r["stvl"]
    if rows:
        print("stvl voxels: first %d, max %d, last %d; age max over the run %.1f s" % (rows[0]["n"], max(x["n"] for x in rows), rows[-1]["n"],
                                                                                    max(x["age_max"] or 0 for x in rows)))


if __name__ == "__main__":
    main()

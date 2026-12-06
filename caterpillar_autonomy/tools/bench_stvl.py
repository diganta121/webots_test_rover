"""ms per depth frame of the STVL (cloud -> clear + mark + decay -> layer mask) and of the mesh export, on simulated garage frames.
python tools/bench_stvl.py   (prints one line per image size)"""
import json
import os
import sys
import tempfile
import time

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
import tests  # noqa: F401,E402
from autonomy.config import load_config  # noqa: E402
from autonomy.lidar_proc import OccupancyGrid  # noqa: E402
from autonomy.sim.kinsim import KinSim  # noqa: E402
from autonomy.stvl import Stvl  # noqa: E402
from autonomy.terrain import mesh as M  # noqa: E402
from autonomy.terrain.cloud import cloud_for_frame  # noqa: E402
from tools.map_eval import garage_overrides  # noqa: E402


def main(n=60):
    out = {}
    for (w, h) in ((424, 240), (848, 480)):
        cfg = load_config(profile="webots", stage=6, overrides=garage_overrides(tempfile.mkdtemp(), True, False, extra={"stvl": {"enabled": True}}))
        sim = KinSim(cfg, seed=1, start=dict(x=1.0, y=1.0, yaw=0.0))
        s = Stvl(cfg)
        grid = OccupancyGrid(cfg)
        cl, mk, tot, lay = [], [], [], []
        t = 0.0
        for i in range(n):
            sim.x, sim.y, sim.yaw = 1.0 + 0.05 * i, 1.0 + 0.03 * i, 0.02 * i      # a slow drive through the west room
            fr = sim.render_depth(w, h)
            t += 0.1
            cloud, _ = cloud_for_frame(fr, cfg)
            t0 = time.perf_counter()
            s.update_depth(cloud, (sim.x, sim.y, sim.yaw), t)
            t1 = time.perf_counter()
            grid.set_stvl(s.layer_mask(grid))
            t2 = time.perf_counter()
            if i >= 5:
                cl.append(s.stats["ms_clear"]); mk.append(s.stats["ms_mark"]); tot.append((t1 - t0) * 1e3); lay.append((t2 - t1) * 1e3)
        t0 = time.perf_counter()
        vm = M.voxel_mesh(s.voxel_centres(), s.res)
        t_vox = (time.perf_counter() - t0) * 1e3
        out[f"{w}x{h}"] = dict(pts=len(cloud.pts), voxels=len(s), update_ms_p50=round(float(np.median(tot)), 2), update_ms_p95=round(float(np.percentile(tot, 95)), 2),
                               clear_ms=round(float(np.median(cl)), 2), mark_ms=round(float(np.median(mk)), 2), layer_ms=round(float(np.median(lay)), 2),
                               voxel_mesh_ms=round(t_vox, 1), voxel_mesh_tris=len(vm.f), ply_bytes=len(M.ply_bytes(vm)))
        print(w, h, json.dumps(out[f"{w}x{h}"]), flush=True)
    return out


if __name__ == "__main__":
    main()

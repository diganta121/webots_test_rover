"""Export a 3-D mesh (binary PLY and/or OBJ) from a saved map. Offline: never touches the rover.

  python tools/export_mesh.py --elevation data/elevation.npz --out garage          # heightfield from a saved ElevationMap
  python tools/export_mesh.py --grid data/arena_arena_garage --out garage_map      # the learned occupancy map extruded to --height m
  python tools/export_mesh.py --sim-garage --out sim_garage                        # map the simulated garage (LiDAR + depth + STVL), export the voxel surface and the map
Writes <out>.ply and <out>.obj (use --format ply|obj|both). Prints triangles, bytes and milliseconds.
"""
import argparse
import json
import os
import sys
import time
from types import SimpleNamespace

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
from autonomy.terrain import mesh as M  # noqa: E402


def _load_grid(path):
    p = os.path.join(path, "grid.npz") if os.path.isdir(path) else path
    try:
        d = np.load(p)
        return SimpleNamespace(L=np.asarray(d["L"], np.float32), res=float(d["res"]), ox=float(d["ox"]), oy=float(d["oy"]), nx=int(d["nx"]),
                               ny=int(d["ny"]), thresh=0.6)
    except Exception as e:                                   # noqa: BLE001
        raise SystemExit(f"cannot read the saved grid {p}: {e!r}")


def _load_elevation(path):
    from autonomy.terrain.elevation import ElevationMap
    try:
        with np.load(path, allow_pickle=False) as d:
            m = ElevationMap.blank(float(d["res"]), (float(d["ox"]), float(d["oy"])), (int(d["ny"]), int(d["nx"])))
            for k in ("h", "var", "n", "hmin", "hmax", "seen"):
                getattr(m, k)[:] = d[k]
        return m
    except Exception as e:                                   # noqa: BLE001
        raise SystemExit(f"cannot read the saved elevation map {path}: {e!r}")


def build(spec):
    """spec: dict(source=elevation|grid|sim, file=..., height=0.5, color=height) -> list of (suffix, Mesh)."""
    src = spec["source"]
    if src == "elevation":
        return [("", M.heightfield_mesh(_load_elevation(spec["file"]), color=spec.get("color", "height")))]
    if src == "grid":
        return [("", M.grid_mesh(_load_grid(spec["file"]), height_m=float(spec.get("height", 0.5)), include=("learned",)))]
    if src == "sim":
        from tools.map_eval import garage_overrides
        from tests.harness import run_mission
        import tempfile
        ov = garage_overrides(tempfile.mkdtemp(prefix="exp_mem_"), True, False, extra={"stvl": {"enabled": True, "decay_s": 0.0}})
        r = run_mission(6, seed=1, secs=float(spec.get("secs", 120)), start=dict(x=1.0, y=1.0, yaw=0.0), overrides=ov)
        c = r["core"]
        return [("_voxels", M.voxel_mesh(c.stvl.voxel_centres(), c.stvl.res, hmin=0.0, hmax=1.0)),
                ("_map", M.grid_mesh(c.grid, height_m=0.5, include=("learned",)))]
    raise SystemExit(f"unknown source {src!r}")


def export(spec, out, formats=("ply", "obj")):
    t0 = time.perf_counter()
    meshes = build(spec)
    info = dict(triangles=0, bytes=0, files=[])
    for suf, mesh in meshes:
        if mesh.empty:
            print(f"nothing to export for {suf or spec['source']} (empty map)")
        info["triangles"] += int(len(mesh.f))
        if "ply" in formats:
            info["bytes"] += M.write_ply(mesh, out + suf + ".ply")
            info["files"].append(out + suf + ".ply")
        if "obj" in formats:
            info["bytes"] += M.write_obj(mesh, out + suf + ".obj")
            info["files"].append(out + suf + ".obj")
    info["ms"] = round((time.perf_counter() - t0) * 1e3, 1)
    return info


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    g = ap.add_mutually_exclusive_group(required=True)
    g.add_argument("--elevation")
    g.add_argument("--grid")
    g.add_argument("--sim-garage", action="store_true")
    ap.add_argument("--out", required=True)
    ap.add_argument("--format", default="both", choices=["ply", "obj", "both"])
    ap.add_argument("--height", type=float, default=0.5)
    ap.add_argument("--color", default="height", choices=["height", "slope", "sigma", "flat"])
    a = ap.parse_args()
    spec = (dict(source="elevation", file=a.elevation, color=a.color) if a.elevation else
            dict(source="grid", file=a.grid, height=a.height) if a.grid else dict(source="sim"))
    print(json.dumps(export(spec, a.out, ("ply", "obj") if a.format == "both" else (a.format,))))


if __name__ == "__main__":
    main()

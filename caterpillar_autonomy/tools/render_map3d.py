#!/usr/bin/env python3
"""Render a PLY point cloud (RTAB-Map's rtabmap-export --cloud output) as a PNG: a top view (x-y, colour = height z) and an oblique 3-D
scatter, with the point count and the extents in the title.

    python tools/render_map3d.py map.ply out.png

The reader needs numpy only (ascii or binary_little_endian / binary_big_endian PLY; float / double / integer vertex properties; colour as
uchar red green blue, or a packed float / uint32 `rgb`). matplotlib is imported only when a PNG is drawn. The 3-D view is subsampled to
at most MAX_3D points (the top view uses every point).
"""
import argparse
import os
import sys

import numpy as np

MAX_3D = 60000                       # points drawn in the oblique view (fixed seed, so a re-render is the same picture)

PLY_TYPES = {                        # PLY scalar type -> numpy dtype (both spellings of each)
    "char": "i1", "int8": "i1", "uchar": "u1", "uint8": "u1",
    "short": "i2", "int16": "i2", "ushort": "u2", "uint16": "u2",
    "int": "i4", "int32": "i4", "uint": "u4", "uint32": "u4",
    "float": "f4", "float32": "f4", "double": "f8", "float64": "f8",
}


def _parse_header(fh):
    """Read the header from an open binary file. Returns (format, elements, data offset) where elements is a list of
    dict(name, count, props=[(name, type)], lists=[name]). Raises ValueError on anything else."""
    first = fh.readline().strip()
    if first != b"ply":
        raise ValueError("not a PLY file (no 'ply' magic)")
    fmt, elements = None, []
    while True:
        line = fh.readline()
        if not line:
            raise ValueError("PLY header ends before end_header")
        parts = line.decode("ascii", "replace").split()
        if not parts:
            continue
        if parts[0] == "format":
            fmt = parts[1]
        elif parts[0] == "element":
            elements.append(dict(name=parts[1], count=int(parts[2]), props=[], lists=[]))
        elif parts[0] == "property":
            if not elements:
                raise ValueError("PLY property before any element")
            if parts[1] == "list":
                elements[-1]["lists"].append(parts[-1])
            else:
                elements[-1]["props"].append((parts[-1], parts[1]))
        elif parts[0] == "end_header":
            return fmt, elements, fh.tell()
    # unreachable


def _vertex_element(elements):
    """The vertex element; it must come first among the elements that carry data (faces after it are not read)."""
    for el in elements:
        if el["name"] == "vertex":
            if el["lists"]:
                raise ValueError("vertex element with list properties is not supported")
            return el
        if el["name"] != "vertex" and el["count"] > 0:
            raise ValueError(f"element {el['name']!r} comes before the vertices: not supported")
    raise ValueError("PLY has no vertex element")


def _colors(names, cols):
    """(N, 3) uint8 colours from named columns, or None. cols: dict name -> array."""
    if all(c in cols for c in ("red", "green", "blue")):
        return np.stack([cols["red"], cols["green"], cols["blue"]], axis=1).astype(np.uint8)
    if "rgb" in cols:
        bits = np.asarray(cols["rgb"]).astype(np.float32).view(np.uint32)        # PCL convention: packed 0xRRGGBB
        return np.stack([(bits >> 16) & 255, (bits >> 8) & 255, bits & 255], axis=1).astype(np.uint8)
    return None


def read_ply(path):
    """Read the vertices of a PLY file. Returns dict(format, count (vertices in the header), xyz (N, 3) float64 with the non-finite
    rows removed, rgb (N, 3) uint8 or None, props (vertex property names)). Raises ValueError for an unsupported or broken file."""
    with open(path, "rb") as fh:
        fmt, elements, offset = _parse_header(fh)
        if fmt is None:
            raise ValueError("PLY header has no format line")
        v = _vertex_element(elements)
        names = [p[0] for p in v["props"]]
        for need in ("x", "y", "z"):
            if need not in names:
                raise ValueError(f"vertex element has no {need!r} property")
        n = v["count"]
        if fmt == "ascii":
            body = fh.read().decode("ascii", "replace").split("\n")
            rows = [line.split() for line in body[:n] if line.strip()]
            if len(rows) != n or any(len(r) < len(names) for r in rows):
                raise ValueError(f"ascii PLY: expected {n} vertex rows with {len(names)} values")
            data = np.array([[float(t) for t in r[:len(names)]] for r in rows], dtype=np.float64).reshape(n, len(names))
            cols = {name: data[:, i] for i, name in enumerate(names)}
        elif fmt in ("binary_little_endian", "binary_big_endian"):
            order = "<" if fmt == "binary_little_endian" else ">"
            dt = np.dtype([(name, order + PLY_TYPES[typ]) for name, typ in v["props"]])
            fh.seek(offset)
            raw = fh.read(dt.itemsize * n)
            if len(raw) != dt.itemsize * n:
                raise ValueError(f"binary PLY: {n} vertices expected, the file is short")
            arr = np.frombuffer(raw, dtype=dt, count=n)
            cols = {name: arr[name] for name in names}
        else:
            raise ValueError(f"unsupported PLY format {fmt!r}")
    xyz = np.stack([np.asarray(cols["x"], dtype=np.float64), np.asarray(cols["y"], dtype=np.float64),
                    np.asarray(cols["z"], dtype=np.float64)], axis=1)
    keep = np.all(np.isfinite(xyz), axis=1)
    rgb = _colors(names, cols)
    return dict(format=fmt, count=n, xyz=xyz[keep], rgb=None if rgb is None else rgb[keep], props=names)


def render(cloud, png, title_extra=""):
    """Draw the top view and the oblique view of read_ply()'s dict into the PNG file `png`. Returns the number of points drawn in the 3-D
    view. Raises ValueError for an empty cloud."""
    xyz = cloud["xyz"]
    if len(xyz) == 0:
        raise ValueError("the cloud has no finite points to draw")
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    mn, mx = xyz.min(axis=0), xyz.max(axis=0)
    title = (f"{len(xyz)} points, x {mn[0]:.2f}..{mx[0]:.2f} m, y {mn[1]:.2f}..{mx[1]:.2f} m, z {mn[2]:.2f}..{mx[2]:.2f} m"
             + (f"\n{title_extra}" if title_extra else ""))
    sub = xyz
    if len(xyz) > MAX_3D:
        idx = np.random.default_rng(0).choice(len(xyz), MAX_3D, replace=False)
        sub = xyz[idx]
    fig = plt.figure(figsize=(12, 5.5))
    ax2 = fig.add_subplot(1, 2, 1)
    sc = ax2.scatter(xyz[:, 0], xyz[:, 1], c=xyz[:, 2], s=0.5, cmap="viridis", linewidths=0)
    fig.colorbar(sc, ax=ax2, label="height z (m)")
    ax2.set_xlabel("x (m)")
    ax2.set_ylabel("y (m)")
    ax2.set_aspect("equal")
    ax2.set_title("top view")
    ax3 = fig.add_subplot(1, 2, 2, projection="3d")
    ax3.scatter(sub[:, 0], sub[:, 1], sub[:, 2], c=sub[:, 2], s=0.5, cmap="viridis", linewidths=0, depthshade=False)
    ax3.view_init(elev=35, azim=-60)
    ax3.set_xlabel("x")
    ax3.set_ylabel("y")
    ax3.set_zlabel("z")
    ax3.set_title(f"oblique view ({len(sub)} points drawn)")
    fig.suptitle(title, fontsize=9)
    fig.tight_layout()
    fig.savefig(png, dpi=100)
    plt.close(fig)
    return len(sub)


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("ply", help="input PLY (ascii or binary)")
    ap.add_argument("png", help="output PNG")
    a = ap.parse_args(argv)
    cloud = read_ply(a.ply)
    n = render(cloud, a.png, os.path.basename(a.ply))
    print(f"{len(cloud['xyz'])} points -> {a.png} ({n} in the oblique view)")
    return 0


if __name__ == "__main__":
    sys.exit(main())

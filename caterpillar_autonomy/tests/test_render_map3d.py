"""tools/render_map3d.py: the PLY reader (ascii, binary little endian, packed rgb, non-finite rows) and the PNG renderer. numpy + matplotlib only,
no ROS, no Webots. python -m unittest tests.test_render_map3d -v"""
import os
import struct
import sys
import tempfile
import unittest

import numpy as np

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(ROOT, "tools"))
import render_map3d as R  # noqa: E402

ASCII = """ply
format ascii 1.0
element vertex 3
property float x
property float y
property float z
property uchar red
property uchar green
property uchar blue
end_header
0 0 0 255 0 0
1 0 0.5 0 255 0
0 2 1.0 0 0 255
"""


def binary_ply(points, colors=None, fmt="binary_little_endian"):
    props = "property float x\nproperty float y\nproperty float z\n"
    if colors is not None:
        props += "property uchar red\nproperty uchar green\nproperty uchar blue\n"
    head = f"ply\nformat {fmt} 1.0\nelement vertex {len(points)}\n{props}end_header\n".encode("ascii")
    body = bytearray()
    for i, p in enumerate(points):
        body += struct.pack("<fff", *p)
        if colors is not None:
            body += struct.pack("<BBB", *colors[i])
    return head + bytes(body)


class ReadPlyTests(unittest.TestCase):
    def setUp(self):
        self.dir = tempfile.mkdtemp(prefix="render_map3d_")

    def write(self, name, data):
        path = os.path.join(self.dir, name)
        with open(path, "wb") as fh:
            fh.write(data if isinstance(data, bytes) else data.encode("ascii"))
        return path

    def test_ascii_with_colour(self):
        cloud = R.read_ply(self.write("a.ply", ASCII))
        self.assertEqual(cloud["format"], "ascii")
        self.assertEqual(cloud["count"], 3)
        self.assertEqual(cloud["xyz"].shape, (3, 3))
        np.testing.assert_allclose(cloud["xyz"][2], [0, 2, 1.0])
        self.assertEqual(cloud["rgb"][0].tolist(), [255, 0, 0])

    def test_binary_little_endian_without_colour(self):
        pts = [(0.0, 0.0, 0.0), (1.5, -2.0, 0.25)]
        cloud = R.read_ply(self.write("b.ply", binary_ply(pts)))
        self.assertIsNone(cloud["rgb"])
        np.testing.assert_allclose(cloud["xyz"], np.array(pts, dtype=float), atol=1e-6)

    def test_binary_with_colour(self):
        pts = [(0.0, 1.0, 2.0), (3.0, 4.0, 5.0)]
        cols = [(10, 20, 30), (200, 100, 0)]
        cloud = R.read_ply(self.write("c.ply", binary_ply(pts, cols)))
        self.assertEqual(cloud["rgb"].tolist(), [[10, 20, 30], [200, 100, 0]])

    def test_packed_rgb_float(self):
        head = ("ply\nformat ascii 1.0\nelement vertex 1\nproperty float x\nproperty float y\nproperty float z\n"
                "property float rgb\nend_header\n")
        packed = struct.unpack("<f", struct.pack("<I", (12 << 16) | (34 << 8) | 56))[0]
        cloud = R.read_ply(self.write("d.ply", head + f"1 2 3 {packed!r}\n"))
        self.assertEqual(cloud["rgb"][0].tolist(), [12, 34, 56])

    def test_non_finite_rows_are_dropped(self):
        text = ASCII.replace("1 0 0.5", "nan 0 0.5")
        cloud = R.read_ply(self.write("e.ply", text))
        self.assertEqual(len(cloud["xyz"]), 2)

    def test_not_a_ply_and_short_binary_raise(self):
        with self.assertRaises(ValueError):
            R.read_ply(self.write("f.ply", "hello\n"))
        short = binary_ply([(0.0, 0.0, 0.0), (1.0, 1.0, 1.0)])[:-4]
        with self.assertRaises(ValueError):
            R.read_ply(self.write("g.ply", short))


class RenderTests(unittest.TestCase):
    def test_renders_png_for_ascii_and_binary(self):
        d = tempfile.mkdtemp(prefix="render_map3d_png_")
        ply_a = os.path.join(d, "a.ply")
        with open(ply_a, "w", encoding="ascii") as fh:
            fh.write(ASCII)
        ply_b = os.path.join(d, "b.ply")
        with open(ply_b, "wb") as fh:
            fh.write(binary_ply([(x * 0.1, y * 0.1, 0.05 * (x + y)) for x in range(20) for y in range(20)]))
        for src, name in ((ply_a, "a.png"), (ply_b, "b.png")):
            out = os.path.join(d, name)
            R.main([src, out])
            self.assertTrue(os.path.getsize(out) > 1000, name)
            with open(out, "rb") as fh:
                self.assertEqual(fh.read(8), b"\x89PNG\r\n\x1a\n")

    def test_empty_cloud_raises(self):
        with self.assertRaises(ValueError):
            R.render({"xyz": np.zeros((0, 3))}, os.path.join(tempfile.mkdtemp(), "x.png"))


if __name__ == "__main__":
    unittest.main()

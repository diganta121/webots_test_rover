"""tools/make_gazebo_world.py: the CAC 2027 arena for Gazebo. Checks the generated files without Gazebo: XML, rules, frames, mesh."""
import copy
import math
import os
import re
import tempfile
import unittest
import xml.etree.ElementTree as ET

import numpy as np

from tools import make_gazebo_world as G


def read(path, mode="r"):
    with open(path, mode, **({} if "b" in mode else {"encoding": "utf-8"})) as f:
        return f.read()


def spec():
    s = G.load_spec()
    s["terrain"]["resolution_m"] = 0.1                       # fast
    return s


class LayoutRuleTests(unittest.TestCase):
    def test_the_drawing_layout_obeys_the_rules(self):
        s = spec()
        errors, _ = G.validate(s, s["obstacles"])
        self.assertEqual(errors, [])
        kinds = [o["kind"] for o in s["obstacles"]]
        self.assertGreaterEqual(kinds.count("rock"), 3)
        self.assertGreaterEqual(kinds.count("crater"), 3)

    def test_rule_violations_are_errors(self):
        s = spec()
        base = copy.deepcopy(s["obstacles"])

        def errs(extra=None, drop=None):
            obs = [o for o in base if not (drop and o["kind"] == drop)] + (extra or [])
            return G.validate(s, obs)[0]
        self.assertTrue(any("start zone" in e for e in errs([dict(kind="rock", x=1.0, y=1.0, d=0.3)])))
        self.assertTrue(any("start zone" in e for e in errs([dict(kind="crater", x=2.1, y=1.9, d=0.5)])))      # overlaps the zone edge
        self.assertTrue(any("outside the arena" in e for e in errs([dict(kind="rock", x=8.95, y=2.0, d=0.3)])))
        self.assertTrue(any("diameter" in e for e in errs([dict(kind="rock", x=5.0, y=2.5, d=0.6)])))
        self.assertTrue(any("diameter" in e for e in errs([dict(kind="crater", x=5.0, y=2.5, d=0.8)])))
        self.assertTrue(any("kind" in e for e in errs([dict(kind="sofa", x=5.0, y=2.5, d=0.3)])))
        self.assertTrue(any("at least" in e for e in errs(drop="crater")))
        self.assertTrue(any("at least" in e for e in errs(drop="rock")))

    def test_tag_rules(self):
        s = spec()
        self.assertEqual(G.validate_tags(s), [])
        big = copy.deepcopy(s)
        big["tags"]["size_m"] = 0.40
        self.assertTrue(any("limit" in e for e in G.validate_tags(big)))
        tall = copy.deepcopy(s)
        tall["tags"]["center_z"] = 0.55
        self.assertTrue(any("top" in e for e in G.validate_tags(tall)))
        away = copy.deepcopy(s)
        away["tags"]["items"][0]["x"] = 5.0
        self.assertTrue(any("start zone" in e for e in G.validate_tags(away)))
        dup = copy.deepcopy(s)
        dup["tags"]["items"][1]["id"] = 0
        self.assertTrue(any("duplicate" in e for e in G.validate_tags(dup)))

    def test_circle_rect_distance(self):
        rect = (0.0, 0.0, 2.0, 2.0)
        self.assertEqual(G.circle_rect_distance(1.0, 1.0, rect), 0.0)
        self.assertAlmostEqual(G.circle_rect_distance(3.0, 1.0, rect), 1.0)
        self.assertAlmostEqual(G.circle_rect_distance(3.0, 3.0, rect), math.sqrt(2))


class RandomLayoutTests(unittest.TestCase):
    def test_many_seeds_are_valid_and_spaced(self):
        s = spec()
        gap = s["random"]["min_gap_m"]
        for seed in range(25):
            obs = G.random_layout(s, seed)
            errors, warnings = G.validate(s, obs, check_gap=True)
            self.assertEqual(errors, [], f"seed {seed}")
            self.assertEqual(warnings, [], f"seed {seed}")
            for i, a in enumerate(obs):
                for b in obs[i + 1:]:
                    self.assertGreaterEqual(G.edge_gap(a, b), gap - 1e-9)
            for o in obs:
                for zone in s["random"]["clear_zones"]:
                    self.assertGreaterEqual(G.circle_rect_distance(o["x"], o["y"], G.rect_of(s["zones"][zone])), o["d"] / 2)

    def test_same_seed_same_layout_different_seed_differs(self):
        s = spec()
        self.assertEqual(G.random_layout(s, 3), G.random_layout(s, 3))
        self.assertNotEqual(G.random_layout(s, 3), G.random_layout(s, 4))

    def test_counts_follow_the_config(self):
        s = spec()
        obs = G.random_layout(s, 1)
        self.assertEqual(sum(o["kind"] == "rock" for o in obs), s["random"]["n_rocks"])
        self.assertEqual(sum(o["kind"] == "crater" for o in obs), s["random"]["n_craters"])

    def test_impossible_request_is_a_clear_error_not_a_hang(self):
        s = spec()
        s["random"]["n_rocks"] = 200
        s["random"]["max_tries"] = 500
        with self.assertRaises(ValueError):
            G.random_layout(s, 0)


class FrameTests(unittest.TestCase):
    def test_layout_heading_to_internal_yaw(self):
        self.assertAlmostEqual(G.yaw_from_layout_heading(0.0), 0.0)
        self.assertAlmostEqual(G.yaw_from_layout_heading(90.0), -math.pi / 2)       # south on the drawing = -y in the y-up frame
        self.assertAlmostEqual(abs(G.yaw_from_layout_heading(180.0)), math.pi)


class TerrainTests(unittest.TestCase):
    def test_craters_are_real_depressions(self):
        s = spec()
        s["terrain"]["resolution_m"] = 0.05
        crater = dict(kind="crater", x=4.0, y=2.0, d=0.5)                   # layout frame; centre in the y-up frame is (4, 3)
        xs, ys, Z = G.build_heightfield(s, [crater])
        depth = s["terrain"]["crater_depth_m"]
        i, j = int(np.argmin(abs(xs - 4.0))), int(np.argmin(abs(ys - 3.0)))
        self.assertAlmostEqual(Z[j, i], -depth, places=3)
        self.assertEqual(Z[0, 0], 0.0)
        self.assertAlmostEqual(Z.min(), -depth, places=3)
        i_rim = int(np.argmin(abs(xs - (4.0 + 0.25))))
        self.assertAlmostEqual(Z[j, i_rim], 0.0, places=3)
        self.assertEqual(int((Z < -1e-6).sum()) > 0, True)

    def test_crater_profile_is_smooth_and_bounded(self):
        self.assertEqual(G.crater_depth_at(0.3, 0.25, 0.15), 0.0)
        self.assertAlmostEqual(G.crater_depth_at(0.0, 0.25, 0.15), -0.15)
        vals = [G.crater_depth_at(r / 100.0, 0.25, 0.15) for r in range(0, 26)]
        self.assertTrue(all(b >= a - 1e-12 for a, b in zip(vals, vals[1:])))     # rises monotonically from the centre to the rim

    def test_no_craters_means_flat(self):
        s = spec()
        _, _, Z = G.build_heightfield(s, [])
        self.assertEqual(float(abs(Z).max()), 0.0)


class GeneratedFilesTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.tmp = tempfile.mkdtemp(prefix="cat_gz_")
        cls.spec = spec()
        cls.res = G.generate(cls.spec, cls.tmp)
        cls.world_dir = os.path.join(cls.tmp, "worlds")
        cls.root = ET.parse(os.path.join(cls.world_dir, "cac2027_arena.sdf")).getroot()

    def models(self):
        return {m.get("name"): m for m in self.root.iter("model")}

    def test_generation_succeeded_and_wrote_everything(self):
        self.assertEqual(self.res["errors"], [])
        for p in self.res["paths"]:
            self.assertTrue(os.path.getsize(p) > 0, p)

    def test_sdf_is_well_formed_and_complete(self):
        self.assertEqual(self.root.tag, "sdf")
        self.assertEqual(self.root.get("version"), "1.10")
        names = set(self.models())
        self.assertTrue({"sand_terrain", "sand_base", "frame", "tag_0", "tag_1", "tag_2"} <= names)
        self.assertEqual(sum(1 for n in names if n.startswith("rock_")), 9)
        plugins = {p.get("filename") for p in self.root.iter("plugin")}
        self.assertTrue({"gz-sim-physics-system", "gz-sim-sensors-system", "gz-sim-imu-system"} <= plugins)
        self.assertTrue(all(m.find("static").text == "true" for m in self.root.iter("model")))

    def test_referenced_files_exist(self):
        uris = [e.text for tag in ("uri", "albedo_map") for e in self.root.iter(tag)]
        self.assertTrue(uris)
        for u in uris:
            self.assertTrue(os.path.exists(os.path.normpath(os.path.join(self.world_dir, u))), u)

    def test_rocks_are_in_the_y_up_frame_and_sit_in_the_sand(self):
        H = G.arena_size(self.spec)[1]
        rocks = [o for o in self.spec["obstacles"] if o["kind"] == "rock"]
        got = []
        for k in range(9):
            m = self.models()[f"rock_{k}"]
            x, y, z = (float(v) for v in m.find("pose").text.split()[:3])
            r = float(m.find(".//radius").text)
            got.append((x, y, round(r * 2, 3)))
            self.assertAlmostEqual(z, r * (1 - self.spec["rocks"]["embed_frac"]), places=3)
            self.assertLess(z, r)                                          # partly buried
        want = [(o["x"], H - o["y"], o["d"]) for o in rocks]
        for w in want:
            self.assertTrue(any(abs(g[0] - w[0]) < 1e-3 and abs(g[1] - w[1]) < 1e-3 and abs(g[2] - w[2]) < 2e-3 for g in got), w)

    def test_tags_face_the_right_way_and_stand_upright(self):
        """Model frame check: local +z must be the facing direction, local +y must be world up (texture up = world up)."""
        H = G.arena_size(self.spec)[1]
        for it in self.spec["tags"]["items"]:
            m = self.models()[f"tag_{it['id']}"]
            x, y, z, roll, pitch, yaw = (float(v) for v in m.find("pose").text.split())
            Rx = np.array([[1, 0, 0], [0, math.cos(roll), -math.sin(roll)], [0, math.sin(roll), math.cos(roll)]])
            Ry = np.array([[math.cos(pitch), 0, math.sin(pitch)], [0, 1, 0], [-math.sin(pitch), 0, math.cos(pitch)]])
            Rz = np.array([[math.cos(yaw), -math.sin(yaw), 0], [math.sin(yaw), math.cos(yaw), 0], [0, 0, 1]])
            R = Rz @ Ry @ Rx                                                # SDF rpy: fixed-axis, yaw last
            face = R @ np.array([0, 0, 1.0])
            up = R @ np.array([0, 1.0, 0])
            want = G.yaw_from_layout_heading(it["facing_deg"])
            self.assertAlmostEqual(face[0], math.cos(want), places=6)
            self.assertAlmostEqual(face[1], math.sin(want), places=6)
            self.assertAlmostEqual(face[2], 0.0, places=6)
            self.assertAlmostEqual(up[2], 1.0, places=6)
            self.assertAlmostEqual(x, it["x"], places=3)
            self.assertAlmostEqual(y, H - it["y"], places=3)
            self.assertAlmostEqual(z, self.spec["tags"]["center_z"], places=3)

    def test_tags_are_inside_the_start_zone_and_within_the_limits(self):
        H = G.arena_size(self.spec)[1]
        sx, sy, sw, sh = G.rect_of(self.spec["zones"]["start"])
        for it in self.spec["tags"]["items"]:
            m = self.models()[f"tag_{it['id']}"]
            x, y, z = (float(v) for v in m.find("pose").text.split()[:3])
            self.assertTrue(sx <= x <= sx + sw and (H - sy - sh) <= y <= (H - sy), it)
            plate = max(float(e.text.split()[0]) for e in m.iter("size") if e.text and len(e.text.split()) == 3)
            self.assertLessEqual(z + plate / 2, self.spec["rules"]["tag_max_height_m"] + 1e-6)

    def test_walls_surround_the_arena_just_outside(self):
        W, H = G.arena_size(self.spec)
        frame = self.models()["frame"]
        centres = {c.get("name"): [float(v) for v in c.find("pose").text.split()[:3]] for c in frame.iter("collision")}
        self.assertLess(centres["west_col"][0], 0)
        self.assertGreater(centres["east_col"][0], W)
        self.assertLess(centres["south_col"][1], 0)
        self.assertGreater(centres["north_col"][1], H)

    def test_tag_textures_decode_as_apriltag_36h11(self):
        import cv2
        det = cv2.aruco.ArucoDetector(cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_APRILTAG_36h11), cv2.aruco.DetectorParameters())
        for it in self.spec["tags"]["items"]:
            img = cv2.imread(os.path.join(self.tmp, "media", f"tag36h11_{it['id']}.png"))
            img = cv2.copyMakeBorder(img, 60, 60, 60, 60, cv2.BORDER_CONSTANT, value=(255, 255, 255))      # the plate's quiet zone
            _, ids, _ = det.detectMarkers(img)
            self.assertEqual(ids.ravel().tolist(), [it["id"]])

    def test_mesh_is_a_valid_collada_z_up_surface(self):
        text = read(os.path.join(self.tmp, "media", "terrain.dae"))
        root = ET.fromstring(text.split("\n", 1)[1])
        ns = {"c": "http://www.collada.org/2005/11/COLLADASchema"}
        self.assertEqual(root.find("c:asset/c:up_axis", ns).text, "Z_UP")
        pos = np.array(root.find(".//c:source[@id='pos']/c:float_array", ns).text.split(), float).reshape(-1, 3)
        nrm = np.array(root.find(".//c:source[@id='nrm']/c:float_array", ns).text.split(), float).reshape(-1, 3)
        uv = np.array(root.find(".//c:source[@id='uv']/c:float_array", ns).text.split(), float).reshape(-1, 2)
        idx = np.array(root.find(".//c:triangles/c:p", ns).text.split(), int).reshape(-1, 3)
        self.assertEqual(len(pos), len(nrm))
        self.assertEqual(len(pos), len(uv))
        self.assertTrue(idx.min() >= 0 and idx.max() < len(pos))
        W, H = G.arena_size(self.spec)
        self.assertAlmostEqual(pos[:, 0].min(), 0.0)
        self.assertAlmostEqual(pos[:, 0].max(), W, places=3)
        self.assertAlmostEqual(pos[:, 1].max(), H, places=3)
        self.assertTrue((nrm[:, 2] > 0).all())                                          # all normals point up
        self.assertLessEqual(pos[:, 2].max(), 1e-9)
        depth = self.spec["terrain"]["crater_depth_m"]
        self.assertLess(pos[:, 2].min(), -0.8 * depth)                                  # the coarse test grid may miss the exact centre
        self.assertGreaterEqual(pos[:, 2].min(), -depth - 1e-9)
        a, b, c = (pos[idx[:, k]] for k in range(3))
        self.assertTrue((np.cross(b - a, c - a)[:, 2] >= -1e-9).all())                  # counter-clockwise seen from above
        self.assertEqual(self.res["mesh"]["triangles"], len(idx))

    def test_craters_in_the_layout_are_in_the_mesh_at_the_mirrored_position(self):
        text = read(os.path.join(self.tmp, "media", "terrain.dae"))
        root = ET.fromstring(text.split("\n", 1)[1])
        ns = {"c": "http://www.collada.org/2005/11/COLLADASchema"}
        pos = np.array(root.find(".//c:source[@id='pos']/c:float_array", ns).text.split(), float).reshape(-1, 3)
        H = G.arena_size(self.spec)[1]
        for c in (o for o in self.spec["obstacles"] if o["kind"] == "crater"):
            d = np.hypot(pos[:, 0] - c["x"], pos[:, 1] - (H - c["y"]))
            self.assertLess(pos[d.argmin(), 2], -0.5 * self.spec["terrain"]["crater_depth_m"], c)


class OptionsTests(unittest.TestCase):
    def test_walls_can_be_switched_off(self):
        s = spec()
        s["walls"]["enabled"] = False
        names = {m.get("name") for m in ET.fromstring(G.build_sdf(s, s["obstacles"])).iter("model")}
        self.assertNotIn("frame", names)

    def test_no_textures_needs_no_opencv_files(self):
        s = spec()
        with tempfile.TemporaryDirectory() as d:
            res = G.generate(s, d, textures=False)
            self.assertEqual(res["errors"], [])
            self.assertFalse(os.path.exists(os.path.join(d, "media", "terrain_zones.png")))
            self.assertNotIn("terrain_zones.png", read(os.path.join(d, "media", "terrain.dae")))

    def test_rule_breaking_layout_writes_nothing(self):
        s = spec()
        s["obstacles"].append(dict(kind="rock", x=1.0, y=1.0, d=0.3))
        with tempfile.TemporaryDirectory() as d:
            res = G.generate(s, d)
            self.assertTrue(res["errors"])
            self.assertEqual(os.listdir(d), [])

    def test_texture_size_must_fit_the_tag_grid(self):
        s = spec()
        s["tags"]["texture_px"] = 401
        with tempfile.TemporaryDirectory() as d, self.assertRaises(ValueError):
            G.generate(s, d)

    def test_seeded_world_is_reproducible(self):
        s = spec()
        with tempfile.TemporaryDirectory() as a, tempfile.TemporaryDirectory() as b:
            G.generate(copy.deepcopy(s), a, seed=5, textures=False)
            G.generate(copy.deepcopy(s), b, seed=5, textures=False)
            for rel in ("worlds/cac2027_arena.sdf", "media/terrain.dae"):
                self.assertEqual(read(os.path.join(a, rel), "rb"), read(os.path.join(b, rel), "rb"))

    def test_committed_default_world_matches_the_generator(self):
        """gazebo/worlds/cac2027_arena.sdf is the committed output of `python tools/make_gazebo_world.py`: regenerate it after editing
        arena_2027.yaml or the generator."""
        s = G.load_spec()
        committed = os.path.join(G.ROOT, "gazebo", "worlds", "cac2027_arena.sdf")
        self.assertTrue(os.path.exists(committed), "run: python tools/make_gazebo_world.py")
        now = G.build_sdf(s, s["obstacles"])
        self.assertEqual(re.sub(r"\s+", " ", read(committed)), re.sub(r"\s+", " ", now))


if __name__ == "__main__":
    unittest.main()

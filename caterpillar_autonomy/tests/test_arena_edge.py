"""2026 arena edge: clear acrylic walls (the LiDAR sees through them), a raised platform, spectators outside (autonomy/arena_edge.py,
depth.edges, the simulator's sim.walls / platform_h_m / spectators)."""
import math
import os
import sys
import unittest

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
import tests  # noqa: F401,E402
import numpy as np  # noqa: E402

from autonomy.arena_edge import ArenaEdge  # noqa: E402
from autonomy.config import load_config  # noqa: E402
from tests.harness import test_overrides  # noqa: E402


def _cfg(stage=5, **sim):
    ov = test_overrides(None, False)
    ov["sim"] = dict(ov["sim"], **sim)
    return load_config(profile="webots", stage=stage, overrides=ov)


def _east(cfg):
    a = cfg["sim"]["arena"]
    return a["cx"] + a["w"] / 2, a["cy"]


class FenceTests(unittest.TestCase):
    def test_virtual_wall_points_sit_on_the_wall_moved_in_by_the_pose_uncertainty(self):
        cfg = _cfg()
        e = ArenaEdge(cfg)
        xe, yc = _east(cfg)
        pose = (xe - 1.0, yc, 0.0)                                       # 1 m from the east wall, facing it
        pts = e.fence_points(pose, 0.0)
        ahead = pts[(np.abs(pts[:, 1]) < 0.3) & (pts[:, 0] > 0)]
        self.assertAlmostEqual(float(ahead[:, 0].min()), 1.0, delta=0.01)
        pts = e.fence_points(pose, 0.1)                                  # sigma_k 1 x 0.1 m
        ahead = pts[(np.abs(pts[:, 1]) < 0.3) & (pts[:, 0] > 0)]
        self.assertAlmostEqual(float(ahead[:, 0].min()), 0.9, delta=0.01)
        self.assertEqual(len(e.fence_points(pose, 5.0)), 0)               # lost pose: no invented walls

    def test_far_from_every_wall_there_are_no_fence_points(self):
        cfg = _cfg()
        a = cfg["sim"]["arena"]
        self.assertEqual(len(ArenaEdge(cfg).fence_points((a["cx"], a["cy"], 0.3), 0.05, reach=1.5)), 0)

    def test_outside_filter_keeps_the_wall_and_drops_what_is_well_beyond_it(self):
        cfg = _cfg()
        e = ArenaEdge(cfg)
        xe, yc = _east(cfg)
        pose = (xe - 1.0, yc, 0.0)
        keep = e.inside_robot(np.array([[0.5, 0.0], [1.0, 0.2], [1.2, 0.0], [2.0, 0.0]]), pose, 0.05)
        self.assertEqual(keep.tolist(), [True, True, True, False])      # wall at 1.0, +0.3 margin +2 sigma: 2.0 is a spectator


class SimulatedEdgeTests(unittest.TestCase):
    def _sim(self, **kw):
        from autonomy.sim.kinsim import SimIO
        cfg = _cfg(**kw)
        xe, yc = _east(cfg)
        return cfg, SimIO(cfg, seed=1, start=dict(x=xe - 1.3, y=yc, yaw=0.0))

    def test_acrylic_walls_let_the_lidar_see_people_behind_them(self):
        cfg, io = self._sim(walls="acrylic", spectators=12)
        xe, _ = _east(cfg)
        far = []
        for _ in range(10):
            sc = io.sim.lidar_scan()
            far.append(int((sc.xy[:, 0] > 1.3 + 0.2).sum()))            # robot frame: beyond the east wall (1.3 m ahead)
            io.advance(0.1)
        cfg2, io2 = self._sim(walls="solid", spectators=12)
        self.assertEqual(int((io2.sim.lidar_scan().xy[:, 0] > 1.3 + 0.2).sum()), 0)
        self.assertGreater(max(far), 0)

    def test_depth_camera_sees_the_platform_drop_and_places_it_no_further_than_the_edge(self):
        from autonomy.depth import DepthProcessor
        for H, expect in ((0.0, False), (0.5, True)):
            cfg, io = self._sim(walls="acrylic", platform_h_m=H)
            cfg["depth"]["enabled"] = True
            res = DepthProcessor(cfg).process(io.sim.render_depth())
            self.assertEqual(bool(len(res.edges)), expect, f"platform {H} m")
            if expect:
                d = float(np.hypot(res.edges[:, 0], res.edges[:, 1]).min())
                front = 1.3 - cfg["depth"]["x_m"] * 0                        # edge 1.3 m ahead of the robot origin
                self.assertLess(d, front + 0.15)                               # never placed beyond the real edge (+ one cell)
                self.assertGreater(d, 0.3)


class SafetyLayerTests(unittest.TestCase):
    """The protection itself: the safety supervisor stops a forward command at the virtual wall / the depth drop-off.
    (An end-to-end 'drive at the wall' run did not bite: the planner and the arrival logic already keep the rover off a wall it KNOWS
    about, and the tags fixed a 0.6 m start error within 6 s. The real danger is a pose error far from the tags; tools/fuzz_core.py
    --gen 2 explores that.)"""

    def _cmd(self, extras, stage=4, v=0.3):
        from autonomy.safety import SafetySupervisor
        from autonomy.types import DriveCommand, SensorFrame
        cfg = _cfg(stage=stage)
        sf = SafetySupervisor(cfg)
        for name, pts in extras.items():
            sf.set_extra(name, 10.0, pts)
        out = None
        for k in range(40):                                              # let the ramps settle
            out = sf.filter(10.0 + k * 0.05, 0.05, DriveCommand(v=v, w=0.0), SensorFrame(t=10.0 + k * 0.05))
            for name, pts in extras.items():
                sf.set_extra(name, 10.0 + k * 0.05, pts)
        return out, sf.info

    def test_forward_stops_at_the_virtual_wall_without_a_lidar(self):
        cfg = _cfg(stage=4)
        xe, yc = _east(cfg)
        half = cfg["robot"]["length_m"] / 2
        near = ArenaEdge(cfg).fence_points((xe - half - 0.05, yc, 0.0), 0.05, half_len=half)     # shifted wall AT the bumper
        out, info = self._cmd({"fence": near})
        self.assertEqual(out.v, 0.0, info)
        inside = ArenaEdge(cfg).fence_points((xe - half + 0.1, yc, 0.0), 0.0, half_len=half)     # already 0.1 m over it (pose moved)
        self.assertEqual(self._cmd({"fence": inside})[0].v, 0.0)
        back = self._cmd({"fence": inside}, v=-0.2)[0]                    # backing away from it is allowed
        self.assertLess(back.v, -0.1)
        mid = ArenaEdge(cfg).fence_points((xe - half - 0.3, yc, 0.0), 0.0, half_len=half)       # 0.3 m to go: slowed, not stopped
        out, info = self._cmd({"fence": mid})
        self.assertLess(out.v, 0.3, info)
        self.assertEqual(info["limit"], "speed reduced for clearance")
        far = ArenaEdge(cfg).fence_points((xe - half - 2.5, yc, 0.0), 0.05, half_len=half)
        out, info = self._cmd({"fence": far})
        self.assertGreater(out.v, 0.2, info)

    def test_forward_stops_at_a_depth_drop_off(self):
        cfg = _cfg(stage=4)
        half = cfg["robot"]["length_m"] / 2
        edge = np.array([[half + 0.05, y] for y in np.linspace(-0.4, 0.4, 9)])
        out, info = self._cmd({"edge": edge})
        self.assertEqual(out.v, 0.0, info)


class SpectatorTests(unittest.TestCase):
    """People standing outside a raised platform: their feet are below / hidden by the rim, so the floor projection put them just
    INSIDE the walls as obstacles (found with the simulator: 10 'person' obstacles along the walls). They must not be mapped."""

    def _people(self, filt, H=0.6, secs=60):
        from autonomy.core import AutonomyCore
        from autonomy.sim.kinsim import SimIO
        ov = test_overrides(None, False)
        ov["mission"] = {"tour": [0, 1, 2], "mode": "tour"}
        ov["sim"] = dict(ov["sim"], walls="acrylic", spectators=10, platform_h_m=H)
        ov["yolo"] = {"enabled": True}
        ov["arena_edge"] = {"walls": "acrylic"} if filt else {"walls": "acrylic", "people_band_m": 0.0, "outside_margin_m": 50.0}
        cfg = load_config(profile="webots", stage=6, overrides=ov)
        io = SimIO(cfg, seed=4)
        core = AutonomyCore(cfg)
        core.start(0.0)
        for _ in range(int(secs / 0.05)):
            io.advance(0.05)
            io.apply(core.step(io.read_frame()))
        n = len([o for o in core.obstacles.items if o.get("label") == "person"])
        core.close()
        return n

    def test_spectators_outside_the_platform_are_not_mapped(self):
        self.assertEqual(self._people(True), 0)

    def test_control_without_the_filter_they_are(self):
        self.assertGreater(self._people(False), 0)

    def test_a_person_really_inside_the_arena_is_mapped_as_dynamic_and_expires(self):
        """The hall-floor projection must not hide someone standing on the arena floor: still a dynamic obstacle, forgotten after dynamic_ttl_s."""
        from autonomy.core import AutonomyCore
        from autonomy.sim.kinsim import SimIO
        ov = test_overrides(None, False)
        ov["mission"] = {"tour": [0], "mode": "tour"}
        ov["sim"] = dict(ov["sim"], walls="acrylic", spectators=0, platform_h_m=0.6)
        ov["yolo"] = {"enabled": True, "dynamic": True}   # the simulated detector is the primary model: people are dynamic like the "objects" model
        ov["arena_edge"] = {"walls": "acrylic"}
        cfg = load_config(profile="webots", stage=6, overrides=ov)
        io = SimIO(cfg, seed=4)
        core = AutonomyCore(cfg)
        core.start(0.0)
        sim = io.sim if hasattr(io, "sim") else io
        ahead = 1.6                                             # in view, hall-floor projection about twice as far: still inside the walls
        sim.spectators = [dict(x=sim.x + ahead * math.cos(sim.yaw), y=sim.y + ahead * math.sin(sim.yaw), r=0.22, h=1.7, vx=0.0, vy=0.0)]
        people = lambda: [o for o in core.obstacles.items if o.get("label") == "person"]   # noqa: E731
        seen = 0
        for _ in range(int(4.0 / 0.05)):
            io.advance(0.05)
            io.apply(core.step(io.read_frame()))
            seen = max(seen, len(people()))
        self.assertGreater(seen, 0, "a person standing inside the arena was dropped as a spectator")
        self.assertTrue(all(o.get("dyn") for o in people()))
        sim.spectators = []
        for _ in range(int((cfg["yolo"]["dynamic_ttl_s"] + 3.0) / 0.05)):
            io.advance(0.05)
            io.apply(core.step(io.read_frame()))
        n = len(people())
        core.close()
        self.assertEqual(n, 0, "a dynamic person must expire after dynamic_ttl_s")


if __name__ == "__main__":
    unittest.main()

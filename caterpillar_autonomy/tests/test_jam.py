"""Jam detection (autonomy/jam.py), the driven-ground retreat and the jam ladder of recovery.py (docs/PLAN_ROCKS.md Task 2).
Depth pictures are rendered by a small ray caster (floor, walls, rocks, a person), 53 x 30 like the Webots camera."""
import copy
import math
import os
import sys
import unittest
from types import SimpleNamespace

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
import tests  # noqa: F401,E402
from tests import IsolatedTest  # noqa: E402
from autonomy import navigator as nv  # noqa: E402
from autonomy.config import load_config  # noqa: E402
from autonomy.jam import DrivenGround, JamWatch  # noqa: E402
from tests.harness import front_of_cfg  # noqa: E402
from tests.test_recovery import TOUR, _loop  # noqa: E402

W, H, FX = 53, 30, 27.926
CAM = dict(x_m=0.0, y_m=0.0, z_m=0.6, pitch_deg=12.0)


def render(pose, rocks=(), walls=((0, 4.0),), people=()):
    """Depth picture (H, W) metres seen from pose (x, y, yaw). rocks / people: (x, y, r, height); walls: (axis 0 = x, 1 = y, value)."""
    x0, y0, yaw = pose
    ph = math.radians(CAM["pitch_deg"])
    u, v = np.meshgrid(np.arange(W), np.arange(H))
    dx_c, dy_c = (u - (W - 1) / 2.0) / FX, (v - (H - 1) / 2.0) / FX
    fwd, left, up = np.cos(ph) - dy_c * np.sin(ph), -dx_c, -np.sin(ph) - dy_c * np.cos(ph)
    dwx, dwy = np.cos(yaw) * fwd - np.sin(yaw) * left, np.sin(yaw) * fwd + np.cos(yaw) * left
    best = np.full(u.shape, np.inf)
    with np.errstate(divide="ignore", invalid="ignore"):
        t = -CAM["z_m"] / up
        best = np.where((up < 0) & (t > 0), t, best)
        for axis, val in walls:
            d, p = (dwx, x0) if axis == 0 else (dwy, y0)
            t = (val - p) / d
            hit = (t > 0) & (CAM["z_m"] + up * t > 0)
            best = np.where(hit & (t < best), t, best)
        for cx, cy, r, h in list(rocks) + list(people):
            a = dwx ** 2 + dwy ** 2
            b = 2 * (dwx * (x0 - cx) + dwy * (y0 - cy))
            c0 = (x0 - cx) ** 2 + (y0 - cy) ** 2 - r * r
            disc = b * b - 4 * a * c0
            t = (-b - np.sqrt(np.where(disc >= 0, disc, np.nan))) / (2 * a)
            hit = (t > 0) & (CAM["z_m"] + up * t > 0) & (CAM["z_m"] + up * t < h)
            best = np.where(hit & (t < best), t, best)
    best[(best < 0.3) | (best > 6.0)] = 0.0
    best[~np.isfinite(best)] = 0.0
    return best.astype(np.float32)


ROCKS = [(1.6, 0.5, 0.1, 0.12), (2.3, -0.6, 0.1, 0.12), (3.0, 0.2, 0.12, 0.14), (1.2, -0.9, 0.1, 0.12)]


def make_jam(cfg=None):
    own, cfg = cfg is not None, copy.deepcopy(cfg or load_config())
    if not own:
        cfg["jam"]["enabled"] = True          # off in robot.yaml (its replay test failed): these tests are about the detector itself
    cfg["depth"].update(CAM)
    return cfg, JamWatch(cfg)


def drive(jam, secs, v=0.2, w=0.0, frac=1.0, rocks=ROCKS, walls=((0, 4.0), (1, 1.5), (1, -1.5)), person=None, dt=0.05, every=0.5,
          pose=(0.0, 0.0, 0.0)):
    """Command (v, w) for secs; the rover really moves `frac` of it. Returns (alarm time or None, final pose, truth moved / commanded)."""
    x, y, yaw = pose
    t0 = getattr(jam, "test_clock", 0.0)                         # the clock goes on over several calls on one watch
    t, next_pic, alarm, moved = t0, t0, None, 0.0
    while t < t0 + secs:
        jam.command(v, w, dt)
        x += frac * v * dt * math.cos(yaw)
        y += frac * v * dt * math.sin(yaw)
        yaw += frac * w * dt
        moved += frac * abs(v) * dt
        t += dt
        if t >= next_pic:
            next_pic += every
            people = [] if person is None else [(person[0] + person[2] * (t - t0), person[1] + person[3] * (t - t0), 0.2, 1.7)]
            fr = SimpleNamespace(depth=render((x, y, yaw), rocks, walls, people), fx=FX, fy=FX, cx=(W - 1) / 2.0, cy=(H - 1) / 2.0)
            msg = jam.depth(fr, yaw, t)
            if msg and alarm is None:
                alarm = t
    jam.test_clock = t
    return alarm, (x, y, yaw), moved


class Detector(IsolatedTest):
    def test_spinning_wheels_with_a_fixed_picture_is_an_alarm(self):
        _, jam = make_jam()
        alarm, _, _ = drive(jam, 12.0, v=0.2, frac=0.0)
        self.assertIsNotNone(alarm)
        self.assertLess(alarm, 6.0)
        self.assertTrue(jam.jammed)
        self.assertIn("stood still", jam.text)

    def test_a_creeping_jam_is_found(self):
        _, jam = make_jam()
        alarm, _, _ = drive(jam, 14.0, v=0.03, frac=0.0)           # 0.36 m in 12 s: only the variable spacing reaches min_cmd_m
        self.assertIsNotNone(alarm)

    def test_normal_driving_is_never_an_alarm(self):
        for v, frac in ((0.2, 1.0), (0.2, 0.7), (0.08, 1.0), (0.2, 1.3)):
            _, jam = make_jam()
            alarm, _, _ = drive(jam, 14.0, v=v, frac=frac, pose=(-0.5, 0.0, 0.0))
            self.assertIsNone(alarm, (v, frac))

    def test_driving_a_curve_is_not_an_alarm(self):
        _, jam = make_jam()
        alarm, _, _ = drive(jam, 14.0, v=0.2, w=0.25, pose=(-0.5, -0.6, 0.0))
        self.assertIsNone(alarm)

    def test_pure_turning_is_not_a_jam(self):
        _, jam = make_jam()
        alarm, _, _ = drive(jam, 10.0, v=0.0, w=0.5)
        self.assertIsNone(alarm)

    def test_an_empty_flat_floor_is_undecided_both_ways(self):
        for frac in (1.0, 0.0):
            _, jam = make_jam()
            alarm, _, _ = drive(jam, 12.0, v=0.2, frac=frac, rocks=[], walls=())
            self.assertIsNone(alarm, frac)

    def test_a_person_walking_by_is_not_an_alarm_while_driving(self):
        _, jam = make_jam()
        alarm, _, _ = drive(jam, 12.0, v=0.2, person=(2.5, 1.2, 0.0, -0.25), pose=(-0.5, 0.0, 0.0))
        self.assertIsNone(alarm)

    def test_a_held_rover_commands_nothing_and_so_is_no_jam(self):
        _, jam = make_jam()
        alarm, _, _ = drive(jam, 20.0, v=0.0, frac=0.0)
        self.assertIsNone(alarm)

    def test_off_without_the_block(self):
        cfg = copy.deepcopy(load_config())
        del cfg["jam"]
        jam = JamWatch(cfg)
        self.assertFalse(jam.enabled)
        self.assertIsNone(drive(jam, 8.0, frac=0.0)[0])

    def test_it_is_free_again_when_it_moves(self):
        _, jam = make_jam()
        _, pose, _ = drive(jam, 8.0, v=0.2, frac=0.0)
        self.assertTrue(jam.jammed)
        drive(jam, 6.0, v=0.2, frac=1.0, pose=pose)
        self.assertFalse(jam.jammed)

    def test_displacement_measures_the_retreat(self):
        _, jam = make_jam()
        pose = (0.0, 0.0, 0.0)
        drive(jam, 1.0, v=0.0, frac=0.0)
        jam.mark()
        _, pose, _ = drive(jam, 3.0, v=-0.1, frac=1.0, pose=pose)
        moved = jam.displacement()
        self.assertIsNotNone(moved)
        self.assertAlmostEqual(moved, -0.3, delta=0.08)


class Ground(IsolatedTest):
    cfg = None

    def setUp(self):
        super().setUp()
        if Ground.cfg is None:
            Ground.cfg = load_config()
        self.g = DrivenGround(self.cfg)

    def run_arc(self, length, curvature=0.0, start=(0.0, 0.0, 0.0), step=0.02):
        x, y, yaw = start
        for _ in range(int(length / step)):
            yaw += curvature * step
            x += step * math.cos(yaw)
            y += step * math.sin(yaw)
            self.g.add((x, y, yaw))
        return x, y, yaw

    def test_straight_track_gives_a_straight_retreat(self):
        pose = self.run_arc(1.2)
        self.assertTrue(math.isinf(self.g.retreat(pose, 0.35, [])))

    def test_a_curve_driven_in_is_the_curve_driven_out(self):
        pose = self.run_arc(1.4, curvature=1.0)               # radius 1 m, to the left
        r = self.g.retreat(pose, 0.35, [])
        self.assertIsNotNone(r)
        self.assertAlmostEqual(r, 1.0, delta=0.15)
        pose = DrivenGround(self.cfg)
        self.g = pose
        end = self.run_arc(1.4, curvature=-1.0)
        self.assertAlmostEqual(self.g.retreat(end, 0.35, []), -1.0, delta=0.15)

    def test_refused_when_the_track_is_shorter_than_the_retreat(self):
        pose = self.run_arc(0.2)
        self.assertIsNone(self.g.retreat(pose, 0.35, []))

    def test_refused_off_the_driven_ground(self):
        self.run_arc(1.2)
        self.assertIsNone(self.g.retreat((1.2, 0.8, 0.0), 0.35, []))             # the pose is a metre beside the track
        self.assertIsNone(self.g.retreat((1.2, 0.0, math.radians(70)), 0.35, []))    # turned: the swept area is mostly new floor

    def test_refused_with_a_known_rock_behind(self):
        pose = self.run_arc(1.2)
        self.assertIsNone(self.g.retreat(pose, 0.35, np.array([[-0.45, 0.0]])))    # robot frame: right behind the tail
        self.assertTrue(math.isinf(self.g.retreat(pose, 0.35, np.array([[-0.45, 0.8]]))))     # far to the side: not in the way

    def test_a_rock_touching_the_nose_does_not_prevent_leaving_it(self):
        pose = self.run_arc(1.2)
        nose = np.array([[self.cfg["robot"]["length_m"] / 2.0 + 0.005, 0.0]])
        self.assertTrue(math.isinf(self.g.retreat(pose, 0.35, nose)))

    def test_nothing_without_a_trail(self):
        self.assertIsNone(DrivenGround(self.cfg).retreat((0, 0, 0), 0.35, []))


class Ladder(IsolatedTest):
    _forced = None

    def run_forced(self, jam_at, no_path_at=4.0):
        if Ladder._forced is None:                       # one simulator run answers the three tests that look at it
            Ladder._forced = self._run_forced(jam_at, no_path_at)
        return Ladder._forced

    def _run_forced(self, jam_at, no_path_at, driven=False, secs=150, dist=3.0):
        st = dict(sent=False, np=False, fwd=[], back=[], note=0)

        def hook(i, t, core, io):
            if driven:                                   # what the core hook will do: the fused pose of every cycle goes into the driven ground
                if not hasattr(core, "driven") or core.driven is None:
                    core.driven = DrivenGround(core.cfg)
                if not (core.mission.recovery.active and core.mission.recovery.kind == "jam"):
                    core.driven.add(core.ekf.x[:3])
            rec = core.mission.recovery
            if rec.active and rec.kind == "jam":
                st["fwd"].append(rec._v)
                st["back"].append(rec._v)
            if no_path_at is None:                       # no recovery before it: the rover just drives (GOTO) and jams
                if not st["sent"] and t > jam_at and core.mission.state == "GOTO":
                    st["sent"] = True
                    core.mission.fault("jam: forced by the test", t, kind="jam")
                return
            if t > no_path_at and not st["np"] and core.mission.state == "GOTO" and core.nav.mode not in nv.END_MODES and core.nav.mode != nv.IDLE:
                st["np"] = True
                core.nav._go(nv.NO_PATH, "forced by the test")
            if st["np"] and not st["sent"] and t > jam_at and rec.active:
                st["sent"] = True
                core.mission.fault("jam: forced by the test", t, kind="jam")
        core, io, log = _loop(secs, front_of_cfg(1, dist), overrides=TOUR, hook=hook, stage=4)
        return core, st

    def test_a_jam_interrupts_a_running_recovery_and_the_tour_goes_on(self):
        core, st = self.run_forced(jam_at=4.2)
        rec = core.mission.recovery
        self.assertTrue(st["sent"])
        self.assertEqual(rec.by_kind.get("jam"), 1, rec.history)
        self.assertTrue(any("interrupts the running no_path" in h for h in rec.history), rec.history)
        self.assertEqual(core.mission.state, "DONE", core.mission.reason)

    def test_no_driving_forward_instead_and_no_target_skipped(self):
        core, st = self.run_forced(jam_at=4.2)
        self.assertTrue(st["fwd"], "the jam ladder never ran")
        self.assertLessEqual(max(st["fwd"]), 1e-6, "the jam ladder must never command forward motion")
        self.assertFalse(any("skipping" in h for h in core.mission.recovery.history), core.mission.recovery.history)

    def test_without_driven_ground_the_retreat_is_refused_and_it_turns_instead(self):
        core, st = self.run_forced(jam_at=4.2)
        hist = " | ".join(core.mission.recovery.history)
        self.assertIn("not backing", hist)
        self.assertIn("turn away done", hist)

    def test_retreat_over_the_driven_track_is_backwards_only(self):
        core, st = self._run_forced(jam_at=9.0, no_path_at=None, driven=True, secs=60, dist=6.5)
        hist = " | ".join(core.mission.recovery.history)
        self.assertTrue(st["sent"], hist)
        self.assertTrue(any(v < -0.01 for v in st["back"]), "it never reversed: " + hist)
        self.assertLessEqual(max(st["fwd"]), 1e-6)
        self.assertNotIn("not backing", hist)

    def test_a_jam_in_a_state_that_moves_on_purpose_is_not_a_fault(self):
        from autonomy.recovery import Recovery
        ms = SimpleNamespace(running=True, state="EXC_ADVANCE", GOTO="GOTO", RECOVER="RECOVER")
        rec = Recovery(load_config(), ms)
        self.assertTrue(rec.engage("jam", "x", 1.0))
        self.assertFalse(rec.active)


class SafetyStillDecides(IsolatedTest):
    def test_the_retreat_is_stopped_by_something_behind(self):
        from autonomy.safety import SafetySupervisor
        from autonomy.types import DriveCommand
        cfg = load_config()
        cfg["features"]["lidar"] = False
        sup = SafetySupervisor(cfg)
        sup.set_extra("depth", 0.0, np.array([[-cfg["robot"]["length_m"] / 2.0 - 0.04, -0.02], [-cfg["robot"]["length_m"] / 2.0 - 0.04, 0.02]]))
        fr = SimpleNamespace(estop=False, manual=False, link_ok=True)
        out = sup.filter(0.0, 0.05, DriveCommand(v=-0.1, w=0.0, retrace=False), fr)
        self.assertEqual(sup.info["limit"], "obstacle behind")
        self.assertEqual(out.v, 0.0)


if __name__ == "__main__":
    unittest.main()

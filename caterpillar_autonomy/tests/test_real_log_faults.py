"""Faults found in the real rover logs of 2026-12-22. python -m unittest tests.test_real_log_faults -v"""
import math
import unittest
from types import SimpleNamespace as NS

import numpy as np

from autonomy.arena_edge import ArenaEdge
from autonomy.config import load_config
from autonomy.recovery import Recovery
from autonomy.safety import SafetySupervisor
from autonomy.types import DriveCommand, SensorFrame


def cfg(**over):
    return load_config(profile="hardware", stage=6, overrides=dict({"features": {"lidar": False}, "competition": {"no_walls": False}}, **over))


def drive(s, pts, v=0.0, w=0.0, n=30, src="depth"):
    out = None
    for k in range(n):
        t = 10.0 + 0.05 * k
        s.set_extra(src, t, np.asarray(pts, float).reshape(-1, 2))
        out = s.filter(t, 0.05, DriveCommand(v=v, w=w), SensorFrame(t=t, link_ok=True))
    return out


class VirtualWall(unittest.TestCase):
    """pose (0.4, 4.9) in a 9 x 5 m arena file, nothing real within 1.5 m: 311 x 'pivot blocked', 49 x 'obstacle ahead' in 100 s."""

    def fence(self, c, pose, std=0.03, edge=None):
        e = edge or ArenaEdge(c)
        e.give_way(pose, std)
        return e, e.fence_points(pose, std, half_len=c["robot"]["length_m"] / 2, give=e.give)

    def setUp(self):
        self.c = cfg(sim={"arena": {"w": 9.0, "h": 5.0, "cx": 4.5, "cy": 2.5}}, robot={"width_m": 0.45})      # the width these poses were chosen for

    def test_the_rover_can_turn_and_leave_when_the_position_is_inside_the_wall(self):
        for pose in ((0.4, 4.9, math.radians(-36)), (0.2, 5.0, math.radians(-26)), (2.4, -0.1, math.radians(97))):
            _, pts = self.fence(self.c, pose)
            for w in (0.4, -0.4):
                s = SafetySupervisor(self.c)
                self.assertGreater(abs(drive(s, pts, w=w, src="fence").w), 0.3, f"{pose} {w} {s.info}")
        _, pts = self.fence(self.c, (0.4, 4.9, math.radians(-90)))                        # heading back in
        self.assertGreater(drive(SafetySupervisor(self.c), pts, v=0.1, src="fence").v, 0.05)

    def test_with_the_real_width_it_is_never_trapped(self):
        """CAD width 0.51 m: as wide as long, facing the wall it is "in" the corners could not come round either way."""
        c = cfg(sim={"arena": {"w": 9.0, "h": 5.0, "cx": 4.5, "cy": 2.5}})
        self.assertEqual(c["robot"]["width_m"], 0.51)

        def sup(e):
            s = SafetySupervisor(c)
            s.in_fence = e.inside
            return s
        for x, y, inward in ((4.0, 4.9, -90), (4.0, 0.1, 90), (0.1, 2.5, 0), (8.9, 2.5, 180), (2.4, -0.1, 90), (0.4, 4.9, -45), (0.2, 5.0, -45)):
            for deg in range(-180, 180, 12):
                e, pts = self.fence(c, (x, y, math.radians(deg)))
                for w in (0.4, -0.4):
                    self.assertGreater(abs(drive(sup(e), pts, w=w, src="fence").w), 0.3, f"trapped at {(x, y, deg)}")
            e, pts = self.fence(c, (x, y, math.radians(inward)))
            self.assertGreater(drive(sup(e), pts, v=0.1, src="fence").v, 0.05, f"cannot leave {(x, y)}")
            e, pts = self.fence(c, (x, y, math.radians(inward + 180)))
            self.assertEqual(drive(sup(e), pts, v=0.15, src="fence").v, drive(SafetySupervisor(c), pts, v=0.15, src="fence").v)      # further out: as before
            rock = np.array([[0.25, 0.30], [0.27, 0.31], [0.24, 0.32]])                 # something the camera sees still stops the turn
            s = sup(e)
            self.assertEqual(drive(s, rock, w=0.4).w, 0.0)
        e, _ = self.fence(c, (4.0, 4.70, math.radians(90)))                              # near a wall, not in it: the wall counts
        self.assertFalse(e.inside)

    def test_driving_further_out_stays_blocked_and_does_not_push_the_wall(self):
        e, pose = ArenaEdge(self.c), [4.0, 4.9, math.radians(90)]
        s = SafetySupervisor(self.c)
        for _ in range(200):
            _, pts = self.fence(self.c, pose, edge=e)
            pose[1] += 0.05 * drive(s, pts, v=0.15, n=1, src="fence").v
        self.assertLess(pose[1], 4.93)
        self.assertEqual(s.info["source"], "fence")

    def test_the_wall_is_back_after_leaving_and_normal_walls_are_unchanged(self):
        e, _ = self.fence(self.c, (4.0, 4.9, 0.0))
        self.assertGreater(e.give[3], 0.2)
        e, pts = self.fence(self.c, (4.0, 3.5, 0.0), edge=e)
        self.assertEqual(e.give, [0.0] * 4)
        np.testing.assert_allclose(pts, ArenaEdge(self.c).fence_points((4.0, 3.5, 0.0), 0.03, half_len=0.25))
        y = 3.5                                                                         # driving at a wall from inside: stops before it as before
        s = SafetySupervisor(self.c)
        for _ in range(600):
            _, pts = self.fence(self.c, (4.0, y, math.radians(90)), edge=e)
            y += 0.05 * drive(s, pts, v=0.15, n=1, src="fence").v
        self.assertLess(y + 0.25, 5.0 - 0.03 - 0.07)


class TurnCheck(unittest.TestCase):
    def setUp(self):
        self.c = cfg(robot={"width_m": 0.45})                                       # the rocks below are placed around this body
        self.s = SafetySupervisor(self.c)

    def w(self, pts, w):
        self.s = SafetySupervisor(self.c)
        return drive(self.s, pts, w=w).w

    def test_a_rock_near_one_corner_blocks_only_the_turn_towards_it(self):
        rock = [[0.25, 0.27], [0.27, 0.28], [0.24, 0.29]]                               # front left, 4 cm outside the body
        self.assertEqual(self.w(rock, 0.4), 0.0)
        self.assertEqual((self.s.info["limit"], self.s.info["source"]), ("pivot blocked", "depth"))
        self.assertLess(self.w(rock, -0.4), -0.3)
        beside = [[0.02, 0.29], [0.0, 0.30], [-0.02, 0.29]]                             # beside the middle: the corners come round either way
        rear = [[-0.24, 0.29], [-0.25, 0.28], [-0.26, 0.28]]
        self.assertEqual(self.w(rear, -0.4), 0.0)
        self.assertGreater(abs(self.w(rear, 0.4)), 0.0)
        self.assertGreater(abs(self.w(beside, 0.4)), 0.0)                               # room for some degrees ...

    def test_a_long_turn_never_touches_anything(self):
        """Turn on the spot next to random rocks, both ways, with the 0.3 s delay of the real rover: the body never comes closer than 1 cm."""
        rng = np.random.default_rng(3)
        turned = 0
        for _ in range(150):
            a, r = rng.uniform(-math.pi, math.pi), rng.uniform(0.25, 0.42)
            p = np.array([[r * math.cos(a), r * math.sin(a)]]) + rng.normal(0, 0.01, (4, 2))
            if self.s._gap(p, 0.0) < 0.04:
                continue
            for sg in (1, -1):
                s, th, q = SafetySupervisor(self.c), 0.0, [0.0] * 6
                for k in range(160):
                    c, n = math.cos(th), math.sin(th)
                    pts = np.stack([c * p[:, 0] + n * p[:, 1], -n * p[:, 0] + c * p[:, 1]], 1)
                    self.assertGreater(s._gap(pts, 0.0), 0.01)
                    s.set_extra("depth", 0.05 * k, pts)
                    q.append(s.filter(0.05 * k, 0.05, DriveCommand(w=0.5 * sg), SensorFrame(t=0.05 * k, link_ok=True)).w)
                    th += 0.05 * q.pop(0)
                turned += abs(th) > 0.1
        self.assertGreater(turned, 60)


class ReviewFindings(unittest.TestCase):
    def test_a_point_inside_the_body_does_not_hide_a_real_obstacle(self):
        s = SafetySupervisor(cfg())
        L, W = s.rb["length_m"] / 2, s.rb["width_m"] / 2
        real = np.array([[L + 0.05, -W + 0.02]])
        self.assertFalse(s._turn_clear(real, 0.4))
        self.assertFalse(s._turn_clear(np.vstack([real, [[-0.6 * L, 0.6 * W]]]), 0.4))

    def test_the_virtual_wall_comes_back_when_the_position_is_corrected(self):
        c = cfg()
        e = ArenaEdge(c)
        r, hl, m = e.rect(), c["robot"]["length_m"] / 2, c["safety"]["margin_m"] + 0.01
        d = float(e.c.get("wall_margin_m", 0.0)) + e._shift(0.05)
        y = 0.5 * (r[2] + r[3])
        e.give_way((r[1] + 1.0, y, 0.0), 0.05)
        self.assertGreater(e.give[1], 1.0)
        e.give_way((r[1] - hl - d - 0.02, y, 0.0), 0.05)          # a tag put the bumper 2 cm before the virtual wall
        self.assertAlmostEqual(e.give[1], m - 0.02, places=3)


class RefusedTurns(unittest.TestCase):
    """The log: 'look around: spinning up to 360 deg' ... 20 s of 'pivot blocked' ... 'no marker seen in a full lap'. The wheels never turned."""

    def recovery(self, allowed):
        c = cfg()
        core = NS(safety=NS(info=dict(limit="", source="fence")), stall_t=0.0)
        nav = NS(_turn_pwm=lambda: None, guard=NS(exceeded=False, turned=0.0, cap=99.0), kind="point", target="w:x")
        m = NS(nav=nav, zone=NS(active=False), cfg=c)
        r = Recovery(c, m)
        r.core, r.log, notes = core, (lambda msg, *a, **k: notes.append(msg)), []
        self.turned = self.moved = self.t = 0.0

        def run(gen, limit=60.0):
            r.c, r.t = NS(dt=0.05, dth=0.0, ds=0.0, measured=False, blocked=False, obs=[], grid=None, pose=None), 0.0
            try:
                cmd = next(gen)
                while self.t < limit:
                    v, w = cmd[0], cmd[1]
                    ok = allowed(v, w, self)
                    self.t += 0.05
                    v, w = (v, w) if ok else (0.0, 0.0)
                    self.turned += w * 0.05
                    self.moved += v * 0.05
                    core.safety.info["limit"] = "" if ok else ("pivot blocked" if abs(cmd[0]) < 1e-3 else "obstacle ahead")
                    r.c = NS(dt=0.05, dth=w * 0.05, ds=v * 0.05, measured=False, blocked=not ok, obs=[], grid=None, pose=None)
                    r.t = self.t
                    cmd = next(gen)
            except StopIteration as e:
                return e.value
            return "still running"
        return r, run, notes

    def test_a_refused_lap_ends_quickly_and_says_so(self):
        r, run, notes = self.recovery(lambda v, w, s: v == 0 and w == 0)
        self.assertFalse(run(r._look_around()))
        self.assertLess(self.t, 8.0)
        self.assertFalse(any("full lap" in n for n in notes), notes)
        self.assertTrue(any("wall in the arena file" in n for n in notes), notes)

    def test_the_other_way_is_used(self):
        r, run, _ = self.recovery(lambda v, w, s: w <= 0)
        run(r._look_around())
        self.assertLess(self.turned, -math.radians(300))

    def test_room_after_a_short_move(self):
        r, run, _ = self.recovery(lambda v, w, s: abs(w) < 1e-6 or s.moved > 0.15)
        run(r._look_around())
        self.assertGreater(abs(self.turned), math.radians(300))


FWD = (0, 0, 27, -27)          # counts per 20 ms of FL FR RL RR while the rover drove forward (motor_lines.txt: about 1345 counts/s, front wheels 0)


def core(**over):
    from autonomy.core import AutonomyCore
    c = AutonomyCore(cfg(**over))
    c.said = []
    old = c._event
    c._event = lambda msg, *a, **k: (c.said.append(msg), old(msg, *a, **k))[1]
    c.ekf.reset(2.0, 2.0, 0.0) if hasattr(c.ekf, "reset") else None
    return c


def feed(c, n, step, v=0.0, w=0.0, vo=None, t0=0.0, raw=(0, 0, 17189, -41146), cpr=None):
    """n control steps of 20 ms with the encoder lines of the motor board. Returns (sum ds, sum dth, last raw, last t)."""
    raw, S, H, t = list(raw), 0.0, 0.0, t0
    for k in range(n):
        t += 0.02
        raw = [a + b for a, b in zip(raw, step)]
        f = SensorFrame(t=t, link_ok=True)
        f.aux["enc"] = dict(state="ok" if cpr else "uncalibrated", note="encoders.counts_per_rev is not set (CALIBRATE)", raw=tuple(raw))
        if cpr:
            f.wheels = tuple(x * 2 * math.pi / cpr for x in raw)
            f.wheel_pos = ((f.wheels[0] + f.wheels[2]) / 2, (f.wheels[1] + f.wheels[3]) / 2)
        if vo is not None:
            c._vo_new = dict(ok=True, speed=vo, dx=vo * 0.02, dy=0.0, dth=0.0, inliers=50, n=60, ratio=0.9, reason="ok", _fresh=True, t=t, t_prev=t - 0.02)
            if c.vo is not None:
                c.vo.last, c.vo.prev_t = c._vo_new, t
        c.v_prev, c.w_prev = v, w
        ds, dth, *_ = c._odometry(f, 0.02, t)
        S, H = S + ds, H + dth
    return S, H, raw, t


class Encoders(unittest.TestCase):
    def test_dead_front_encoders_are_reported_without_a_calibration(self):
        c = core()
        feed(c, 200, FWD, v=0.15)
        st, why = c.enc_state()
        self.assertEqual(st, "NOT USED")
        for word in ("counts_per_rev", "front-left encoder dead", "front-right encoder dead", "rear-right counts down"):
            self.assertIn(word, why)
        self.assertTrue(any("front-left encoder dead" in m for m in c.said))
        self.assertNotIn("rear-left", why)

    def test_the_rear_wheels_alone_measure_the_drive_once_calibrated(self):
        cpr = 2000.0                                          # any number: the test only checks that the two rear wheels are used the right way round
        c = core()
        feed(c, 200, FWD, v=0.15, cpr=cpr)                    # finds the dead ones and the direction
        _, _, raw, t = feed(c, 1, FWD, v=0.15, cpr=cpr, t0=4.0, raw=(0, 0, 17189 + 5400, -41146 - 5400))
        ds, dth, *_ = feed(c, 100, FWD, v=0.15, cpr=cpr, t0=t, raw=raw)
        want = 2700 / cpr * 2 * math.pi * c.cfg["robot"]["wheel_radius_m"]
        self.assertAlmostEqual(ds, want, delta=0.02 * want)
        self.assertLess(abs(dth), 0.02)
        self.assertIn("used the other way round", c.health.reason)

    def test_healthy_wheels_stay_ok(self):
        c = core()
        feed(c, 300, (27, 27, 27, 27), v=0.15, cpr=2000.0)
        self.assertEqual(c.enc_state(), ("OK", ""))
        feed(c, 100, (-20, 20, -20, 20), w=0.5, cpr=2000.0, t0=6.0, raw=(8100, 8100, 25289, -33046))
        self.assertEqual(c.enc_state()[0], "OK")


class StandingStill(unittest.TestCase):
    """13:24:44 - 13:25:20: mission stopped, no DRIVE sent, no counts, and the position went to (-6.1, 10.9): the camera saw up to 4.2 m/s."""

    VO = {"features": {"lidar": False, "vo": True}, "vo": {"use_for_odometry": True}}

    def test_carrying_the_rover_does_not_drive_the_position_and_is_reported(self):
        c = core(**self.VO)
        _, _, raw, t = feed(c, 50, (0, 0, 0, 0))
        ds, dth, *_ = feed(c, 250, (0, 0, 0, 0), vo=0.5, t0=t, raw=raw)
        self.assertEqual((ds, dth), (0.0, 0.0))
        self.assertTrue(any("moved by hand" in m for m in c.said), c.said)

    def test_the_first_counts_after_a_stop_are_driving_again(self):
        c = core(**self.VO)
        _, _, raw, t = feed(c, 50, (0, 0, 0, 0))
        ds, *_ = feed(c, 100, FWD, v=0.15, vo=0.15, t0=t, raw=raw)
        self.assertAlmostEqual(ds, 0.3, delta=0.05)

    def test_an_impossible_camera_speed_is_not_a_measurement(self):
        from autonomy.vo import GroundVO
        self.assertEqual(float(cfg()["vo"].get("max_speed_mps", 1.0)), 1.0)
        self.assertTrue(hasattr(GroundVO, "_mount"))

    def test_driving_faster_than_commanded_brakes_earlier(self):
        c = core(**self.VO)
        feed(c, 200, FWD, v=0.15, vo=0.34)
        self.assertGreater(c.safety.speed_ratio, 2.0)
        self.assertTrue(any("full_pwm_speed_mps" in m for m in c.said))
        wall = [[0.25 + 0.2, y] for y in np.arange(-0.2, 0.21, 0.02)]
        slow = drive(c.safety, wall, v=0.15).v
        self.assertLess(slow, 0.75 * drive(SafetySupervisor(cfg()), wall, v=0.15).v)


class FirstLook(RefusedTurns):
    """Zone mission: the start heading is set by hand; before the first 8 m leg the rover turns to a start tag (once, only when none was seen)."""

    def test_it_turns_to_the_tag_and_ends_without_one(self):
        r, run, notes = self.recovery(lambda v, w, s: True)
        self.assertEqual(run(r._m_first_look(math.radians(100))), "resume")
        self.assertAlmostEqual(math.degrees(self.turned), 95, delta=12)
        self.assertLess(self.t, 25)
        self.assertIn("no tag seen", notes[-1])

    def test_which_tag(self):
        c = core(camera={"pitch_deg": 0.0}, mission={"plan": None, "zones": {"enabled": True, "need_heading": False}})
        c.cfg["markers"] = {0: dict(x=0.0, y=1.0, normal_yaw=0.0), 1: dict(x=6.0, y=1.0, normal_yaw=math.pi)}
        c.ekf.x[:3], c.ekf.initialised = (2.0, 1.0, math.radians(60)), True
        z = c.mission.zone
        self.assertAlmostEqual(math.degrees(z.first_tag(10.0)), 120, delta=1)       # tag 0; tag 1 stands closer to the heading and is 4 m away: too far
        c.tag_fixes.extend([(9.0, 2.0, 1.0, 1.0, 2.0, 0)] * 10)
        self.assertIsNone(z.first_tag(10.0))


    def look(self, dist, **cam):
        """first_tag for one 0.18 m tag (centre 0.45 m) straight behind the rover, seen by the camera 0.6 m up."""
        c = core(camera={"width": 1280, "height": 720, "hfov_rad": 1.05, "z_m": 0.6, "x_m": 0.2, **cam}, mission={"plan": None, "zones": {"enabled": True, "need_heading": False}})
        c.cfg["markers"] = {0: dict(x=0.0, y=1.0, normal_yaw=0.0, center_z=0.45, size_m=0.18)}
        c.ekf.x[:3], c.ekf.initialised = (dist, 1.0, 0.0), True
        return c.mission.zone.first_tag(10.0)

    def test_a_tag_below_the_lens_is_seen_near_not_far(self):
        """Real rover, 20 deg down: the top edge of the 16:9 picture looks 2 deg down, a tag under the lens is whole until about 1.7 m."""
        for d in (0.8, 1.0, 1.4):
            self.assertIsNotNone(self.look(d, pitch_deg=20.0), d)
        for d in (2.2, 2.9):
            self.assertIsNone(self.look(d, pitch_deg=20.0), d)
        self.assertIsNotNone(self.look(2.9, pitch_deg=12.0))             # less pitch: also far away

    def test_a_tag_under_the_picture_is_not_seen(self):
        self.assertIsNone(self.look(0.8, pitch_deg=0.0, z_m=0.9))        # its lower edge is cut off
        self.assertIsNotNone(self.look(2.9, pitch_deg=0.0, z_m=0.9))


class GivingUp(unittest.TestCase):
    def test_a_dig_that_keeps_tilting_ends_in_the_way_to_the_dump(self):
        """Webots medium: 9 x "tilt too large" while digging, then core exception KeyError('target')."""
        c = core(mission={"plan": None, "zones": {"enabled": True, "need_heading": False}}, autonomy={"mode": "competition"})
        c.t_prev = 1.0
        c.start(1.0)
        m = c.mission
        m.idx = next(i for i, s in enumerate(m.plan) if s["kind"] == "excavate")
        m._enter_step(1.0, "test")
        for k in range(3):
            self.assertTrue(m.running, k)
            m.recovery.cancel()
            m.fault("tilt too large", 2.0 + k, kind="tilt")
        self.assertTrue(m.running)
        self.assertEqual((m.plan[m.idx]["phase"], m.plan[m.idx]["kind"]), ("dump", "goto_waypoint"))


    def test_a_detour_far_from_the_dig_gets_more_time(self):
        """Webots, easy ground 18x10 and open: gave the dig up after a 60 s detour while still 14 m away. In a 9x5 arena it stays 60 s."""
        for dist, want in ((6.0, 60.0), (16.0, 108.0)):
            c = core(mission={"plan": None, "zones": {"enabled": True, "need_heading": False, "limits": {"find_start": False, "bank": False}}}, autonomy={"mode": "competition"})      # the per-cycle rule; with the time bank the leg clock decides
            c.t_prev = 1.0
            c.start(1.0)
            m, t = c.mission, 0.0
            m.zone._dist = lambda name: 1.0 if name == "z_dump" else dist
            while m.plan[m.idx]["phase"] == "dig" and t < 300.0:
                m.state, t = "GOTO", t + 0.5
                m.zone.tick(NS(dt=0.5), t)
            self.assertAlmostEqual(t, want, delta=1.5)

    def test_the_arm_is_raised_first_and_an_old_arm_command_is_forgotten(self):
        c = core(mission={"plan": None, "zones": {"enabled": True, "need_heading": False}}, autonomy={"mode": "competition"},
                 features={"mechanism": True})
        c.t_prev = 1.0
        c.start(1.0)
        m = c.mission
        self.assertTrue(m.mech_on)
        m.idx = next(i for i, s in enumerate(m.plan) if s["kind"] == "excavate")
        m._enter_step(1.0, "test")
        m._mech_pending, m.zone.done = (7, 2.0), True
        self.assertTrue(m.zone.go_dump(3.0, "test"))
        self.assertEqual((m.state, m._mech_pending, m.plan[m.idx]["phase"]), ("RECOVER_ARM", None, "dump"))
        self.assertFalse(m.zone.work_done())                      # else the drive to the dump would be skipped


class MotorMapping(unittest.TestCase):
    def test_the_result_is_the_whole_wiring(self):
        """The pulses bypass every direction setting, so an old invert_forward (true on this rover) must not stay: it would drive backwards."""
        from types import SimpleNamespace
        from autonomy.mixer import mix
        from autonomy.selftest import SelfTest
        from autonomy.types import DriveCommand
        h = dict(cfg()["hardware"], invert_forward=True, swap_sides=False, invert_left=False, invert_right=False)
        conf = dict(cfg(), hardware=h)
        st = SelfTest.__new__(SelfTest)
        st.app = SimpleNamespace(io=SimpleNamespace(motor=object()), cfg=conf)
        answers = iter(["Wheels raised (recommended)", "Go", "Left side backward", "Go", "Right side backward"])      # both sides wired backwards
        st.ask = lambda *a, **k: next(answers)
        st.pulse_slots = lambda *a: None
        st.yaw_now = lambda: None
        st.fix = lambda path, v, **k: h.__setitem__(path.split(".")[1], v)
        self.assertEqual(st.t_motors({})[0], "pass")
        l, r = mix(DriveCommand(v=0.1, w=0.0), h, conf["robot"])
        self.assertTrue(l < 0 and r < 0, (l, r))                 # slots run backwards = the rover drives forwards


class Wheelspin(unittest.TestCase):
    def test_spinning_wheels_do_not_run_the_position_ahead_and_the_error_shows_it(self):
        out = {}
        for vo in (0.0, 0.15):
            c = core(features={"lidar": False, "vo": True}, vo={"use_for_odometry": False})
            c.ekf.initialised = True
            before = c.pose_error.std(c.ekf)
            k = 0.15 * 0.02 / c.cfg["robot"]["wheel_radius_m"] * 2000 / (2 * math.pi)
            ds, *_ = feed(c, 300, (k,) * 4, v=0.15, vo=vo, cpr=2000.0)
            out[vo] = (ds, c.pose_error.std(c.ekf) - before)
        self.assertAlmostEqual(out[0.15][0], 0.9, delta=0.02)
        self.assertLess(out[0.0][0], 0.35)                    # 0.9 m of wheel travel, the rover stood still
        self.assertGreater(out[0.0][1], 0.2)
        self.assertLess(abs(out[0.15][1]), 0.02)


class Heading(unittest.TestCase):
    ZONE = {"mission": {"plan": None, "zones": {"enabled": True}}}

    def test_a_zone_mission_does_not_start_without_an_imu(self):
        c = core(**self.ZONE)
        c.t_prev = 5.0
        c.start()
        self.assertEqual(c.mission.state, "FAULT")
        self.assertIn("no heading sensor", c.mission.reason)
        c.retry()
        self.assertFalse(c.mission.running)
        c.imu.fresh = lambda t: True                         # the rule was installed, data arrives
        c.retry()
        self.assertTrue(c.mission.running)

    def test_the_owner_can_allow_it(self):
        c = core(mission={"plan": None, "zones": {"enabled": True, "need_heading": False}})
        c.t_prev = 5.0
        c.start()
        self.assertTrue(c.mission.running)

    def test_no_data_is_reported(self):
        c = core()
        feed(c, 400, (0, 0, 0, 0))
        self.assertTrue(any("IMU: NO DATA" in m for m in c.said))


class TagSpacing(unittest.TestCase):
    def test_a_wrong_arena_file_is_named(self):
        from autonomy.zones import PoseCheck
        m = {0: dict(x=0.0, y=0.0), 1: dict(x=1.5, y=0.0)}
        rng = np.random.default_rng(0)
        for real, wrong in ((1.10, True), (1.47, False)):
            p = PoseCheck(cfg())
            for _ in range(30):
                n = rng.normal(0, 0.01, 4)
                txt = p.tag_pairs([NS(id=0, range_m=2.0, p_robot=(2 + n[0], n[1])), NS(id=1, range_m=2.0, p_robot=(2 + n[2], real + n[3]))], m)
            self.assertEqual(bool(txt), wrong, txt)
            if wrong:
                self.assertIn("arena file says 1.50 m", txt)



class LyingSensors(unittest.TestCase):
    """2026-12-23, tools/sensor_tamper.py: depth picture frozen or covered = 16 m driven blind, nothing said."""

    def picture(self, seed=0, near=2.0):
        rng = np.random.default_rng(seed)
        d = np.tile(np.linspace(5.0, near, 48)[:, None], (1, 64)) + rng.normal(0, 0.01, (48, 64))
        return d.astype(np.float32)

    def guard(self):
        from autonomy.sensor_guard import SensorGuard
        return SensorGuard(cfg())

    def test_a_frozen_picture_stops_only_a_moving_rover(self):
        g, p = self.guard(), self.picture()
        for i in range(40):
            self.assertEqual(g.depth(p, (0.0, 0.0, 0.0), 0.1 * i)[0], "")
        self.assertEqual(g.depth(p, (0.08, 0.0, 0.0), 5.0)[0], "hold")
        self.assertEqual(g.depth(self.picture(1), (0.08, 0.0, 0.0), 5.1)[0], "")

    def test_a_perfect_simulated_floor_is_not_frozen(self):
        """Webots, large flat arenas: bare floor from a camera without noise is the same picture wherever the rover stands (6 of 6 runs ended in a fault)."""
        v = np.arange(30)[:, None] / 30.0
        floor = np.where(v > 0.5, np.round(1.0 / np.maximum(4.7 * (v - 0.5), 1e-3), 3), 0.0) * np.ones((1, 53))
        rng = np.random.default_rng(3)
        rock = floor.copy()
        rock[18:24, 20:26] = 0.7
        edge = np.where(np.arange(53)[None, :] < 40 - 60 * (v - 0.5), 0.0, floor)          # the ground ends in one corner of the picture
        cases = [(floor, ""), (edge, ""), (np.where(floor > 0, floor + rng.normal(0, 0.003, floor.shape), 0.0), "hold"), (rock, "hold"), (np.full((30, 53), 0.8), "hold")]
        for pic, want in cases:
            g = self.guard()
            g.depth(pic, (0, 0, 0), 0.0)
            self.assertEqual(g.depth(pic, (0.3, 0, 0), 1.0)[0], want)
        g, other = self.guard(), rock.copy()
        other[19, 21] = 0.75                                    # one pixel differs: a new picture
        g.depth(rock, (0, 0, 0), 0.0)
        self.assertEqual(g.depth(other, (0.3, 0, 0), 1.0)[0], "")

    def test_a_covered_lens_holds_the_rover(self):
        g = self.guard()
        for i in range(10):
            g.depth(self.picture(i), (0.1 * i, 0, 0), 0.1 * i)
        r = [g.depth(np.zeros((48, 64)), (1.0, 0, 0), 1.0 + 0.1 * i)[0] for i in range(8)]
        self.assertEqual((r[0], r[-1]), ("ahead", "hold"))

    def test_too_close_to_a_wall_blocks_forward_even_when_it_got_dark_slowly(self):
        g = self.guard()
        for i in range(60):                                     # driving up to a wall; nothing nearer than 0.6 m has a value
            d = np.minimum(self.picture(i, near=0.5), 2.0 - 0.0235 * i)
            d[d < 0.6] = 0.0
            g.depth(d, (0.02 * i, 0, 0), 0.1 * i)
        self.assertEqual(g.depth(np.zeros((48, 64)), (1.2, 0, 0), 7.0)[0], "ahead")
        s = SafetySupervisor(cfg())
        s.no_forward = "blind"
        self.assertEqual(drive(s, np.zeros((0, 2)), v=0.1).v, 0.0)
        self.assertGreater(drive(s, np.zeros((0, 2)), w=0.5).w, 0.2)

    def test_a_rock_too_close_in_half_of_the_picture_blocks_forward(self):
        """Stuck case, seed 8: turned towards rocks 0.4 m away and drove into them; only a part of the picture was empty."""
        g = self.guard()
        for i in range(10):
            self.assertEqual(g.depth(self.picture(i), (0, 0, 0.1 * i), 0.1 * i)[0], "")
        r = []
        for i in range(5):
            d = self.picture(20 + i)
            d[:, 16:36] = 0.0
            r.append(g.depth(d, (0, 0, 1.0 + 0.1 * i), 1.0 + 0.1 * i)[0])
        self.assertEqual((r[0], r[-1]), ("", "ahead"))
        self.assertEqual(g.depth(self.picture(40), (0, 0, 1.6), 1.6)[0], "")

    def test_one_distance_everywhere_may_be_a_wall_but_not_while_the_rover_moves(self):
        g = self.guard()
        self.assertEqual(g.depth(np.full((48, 64), 0.8), (0, 0, 0), 0.0)[0], "")                 # a wall straight ahead: it must be able to turn away
        self.assertEqual(g.depth(np.full((48, 64), 6.0), (0, 0, 0), 0.1)[0], "")
        self.assertEqual(g.depth(np.full((48, 64), 6.0), (0.08, 0, 0), 0.5)[0], "hold")

    def test_frozen_imu_and_dead_encoders(self):
        g, s = self.guard(), NS(q=(1.0, 0, 0, 0), gyro=(0.01, 0, 0), acc=(0, 0, 9.8))
        self.assertFalse(any(g.imu_frozen(s, False, 0.05) for _ in range(100)))
        self.assertTrue([g.imu_frozen(s, True, 0.05) for _ in range(15)][-1])
        self.assertFalse(g.imu_frozen(NS(q=(0.99, 0, 0, 0), gyro=(0.02, 0, 0), acc=(0, 0, 9.8)), True, 0.05))
        self.assertFalse(any(g.encoders_dead((0, 0, 0, 0), 0.0) for _ in range(100)))              # standing, or stuck without turning
        self.assertTrue([g.encoders_dead((0, 0, 0, 0), 0.03) for _ in range(20)][-1])
        self.assertFalse([g.encoders_dead((0.05, 0.05, 0.05, 0.05), 0.0) for _ in range(15)][-1])

    def test_encoders_of_one_side_dead(self):
        def run(left, right, dyaw, vo=None, n=80):
            g = self.guard()
            return [g.encoder_side((left, right, left, right), 0.08, 0.6, dyaw, vo, 0.05) for _ in range(n)][-1], g
        self.assertEqual(run(0, 0.06, 0.0)[0], "left")                                                      # drives straight: the IMU sees no turn
        self.assertEqual(run(0.06, 0, 0.001)[0], "right")
        self.assertEqual(run(0, 0.06, 0.016)[0], "left")                                                    # turning on the spot: twice the turn of one side
        self.assertEqual(run(0, 0.06, 0.008)[0], "")                                                        # the left track is blocked: the rover turns round it
        self.assertEqual(run(0, 0.06, 0.0, vo=0.0)[0], "")                                                  # stuck, the right track spins: the stall check decides
        self.assertEqual(run(0, 0.0, 0.01)[0], "")
        self.assertEqual(run(0.05, 0.06, 0.0)[0], "")
        self.assertEqual(run(0, 0.06, None)[0], "")                                                         # no IMU (2026-12-22)
        g = run(0, 0.06, 0.0)[1]
        self.assertEqual([g.encoder_side((0.06,) * 4, 0.08, 0.6, 0.0, None, 0.05) for _ in range(40)][-1], "")
        from autonomy.encoders import EncoderOdometry
        o = EncoderOdometry(cfg())
        o.update((0, 0), 0.05)
        o.update((0, 0.05), 0.05)
        o.fill_side("left", 0.0, 0.05)
        self.assertAlmostEqual(o.ds, 0.05 * o.r)
        self.assertAlmostEqual(o.vl, o.vr)

    def test_a_heading_step_no_rover_can_turn_is_left_out(self):
        from autonomy.imu import ImuHeading
        def feed_yaw(h, yaw, t):
            h.update_frame(NS(imu=NS(q=(math.cos(yaw / 2), 0, 0, math.sin(yaw / 2)), gyro=None, acc=None, cal=(3, 3, 3, 0)), t=t))
        h = ImuHeading(cfg())
        for i in range(40):
            feed_yaw(h, 0.05 * i, 0.05 * i)                                                                 # 1 rad/s: a turn
        self.assertEqual(h.steps, 0)
        before = h.raw
        feed_yaw(h, 1.95 + math.radians(60), 2.0)
        self.assertAlmostEqual(h.raw, before)
        self.assertEqual(h.steps, 1)
        feed_yaw(h, 1.95 + math.radians(60) + 0.05, 2.05)
        self.assertAlmostEqual(h.raw, before + 0.05, places=6)
        feed_yaw(h, 1.95 + math.radians(60) + 1.05, 3.5)                                                    # silent for 1.5 s while the rover turned
        self.assertAlmostEqual(h.raw, before + 1.05, places=6)

    def test_a_zone_mission_does_not_go_on_without_the_imu(self):
        from autonomy.recovery import Recovery
        for zones, need, dropped in ((True, True, False), (True, False, True), (False, True, True)):
            c = cfg()
            c["mission"]["zones"].update(enabled=zones, need_heading=need)
            r = Recovery.__new__(Recovery)
            r.cfg, r.degraded, r.history, r.log = c, {}, [], lambda *a, **k: None
            r.core = NS(f={"imu": True, "lidar": False}, t_prev=1.0)
            r._a = lambda k: 3.0
            self.assertEqual((r._degrade(["imu"]), r.core.f["imu"]), (dropped, not dropped))


class UnseenBack(unittest.TestCase):
    """2026-12-23, easy2 seed 3: the rover drove round a rock and touched its back, 7 cm nearer than the front it remembered."""

    def test_the_strip_behind_a_rock_is_occupied_until_the_camera_looks_there(self):
        from autonomy.near_memory import NearMemory
        c = cfg()
        c["mission"]["zones"]["enabled"] = True
        n = NearMemory(c)
        n.mount = (0.2, 0.0)
        pic = NS(depth=np.full((48, 64), 3.0), fx=55.0, fy=55.0, cx=32.0, cy=24.0)
        front = np.array([[1.5, y] for y in np.linspace(-0.1, 0.1, 9)])
        n.update(front, pic, (0.0, 0.0, 0.0), 0.0)
        p = n.points((0.0, 0.0, 0.0), 0.0)
        self.assertGreater(p[:, 0].max(), 1.6)
        for i in range(60):                                              # from the other side: the back is bare, only the old front is seen
            n.update(np.zeros((0, 2)), pic, (3.2, 0.0, math.pi), 0.1 * i + 0.1)
        self.assertEqual(len(n.points((3.2, 0.0, math.pi), 6.1)), 0)


class RandomStart(unittest.TestCase):
    """2026-12-23, owner: 'launching off at first without position recover; in comp the start pos will be randomised'."""
    M = {0: dict(x=0.1, y=4.9, normal_yaw=-math.pi / 4), 1: dict(x=0.05, y=3.4, normal_yaw=0.0), 2: dict(x=1.6, y=4.95, normal_yaw=-math.pi / 2)}

    def sights(self, pose, ids, odo0=(3.0, -2.0, 1.0), markers=None, seed=0):
        """Sightings of the tags while turning on the spot, with 3 cm and 4 deg noise. Returns (StartFix, odometry pose at the first one)."""
        from autonomy.start_fix import StartFix
        rng, f = np.random.default_rng(seed), StartFix(self.M)
        for k in ids:
            m = (markers or self.M)[k]
            for i in range(12):
                yaw = pose[2] + 0.3 * i
                c, s = math.cos(yaw), math.sin(yaw)
                dx, dy = m["x"] - pose[0] + rng.normal(0, 0.03), m["y"] - pose[1] + rng.normal(0, 0.03)
                f.add(k, (c * dx + s * dy, -s * dx + c * dy), m["normal_yaw"] - yaw + rng.normal(0, 0.07), math.hypot(dx, dy), (odo0[0], odo0[1], odo0[2] + 0.3 * i))
        return f, odo0

    def test_two_tags_give_position_and_heading_anywhere(self):
        rng = np.random.default_rng(3)
        for i in range(40):
            p = (rng.uniform(0.4, 1.8), rng.uniform(3.2, 4.6), rng.uniform(-math.pi, math.pi))
            f, o = self.sights(p, (0, 1) if i % 2 else (0, 1, 2), seed=i)
            self.assertTrue(f.ready())
            r = f.solve(o)
            self.assertLess(math.hypot(r["x"] - p[0], r["y"] - p[1]), 0.08)
            self.assertLess(abs(math.degrees(math.remainder(r["yaw"] - p[2], 2 * math.pi))), 4.0)

    def test_tags_that_do_not_fit_the_arena_file_give_no_position(self):
        """Webots with a wrong tag size: "position found ... the tags fit the arena file to 170 cm", then 1-2 m off all the way."""
        from autonomy.start_fix import StartFix
        p = (0.9, 4.0, 0.3)
        for scale, ok in ((1.0, True), (2.2, False)):
            f = StartFix(self.M)
            for k in (0, 1, 2):
                dx, dy = scale * (self.M[k]["x"] - p[0]), scale * (self.M[k]["y"] - p[1])
                for i in range(10):
                    f.add(k, (math.cos(p[2]) * dx + math.sin(p[2]) * dy, -math.sin(p[2]) * dx + math.cos(p[2]) * dy), self.M[k]["normal_yaw"] - p[2], math.hypot(dx, dy), (0, 0, 0))
            self.assertEqual(not f.solve((0, 0, 0))["bad"], ok)

        near = {**self.M, 1: dict(x=0.1, y=3.8, normal_yaw=0.0)}               # the real field of 2026-12-22: tags 0 and 1 stand 1.10 m apart, the file says 1.50
        f, o = self.sights((1.2, 4.0, 0.5), (0, 1), markers=near)
        self.assertFalse(f.solve(o)["bad"])

    def test_one_tag_is_only_taken_with_a_larger_error(self):
        f, o = self.sights((1.2, 4.0, 0.5), (0,))
        self.assertFalse(f.ready())
        self.assertGreater(f.solve(o)["sigma_m"], 0.1)

    def test_swapped_tags_are_refused(self):
        sw = {0: self.M[2], 1: self.M[1], 2: self.M[0]}
        f, o = self.sights((1.2, 4.0, 0.5), (0, 2), markers=sw)
        self.assertIn("arena file", f.solve(o)["bad"])

    def test_looks_again_from_the_open_side_not_from_the_corner(self):
        """Webots, start spot 1.1 m from the tags: all cut off at the top of the picture; 0.4 m straight on ended 1 cm from a wall."""
        from autonomy.recovery import Recovery
        r, went = Recovery.__new__(Recovery), []

        def turn(a):
            went.append(("turn", round(a, 2)))
            return True
            yield

        def drive(d, label):
            went.append(("drive", round(d, 2)))
            yield
        r.t, r.core, r._note = 0.0, NS(hist=NS(pose_at=lambda t: (0.0, 0.0, 0.5))), lambda *a, **k: None
        r._turn_chunks, r._drive_forward, r._free_ahead = turn, drive, lambda: 3.0
        list(r._to_open_floor([(0.5, 0.7), (1.5, 3.0), (2.5, 0.0)]))
        self.assertEqual(went, [("turn", 1.0), ("drive", 0.8)])
        went.clear()
        list(r._to_open_floor([(0.5, 0.7), (1.5, 0.9)]))                 # nowhere enough room: it stays
        self.assertEqual(went, [])

    def test_nothing_seen_gives_nothing(self):
        f, o = self.sights((1.2, 4.0, 0.5), ())
        self.assertIsNone(f.solve(o))


class EstopDrive(unittest.TestCase):
    """2026-12-23, Webots operator check, 3 of 3 seeds: a drive command sent during the E-stop ran for its last 0.3 s after the release."""

    def app(self):
        from autonomy.app import App
        import threading
        a = App.__new__(App)
        a.lock, a.core, a.io = threading.RLock(), core(), NS(emergency_stop=lambda: None)
        a.core.t_prev = 10.0
        return a

    def test_a_drive_command_during_the_estop_is_dropped(self):
        a = self.app()
        a.command("estop")
        a.command("drive", dict(v=0.15, w=0.0, sec=3.0))
        self.assertIsNone(a.core.override)
        a.command("clear_estop")
        self.assertIsNone(a.core.override)
        a.command("drive", dict(v=0.15, w=0.0, sec=1.0))
        self.assertIsNotNone(a.core.override)

    def test_the_estop_ends_a_drive_command(self):
        a = self.app()
        a.command("drive", dict(v=0.15, w=0.0, sec=3.0))
        a.command("estop")
        a.command("clear_estop")
        self.assertIsNone(a.core.override)


class LeftOverTurn(unittest.TestCase):
    """2026-12-23, Webots stuck case with Nav2: driving was blocked, the turning part of the same command swung a rear corner into a block."""

    def points(self, corner):
        c = cfg()
        hl, hw = c["robot"]["length_m"] / 2, c["robot"]["width_m"] / 2
        ahead = [(hl + 0.08, y) for y in np.arange(-0.06, 0.07, 0.02)]
        beside = [(-hl + 0.02 * i, hw + 0.045) for i in range(5)] if corner else []         # a block beside the rear left corner, farther than 4 cm
        return c, np.array(ahead + beside)

    def test_the_turn_left_of_a_blocked_drive_command_is_checked_like_any_turn(self):
        c, p = self.points(True)
        w = -0.9                                                  # turning right swings the rear left corner outwards
        self.assertEqual(drive(SafetySupervisor(c), p, w=w).w, 0.0)
        out = drive(SafetySupervisor(c), p, v=0.05, w=w)
        self.assertEqual((out.v, out.w), (0.0, 0.0))

    def test_both_directions_get_the_same_answer_as_a_pure_turn(self):
        for corner in (True, False):
            for w in (0.9, -0.9):
                c, p = self.points(corner)
                pure, mixed = drive(SafetySupervisor(c), p, w=w), drive(SafetySupervisor(c), p, v=0.05, w=w)
                self.assertEqual(mixed.v, 0.0)
                self.assertEqual(mixed.w == 0.0, pure.w == 0.0, (corner, w))


class Nav2Stuck(unittest.TestCase):
    """2026-12-23, Webots easy2 with Nav2: held by our safety for 25 s at one spot, but a zero velocity now and then restarted the 4 s count."""

    def run_leg(self, pose_at, sec=8.0):
        from autonomy.explorer import ExternalDrive
        from autonomy.mathutil import Pose2D
        e = ExternalDrive(cfg())
        for i in range(int(sec / 0.05)):
            t = i * 0.05
            e.drive(t, ("w", 1), (3.0, 0.0), None, Pose2D(*pose_at(t)), blocked=i % 20 != 0, dt=0.05)     # one free tick per second
        return e.fails

    def test_a_free_tick_does_not_restart_the_count_while_it_stands(self):
        self.assertGreaterEqual(self.run_leg(lambda t: (1.7, 1.5, -0.4 + 0.1 * math.sin(t))), 1)

    def test_a_rover_that_gets_on_is_not_stuck(self):
        self.assertEqual(self.run_leg(lambda t: (1.7 + 0.1 * t, 1.5, 0.0)), 0)


if __name__ == "__main__":
    unittest.main()

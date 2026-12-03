"""v4: UKF, timestamped channels / latency compensation, faster sensor plumbing, sand-safe search with marker memory,
vantage points and exploration, and the new calibrations.        python -m unittest tests.test_speed_search -v"""
import math
import os
import sys
import tempfile
import time
import unittest

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
import tests  # noqa: F401,E402  (keeps your real settings and data/ out of the tests)
from autonomy.channels import HELD, MEASURED, PREDICTED, STALE, Channel, Mailbox, PoseHistory, compose_pose, to_now  # noqa: E402
from autonomy.config import load_config  # noqa: E402
from autonomy.ekf import PoseEKF  # noqa: E402
from autonomy.explore import CoverageMap, SearchPlanner  # noqa: E402
from autonomy.marker_memory import MarkerMemory  # noqa: E402
from autonomy.mathutil import wrap  # noqa: E402
from autonomy.navigator import SpinGuard, TargetTracker  # noqa: E402
from autonomy.types import LidarScan, TagObs  # noqa: E402
from autonomy.ukf import PoseUKF, make_pose_filter  # noqa: E402
from autonomy.workers import VisionWorker  # noqa: E402
from tests import IsolatedTest  # noqa: E402
from tests.apprun import SimApp  # noqa: E402
from tests.harness import front_of_cfg, run_mission  # noqa: E402


def obs(p, nh, t=0.0, tid=1):
    r = math.hypot(*p)
    los = math.atan2(p[1], p[0])
    return TagObs(id=tid, t=t, p_robot=p, normal_heading=nh, range_m=r, bearing=los, quality=50.0, err=0.0,
                  view_angle=abs(wrap(nh + math.pi - los)))


class FilterTests(unittest.TestCase):
    def test_factory_and_kind(self):
        cfg = load_config(profile="webots")
        self.assertIsInstance(make_pose_filter(cfg), PoseUKF)
        cfg["ekf"]["kind"] = "ekf"
        f = make_pose_filter(cfg)
        self.assertEqual(f.kind, "ekf")

    def test_ukf_matches_ekf_when_nearly_linear_and_wraps_at_pi(self):
        cfg = load_config(profile="webots")
        e, u = PoseEKF(cfg), PoseUKF(cfg)
        for f in (e, u):
            f.init_pose(1, 2, 0.3, 0.1, 0.05)
        rng = np.random.default_rng(0)
        for i in range(300):
            for f in (e, u):
                f.predict(0.01, 0.01 * math.sin(i / 30), 1.5)
            if i % 25 == 0:
                z = (e.x[0] + rng.normal(0, .03), e.x[1] + rng.normal(0, .03), e.x[2] + rng.normal(0, .02))
                for f in (e, u):
                    f.update_tag(z, 2.0, i)
        self.assertLess(np.abs(e.x - u.x).max(), 0.01)
        self.assertLess(abs(e.pos_std - u.pos_std), 0.01)
        u.init_pose(0, 0, math.pi - 0.01, 0.1, 0.2)
        u.predict(0.1, 0.05)
        self.assertLess(abs(wrap(u.x[2] - (math.pi + 0.04))), 1e-3)          # crossed +-pi cleanly
        self.assertTrue(np.all(np.isfinite(u.P)))

    def test_ukf_landmark_update_shrinks_uncertainty_and_gates(self):
        cfg = load_config(profile="webots")
        u = PoseUKF(cfg)
        u.init_pose(2.0, 1.0, 0.0, 0.3, 0.2)
        s0 = u.pos_std
        self.assertTrue(u.update_landmark((3.0, 1.0), (1.0, 0.0), 0.05))
        self.assertLess(u.pos_std, s0)
        self.assertFalse(u.update_landmark((3.0, 1.0), (4.0, 3.0), 0.05))     # 3 m off: gated
        self.assertTrue(u.update_range_bearing((3.0, 2.0), math.hypot(1, 1), math.pi / 4, 0.05, 0.02))


class ChannelTests(unittest.TestCase):
    def test_interpolate_hold_predict_stale(self):
        c = Channel("x", hold_s=0.2, predict_s=0.05)
        c.push(0.0, 0.0)
        c.push(0.1, 1.0)
        s = c.at(0.05)
        self.assertEqual(s.kind, MEASURED)
        self.assertAlmostEqual(s.v, 0.5)
        s = c.at(0.13)
        self.assertEqual(s.kind, PREDICTED)
        self.assertAlmostEqual(s.v, 1.3)
        self.assertEqual(c.at(0.25).kind, HELD)
        self.assertEqual(c.at(0.5).kind, STALE)
        c.push(0.07, 9.0)                                    # out of order: kept sorted
        self.assertEqual([round(x.t, 2) for x in c.buf], [0.0, 0.07, 0.1])

    def test_angle_channel_interpolates_on_the_circle(self):
        c = Channel("yaw", angle=True)
        c.push(0.0, math.pi - 0.1)
        c.push(1.0, -math.pi + 0.1)
        self.assertAlmostEqual(abs(c.at(0.5).v), math.pi, places=6)

    def test_pose_history_moves_a_delayed_observation_to_now(self):
        h = PoseHistory()
        t = 0.0
        for _ in range(20):                                  # 1 s: forward 0.2 m while turning 0.5 rad
            t += 0.05
            h.step(t, 0.01, 0.025)
        d = h.delta(0.5)                                     # motion during the last 0.5 s
        self.assertAlmostEqual(d[2], 0.25, places=6)
        # a tag 2 m ahead at t=0.5 is now a bit closer and to the right
        p = to_now((2.0, 0.0), d)
        self.assertLess(p[0], 2.0)
        self.assertLess(p[1], 0.0)
        z = compose_pose((1.0, 1.0, 0.0), d)
        self.assertAlmostEqual(z[2], 0.25, places=6)

    def test_mailbox_keeps_only_the_newest(self):
        m = Mailbox()
        m.put(1)
        m.put(2)
        self.assertEqual(m.get(0.01), 2)
        self.assertEqual(m.dropped, 1)
        self.assertIsNone(m.get(0.01))

    def test_vision_worker_thread_and_inline(self):
        for mode in ("inline", "thread"):
            w = VisionWorker(lambda job: dict(v=job * 2), mode)
            for k in range(3):
                w.submit(k)
            t0 = time.time()
            got = []
            while time.time() - t0 < 2.0 and not any(r.get("v") == 4 for r in got):
                got += w.poll()
                time.sleep(0.005)
            w.close()
            self.assertTrue(any(r.get("v") == 4 for r in got), (mode, got))   # the newest job always gets done


class SensorPlumbingTests(unittest.TestCase):
    def test_every_imu_sample_is_kept_with_a_host_time(self):
        from autonomy.delta2c import Delta2CStream
        st = Delta2CStream(load_config(profile="hardware"))
        rng = np.random.default_rng(0)
        for k in range(10):                                  # 100 Hz board clock, jittery serial delivery
            ts = 5_000_000 + k * 10_000
            st.feed_line(f"IMU,{ts},1,0,0,0,0.01,0.02,0.03,0.1,0.0,0.0,0.1,0.0,9.8,3,3,2,0", now=100.0 + k * 0.01 + rng.uniform(0, 0.004))
        b = st.take_imu_all()
        self.assertEqual(len(b), 10)
        ts = [s.t for s in b]
        self.assertTrue(all(b2 > a for a, b2 in zip(ts, ts[1:])))
        self.assertTrue(all(abs((b2 - a) - 0.01) < 0.005 for a, b2 in zip(ts, ts[1:])), np.diff(ts))   # board spacing, not jitter
        self.assertLess(abs(ts[-1] - (100.0 + 0.09)), 0.005)
        self.assertEqual(st.take_imu_all(), [])

    def test_scan_points_carry_their_position_in_the_revolution(self):
        from autonomy.delta2c import Delta2CStream
        st = Delta2CStream(load_config(profile="hardware"))
        st.feed_line("SCAN,1,5.0", now=1.0)
        for i, a in enumerate(range(0, 360, 3)):
            st.feed_line(f"P,1,{a},1500,40", now=1.0 + i * 0.0015)
        st.feed_line("SCAN,2,5.0", now=1.2)
        sc = st.take_scan()
        self.assertEqual(len(sc.frac), len(sc.xy))
        self.assertAlmostEqual(sc.frac[0], 0.0)
        self.assertAlmostEqual(sc.frac[-1], 1.0)
        self.assertAlmostEqual(sc.t0, 1.0)
        self.assertLess(sc.t, 1.2)                           # time of the last point, not of the next SCAN line

    def test_deskew_straightens_a_scan_taken_while_turning(self):
        from autonomy.core import AutonomyCore
        cfg = load_config(profile="webots", stage=5, overrides={"memory": {"dir": tempfile.mkdtemp(), "load_map": False, "autosave": False}})
        core = AutonomyCore(cfg)
        core.v_prev, core.w_prev = 0.0, 1.0                  # turning at 1 rad/s, no IMU motion state
        T, n = 0.2, 60
        ys = np.linspace(-1.0, 1.0, n)
        P = np.stack([np.full(n, 2.0), ys], 1)               # a wall 2 m ahead in the END frame
        frac = np.linspace(0, 1, n)
        tau = (1 - frac) * T
        c, s = np.cos(tau), np.sin(tau)                      # seen from a robot that was rotated by -wz*tau
        raw = np.stack([c * P[:, 0] - s * P[:, 1], s * P[:, 0] + c * P[:, 1]], 1)
        out = core._deskew(LidarScan(t=10.0, xy=raw, n_raw=n, frac=frac, t0=10.0 - T), 10.0)
        self.assertLess(np.abs(out.xy - P).max(), 1e-6)
        self.assertGreater(np.abs(raw - P).max(), 0.3)


class MarkerMemoryTests(unittest.TestCase):
    def test_learns_confirms_and_relearns_a_moved_tag(self):
        cfg = load_config(profile="webots")
        mm = MarkerMemory(cfg)
        rng = np.random.default_rng(1)
        for k in range(6):                                   # tag really at (3, 2), facing -x (yaw pi), seen from (1, 2)
            o = obs((2.0 + rng.normal(0, 0.02), rng.normal(0, 0.02)), math.pi + rng.normal(0, 0.03))
            mm.observe(1, (1.0, 2.0, 0.0), 0.05, o, k)
        m = mm.search_marker(1)
        self.assertIsNotNone(m)
        self.assertLess(math.hypot(m["x"] - 3.0, m["y"] - 2.0), 0.05)
        self.assertLess(abs(wrap(m["normal_yaw"] - math.pi)), 0.05)
        self.assertTrue(mm.items[1]["views"])
        self.assertFalse(mm.observe(1, (1.0, 2.0, 0.0), 0.9, obs((2.0, 0.0), math.pi), 9))   # bad pose: ignored
        for k in range(5):                                   # the tag was moved 1.5 m
            mm.observe(1, (1.0, 2.0, 0.0), 0.05, obs((2.0, 1.5), math.pi), 10 + k)
        self.assertLess(math.hypot(mm.items[1]["x"] - 3.0, mm.items[1]["y"] - 3.5), 0.05)
        p = os.path.join(tempfile.mkdtemp(), "markers.json")
        mm.save(p)
        mm2 = MarkerMemory(cfg)
        self.assertTrue(mm2.load(p))
        self.assertEqual(mm2.items[1]["n"], mm.items[1]["n"])
        with open(p, "w") as f:
            f.write("{broken")
        self.assertFalse(MarkerMemory(cfg).load(p))          # corrupt file: ignored, never a crash


class PlannerTests(unittest.TestCase):
    def setUp(self):
        self.cfg = load_config(profile="webots", overrides={"sim": {"obstacles": [], "craters": []}})
        a = self.cfg["sim"]["arena"]
        self.x0, self.y0, self.W, self.H = a["cx"] - a["w"] / 2, a["cy"] - a["h"] / 2, a["w"], a["h"]
        self.cov = CoverageMap(self.cfg)
        self.pl = SearchPlanner(self.cfg, self.cov)

    def test_open_space_moves_away_from_the_wall(self):
        d, _ = self.pl.clearance()
        start = (self.x0 + 0.35, self.y0 + self.H / 2, 0.0)
        p = self.pl.open_space(start)
        self.assertIsNotNone(p)
        ix, iy = self.cov.cell(*p)
        self.assertGreater(d[iy, ix], 1.0)
        self.assertGreater(p[0], start[0] + 0.5)

    def test_vantage_point_is_in_front_of_the_tag_and_faces_it(self):
        m = dict(x=self.x0 + 0.2, y=self.y0 + self.H / 2, normal_yaw=0.0)         # tag on the left wall facing +x
        v = self.pl.vantage(m, (self.x0 + self.W - 1.0, self.y0 + 1.0, 0.0))
        self.assertIsNotNone(v)
        self.assertGreater(v[0], m["x"] + 1.0)
        self.assertLess(abs(wrap(v[2] - math.atan2(m["y"] - v[1], m["x"] - v[0]))), 1e-6)

    def test_explore_goes_where_the_camera_has_not_looked(self):
        cx, cy = self.x0 + self.W * 0.25, self.y0 + self.H / 2
        for yaw in np.linspace(-math.pi, math.pi, 24):         # looked all around in the left half
            self.cov.mark((cx, cy, yaw), 1.0, 2.5)
        p = self.pl.explore((cx, cy, 0.0), spots=[(cx, cy)])
        self.assertIsNotNone(p)
        self.assertGreater(p[0], cx + 1.0)


class NavigatorPieceTests(unittest.TestCase):
    def test_a_single_flipped_tag_normal_is_ignored(self):
        tr = TargetTracker()
        off = {"distance_m": 1.0}
        tr.set_vision(obs((3.0, 0.0), math.pi), off)
        S0 = tr.S
        tr.set_vision(obs((3.0, 0.0), math.pi + 1.2), off)       # ambiguous pose: normal jumps 70 deg
        self.assertLess(math.hypot(tr.S[0] - S0[0], tr.S[1] - S0[1]), 0.05)
        for _ in range(3):
            tr.set_vision(obs((3.0, 0.0), math.pi + 1.2), off)
        self.assertGreater(math.hypot(tr.S[0] - S0[0], tr.S[1] - S0[1]), 0.3)   # consistent: accepted

    def test_spin_guard(self):
        g = SpinGuard(720, 0.5)
        for _ in range(100):
            g.update(0.0, math.radians(7.3))
        self.assertTrue(g.exceeded)
        g.update(0.6, 0.0)
        self.assertFalse(g.exceeded)


class SandSafeSearchTests(unittest.TestCase):
    def _truth_spin(self):
        st = dict(spot=None, turned=0.0, worst=0.0, kinds=[], modes=set())

        def hook(i, t, cfg, io, core, cmd):
            s = io.sim
            st["modes"].add(core.nav.mode)
            k = core.planner.last.get("kind")
            if k and (not st["kinds"] or st["kinds"][-1] != k):
                st["kinds"].append(k)
            if st["spot"] is None or math.hypot(s.x - st["spot"][0], s.y - st["spot"][1]) > 0.5:   # left the dug-up patch
                st["spot"], st["turned"] = (s.x, s.y), 0.0
            if abs(s.v_true) < 0.03:                         # pivoting (tracks scrub in place); arcs roll over fresh sand
                st["turned"] += abs(s.w_true) * 0.05
            st["worst"] = max(st["worst"], st["turned"])
        return st, hook

    def test_never_more_than_two_turns_on_one_spot_then_open_space_then_explore(self):
        st, hook = self._truth_spin()

        def setup(cfg, io, core):
            io.sim.hidden.add(1)
        start = front_of_cfg(1, 2.0)
        r = run_mission(2, seed=3, secs=420, start=start, overrides={"mission": {"tour": [1]}, "search": {"max_recoveries": 4}},
                        setup=setup, hook=hook)
        self.assertEqual(r["state"], "FAULT", r["reason"])                 # never found (hidden), gave up as configured
        self.assertLess(math.degrees(st["worst"]), 720 + 40, st)            # hard limit (+ the last ramp-down)
        self.assertIn("RECOVER_MOVE", st["modes"])
        self.assertIn("open_space", st["kinds"])
        self.assertIn("explore", st["kinds"])
        self.assertGreater(r["core"].coverage.fraction, 0.15)

    def test_remembered_tag_gives_a_vantage_point(self):
        st, hook = self._truth_spin()
        state = dict(shown=False)

        def setup(cfg, io, core):
            m = cfg["markers"][1]
            core.markers_mem.items[1] = dict(x=m["x"], y=m["y"], normal_yaw=m["normal_yaw"], var=0.0004, var_n=0.001, n=5, t=0.0,
                                             conflicts=0, views=[])
            io.sim.hidden.add(1)

        def hook2(i, t, cfg, io, core, cmd):
            hook(i, t, cfg, io, core, cmd)
            if not state["shown"] and core.nav.mode == "RECOVER_MOVE":
                state["shown"] = True
                io.sim.hidden.discard(1)                                   # it is there when we get to the vantage point
        start = front_of_cfg(1, 5.5, off=1.5, yaw_err=math.pi)
        r = run_mission(2, seed=1, secs=300, start=start, overrides={"mission": {"tour": [1]}, "search": {"vantage_from_layout": False},
                                                                   "world": {"use_start_pose": True}}, setup=setup, hook=hook2)
        self.assertEqual(r["state"], "DONE", r["reason"])
        self.assertEqual(st["kinds"][0], "vantage", st["kinds"])


class CalibrationTests(IsolatedTest):
    def test_cmd_model_gains_from_the_camera_and_imu(self):
        st = front_of_cfg(0, 3.0)
        sa = SimApp(stage=2, speed=40, start=st).start()
        try:
            t = sa.app.tuner
            t.auto_answer = "Ready"
            t.settings["cmd_model"].update(speeds=[0.12], drive_s=2.0)
            sa.wait_sim(0.5)
            t.run(["cmd_model"])
            sa.wait_thread(lambda: t.thread, 150)
            r = t.results["cmd_model"]
            self.assertEqual(r["status"], "done", (r["msg"], r["table"]))
            self.assertTrue(0.85 < t.pending["cmd_model.v_gain"] < 1.15, r["table"])
            self.assertTrue(0.7 < t.pending["cmd_model.w_gain"] < 1.05, r["table"])    # simulated sand loses ~12 % of the turn
        finally:
            sa.stop()

    def test_latency_run_finds_no_extra_camera_delay_in_the_simulator(self):
        st = front_of_cfg(0, 2.0)
        sa = SimApp(stage=2, speed=40, start=st).start()
        try:
            t = sa.app.tuner
            t.auto_answer = "Ready"
            t.settings["latency"].update(cycles=2)
            sa.wait_sim(0.5)
            t.run(["latency"])
            sa.wait_thread(lambda: t.thread, 150)
            r = t.results["latency"]
            self.assertEqual(r["status"], "done", (r["msg"], r["table"]))
            self.assertLessEqual(t.pending["camera.latency_s"], 0.06, r["table"])
            self.assertIn("cmd_model.lag_s", t.pending)
        finally:
            sa.stop()

    def test_camera_yaw_offset_step(self):
        st = front_of_cfg(0, 2.0)
        sa = SimApp(stage=1, speed=25, start=st, overrides={"camera": {"yaw_deg": 3.0}}).start()   # mis-set by 3 deg
        try:
            stt = sa.app.selftest
            stt.auto_answer = lambda text, opts: "0"
            sa.wait_sim(1.0)
            stt.run("cam_yaw")
            sa.wait_thread(lambda: stt.worker, 60)
            s = stt.step("cam_yaw")
            self.assertEqual(s["status"], "pass", s["msg"])
            self.assertLess(abs(sa.app.cfg["camera"]["yaw_deg"]), 1.0, s)
        finally:
            sa.stop()


if __name__ == "__main__":
    unittest.main()

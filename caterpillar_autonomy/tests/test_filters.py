"""A13: particle filter, filter bank (single / shadow / fuse / chain), calibration against the tags, live swap, API, tag-noise self-test.
python -m unittest tests.test_filters -v"""
import json
import math
import os
import socket
import sys
import time
import unittest
import urllib.request

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
import tests  # noqa: F401,E402  (keeps your real settings and data/ out of the tests)
from tests import IsolatedTest  # noqa: E402
from autonomy.config import load_config  # noqa: E402
from autonomy.ekf import PoseEKF  # noqa: E402
from autonomy.filters import FilterBank, PosePF  # noqa: E402
from autonomy.mathutil import wrap  # noqa: E402
from autonomy.ukf import PoseUKF, make_pose_filter  # noqa: E402
from tests.apprun import SimApp  # noqa: E402
from tests.harness import front_of_cfg, run_mission  # noqa: E402


def cfg_(**ekf):
    c = load_config(profile="webots", stage=4)
    c["ekf"]["tag_guard"] = dict(c["ekf"]["tag_guard"], enabled=False)       # the filters themselves; the guard has tests/test_tag_pairs.py
    c["ekf"].update(ekf)
    return c


class Stream:
    """A rover driving a slow S-curve past a tag, with noisy odometry, a noisy IMU yaw and tag fixes: feed it to any filter."""

    def __init__(self, seed=0, odo_noise=0.05, yaw_noise=0.02, tag_every=8, tag_sigma=0.04, start=(2.0, 2.0, 0.0), rng_m=2.5, odo_bias=0.0):
        self.r = np.random.default_rng(seed)
        self.truth = np.array(start, float)
        self.k = 0
        self.odo_noise, self.yaw_noise, self.tag_every, self.tag_sigma, self.rng_m = odo_noise, yaw_noise, tag_every, tag_sigma, rng_m
        self.t = 0.0
        self.odo_bias = odo_bias                                  # wheels slip: the measured distance is this much too long (a systematic odometry error)

    def step(self):
        """-> (ds_measured, dth_measured, yaw_measured, tag_fix or None); the truth is advanced."""
        r = self.r
        ds = 0.02
        dth = 0.012 * math.sin(self.k / 25.0)
        th = self.truth[2] + dth / 2
        self.truth += [ds * math.cos(th), ds * math.sin(th), dth]
        self.truth[2] = wrap(self.truth[2])
        self.k += 1
        self.t += 0.05
        fix = None
        if self.k % self.tag_every == 0:
            fix = self.truth + r.normal(0, [self.tag_sigma, self.tag_sigma, self.tag_sigma * 0.6])
            fix[2] = wrap(fix[2])
        return ds * (1 + self.odo_bias + self.odo_noise * r.normal()), dth + 0.004 * r.normal(), wrap(self.truth[2] + self.yaw_noise * r.normal()), fix


def drive(f, st, steps, nis=None, pos_err=None):
    for _ in range(steps):
        ds, dth, yaw, fix = st.step()
        f.predict(ds, dth, 1.0, 0.05)
        f.update_yaw(yaw, 0.02)
        if fix is not None:
            f.update_tag(fix, st.rng_m, st.t, 0.0)
            if nis is not None:
                nis.append(getattr(f, "last_nis", 0.0))
        if pos_err is not None:
            pos_err.append(math.hypot(f.x[0] - st.truth[0], f.x[1] - st.truth[1]))
    return f


def err(f, st):
    return math.hypot(f.x[0] - st.truth[0], f.x[1] - st.truth[1])


class ParticleFilterTests(IsolatedTest):
    def test_converges_from_an_uncertain_start_and_is_consistent(self):
        f = PosePF(cfg_(), seed=1)
        st = Stream(seed=2)
        f.init_pose(2.1, 1.9, 0.1, 0.3, 0.2)
        nis, errs = [], []
        drive(f, st, 400, nis, errs)
        self.assertLess(err(f, st), 0.12)
        self.assertLess(float(np.mean(errs[-150:])), 0.12)
        self.assertLess(abs(wrap(f.x[2] - st.truth[2])), 0.1)
        m = float(np.mean(nis[10:]))
        self.assertTrue(0.3 < m < 9.0, f"mean NIS {m:.2f} (3 = consistent)")
        self.assertGreater(f.n_eff, 10)
        self.assertEqual(f.kind, "pf")

    def test_three_filters_agree_on_the_same_inputs(self):
        outs = {}
        for name, cls in (("ekf", PoseEKF), ("ukf", PoseUKF), ("pf", PosePF)):
            f = cls(cfg_())
            st = Stream(seed=5)
            f.init_pose(2.0, 2.0, 0.0, 0.15, 0.1)
            drive(f, st, 300)
            outs[name] = (f.x.copy(), err(f, st), f.pos_std)
        for n, (x, e, s) in outs.items():
            self.assertLess(e, 0.15, (n, e))
            self.assertTrue(0.01 < s < 0.4, (n, s))
        for a in outs:
            for b in outs:
                self.assertLess(math.hypot(*(outs[a][0][:2] - outs[b][0][:2])), 0.25, (a, b))

    def test_recovers_from_a_wrong_start_pose_faster_than_the_kalman_filters(self):
        res = {}
        for name, cls in (("ukf", PoseUKF), ("pf", PosePF)):
            f = cls(cfg_())
            st = Stream(seed=7, tag_every=4)
            f.init_pose(2.0 + 1.6, 2.0 - 1.1, 0.5, 0.15, 0.1)               # 1.9 m and 0.5 rad off, but it believes it is within 15 cm
            fixes = 0
            for _ in range(200):
                ds, dth, yaw, fix = st.step()
                f.predict(ds, dth, 1.0, 0.05)
                if fix is not None:
                    fixes += 1
                    f.update_tag(fix, 2.5, st.t, 0.0)
                    if err(f, st) < 0.3:
                        break
            res[name] = (fixes, f.reinits)
        self.assertLessEqual(res["pf"][0], 3, res)                                          # two consistent close-range fixes (plus the first, rejected)
        self.assertLessEqual(res["pf"][0], res["ukf"][0], res)
        self.assertGreaterEqual(res["pf"][1], 1)
        self.assertGreaterEqual(res["ukf"][0], 3, res)                                      # the Kalman rule needs three consistent fixes

    def test_a_far_tag_fix_does_not_hijack_the_particles(self):
        f = PosePF(cfg_(), seed=3)
        st = Stream(seed=3)
        f.init_pose(2.0, 2.0, 0.0, 0.15, 0.1)
        drive(f, st, 100)
        before = f.x.copy()
        used = f.update_tag(before + [2.0, -1.5, 0.4], 5.5, 9.9, 0.0)                         # a bad fix from a FAR tag: rejected, no injection
        self.assertFalse(used)
        self.assertFalse(f.inj.any())
        self.assertLess(math.hypot(*(f.x[:2] - before[:2])), 1e-6)

    def test_speed(self):
        f = PosePF(cfg_(), seed=0)
        st = Stream(seed=0)
        f.init_pose(2.0, 2.0, 0.0, 0.15, 0.1)
        drive(f, st, 50)
        t0 = time.perf_counter()
        drive(f, st, 400)
        ms = (time.perf_counter() - t0) / 400 * 1000.0
        self.assertLess(ms, 3.0, f"{ms:.2f} ms per tick (predict + yaw update + a tag every 8th)")


class BankApiTests(IsolatedTest):
    METHODS = ("init_pose", "predict", "update_yaw", "update_tag", "update_pose", "update_landmark", "apply_correction", "inflate", "tag_sigmas")
    ATTRS = ("x", "P", "initialised", "accepted", "rejected", "reinits", "last_tag_t", "pos_std", "trusted")

    def test_same_surface_as_the_plain_filters(self):
        for obj in (FilterBank(cfg_(mode="chain")), PosePF(cfg_()), PoseUKF(cfg_()), PoseEKF(cfg_())):
            for m in self.METHODS:
                self.assertTrue(callable(getattr(obj, m)), (type(obj).__name__, m))
            for a in self.ATTRS:
                self.assertTrue(hasattr(obj, a), (type(obj).__name__, a))

    def test_factory_returns_the_plain_filter_unless_asked(self):
        self.assertIsInstance(make_pose_filter(cfg_(kind="ukf")), PoseUKF)
        self.assertIsInstance(make_pose_filter(cfg_()), PoseEKF)               # auto, stage 4: no LiDAR
        self.assertIsInstance(make_pose_filter(cfg_(kind="ekf")), PoseEKF)
        self.assertIsInstance(make_pose_filter(cfg_(kind="pf")), FilterBank)
        self.assertIsInstance(make_pose_filter(cfg_(mode="shadow")), FilterBank)

    def test_every_operation_reaches_every_member(self):
        b = FilterBank(cfg_(mode="shadow", kind="ukf", bank=["ekf", "pf"]))
        b.init_pose(2.0, 2.0, 0.0, 0.2, 0.1)
        b.predict(0.1, 0.02, 1.0, 0.05)
        b.update_yaw(0.02)
        b.update_pose((2.1, 2.0, 0.02), (0.05, 0.05, 0.03))
        b.update_landmark((4.0, 2.0), (1.9, 0.0), 0.1)
        b.apply_correction((0.05, 0.0, 0.01))
        b.inflate(0.1, 0.05)
        for n, f in b.members.items():
            self.assertTrue(f.initialised, n)
            self.assertLess(math.hypot(*(f.x[:2] - b.x[:2])), 0.25, n)


class ModeTests(IsolatedTest):
    def run_stream(self, f, seed=11, steps=250):
        st = Stream(seed=seed)
        f.init_pose(2.0, 2.0, 0.0, 0.15, 0.1)
        drive(f, st, steps)
        return st

    def test_single_bank_equals_the_plain_filter(self):
        plain = PoseUKF(cfg_())
        bank = FilterBank(cfg_(mode="single", kind="ukf"))
        self.run_stream(plain)
        self.run_stream(bank)
        np.testing.assert_allclose(bank.x, plain.x, atol=1e-12)
        np.testing.assert_allclose(bank.P, plain.P, atol=1e-12)

    def test_shadow_never_changes_the_output(self):
        plain = PoseUKF(cfg_())
        bank = FilterBank(cfg_(mode="shadow", kind="ukf", bank=["ekf", "pf"]))
        self.run_stream(plain)
        self.run_stream(bank)
        np.testing.assert_allclose(bank.x, plain.x, atol=1e-12)
        self.assertEqual(set(bank.members), {"ukf", "ekf", "pf"})
        st = bank.status()
        self.assertEqual([m["role"] for m in st["members"]], ["output", "shadow", "shadow"])
        for m in st["members"]:
            self.assertIn("dist_to_output_m", m)

    def test_fuse_is_the_best_compromise_and_never_more_certain_than_any_member(self):
        """Not 'between the members on each axis': with full covariances (x and y correlated) the fused place may lie outside the box of the members
        (6 of 40 seeds, 0.64 mm), and the smallest trace is no lower bound either (two thin crossed ellipses). True for every input: the weighted
        distance to all members, each measured in its own covariance, is smallest there, and no direction gets more certain than the most certain
        direction of any member (information is averaged, never added: the members share their inputs)."""
        for seed in range(6):
            b = FilterBank(cfg_(mode="fuse", bank=["ukf", "ekf", "pf"]))
            self.run_stream(b, seed=seed)
            ms = list(b.members.values())
            w = np.array([1.0 / np.trace(m.P[:2, :2]) for m in ms])
            w /= w.sum()

            def cost(x):
                d = [np.append(x[:2] - m.x[:2], wrap(x[2] - m.x[2])) for m in ms]
                return sum(wi * e @ np.linalg.solve(m.P, e) for wi, m, e in zip(w, ms, d))
            r = np.random.default_rng(seed)
            for x in [m.x for m in ms] + [b.x + 0.002 * r.normal(size=3) for _ in range(20)]:
                self.assertLess(cost(b.x), cost(x) + 1e-9, seed)
            self.assertGreaterEqual(np.linalg.eigvalsh(b.P)[0], min(np.linalg.eigvalsh(m.P)[0] for m in ms) - 1e-12, seed)
        self.assertEqual(b.status()["members"][0]["role"], "fused")

    def test_chain_hands_over_to_the_particle_filter_after_a_wrong_start(self):
        b = FilterBank(cfg_(mode="chain", chain=["ukf", "pf"], chain_lost_rejects=2))
        st = Stream(seed=7, tag_every=4)
        b.init_pose(2.0 + 1.6, 2.0 - 1.1, 0.5, 0.15, 0.1)
        self.assertEqual(b.head, "ukf")
        fixes = 0
        for _ in range(200):
            ds, dth, yaw, fix = st.step()
            b.predict(ds, dth, 1.0, 0.05)
            if fix is not None:
                fixes += 1
                b.update_tag(fix, 2.5, st.t, 0.0)
                if err(b, st) < 0.3:
                    break
        self.assertLessEqual(fixes, 3)
        self.assertEqual(b.head, "pf")                                                       # right after the second fix: the UKF is lost, the PF drives
        self.assertGreaterEqual(b.handovers, 1)
        self.assertLess(err(b, st), 0.3)
        # the lost UKF was re-seeded from the PF: it follows now
        drive(b, st, 5)
        self.assertLess(math.hypot(*(b.members["ukf"].x[:2] - b.members["pf"].x[:2])), 0.4)
        s = b.status()
        self.assertIn(s["head"], ("ukf", "pf"))                                              # the re-seeded UKF is healthy again and takes the lead back (first healthy wins)
        self.assertEqual({m["name"]: m["role"] for m in s["members"]}["pf"], "chain #2")

    def test_live_reconfigure_keeps_the_estimate_and_seeds_new_members(self):
        cfg = cfg_(mode="single", kind="ukf")
        b = FilterBank(cfg)
        st = self.run_stream(b, steps=150)
        x0, P0 = b.x.copy(), b.P.copy()
        cfg["ekf"].update(mode="shadow", bank=["ekf", "pf"])
        b.configure()
        np.testing.assert_allclose(b.x, x0, atol=1e-12)
        np.testing.assert_allclose(b.P, P0, atol=1e-12)
        self.assertEqual(set(b.members), {"ukf", "ekf", "pf"})
        self.assertLess(math.hypot(*(b.members["pf"].x[:2] - x0[:2])), 0.1)
        self.assertLess(math.hypot(*(b.members["ekf"].x[:2] - x0[:2])), 1e-9)
        drive(b, st, 100)
        self.assertLess(err(b, st), 0.15)
        cfg["ekf"].update(kind="ekf", mode="single")                                         # swap the driver
        b.configure()
        self.assertEqual(b.head, "ekf")
        self.assertEqual(list(b.members), ["ekf"])
        cfg["ekf"].update(pf_particles=120, kind="pf")
        b.configure()
        self.assertEqual(b.members["pf"].N, 120)
        self.assertLess(math.hypot(*(b.x[:2] - st.truth[:2])), 0.3)

    def test_calibration_statistics_say_too_confident_or_too_cautious_and_suggest_a_fix(self):
        cfg = cfg_(mode="shadow", kind="ukf", bank=["ekf"], noise_scale={"ukf": 0.05, "ekf": 25.0})
        b = FilterBank(cfg)
        st = Stream(seed=9, odo_noise=0.08, yaw_noise=0.03, tag_every=40, tag_sigma=0.105, odo_bias=0.15)         # tag noise = the filter's own tag model at 2.5 m
        b.init_pose(2.0, 2.0, 0.0, 0.1, 0.05)
        drive(b, st, 2400)
        s = {m["name"]: m for m in b.status()["members"]}
        self.assertEqual(s["ukf"]["verdict"], "too confident", s["ukf"])
        self.assertEqual(s["ekf"]["verdict"], "too cautious", s["ekf"])
        self.assertGreater(s["ukf"]["suggested_scale"], 0.05)
        self.assertLess(s["ekf"]["suggested_scale"], 25.0)
        self.assertGreater(s["ukf"]["rms_pos_m"], 0.0)
        applied = b.apply_calibration()
        self.assertEqual(set(applied), {"ukf", "ekf"})
        self.assertAlmostEqual(cfg["ekf"]["noise_scale"]["ukf"], applied["ukf"])
        self.assertAlmostEqual(b.scale["ekf"], applied["ekf"])
        self.assertEqual(b.status()["calibration_samples"], 0)                               # a fresh window after applying

    def test_not_enough_tag_fixes_means_no_verdict(self):
        b = FilterBank(cfg_(mode="shadow", kind="ukf", bank=["ekf"]))
        st = Stream(seed=1, tag_every=40)
        b.init_pose(2.0, 2.0, 0.0, 0.1, 0.05)
        drive(b, st, 120)
        self.assertTrue(all(m.get("verdict", "collecting") == "collecting" for m in b.status()["members"]))
        self.assertEqual(b.apply_calibration(), {})


class AppAndCoreTests(IsolatedTest):
    def test_api_swaps_the_filters_live_and_the_core_keeps_running(self):
        sa = SimApp(stage=4, speed=15, start=front_of_cfg(1, 2.5)).start()
        try:
            sa.wait_sim(1.5)
            app = sa.app
            self.assertEqual(app.filters_state()["mode"], "single")
            x0 = sa.core.ekf.x.copy()
            st = app.filters_action({"action": "set", "mode": "shadow", "kind": "ukf", "bank": ["ekf", "pf", "bogus"]})
            self.assertEqual(st["mode"], "shadow")
            self.assertEqual([m["name"] for m in st["members"]], ["ukf", "ekf"])          # the dropped particle filter is refused
            self.assertEqual(st["config"]["bank"], ["ekf"])
            self.assertEqual(app.filters_action({"action": "set", "kind": "pf"})["config"]["kind"], "ukf")
            self.assertLess(float(np.hypot(*(sa.core.ekf.x[:2] - x0[:2]))), 0.3)             # the estimate survived the swap
            sa.wait_sim(2.0)
            self.assertIn("filters", sa.core.status)
            self.assertEqual(len(sa.core.status["filters"]["members"]), 2)
            st = app.filters_action({"action": "set", "mode": "chain", "chain": ["ukf", "ekf"], "noise_scale": {"ekf": 1.5}})
            self.assertEqual(st["mode"], "chain")
            self.assertEqual(st["config"]["noise_scale"]["ekf"], 1.5)
            self.assertEqual(app.filters_action({"action": "set", "chain": []})["config"]["chain"], ["ukf", "ekf"])      # an empty chain is refused
            sa.wait_sim(2.0)
            app.filters_action({"action": "apply_calibration"})
            app.filters_action({"action": "reset_calibration"})
            st = app.filters_action({"action": "set", "mode": "single", "kind": "ekf"})
            self.assertEqual(st["head"], "ekf")
            sa.wait_sim(1.0)
            self.assertNotIn("error", sa.core.status)
            self.assertTrue(sa.core.ekf.initialised)
        finally:
            sa.stop()

    def test_http_endpoint(self):
        with socket.socket() as so:
            so.bind(("127.0.0.1", 0))
            port = so.getsockname()[1]
        sa = SimApp(stage=4, speed=10, overrides={"dashboard": {"enabled": True, "port": port}, "ekf": {"kind": "ukf"}})
        sa.app.cfg["dashboard"]["enabled"] = True
        sa.app.start_dashboard()
        sa.start()
        base = f"http://127.0.0.1:{port}"
        try:
            sa.wait_sim(1.0)
            st = json.loads(urllib.request.urlopen(base + "/api/filters", timeout=10).read())
            self.assertEqual(st["mode"], "single")
            self.assertEqual(st["kinds"], ["ukf", "ekf"])
            req = urllib.request.Request(base + "/api/filters", data=json.dumps({"action": "set", "mode": "shadow", "bank": ["ekf"]}).encode(),
                                         headers={"Content-Type": "application/json"}, method="POST")
            st = json.loads(urllib.request.urlopen(req, timeout=10).read())
            self.assertEqual([m["name"] for m in st["members"]], ["ukf", "ekf"])
            full = json.loads(urllib.request.urlopen(base + "/api/state", timeout=10).read())
            self.assertIn("filters", full)
        finally:
            sa.app.dashboard.stop()
            sa.stop()

    def test_a_mission_with_the_chain_finishes_like_a_single_filter(self):
        res = {}
        for mode in ("single", "chain"):
            r = run_mission(4, seed=2, secs=150, start=front_of_cfg(1, 3.0, 0.4, 0.2), overrides={"mission": {"tour": [1]}, "ekf": {"mode": mode}})
            self.assertEqual(r["state"], "DONE", (mode, r["reason"]))
            res[mode] = r["arrivals"][0]["pos_err"]
            self.assertFalse(r["collided"])
        self.assertLess(res["chain"], 0.35, res)
        self.assertLess(abs(res["chain"] - res["single"]), 0.2, res)

    def test_noise_scale_acts_on_a_plain_filter_too(self):
        stds = {}
        for sc in (1.0, 4.0):
            r = run_mission(4, seed=1, secs=3, start=front_of_cfg(1, 3.0), overrides={"ekf": {"kind": "ukf", "noise_scale": {"ukf": sc}}, "mission": {"tour": []}})
            stds[sc] = r["core"].ekf.pos_std
            self.assertNotIsInstance(r["core"].ekf, FilterBank)
        self.assertGreater(stds[4.0], stds[1.0])

    def test_filter_calibration_selftest_step_measures_the_tag_scatter(self):
        sa = SimApp(stage=4, speed=25, start=front_of_cfg(1, 2.2)).start()
        try:
            sa.wait_sim(2.0)
            stt = sa.app.selftest
            stt.auto_answer = lambda text, opts: opts[0]
            stt.run("filter_cal")
            sa.wait_thread(lambda: stt.worker, 120)
            s = stt.step("filter_cal")
            self.assertIn(s["status"], ("pass", "warn"), s["msg"])
            self.assertGreaterEqual(s["data"]["n"], 20)
            self.assertGreater(s["data"]["scatter_pos_m"], 0.0)
            self.assertEqual(len(s["data"]["filters"]), 1)
        finally:
            sa.stop()



class PresetTests(IsolatedTest):
    def test_every_preset_applies_live_and_is_recognised(self):
        a = SimApp(stage=5)
        try:
            for name in a.app.FILTER_PRESETS:
                a.app.filters_action(dict(action="preset", name=name))
                st = a.app.filters_state()
                self.assertEqual(st["preset"], name)
                for _ in range(20):
                    a.app.tick()
                self.assertTrue(np.all(np.isfinite(a.core.ekf.x)))
            self.assertIn("preset", a.core.status["filters"])
            a.app.filters_action(dict(action="set", mode="shadow", kind="ekf", bank=["ukf"]))
            self.assertEqual(a.app.filters_state()["preset"], "custom")
        finally:
            a.app.shutdown()

if __name__ == "__main__":
    unittest.main()

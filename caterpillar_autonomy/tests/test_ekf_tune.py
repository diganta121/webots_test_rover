"""autonomy/ekf_tune.py: drift measured between tag fixes -> PROPOSED noise values (never applied). Synthetic fixes: no simulator needed."""
import copy
import hashlib
import os
import unittest

from autonomy.config import load_config
from autonomy.ekf_tune import analyse
from tests import IsolatedTest


def fixes_line(n, step=1.0, rel=0.0, err_filter=0.0, pre_std=0.1, sigma=0.03, src="enc", yaw_pull=0.0, pre_var_yaw=0.01):
    """A straight drive along x with a tag fix every `step` m. The source's track over-reads by `rel` (error = rel * step per interval, 90 degrees
    to the drive so it does not look like a scale error); the filter is `err_filter` m off before each fix and claims pre_std."""
    out, dist = [], 0.0
    for i in range(n):
        out.append(dict(t=float(i), run=0, fx=i * step, fy=0.0, sigma=sigma, rng=2.0,
                        tracks={src: (i * step, rel * dist, 0.0)}, dist={src: dist},
                        pre=(i * step + err_filter, 0.0, 0.0), pre_var=(pre_std ** 2 / 2, pre_std ** 2 / 2, pre_var_yaw), post_yaw=yaw_pull,
                        truth=None))
        dist += step
    return out


def digest(path):
    if not os.path.exists(path):
        return None
    with open(path, "rb") as fh:
        return hashlib.md5(fh.read()).hexdigest()


def make_cfg():
    cfg = load_config(profile="webots", stage=1)
    for k in ("ekf", "odometry", "ekf_tune"):
        cfg[k] = copy.deepcopy(cfg[k])                 # a test may change these; the shared config object stays as loaded
    cfg["ekf"]["kind"] = "ekf"
    return cfg


class ProposalTests(IsolatedTest):
    def test_drift_larger_than_claimed_raises_proposals(self):
        cfg = make_cfg()
        rep = analyse(fixes_line(20, rel=0.2, err_filter=0.4, pre_std=0.1), cfg)
        self.assertTrue(rep.enough)
        self.assertGreater(rep.proposals["ekf.q_ds_rel"], cfg["ekf"]["q_ds_rel"])
        self.assertGreater(rep.proposals["ekf.noise_scale.%s" % cfg["ekf"]["kind"]], 1.0)
        self.assertAlmostEqual(rep.proposals["odometry.drift_rel.enc"], 0.2, delta=0.03)

    def test_step_is_limited(self):
        cfg = make_cfg()
        rep = analyse(fixes_line(20, err_filter=5.0, pre_std=0.05), cfg)           # absurdly overconfident
        self.assertLessEqual(rep.proposals["ekf.q_ds_rel"], cfg["ekf"]["q_ds_rel"] * cfg["ekf_tune"]["max_step"] ** 0.5 + 1e-9)
        self.assertLessEqual(rep.proposals["ekf.noise_scale.%s" % cfg["ekf"]["kind"]], cfg["ekf_tune"]["max_step"] + 1e-9)

    def test_too_cautious_filter_proposes_lower_values(self):
        cfg = make_cfg()
        cfg["odometry"]["drift_rel"]["enc"] = 0.2
        rep = analyse(fixes_line(20, rel=0.0, err_filter=0.01, pre_std=0.5), cfg)
        self.assertLess(rep.proposals["ekf.q_ds_rel"], cfg["ekf"]["q_ds_rel"])
        self.assertLess(rep.proposals["ekf.noise_scale.%s" % cfg["ekf"]["kind"]], 1.0)
        self.assertLess(rep.proposals["odometry.drift_rel.enc"], 0.2)

    def test_honest_filter_changes_nothing_in_the_filter(self):
        cfg = make_cfg()
        # error equals the claim: |err|^2 = pre_std^2 + 2 sigma^2
        rep = analyse(fixes_line(20, err_filter=(0.1 ** 2 + 2 * 0.03 ** 2) ** 0.5, pre_std=0.1), cfg)
        self.assertTrue(rep.enough)
        self.assertNotIn("ekf.q_ds_rel", rep.proposals)
        self.assertIn("Filter:", rep.text())

    def test_heading_pull_proposes_q_th_rel(self):
        cfg = make_cfg()
        rep = analyse(fixes_line(20, err_filter=0.1, pre_std=0.1, yaw_pull=0.3, pre_var_yaw=0.0025), cfg)
        self.assertGreater(rep.proposals["ekf.q_th_rel"], cfg["ekf"]["q_th_rel"])


class NotEnoughDataTests(IsolatedTest):
    def test_too_few_fixes(self):
        cfg = make_cfg()
        rep = analyse(fixes_line(3, rel=0.3, err_filter=1.0), cfg)
        self.assertFalse(rep.enough)
        self.assertEqual(rep.proposals, {})
        self.assertIn("NOT ENOUGH DATA", rep.text())

    def test_too_little_distance(self):
        cfg = make_cfg()
        cfg["ekf_tune"]["min_distance_m"] = 50.0
        rep = analyse(fixes_line(20, step=0.5, rel=0.3, err_filter=1.0), cfg)
        self.assertFalse(rep.enough)
        self.assertEqual(rep.proposals, {})

    def test_no_fixes_at_all(self):
        rep = analyse([], make_cfg())
        self.assertFalse(rep.enough)
        self.assertIn("NOT ENOUGH DATA", rep.text())

    def test_runs_are_never_paired(self):
        cfg = make_cfg()
        a, b = fixes_line(4), fixes_line(4)
        for f in b:
            f["run"] = 1
        self.assertEqual(analyse(a + b, cfg).filter["n"], 6)                           # 3 + 3, not 7


class NeverWritesTests(IsolatedTest):
    def test_analyse_leaves_config_and_overrides_alone(self):
        cfg = make_cfg()
        before = {k: copy.deepcopy(cfg[k]) for k in ("ekf", "odometry", "ekf_tune")}
        real = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "config", "user_overrides.yaml")
        h0 = digest(real)
        tmp = os.path.join(os.environ["CATERPILLAR_CONFIG_DIR"], "user_overrides.yaml")
        analyse(fixes_line(20, rel=0.2, err_filter=0.4), cfg)
        self.assertEqual({k: cfg[k] for k in before}, before)                                                 # proposals are returned, the config is not touched
        self.assertFalse(os.path.exists(tmp))
        self.assertEqual(h0, digest(real))


if __name__ == "__main__":
    unittest.main()

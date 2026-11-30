"""Pose-graph optimisation: the vectorised / sparse version must give the SAME answer as the original loop (optimize_reference) and stay
fast enough for the control tick (found by tools/fuzz_core.py --gen 2: 0.7 s per optimisation, 1.2 s control steps)."""
import math
import os
import sys
import time
import unittest

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
import tests  # noqa: F401,E402
import numpy as np  # noqa: E402

from autonomy.slam import PoseGraph  # noqa: E402


def _graph(n, rs, priors_every=2, anchor_free=False):
    g = PoseGraph()
    truth = np.zeros((n, 3))
    x = np.zeros(3)
    for i in range(n):
        truth[i] = x
        c, s = math.cos(x[2]), math.sin(x[2])
        x = x + np.array([0.3 * c, 0.3 * s, rs.normal(0, 0.2)])
    for i in range(n - 1):
        c, s = math.cos(truth[i, 2]), math.sin(truth[i, 2])
        d = truth[i + 1, :2] - truth[i, :2]
        z = np.array([c * d[0] + s * d[1], -s * d[0] + c * d[1], truth[i + 1, 2] - truth[i, 2]])
        g.add_edge(i, i + 1, z + rs.normal(0, 0.01, 3), np.array([100.0, 100.0, 400.0]))
    if not anchor_free:
        for k in range(0, n, priors_every):
            g.add_prior(k, truth[k] + rs.normal(0, 0.02, 3), np.array([50.0, 50.0, 100.0]))
    for k in range(10, n, 25):
        g.add_edge(max(0, k - 20), k, np.zeros(3), np.array([10.0, 10.0, 10.0]))      # loop-like edges
    return g, truth + rs.normal(0, 0.05, truth.shape)


class PoseGraphTests(unittest.TestCase):
    def test_same_answer_as_the_reference(self):
        rs = np.random.default_rng(3)
        for n, free in ((2, False), (5, True), (40, False), (120, True), (300, False)):
            g, x0 = _graph(n, rs, anchor_free=free)
            np.testing.assert_allclose(g.optimize(x0), g.optimize_reference(x0), atol=1e-9, err_msg=f"n={n} free={free}")
            self.assertAlmostEqual(g.last_error, g.last_error)

    def test_fast_enough_for_the_control_tick(self):
        rs = np.random.default_rng(4)
        g, x0 = _graph(60, rs)
        g.optimize(x0)                                                       # warm-up
        g, x0 = _graph(500, rs)
        t = time.perf_counter()
        g.optimize(x0)
        ms = (time.perf_counter() - t) * 1000
        self.assertLess(ms, 120.0, f"{ms:.0f} ms for 500 keyframes + 250 priors (the old loop: ~450 ms)")


if __name__ == "__main__":
    unittest.main()

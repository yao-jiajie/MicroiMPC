"""Algebraic and support-domain contracts for the offline B-spline trial."""

from pathlib import Path
import sys
import unittest

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "tools"))
from build_environment_bspline import cubic_weights, control_box
from bind_environment_bspline import check_domain


class EnvironmentSplineTest(unittest.TestCase):
    def test_rebinding_accepts_declared_boundaries_with_complete_support(self):
        manifest = {"query_lower_m": [-.72, -.26, -.02], "query_upper_m": [.12, 1.07, 1.10],
                    "resolution_m": .002}
        points = np.array([manifest["query_lower_m"], manifest["query_upper_m"], [0., 0., 0.]])
        self.assertEqual(check_domain(points, manifest), 0.)

    def test_rebinding_rejects_new_centers_outside_the_field(self):
        manifest = {"query_lower_m": [0., 0., 0.], "query_upper_m": [1., 1., 1.], "resolution_m": .002}
        for point in ([1.+1e-12, .5, .5], [.5, -1e-12, .5], [.5, .5, 1.+1e-12]):
            with self.assertRaisesRegex(ValueError, "exceed.*domain"):
                check_domain(np.array([point]), manifest)

    def test_rebinding_rejects_nonfinite_centers(self):
        manifest = {"query_lower_m": [0., 0., 0.], "query_upper_m": [1., 1., 1.], "resolution_m": .002}
        for invalid in (np.nan, np.inf, -np.inf):
            with self.assertRaises(ValueError):
                check_domain(np.array([[invalid, .5, .5]]), manifest)

    def test_point_obstacle_positive_clearance_with_0p1mm_shift(self):
        # Point-obstacle distance is independently known as ||x||. Exercise
        # queries on both sides of the required distance, at varied grid phases.
        rng = np.random.default_rng(20261031)
        h, correction = .002, .0001
        phase = rng.random((256, 3))
        direction = rng.normal(size=(256, 3))
        direction /= np.linalg.norm(direction, axis=1)[:, None]
        weights = [cubic_weights(phase[:, a]) for a in range(3)]
        for required in (.030, .042, .09038255090038438, .13):
            distance = required + np.linspace(-.0002, .0002, 256)
            query = direction*distance[:, None]
            value = np.zeros(256)
            for i in range(4):
                for j in range(4):
                    for k in range(4):
                        weight = weights[0][:, i]*weights[1][:, j]*weights[2][:, k]
                        offset = (np.array([i-1, j-1, k-1])-phase)*h
                        value += weight*np.linalg.norm(query+offset, axis=1)
            self.assertTrue(np.all(value <= np.hypot(distance, h)+1e-14))
            accepted = value-correction >= required
            self.assertTrue(np.any(accepted))
            self.assertTrue(np.all(distance[accepted] >= required))

    def test_cubic_partition_affine_reproduction_and_moment_bound(self):
        t = np.linspace(0, 1, 1001)
        weights = cubic_weights(t)
        self.assertGreaterEqual(weights.min(), 0)
        np.testing.assert_allclose(weights.sum(axis=1), 1, atol=1e-15)
        relative = np.arange(-1, 3)[None, :]-t[:, None]
        np.testing.assert_allclose((weights*relative).sum(axis=1), 0, atol=1e-15)
        variance = (weights*relative**2).sum(axis=1)
        np.testing.assert_allclose(variance, 1/3, atol=1e-15)
        # Three axes give E||p-x||^2=h^2; a 1-Lipschitz field therefore has
        # an ideal interpolation-error bound h by the RMS inequality.
        np.testing.assert_allclose(np.sqrt(3*variance), 1, atol=1e-15)

    def test_declared_query_box_has_complete_four_control_support(self):
        h = .002
        lower = np.array([-.72, -.26, -.02])
        upper = np.array([.12, 1.07, 1.10])
        first, end = control_box(lower, upper, h)
        rng = np.random.default_rng(1)
        points = np.vstack([lower, upper, lower+rng.random((10000, 3))*(upper-lower)])
        support = np.floor(points/h-.5).astype(np.int64)-1
        self.assertTrue(np.all(support >= first))
        self.assertTrue(np.all(support+3 < end))


if __name__ == "__main__":
    unittest.main()

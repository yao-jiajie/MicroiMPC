"""Full-volume coverage and signed source-distance checks for tight sphere assets."""

from pathlib import Path
import sys
import unittest

import numpy as np
import trimesh

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "tools"))
from audit_c12a_sphere_error import convex_reference
from build_c12a_sphere_precision import adaptive_cover, source_clearance, ball_indices, box_cover_pairs, validate_grid_center
from build_c12a_sphere_budget import integer_problem, ensure_witness_cover, UNIT, POINT_RESERVE


class SpherePrecisionTest(unittest.TestCase):
    def setUp(self):
        self.mesh = trimesh.creation.box(extents=[1., 1., 1.])
        self.reference = convex_reference(self.mesh.vertices)

    def test_source_distance_handles_inside_and_outside_convex_edges(self):
        centers = np.asarray([[0., 0., 0.], [.5, 0., 0.], [1., 1., 0.]])
        depth = source_clearance(centers, self.reference)
        np.testing.assert_allclose(depth, [.5, 0., -np.sqrt(.5)], atol=1e-14)
        # An outside center's radius budget subtracts its Euclidean distance,
        # including both edge-normal components, rather than one plane value.
        radius = depth + .8
        self.assertAlmostEqual(radius[2], .8 - np.sqrt(.5))

    def test_ten_mm_radius_policy_respects_the_analytic_box_distance(self):
        center = np.array([[.47, .41, .39]])
        radius = source_clearance(center, self.reference)[0] + .010 - 1e-6
        rng = np.random.default_rng(20261101)
        directions = rng.normal(size=(2048, 3))
        directions /= np.linalg.norm(directions, axis=1)[:, None]
        directions = np.vstack((directions, [1., 0., 0.]))
        points = center + radius * directions
        actual_distance = np.linalg.norm(np.maximum(np.abs(points) - .5, 0), axis=1)
        self.assertLessEqual(float(actual_distance.max()), .009999 + 1e-14)
        self.assertAlmostEqual(float(actual_distance[-1]), .009999, places=14)

    def test_exported_coarse_and_fine_asd_grid_coordinates_are_replayed(self):
        matrix = trimesh.transformations.euler_matrix(.3, -.2, .7)
        matrix[:3, 3] = [.1, -.1, .2]
        origin = np.array([-.02, -.03, -.04])
        index = np.array([2, 3, 4])
        piece = {"T_body_mesh": matrix.tolist(), "asd_candidate_grid": {
            "grid_origin_m": origin.tolist(), "candidate_spacing_m": .006, "stride": 8}}
        for stride in (1, 8):
            local = origin + index * .00075 * stride
            sphere = {"center_m": (matrix[:3, :3] @ local + matrix[:3, 3]).tolist(),
                      "asd_center_index": index.tolist(), "asd_grid_stride": stride}
            validate_grid_center(sphere, piece)
            sphere["center_m"][0] += .0001
            with self.assertRaisesRegex(ValueError, "differs from its ASD source grid"):
                validate_grid_center(sphere, piece)

    def test_two_balls_cover_the_solid_after_partitioning(self):
        balls = np.asarray([[-.25, 0., 0., .8], [.25, 0., 0., .8]])
        report, signatures = adaptive_cover(self.mesh.vertices, self.reference, balls, signatures=True)
        self.assertTrue(report["passed"])
        self.assertEqual(report["unresolved_boxes"], 0)
        self.assertEqual(report["covered_boxes"], 2)
        self.assertEqual(signatures, {1, 2})

    def test_covered_vertices_do_not_hide_an_internal_hole(self):
        balls = np.column_stack((self.mesh.vertices, np.full(len(self.mesh.vertices), .6)))
        with self.assertRaisesRegex(ValueError, "unresolved volume-cover box"):
            adaptive_cover(self.mesh.vertices, self.reference, balls, minimum_extent=.01)

    def test_budget_exhaustion_is_not_a_passing_cover(self):
        balls = np.asarray([[-.25, 0., 0., .8], [.25, 0., 0., .8]])
        with self.assertRaisesRegex(ValueError, "budget exhausted"):
            adaptive_cover(self.mesh.vertices, self.reference, balls, maximum_boxes=1)

    def test_repair_constraints_do_not_accept_a_model_with_an_internal_hole(self):
        balls = np.column_stack((self.mesh.vertices, np.full(len(self.mesh.vertices), .6)))
        candidates = np.vstack([balls, [0., 0., 0., .9]])
        report, masks = adaptive_cover(self.mesh.vertices, self.reference, balls,
                                       minimum_extent=.01, repair_candidates=candidates, repair_extent=.1)
        self.assertFalse(report["passed"])
        self.assertGreater(report["unresolved_boxes"], 0)
        self.assertTrue(masks)
        self.assertIn(1 << 8, masks)

    def test_unresolved_box_witnesses_never_accept_a_model(self):
        balls = np.column_stack((self.mesh.vertices, np.full(len(self.mesh.vertices), .6)))
        witnesses = []
        report, _ = adaptive_cover(self.mesh.vertices, self.reference, balls, minimum_extent=.01,
                                    witnesses=witnesses, maximum_witnesses=12)
        self.assertFalse(report["passed"])
        self.assertTrue(report["witness_search_truncated"])
        self.assertIsNone(report["inward_numerical_upper_m"])
        self.assertEqual(len(witnesses), 12)
        self.assertTrue(all(np.max(np.abs(p)) <= .5 for p in witnesses))

    def test_integer_membership_preserves_the_continuous_point_reserve(self):
        rng = np.random.default_rng(18)
        centers = rng.uniform(-.2, .2, (200, 3))
        radii = rng.uniform(.001, .03, 200)
        direction = rng.normal(size=(200, 3))
        direction /= np.linalg.norm(direction, axis=1)[:, None]
        points = centers + direction * (radii - POINT_RESERVE + rng.uniform(-8, 8, 200) * UNIT)[:, None]
        ci, r2, pi = integer_problem(np.column_stack((centers, radii)), points)
        admitted = np.sum((ci.astype(np.int64) - pi.astype(np.int64)) ** 2, axis=1) < r2
        self.assertTrue(np.any(admitted))
        self.assertTrue(np.any(~admitted))
        clearance = radii - np.linalg.norm(points - centers, axis=1)
        self.assertTrue(np.all(clearance[admitted] >= POINT_RESERVE))

    def test_nearest_center_prefilter_retries_distant_covering_balls(self):
        balls = np.asarray([[.01 * i, 0., 0., .002] for i in range(1, 9)] + [[1., 0., 0., 1.1]])
        points = np.zeros((1, 3))
        # All eight nearest centers miss; the ninth ball covers. No native
        # fine-grid request is available, so a false miss also fails this test.
        result, origins = ensure_witness_cover(points, balls, [], [], {}, None, None)
        np.testing.assert_array_equal(result, balls)
        self.assertEqual(origins, [])

    def test_invalid_parameters_are_rejected(self):
        for balls in (np.empty((0, 4)), np.array([[0., 0., 0., -1.]]),
                      np.array([[0., float("nan"), 0., 1.]])):
            with self.assertRaises(ValueError):
                adaptive_cover(self.mesh.vertices, self.reference, balls)

    def test_spatial_pruning_preserves_every_whole_box_coverer(self):
        rng = np.random.default_rng(712)
        balls = np.column_stack((rng.uniform(-1., 1., (160, 3)), np.exp(rng.uniform(-6., .5, 160))))
        centers = rng.uniform(-1., 1., (80, 3))
        half = rng.uniform(0., .15, (80, 3))
        row, col, _ = box_cover_pairs(centers, half, balls, ball_indices(balls))
        actual = np.zeros((len(centers), len(balls)), dtype=bool)
        actual[row, col] = True
        farthest = np.abs(centers[:, None, :] - balls[None, :, :3]) + half[:, None, :]
        expected = np.linalg.norm(farthest, axis=2) <= balls[None, :, 3] - 1e-8
        np.testing.assert_array_equal(actual, expected)


if __name__ == "__main__":
    unittest.main()

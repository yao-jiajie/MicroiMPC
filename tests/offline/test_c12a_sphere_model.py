"""Geometry checks for the offline sphere workflow; requires numpy/scipy/trimesh.

Run with the ASD project's Python environment and stdlib unittest, independently
of the optional MicroiMPC Python module and of the control runtime test suite.
"""

from pathlib import Path
import sys
import unittest

import numpy as np
import trimesh

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "tools"))
from build_c12a_sphere_model import REPO, minimum_gap, padded_cover, pose, transform
from preview_c12a_sphere_model import PARK, link_poses
from reduce_c12a_sphere_model import minimal_signatures, select_spheres
from audit_c12a_sphere_error import convex_reference, outward_error, inward_error
from cap_c12a_sphere_radii import cap_spheres
from build_c12a_sphere_precision import body_outward_budget


class SphereCoverTest(unittest.TestCase):
    def test_individual_link_budget_cannot_borrow_the_global_cap(self):
        settings = {"maximum_outward_m": .010, "numeric_reserve_m": 1e-6,
                    "maximum_outward_by_body_m": {"link3": .008, "link5": .004}}
        self.assertEqual(body_outward_budget(settings, "link3"), .008)
        self.assertEqual(body_outward_budget(settings, "link5"), .004)
        self.assertEqual(body_outward_budget(settings, "link2"), .010)

    def test_invalid_individual_link_budgets_are_rejected(self):
        for value in (0, 1e-6, .011, float("nan"), float("inf")):
            with self.subTest(value=value), self.assertRaises(ValueError):
                body_outward_budget({"maximum_outward_m": .010, "numeric_reserve_m": 1e-6,
                                     "maximum_outward_by_body_m": {"link5": value}}, "link5")

    def test_radius_cap_preserves_centers_ids_and_count(self):
        cube = convex_reference(trimesh.creation.box(extents=[1, 1, 1]).vertices)
        original = [{"id": 7, "center_m": [0, 0, 0], "radius_m": .6, "source_piece": "cube"},
                    {"id": 8, "center_m": [0, 0, 0], "radius_m": .4, "source_piece": "cube"}]
        capped = cap_spheres(original, {"cube": cube}, .08, 1e-6)
        self.assertEqual(len(capped), len(original))
        self.assertEqual([s["id"] for s in capped], [7, 8])
        self.assertEqual([s["center_m"] for s in capped], [s["center_m"] for s in original])
        self.assertAlmostEqual(capped[0]["radius_m"], .579999)
        self.assertEqual(capped[1]["radius_m"], .4)
        self.assertEqual(original[0]["radius_m"], .6)
        self.assertLess(outward_error(capped, {"cube": cube})["outward_analytic_upper_m"], .08)

    def test_radius_cap_rejects_invalid_parameters_and_outside_centers(self):
        cube = convex_reference(trimesh.creation.box(extents=[1, 1, 1]).vertices)
        spheres = [{"id": 0, "center_m": [1, 0, 0], "radius_m": .1, "source_piece": "cube"}]
        for maximum, reserve in ((.01, 0), (.01, .02), (float("nan"), 1e-6), (.01, 1e-6)):
            with self.assertRaises(ValueError):
                cap_spheres(spheres, {"cube": cube}, maximum, reserve)

    def test_outward_sphere_error_matches_cube_geometry(self):
        box = trimesh.creation.box(extents=[1, 1, 1])
        spheres = [{"id": 0, "center_m": [0, 0, 0], "radius_m": .6, "source_piece": "cube"}]
        result = outward_error(spheres, {"cube": convex_reference(box.vertices)})
        self.assertAlmostEqual(result["outward_witness_distance_m"], .1)
        self.assertAlmostEqual(result["outward_analytic_upper_m"], .1)
        self.assertTrue(result["numerically_tight_within_1e_10_m"])

    def test_other_convex_piece_can_hide_source_piece_outward_error(self):
        small = trimesh.creation.box(extents=[1, 1, 1])
        large = trimesh.creation.box(extents=[2, 2, 2])
        spheres = [{"id": 0, "center_m": [0, 0, 0], "radius_m": .6, "source_piece": "small"}]
        result = outward_error(spheres, {"small": convex_reference(small.vertices),
                                         "large": convex_reference(large.vertices)})
        self.assertEqual(result["outward_witness_distance_m"], 0)
        self.assertAlmostEqual(result["outward_analytic_upper_m"], .1)
        self.assertFalse(result["numerically_tight_within_1e_10_m"])

    def test_inward_upper_accounts_for_grid_cell_radius(self):
        report = {"maximum_exported_grid_gap_m": -.0009, "checked_lattice_points": 1,
                  "independent_probe_count": 1, "maximum_exported_probe_gap_m": -.0001}
        self.assertEqual(inward_error([report], .001)["inward_upper_from_lattice_m"], 0)
        report["maximum_exported_grid_gap_m"] = -.0008
        self.assertGreater(inward_error([report], .001)["inward_upper_from_lattice_m"], 0)
        report["coverage_spacing_m"] = .0005
        self.assertEqual(inward_error([report], .001)["inward_upper_from_lattice_m"], 0)

    def test_subset_constraint_elimination_preserves_feasible_sets(self):
        signatures = {0b0011, 0b0111, 0b1100, 0b1111}
        minimal = minimal_signatures(signatures)
        for selection in range(16):
            self.assertEqual(all(selection & row for row in signatures),
                             all(selection & row for row in minimal))

    def test_indexed_constraint_elimination_matches_exhaustive_subset_oracle(self):
        rng = np.random.default_rng(183)
        for width in (8, 64, 512):
            masks = set()
            for _ in range(600):
                bits = rng.choice(width, min(width, int(rng.integers(1, 14))), replace=False)
                masks.add(sum(1 << int(bit) for bit in bits))
            expected = []
            for mask in sorted(masks, key=lambda s: (s.bit_count(), s)):
                if not any(row & mask == row for row in expected):
                    expected.append(mask)
            self.assertEqual(minimal_signatures(masks), expected)

    def test_fixed_candidate_set_cover_has_known_minimum(self):
        # The middle candidate covers both cells; choosing either end alone
        # leaves a hole. No radius or center changes participate in this solve.
        selected, report = select_spheres({0b011, 0b110, 0b111}, 3, 2)
        self.assertEqual(selected, [1])
        self.assertEqual(report["lower_bound"], 1)
        self.assertTrue(report["fixed_candidate_grid_optimal"])
        with self.assertRaises(ValueError):
            select_spheres({0, 1}, 2, 2)
        with self.assertRaises(ValueError):
            select_spheres({0b100}, 2, 2)

    def test_mandatory_spheres_do_not_hide_remaining_cover_constraints(self):
        selected, report = select_spheres({0b00001, 0b00010, 0b01100, 0b11000}, 5, 2)
        self.assertEqual(selected, [0, 1, 3])
        self.assertEqual(report["lower_bound"], 3)

    def test_vertex_coverage_does_not_hide_interior_hole(self):
        mesh = trimesh.creation.box(extents=[.04, .04, .04])
        raw = np.column_stack([mesh.vertices, np.full(len(mesh.vertices), .012)])
        self.assertLess(np.max(minimum_gap(mesh.vertices, raw)), 0)
        self.assertGreater(minimum_gap(np.zeros((1, 3)), raw)[0], .02)
        padded, report = padded_cover(mesh, raw, .004)
        points = np.array(np.meshgrid(*[np.linspace(-.02, .02, 17)] * 3)).reshape(3, -1).T
        self.assertLessEqual(np.max(minimum_gap(points, padded)), 0)
        self.assertGreater(report["radius_padding_m"], .02)
        self.assertFalse(report["formal_interval_certificate"])
        self.assertFalse(report["outward_error_certified"])

    def test_rigid_frame_roundtrip_preserves_sphere_gaps(self):
        matrix = pose([.1, -.2, .3], [.6, -.4, .2])
        points = np.array([[.01, .02, -.03], [1, .2, .3]])
        raw = np.array([[.1, -.1, .2, .05], [-.2, .3, .4, .03]])
        moved = raw.copy()
        moved[:, :3] = transform(raw[:, :3], matrix)
        np.testing.assert_allclose(transform(transform(points, matrix), np.linalg.inv(matrix)), points, atol=1e-15)
        np.testing.assert_allclose(minimum_gap(points, raw), minimum_gap(transform(points, matrix), moved), atol=1e-15)

    def test_invalid_geometry_is_rejected(self):
        mesh = trimesh.creation.box()
        for raw in (np.empty((0, 4)), np.zeros((1, 3)), np.array([[0, 0, 0, -1]]),
                    np.array([[0, 0, 0, np.nan]])):
            with self.assertRaises(ValueError):
                padded_cover(mesh, raw, .1)

    def test_export_preserves_link_frames_at_multiple_configurations(self):
        source = REPO / "assets/machine_2042522135246671872/device_2042522135309586432/robot_link.urdf"
        exported = REPO / "assets/sphere_models/c12a_10mm/c12a_spheres.urdf"
        for q in ([0] * 6, PARK, [.3, -.4, .8, -.2, .6, .5], [-1, .7, -1.2, .6, -.3, 1]):
            original = link_poses(source, q)
            sphere_frames = link_poses(exported, q)
            self.assertEqual(set(original), set(sphere_frames))
            for link in original:
                np.testing.assert_allclose(original[link], sphere_frames[link], atol=1e-14)


if __name__ == "__main__":
    unittest.main()

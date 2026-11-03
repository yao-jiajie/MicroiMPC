"""Independent geometry checks for the offline environment-field audit."""
from pathlib import Path
import subprocess
import sys
import tempfile
import unittest

import numpy as np
import trimesh

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "tools"))
from audit_environment_bspline import ConvexUnion
from build_c12a_sphere_model import write_json
from build_environment_bspline import EXTERNAL, NATIVE


class EnvironmentGeometryTest(unittest.TestCase):
    def test_union_distance_ignores_internal_faces_and_has_known_outside_distance(self):
        # Two overlapping boxes have internal triangle faces. Distance to the
        # solid union is zero inside, even when the nearest triangle is internal.
        with tempfile.TemporaryDirectory() as directory:
            parts = []
            for x in (-.4, .4):
                mesh = trimesh.creation.box()
                mesh.apply_translation([x, 0, 0])
                parts.append({"vertices_world_m": mesh.vertices.tolist(), "triangles": mesh.faces.tolist()})
            path = Path(directory) / "geometry.json"
            write_json(path, {"parts": parts})
            union = ConvexUnion(path, EXTERNAL)
            points = np.array([[0., 0, 0], [1.2, 0, 0], [.1, .7, .8]])
            distance, nearest = union.distance(points)
            np.testing.assert_allclose(distance, [0, .3, np.sqrt(.13)], atol=1e-12)
            np.testing.assert_allclose(nearest[0], points[0], atol=1e-12)
            np.testing.assert_allclose(nearest[1], [.9, 0, 0], atol=1e-12)

    @unittest.skipUnless((NATIVE / "bspline_geometry_audit").exists(), "build the standalone audit target first")
    def test_native_cover_detects_an_internal_hole(self):
        result = subprocess.run([str(NATIVE / "bspline_geometry_audit"), "--self-test"],
                                text=True, capture_output=True)
        self.assertEqual(result.returncode, 0, result.stderr)
        self.assertIn("PASS", result.stdout)


if __name__ == "__main__":
    unittest.main()

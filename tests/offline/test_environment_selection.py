"""Analytic fixtures for immutable B-spline selection bounds."""
from pathlib import Path
import sys
import unittest

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[2]/"tools"))
from compare_environment_bspline import block_bounds


class EnvironmentSelectionTest(unittest.TestCase):
    def test_affine_field_has_known_coordinate_derivative_bounds(self):
        z,y,x=np.indices((11,11,11))
        h=.002
        coefficients=.03+h*(.1*x-.2*y+.3*z)
        bound=block_bounds(coefficients,h)
        self.assertLessEqual(bound[0], coefficients.min())
        np.testing.assert_allclose(bound[1:], [.1,.2,.3], atol=1e-14)

    def test_final_stencil_in_a_tile_includes_the_three_control_halo(self):
        coefficients=np.zeros((11,11,11))
        coefficients[-1,-1,-1]=1
        bound=block_bounds(coefficients,1)
        # The last first-support key is 7. Its final coefficient at key 10
        # contributes a positive value/derivative to queries in this tile.
        t=.8
        value=(t**3/6)**3
        derivative=(t*t/2)*(t**3/6)**2
        self.assertGreater(value,0)
        self.assertLessEqual(bound[0],value)
        self.assertTrue(np.all(bound[1:]>=derivative))
        np.testing.assert_allclose(bound[1:],1,atol=1e-15)


if __name__=="__main__":unittest.main()

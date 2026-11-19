"""Whole-ball bounds must handle convex seams and filled internal cavities."""
from pathlib import Path
import sys
import unittest
import numpy as np
import trimesh
sys.path.insert(0,str(Path(__file__).resolve().parents[2]/'tools'))
from audit_c12a_sphere_error import convex_reference
from c12b_union_outward import ball_outward_upper


def box(lower,upper):
    vertices=np.asarray([[x,y,z] for x in (lower[0],upper[0]) for y in (lower[1],upper[1]) for z in (lower[2],upper[2])])
    return convex_reference(vertices)


class UnionOutwardTest(unittest.TestCase):
    def test_shared_internal_face_does_not_limit_the_union_ball(self):
        refs={'left':box([-1,-1,-1],[0,1,1]),'right':box([0,-1,-1],[1,1,1])}
        result=ball_outward_upper([0,0,0],1.005,refs)
        self.assertTrue(result['passed'])
        self.assertLessEqual(result['upper_m'],.010)
        self.assertGreater(result['cells'],0)

    def test_an_exposed_outward_violation_is_rejected(self):
        result=ball_outward_upper([0,0,0],1.02,{'cube':box([-1,-1,-1],[1,1,1])})
        self.assertFalse(result['passed'])
        self.assertGreater(result['witness_m'],.010)

    def test_clear_sphere_surface_cannot_hide_an_enclosed_source_cavity(self):
        refs={
            'left':box([-2,-2,-2],[-.2,2,2]),'right':box([.2,-2,-2],[2,2,2]),
            'front':box([-.2,-2,-2],[.2,-.2,2]),'back':box([-.2,.2,-2],[.2,2,2]),
            'bottom':box([-.2,-.2,-2],[.2,.2,-.2]),'top':box([-.2,-.2,.2],[.2,.2,2]),
        }
        center=np.array([-.5,0,0])
        result=ball_outward_upper(center,1.,refs)
        self.assertFalse(result['passed'])
        self.assertGreater(result['witness_m'],.010)
        self.assertLess(np.linalg.norm(np.array(result['point_m'])-center),.95)

    def test_budget_exhaustion_cannot_be_a_success(self):
        refs={'left':box([-1,-1,-1],[0,1,1]),'right':box([0,-1,-1],[1,1,1])}
        with self.assertRaisesRegex(ValueError,'cell budget'):
            ball_outward_upper([0,0,0],1.005,refs,maximum_cells=1)


if __name__=='__main__':
    unittest.main()

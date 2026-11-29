"""Validate the QP30 experiment and reject accidental configuration changes."""
import copy
import os
from pathlib import Path
import sys
import unittest

ROOT=Path(__file__).resolve().parents[2]
sys.path.insert(0,str(ROOT/'tools'))
from audit_c12b_merit_qp30 import audit,validate_request,cap30_auditor
from audit_c12b_uniform40_merit import read


@unittest.skipUnless(os.environ.get('C12B_MERIT_QP30'),'set C12B_MERIT_QP30 to the finished QP30 run')
class MeritQp30Tests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.directory=Path(os.environ['C12B_MERIT_QP30'])
        cls.request=read(cls.directory/'full_once/request.json')
        cls.baseline=read(cls.directory/'baseline_request.json')

    def test_complete_physical_geometry_merit_and_stop_audit(self):
        report=audit(self.directory)
        self.assertTrue(report['audit_passed'])
        self.assertEqual(report['native_iteration_cap'],30)
        self.assertEqual(report['merit_globalization'],'combined')
        if report['passed']:
            self.assertEqual(report['accepted_targets'],27)
            self.assertEqual(len(report['stops']),10)
        else:
            self.assertTrue(report['failure'])

    def test_normal_phase_cannot_keep_qp40(self):
        request=copy.deepcopy(self.request);request['max_solver_iterations']=40
        with self.assertRaises(AssertionError):validate_request(request,self.baseline)

    def test_dangerous_phase_cannot_keep_qp40(self):
        request=copy.deepcopy(self.request);request['dangerous_max_solver_iterations']=40
        with self.assertRaises(AssertionError):validate_request(request,self.baseline)

    def test_merit_policy_cannot_change(self):
        request=copy.deepcopy(self.request);request['merit_globalization']='legacy'
        with self.assertRaises(AssertionError):validate_request(request,self.baseline)

    def test_clearance_cannot_change(self):
        request=copy.deepcopy(self.request);request['safe_distance_m']=.029
        with self.assertRaises(AssertionError):validate_request(request,self.baseline)

    def test_cost_tolerance_cannot_change(self):
        request=copy.deepcopy(self.request);request['near_stationary_cost_tolerance']=.001
        with self.assertRaises(AssertionError):validate_request(request,self.baseline)

    def test_damping_cross_term_does_not_follow_qp_cap(self):
        checker=cap30_auditor().__globals__['check_case']
        # 40 is 2*k_a in the physical damping cost; 30 is the iteration cap.
        self.assertIn(40,checker.__code__.co_consts)
        self.assertIn(30,checker.__code__.co_consts)


if __name__=='__main__':unittest.main()

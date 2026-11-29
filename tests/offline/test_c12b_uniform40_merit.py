"""Check recorded merit arithmetic, rejection reasons and diagnostic neutrality."""
import copy
import os
from pathlib import Path
import sys
import unittest

ROOT=Path(__file__).resolve().parents[2]
sys.path.insert(0,str(ROOT/'tools'))
from audit_c12b_uniform40_merit import audit,check_event,check_case,read,HARDWARE


@unittest.skipUnless(os.environ.get('C12B_UNIFORM40_MERIT'),'set C12B_UNIFORM40_MERIT to the observed replay')
class Uniform40MeritTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.directory=Path(os.environ['C12B_UNIFORM40_MERIT'])
        cls.result=read(cls.directory/'full_once/result.json')
        cls.event=cls.result['failed_merit']['events'][-1]

    def test_complete_attempt_audit_and_exact_control_replay(self):
        report=audit(self.directory)
        self.assertTrue(report['audit_passed'])
        self.assertFalse(report['passed'])
        self.assertEqual((report['accepted_targets'],report['attempted_targets'],report['cycles']),(7,8,974))
        self.assertTrue(report['numerical_control']['q_v_a_jerk_exactly_equal'])
        self.assertEqual(report['merit_statistics']['regular_checks'],990)
        self.assertEqual(len(report['merit_statistics']['small_tolerance_needed']),1)

    def test_failed_merit_cannot_be_reported_as_passed(self):
        e=copy.deepcopy(self.event);e['merit_pass']=True
        with self.assertRaises(AssertionError):check_event(e)

    def test_large_update_cannot_claim_small_step_allowance(self):
        e=copy.deepcopy(self.event);e['small_step']=True
        with self.assertRaises(AssertionError):check_event(e)

    def test_cost_decomposition_cannot_be_modified(self):
        e=copy.deepcopy(self.event);e['cost']+=.01
        with self.assertRaises(AssertionError):check_event(e)

    def test_iteration_limit_is_not_native_convergence(self):
        e=copy.deepcopy(self.event);e['native_converged']=True
        with self.assertRaises(AssertionError):check_event(e)

    def test_geometry_result_cannot_be_inverted(self):
        e=copy.deepcopy(self.event);e['geometry_feasible']=False
        with self.assertRaises(AssertionError):check_event(e)

    def test_geometrically_valid_candidate_cannot_claim_restoration(self):
        e=copy.deepcopy(self.event);e['restoration']=True
        with self.assertRaises(AssertionError):check_event(e)


if __name__=='__main__':unittest.main()

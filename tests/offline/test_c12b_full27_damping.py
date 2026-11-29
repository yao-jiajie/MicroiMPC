"""Reject altered continuous-task, phase-switch and stop evidence."""
import json
import os
from pathlib import Path
import sys
import tempfile
import unittest

ROOT=Path(__file__).resolve().parents[2]
sys.path.insert(0,str(ROOT/'tools'))
from audit_c12b_full27_damping import audit,check_case


@unittest.skipUnless(os.environ.get('C12B_FULL27_CASES'),'set C12B_FULL27_CASES to completed evidence')
class Full27DampingTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.experiment=Path(os.environ['C12B_FULL27_CASES'])
        cls.label=os.environ.get('C12B_FULL27_LABEL','full_once')
        cls.original=cls.experiment/cls.label

    def altered(self,edit_result=lambda r:None,edit_request=lambda r:None):
        with tempfile.TemporaryDirectory() as temporary:
            case=Path(temporary)
            for name in ('actual_1ms.csv','original_command_audit.csv'):
                (case/name).symlink_to((self.original/name).resolve())
            result=json.loads((self.original/'result.json').read_text())
            request=json.loads((self.original/'request.json').read_text())
            edit_result(result);edit_request(request)
            (case/'result.json').write_text(json.dumps(result))
            (case/'request.json').write_text(json.dumps(request))
            with self.assertRaises(AssertionError):check_case(case)

    def test_full_evidence_and_original_safe_prefix(self):
        result=audit(self.experiment,self.label)
        self.assertTrue(result['audit_passed'])
        self.assertTrue(result['passed'])
        self.assertEqual((result['safe_targets_reached'],result['dangerous_targets_stopped']),(17,10))
        self.assertTrue(result['safe_prefix_comparison']['q_v_a_jerk_exactly_equal'])
        self.assertEqual(len(result['stops']),10)

    def test_changed_goal_is_rejected(self):
        self.altered(edit_request=lambda r:r['targets'][17]['position'].__setitem__(0,0))

    def test_damping_on_safe_goal_is_rejected(self):
        self.altered(lambda r:r['trace'][0]['effective_policy'].update(damping_weight=.0001))

    def test_reset_of_analytic_state_is_rejected(self):
        self.altered(lambda r:r['phase_transitions'][0]['after'].update(a=[0]*6))

    def test_wrong_dangerous_qp_budget_is_rejected(self):
        self.altered(lambda r:r['segments'][17]['effective_policy'].update(max_solver_iterations=8))

    def test_unsettled_acceleration_is_rejected(self):
        self.altered(lambda r:r['trace'][r['segments'][17]['end_cycle']-1].update(executed_maximum_acceleration_rad_s2=.002))

    def test_iteration_limit_is_not_convergence(self):
        def edit(result):
            result['trace'][0]['qp_result'].update(solver_status=1,solver_converged=True)
        self.altered(edit)

    def test_geometry_relaxation_is_rejected(self):
        self.altered(lambda r:r['configuration'].update(environment_clearance_m=.029))

    def test_disabled_damping_on_dangerous_goal_is_rejected(self):
        self.altered(lambda r:r['segments'][17]['effective_policy'].update(damping_weight=0))

    def test_forged_original_geometry_clearance_is_rejected(self):
        with tempfile.TemporaryDirectory() as temporary:
            case=Path(temporary)
            for name in ('actual_1ms.csv','request.json','result.json'):
                (case/name).symlink_to((self.original/name).resolve())
            with (self.original/'original_command_audit.csv').open() as source,(case/'original_command_audit.csv').open('w') as target:
                target.write(next(source));row=next(source).split(',');row[2]='-0.001'
                target.write(','.join(row));target.writelines(source)
            with self.assertRaises(AssertionError):check_case(case)


if __name__=='__main__':unittest.main()

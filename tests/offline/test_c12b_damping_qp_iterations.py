"""Audit single-variable QP caps and reject misleading stop/solver evidence."""
import json
import os
from pathlib import Path
import sys
import tempfile
import unittest

ROOT=Path(__file__).resolve().parents[2]
sys.path.insert(0,str(ROOT/'tools'))
from audit_c12b_damping_qp_iterations import audit,audit_case,inspect_solver


@unittest.skipUnless(os.environ.get('C12B_DAMPING_QP_CASES'),'set C12B_DAMPING_QP_CASES to completed runs')
class DampingQpIterationTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):cls.base=Path(os.environ['C12B_DAMPING_QP_CASES'])

    def altered(self,edit,source='qp8_danger_27',geometry=False,solver_only=False):
        original=self.base/source
        request=json.loads((original/'request.json').read_text())
        with tempfile.TemporaryDirectory() as temporary:
            case=Path(temporary)
            for path in original.iterdir():
                if path.is_file() and path.name not in ('result.json','original_command_audit.csv'):
                    (case/path.name).symlink_to(path.resolve())
            result=json.loads((original/'result.json').read_text());edit(result)
            (case/'result.json').write_text(json.dumps(result))
            text=(original/'original_command_audit.csv').read_text()
            if geometry:
                lines=text.splitlines();row=lines[2].split(',');row[2]='-0.001';lines[2]=','.join(row);text='\n'.join(lines)+'\n'
            (case/'original_command_audit.csv').write_text(text)
            with self.assertRaises(AssertionError):
                if solver_only:inspect_solver(result['trace'],result['segments'][0]['initial_state'])
                else:audit_case(case,qp_cap=request['max_solver_iterations'])

    def test_single_variable_matrix_hard_gates_and_baseline_reproduction(self):
        report=audit(self.base)
        self.assertTrue(report['audit_passed'])
        self.assertEqual(sum(c.get('historical_qp8_command_and_result_exactly_equal',False) for c in report['cases']),2)
        for cap in (8,12,20):self.assertGreaterEqual(sum(c['qp_cap']==cap for c in report['cases']),2)

    def test_misreported_native_iteration_cap_is_rejected(self):
        self.altered(lambda r:r['effective_profile17'].update(max_solver_iterations=20))

    def test_iteration_limit_cannot_be_claimed_as_convergence(self):
        def edit(r):
            r['trace'][-1]['qp_result']['solver_converged']=True
            r['trace'][-1]['cost_audit']['solver_converged']=True
        self.altered(edit,solver_only=True)

    def test_failed_long_observation_cannot_be_claimed_as_a_stop(self):
        def edit(r):
            r.update(passed=True,online_passed=True)
            r['segments'][0].update(accepted=True,settled_cycles=200)
        self.altered(edit)

    def test_changed_damping_weight_is_rejected(self):
        self.altered(lambda r:r['damping_feedback_cost'].update(weight=.001))

    def test_relaxed_clearance_is_rejected(self):
        self.altered(lambda r:r['configuration'].update(environment_clearance_m=.029))

    def test_omitted_damping_objective_is_rejected(self):
        self.altered(lambda r:r['trace'][0]['cost_audit'].update(damping_feedback=0))

    def test_original_geometry_violation_is_rejected(self):
        self.altered(lambda r:None,geometry=True)


if __name__=='__main__':unittest.main()

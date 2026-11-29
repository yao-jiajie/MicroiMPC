"""Verify that cost acceptance changes without weakening motion or geometry."""
import json
import os
from pathlib import Path
import sys
import tempfile
import unittest

ROOT=Path(__file__).resolve().parents[2]
sys.path.insert(0,str(ROOT/'tools'))
from audit_c12b_merit_allowance import audit,audit_case


@unittest.skipUnless(os.environ.get('C12B_MERIT_ALLOWANCE_CASES'),'set C12B_MERIT_ALLOWANCE_CASES to completed runs')
class MeritAllowanceTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.base=Path(os.environ['C12B_MERIT_ALLOWANCE_CASES'])
        cls.suite=json.loads((cls.base/'summary.json').read_text())
        cls.selected=cls.suite['selected_cost_allowance'] or cls.suite.get('short_window_first_passing_cost_allowance',.0002)
        cls.deep=next(ROOT/t['case'] for t in cls.suite['trials'] if t['passed'] and
            t['cost_allowance']==cls.selected and t['case'].endswith('danger_27') and t['dwell']==20)

    def altered(self,edit,source=None,geometry=False,expected_error=AssertionError):
        original=source or self.deep
        request=json.loads((original/'request.json').read_text())
        with tempfile.TemporaryDirectory() as temporary:
            case=Path(temporary)
            for p in original.iterdir():
                if p.is_file() and p.name not in ('result.json','original_command_audit.csv'):
                    (case/p.name).symlink_to(p.resolve())
            result=json.loads((original/'result.json').read_text());edit(result)
            (case/'result.json').write_text(json.dumps(result))
            content=(original/'original_command_audit.csv').read_text()
            if geometry:
                lines=content.splitlines();row=lines[2].split(',');row[2]='-0.001';lines[2]=','.join(row)
                content='\n'.join(lines)+'\n'
            (case/'original_command_audit.csv').write_text(content)
            with self.assertRaises(expected_error):
                audit_case(case,maximum_cycles=request['maximum_cycles_per_target'],
                           cost_allowance=request['near_stationary_cost_tolerance'])

    def test_one_parameter_scope_reproducible_rejection_and_sustained_stop(self):
        report=audit(self.base)
        self.assertTrue(report['audit_passed'])
        self.assertGreaterEqual(len(report['repeat_and_long_observation_prefix_checks']),4)
        self.assertEqual(report['selected_cost_allowance'],self.suite['selected_cost_allowance'])

    def test_misreported_effective_cost_allowance_is_rejected(self):
        self.altered(lambda r:r['effective_profile17'].update(near_stationary_cost_tolerance=.009))

    def test_changed_physical_limits_are_rejected(self):
        self.altered(lambda r:r['configuration']['motion_limit_scales'].update(velocity=1))

    def test_environment_clearance_relaxation_is_rejected(self):
        self.altered(lambda r:r['configuration'].update(environment_clearance_m=.029))

    def test_false_stopping_claim_is_rejected(self):
        def edit(r):
            r.update(passed=True,online_passed=True)
            r['segments'][0].update(accepted=True,settled_cycles=20)
        self.altered(edit,source=self.base/'original_allowance_danger_27')

    def test_short_window_success_cannot_hide_failed_long_observation(self):
        def edit(r):
            r.update(passed=True,online_passed=True)
            r['segments'][0].update(accepted=True,settled_cycles=200)
        self.altered(edit,source=self.base/'hold200_danger_27')

    def test_zeroed_velocity_without_consistent_cubic_is_rejected(self):
        self.altered(lambda r:r['trace'][0]['v'].__setitem__(0,0),expected_error=ValueError)

    def test_original_geometry_violation_is_rejected(self):
        self.altered(lambda r:None,geometry=True)


if __name__=='__main__':unittest.main()

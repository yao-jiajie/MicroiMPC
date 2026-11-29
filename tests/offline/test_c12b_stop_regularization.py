"""Regression checks of the real v/a-only experiment and its evidence gates."""
import copy
import json
import os
from pathlib import Path
import sys
import tempfile
import unittest

ROOT=Path(__file__).resolve().parents[2]
sys.path.insert(0,str(ROOT/'tools'))
from audit_c12b_stop_regularization import audit_case


@unittest.skipUnless(os.environ.get('C12B_STOP_REGULARIZATION_CASES'),'set C12B_STOP_REGULARIZATION_CASES to completed experiments')
class AbsoluteRegularizationTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.base=Path(os.environ['C12B_STOP_REGULARIZATION_CASES'])
        cls.summary=json.loads((cls.base/'summary.json').read_text())
        cls.cases=[ROOT/t['case'] for t in cls.summary['trials']]

    def altered(self,source,edit_result=None,edit_geometry=False):
        with tempfile.TemporaryDirectory() as temporary:
            case=Path(temporary)
            for path in source.iterdir():
                if path.is_file() and path.name not in ('result.json','original_command_audit.csv'):
                    (case/path.name).symlink_to(path.resolve())
            result=json.loads((source/'result.json').read_text())
            if edit_result:edit_result(result)
            (case/'result.json').write_text(json.dumps(result))
            geometry=(source/'original_command_audit.csv').read_text()
            if edit_geometry:
                lines=geometry.splitlines();columns=lines[2].split(',');columns[2]='-0.001';lines[2]=','.join(columns)
                geometry='\n'.join(lines)+'\n'
            (case/'original_command_audit.csv').write_text(geometry)
            with self.assertRaises(AssertionError):audit_case(case)

    def test_all_recorded_trials_keep_original_targets_hard_gates_and_exact_cost(self):
        self.assertEqual(len(self.cases),6)
        for case in self.cases:
            with self.subTest(case=case.name):self.assertTrue(audit_case(case)['audit_passed'])

    def test_position_cost_cannot_be_hidden_in_the_v_a_only_profile(self):
        self.altered(self.base/'medium_danger_25',lambda r:r['absolute_regularization'].update(position=.1))

    def test_false_stop_success_is_rejected_using_physical_motion_evidence(self):
        def change(r):
            r.update(passed=True,online_passed=True)
            r['segments'][0].update(accepted=True,settled_cycles=20)
        self.altered(self.base/'baseline_danger_25',change)

    def test_omitted_cost_component_is_rejected(self):
        self.altered(self.base/'medium_danger_25',lambda r:r['trace'][-1]['cost_audit'].update(absolute_velocity=0))

    def test_original_geometry_violation_is_rejected_despite_passed_status(self):
        self.altered(self.base/'medium_danger_25',edit_geometry=True)


if __name__=='__main__':unittest.main()

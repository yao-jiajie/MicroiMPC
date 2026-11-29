"""Check recorded original-cost experiments and rejection of altered evidence."""
import json
import os
from pathlib import Path
import sys
import tempfile
import unittest

ROOT=Path(__file__).resolve().parents[2]
sys.path.insert(0,str(ROOT/'tools'))
from audit_c12b_stop_regularization import audit_case
from audit_c12b_tracking_cost import audit


@unittest.skipUnless(os.environ.get('C12B_TRACKING_COST_CASES'),'set C12B_TRACKING_COST_CASES to completed experiments')
class TrackingCostTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):cls.base=Path(os.environ['C12B_TRACKING_COST_CASES'])

    def test_all_profiles_change_only_original_weights_and_keep_hard_motion_and_geometry_gates(self):
        report=audit(self.base)
        self.assertTrue(report['audit_passed'])
        self.assertGreaterEqual(len(report['cases']),8)
        self.assertEqual(sum(c.get('historical_command_prefix_equal',False) for c in report['cases']),2)

    def altered(self,change):
        source=self.base/'baseline_danger_25'
        with tempfile.TemporaryDirectory() as directory:
            case=Path(directory)
            for p in source.iterdir():
                if p.is_file() and p.name!='result.json':(case/p.name).symlink_to(p.resolve())
            result=json.loads((source/'result.json').read_text());change(result)
            (case/'result.json').write_text(json.dumps(result))
            with self.assertRaises(AssertionError):audit_case(case,maximum_cycles=400)

    def test_tampered_execution_goal_is_rejected(self):
        self.altered(lambda r:r['segments'][0]['execution_goal_rad'].__setitem__(0,r['segments'][0]['execution_goal_rad'][0]+.01))

    def test_false_stop_claim_is_rejected_using_recorded_motion(self):
        def change(r):
            r.update(passed=True,online_passed=True)
            r['segments'][0].update(accepted=True,settled_cycles=20)
        self.altered(change)

    def test_extra_absolute_derivative_cost_is_rejected(self):
        self.altered(lambda r:r['absolute_regularization'].update(velocity=.1))

    def test_tampered_native_objective_is_rejected(self):
        self.altered(lambda r:r['trace'][-1]['cost_audit'].update(native_objective=-1.))


if __name__=='__main__':unittest.main()

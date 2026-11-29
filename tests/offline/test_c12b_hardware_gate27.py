"""Verify the original geometry boundary and reject altered 17+10 evidence."""
import json
import os
from pathlib import Path
import sys
import tempfile
import unittest

ROOT=Path(__file__).resolve().parents[2]
sys.path.insert(0,str(ROOT/'tools'))
from audit_c12b_hardware_gate27 import audit,check_case,read


@unittest.skipUnless(os.environ.get('C12B_HARDWARE_GATE27'),'set C12B_HARDWARE_GATE27 to completed evidence')
class HardwareGate27Tests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.directory=Path(os.environ['C12B_HARDWARE_GATE27'])
        cls.case=cls.directory/'full_once'
        cls.hardware=read(cls.directory/'hardware_request.json')

    def altered(self,edit_result=lambda r:None,edit_request=lambda r:None):
        with tempfile.TemporaryDirectory() as temporary:
            case=Path(temporary)
            for name in ('actual_1ms.csv','original_command_audit.csv','summary.json'):
                (case/name).symlink_to((self.case/name).resolve())
            result=read(self.case/'result.json');request=read(self.case/'request.json')
            edit_result(result);edit_request(request)
            (case/'result.json').write_text(json.dumps(result));(case/'request.json').write_text(json.dumps(request))
            with self.assertRaises(AssertionError):check_case(case,self.hardware)

    def test_complete_sequence_and_hardware_command_identity(self):
        report=audit(self.directory)
        self.assertTrue(report['passed'])
        self.assertEqual(report['accepted_targets'],27)
        self.assertTrue(report['hardware_prefix_comparison']['q_v_a_equal_within_tolerance'])
        self.assertTrue(report['hardware_prefix_comparison']['all_reached_states_exactly_equal'])
        self.assertEqual(len(report['stops']),10)

    def test_extra_execution_geometry_veto_is_rejected(self):
        self.altered(lambda r:r['validation_policy'].update(execution_geometry_veto=True))

    def test_extra_dense_query_is_rejected(self):
        self.altered(lambda r:r.update(model_queries_during_online=r['model_queries_during_online']+1))

    def test_predicted_clearance_cannot_be_bypassed(self):
        self.altered(lambda r:r['trace'][0].update(accepted_prediction_minimum_h_m=-.001))

    def test_unqueried_geometry_cannot_be_reported_as_measured(self):
        self.altered(lambda r:r['trace'][0]['geometry'].update(model_h_m=0))

    def test_hardware_numerical_configuration_is_preserved(self):
        self.altered(edit_request=lambda r:r.update(near_stationary_cost_tolerance=.001))

    def test_no_damping_on_original_targets(self):
        self.altered(lambda r:r['trace'][0]['effective_policy'].update(damping_weight=.001))

    def test_unsettled_acceleration_is_rejected(self):
        self.altered(lambda r:r['trace'][-1].update(executed_maximum_acceleration_rad_s2=.002))

    def test_disabled_physical_gate_is_rejected(self):
        self.altered(lambda r:r['trace'][0].update(physical_limits_verified=False))

    def test_changed_goal_is_rejected(self):
        self.altered(edit_request=lambda r:r['targets'][17]['position'].__setitem__(0,0))


if __name__=='__main__':unittest.main()

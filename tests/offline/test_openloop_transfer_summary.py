"""Reject changed physics and missing audits in transfer performance summaries."""
from copy import deepcopy
from pathlib import Path
import sys
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parents[2]/'tools'))
from summarize_openloop_transfer import audited_result, check_request


class OpenloopTransferSummaryTest(unittest.TestCase):
    def test_output_path_and_implicit_four_samples_do_not_change_the_problem(self):
        base = {'targets': [{'position': [0]}], 'safe_distance_m': .03}
        request = dict(base, output_json='new.json', segment_samples=4,
                       hpipm_primal_check_after=4, hpipm_primal_check_interval=2,
                       hpipm_seed_repair_iterations=8)
        check_request(base, request, 'seed4')
        for changed in ({'safe_distance_m': .02}, {'feedback_control': {}},
                        {'hpipm_riccati_metric': True}, {'segment_samples': 8},
                        {'targets': [{'position': [1]}]}):
            with self.subTest(changed=changed), self.assertRaises(ValueError):
                check_request(base, dict(request, **changed), 'seed4')

    def fixture(self):
        request = {'hpipm_primal_check_after': 4, 'hpipm_primal_check_interval': 2,
                   'hpipm_seed_repair_iterations': 8}
        result = {'robot_transport_opened': False, 'horizon': 32, 'control_period_s': .016,
                  'control_cycle_budget_s': 0, 'cycles': 1,
                  'clearance_profile': {'initial_environment_m': .03, 'terminal_environment_m': .03, 'self_m': .001},
                  'prediction_sampling': {'future_geometry_poses': 128},
                  'provider': {'query_workers': 7, 'field_shift_m': .0001,
                               'validation_clearance_kind': 'complete_minimum', 'self_backend': 'shua'},
                  'prediction_configuration': {'riccati_metric': False, 'seed_repair_iterations': 8,
                      'primal_check_after': 4, 'primal_check_interval': 2, 'max_solver_iterations': 8},
                  'joint_limits': {'dof': 1, 'q_min': [-1], 'q_max': [1], 'v_max': [1], 'a_max': [1], 'jerk_max': [1]},
                  'initial_state': {'q': [0], 'v': [0], 'a': [0]}, 'all_reached': False, 'failure': 'test failure',
                  'trace': [{'elapsed_ms': 2, 'q': [0], 'v': [0], 'a': [0], 'jerk': [0],
                      'min_original_1ms_h_m': .01, 'min_original_environment_1ms_h_m': None,
                      'min_original_self_1ms_h_m': .01},
                      {'elapsed_ms': 3, 'q': [0], 'v': [0], 'a': [0], 'jerk': [0],
                      'min_original_1ms_h_m': .01, 'min_original_environment_1ms_h_m': .02,
                      'min_original_self_1ms_h_m': .01}],
                  'failed_cycle': {'elapsed_ms': 20}}
        result['cycles'] = len(result['trace'])
        return request, result

    def test_failed_attempt_is_counted_and_out_of_range_environment_is_not_zero(self):
        request, result = self.fixture()
        record, elapsed = audited_result(result, request, 'seed4')
        self.assertEqual(elapsed, [2, 3, 20])
        self.assertEqual(record['timing']['over_16ms'], 1)
        self.assertFalse(record['completed'])
        self.assertEqual(record['original_geometry_minimum_h_m']['environment'], .02)
        self.assertEqual(record['original_geometry_null_cycle_counts']['environment'], 1)

    def test_missing_global_or_violating_sample_audit_rejects(self):
        request, base = self.fixture()
        for changed in (None, -.001):
            result = deepcopy(base)
            result['trace'][0]['min_original_1ms_h_m'] = changed
            with self.subTest(changed=changed), self.assertRaises(ValueError):
                audited_result(result, request, 'seed4')

    def test_effective_config_and_analytic_physical_limits_are_mandatory(self):
        request, base = self.fixture()
        result = deepcopy(base)
        result['prediction_configuration']['seed_repair_iterations'] = 0
        with self.assertRaises(ValueError): audited_result(result, request, 'seed4')
        result = deepcopy(base)
        result['trace'][0]['jerk'] = [2]
        with self.assertRaises(ValueError): audited_result(result, request, 'seed4')


if __name__ == '__main__':
    unittest.main()

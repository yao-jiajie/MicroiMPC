"""The original first 16 targets stop before the previously rejected final segment."""
import json
import os
from pathlib import Path
import subprocess
import tempfile
import unittest
from unittest.mock import patch

import test_c12b_six_goals as six

entry = six.entry


class SelectionTests(unittest.TestCase):
    target_count = 16
    ready_flag = 'SIXTEEN_GOAL_HARDWARE_READY'
    test_hardware_keeps_reset_command_and_postchecks_only_final_target = \
        six.SelectionTests.test_hardware_keeps_reset_command_and_postchecks_only_final_target

    def test_exact_first_sixteen_and_separate_velocity_limits(self):
        task = json.loads(entry.TASK.read_text())
        start, targets = entry.load_selected_targets(16)
        self.assertEqual(start, task['start'])
        self.assertEqual(targets, [{k: t[k] for k in ('name', 'position')} for t in task['targets'][:16]])
        self.assertEqual(targets[-1]['name'], 'right_back_outside')
        self.assertNotIn('right_back_inside', [t['name'] for t in targets])
        self.assertEqual(entry.motion_limit_scales(16), {'velocity': .5, 'acceleration': 1., 'jerk': 1.})
        self.assertIsNone(entry.motion_limit_scale(16))
        self.assertEqual(entry.motion_limit_scales(6), entry.motion_limit_scales(16))
        self.assertEqual(entry.motion_limit_scales(17), {'velocity': .5, 'acceleration': 1., 'jerk': 1.})
        self.assertEqual(entry.motion_limit_scale(1), .5)
        self.assertEqual(entry.motion_limit_scale(2), .5)
        self.assertEqual(entry.load_task(), (start, targets[0]))

    def test_unvalidated_send_and_fixed_research_budget_are_rejected_before_reads(self):
        for ready, extra in ((False, []), (True, ['--queued-work-cap-ms', '32'])):
            with self.subTest(ready=ready), patch.object(entry, self.ready_flag, ready), \
                    patch.object(entry, 'ensure_native') as build, patch.object(entry.comm, 'ReadOnlyWeb') as web:
                with self.assertRaises(SystemExit):
                    entry.main(['--target-count', '16', '--mode', 'send', *extra])
                build.assert_not_called()
                web.assert_not_called()


@unittest.skipUnless(os.environ.get('C12B_SIXTEEN_GOAL_CASE'), 'set C12B_SIXTEEN_GOAL_CASE to a completed loopback')
class SequenceEvidenceTests(six.SequenceEvidenceTests):
    __unittest_skip__ = not bool(os.environ.get('C12B_SIXTEEN_GOAL_CASE'))
    target_count = 16
    fault_output_env = 'C12B_SIXTEEN_FAULT_CASE_DIR'

    @classmethod
    def setUpClass(cls):
        cls.case = Path(os.environ['C12B_SIXTEEN_GOAL_CASE']).resolve()
        cls.result = json.loads((cls.case/'result.json').read_text())
        cls.request = json.loads((cls.case/'request.json').read_text())
        cls.session = json.loads((cls.case/'session.json').read_text())

    test_derivative_scale_and_asset_preflight_changes_are_rejected_before_tcp = \
        six.ValidatedEndpointEvidenceTests.test_derivative_scale_and_asset_preflight_changes_are_rejected_before_tcp

    def test_sixteenth_goal_ends_without_reset_or_reduced_clearance(self):
        r = self.result
        self.assertEqual(r['target_name'], 'right_back_outside')
        self.assertEqual(r['active_target_index'], 15)
        self.assertEqual(r['prediction_seed_resets_on_goal_change'], 0)
        self.assertEqual(r['prediction_seed_reset_before_target_indices'], [])
        self.assertEqual(r['maximum_backtracking_steps'], 3)
        self.assertEqual(self.request['safe_distance_m'], .030)
        self.assertEqual(self.request['terminal_environment_clearance_m'], .030)
        self.assertEqual([e['index'] for e in r['endpoint_geometry']], list(range(16)))
        self.assertTrue(all(e['minimum_model_h_m'] >= -1e-5 for e in r['endpoint_geometry']))
        self.assertLess(r['packets'], 4096)
        self.assertLess(r['samples'], 65536)

    def test_native_rejects_changed_clearance_backtracking_or_seed_policy_before_tcp(self):
        variants = [('request', {'safe_distance_m': .029}),
                    ('request', {'terminal_environment_clearance_m': .029}),
                    ('request', {'backtracking_steps': 4}),
                    ('request', {'max_solver_iterations': 64}),
                    ('session', {'prediction_seed_reset_before_target_indices': [15]}),
                    ('session', {'target_count': 17})]
        for kind, update in variants:
            with self.subTest(kind=kind, update=update), tempfile.TemporaryDirectory() as temporary:
                output = Path(temporary)
                request = dict(self.request, **(update if kind == 'request' else {}))
                session = dict(self.session, **(update if kind == 'session' else {}))
                (output/'request.json').write_text(json.dumps(request))
                (output/'session.json').write_text(json.dumps(session))
                process = subprocess.run([str(entry.BUILD/'c12b_first_goal'), str(output/'request.json'),
                    str(output/'session.json'), str(output), '--validate-only'], env=entry.comm.runtime_environment(),
                    stdout=subprocess.PIPE, stderr=subprocess.STDOUT, timeout=10)
                self.assertNotEqual(process.returncode, 0)
                data = json.loads((output/'result.json').read_text())
                self.assertFalse(data['prepared'] or data['tcp_connection_attempted'])


if __name__ == '__main__':
    unittest.main()

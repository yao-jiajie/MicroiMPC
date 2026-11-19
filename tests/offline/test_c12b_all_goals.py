"""The original 17-target task uses the validated six-target cabinet path."""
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
    target_count = 17
    ready_flag = 'ALL_GOALS_HARDWARE_READY'
    test_hardware_keeps_reset_command_and_postchecks_only_final_target = \
        six.SelectionTests.test_hardware_keeps_reset_command_and_postchecks_only_final_target

    def test_original_task_is_complete_and_uses_velocity_point_five(self):
        task = json.loads(entry.TASK.read_text())
        start, targets = entry.load_selected_targets(17)
        self.assertEqual(len(task['targets']), 17)
        self.assertEqual(start, task['start'])
        self.assertEqual(targets, [{k: t[k] for k in ('name', 'position')} for t in task['targets']])
        self.assertEqual(targets[:6], entry.load_selected_targets(6)[1])
        self.assertEqual(entry.motion_limit_scales(17), {'velocity': .5, 'acceleration': 1., 'jerk': 1.})
        self.assertEqual(entry.motion_limit_scales(6), {'velocity': .5, 'acceleration': 1., 'jerk': 1.})
        self.assertIsNone(entry.motion_limit_scale(17))
        self.assertEqual(entry.load_task(), (start, targets[0]))

    def test_unvalidated_send_and_fixed_research_budget_are_rejected_before_reads(self):
        for ready, extra in ((False, []), (True, ['--queued-work-cap-ms', '32'])):
            with self.subTest(ready=ready), patch.object(entry, self.ready_flag, ready), \
                    patch.object(entry, 'ensure_native') as build, patch.object(entry.comm, 'ReadOnlyWeb') as web:
                with self.assertRaises(SystemExit):
                    entry.main(['--target-count', '17', '--mode', 'send', *extra])
                build.assert_not_called()
                web.assert_not_called()


@unittest.skipUnless(os.environ.get('C12B_ALL_GOAL_CASE'), 'set C12B_ALL_GOAL_CASE to a completed loopback')
class SequenceEvidenceTests(six.SequenceEvidenceTests):
    __unittest_skip__ = not bool(os.environ.get('C12B_ALL_GOAL_CASE'))
    target_count = 17
    fault_output_env = 'C12B_ALL_FAULT_CASE_DIR'
    expected_scp_iterations = 3

    @classmethod
    def setUpClass(cls):
        cls.case = Path(os.environ['C12B_ALL_GOAL_CASE']).resolve()
        cls.result = json.loads((cls.case/'result.json').read_text())
        cls.request = json.loads((cls.case/'request.json').read_text())
        cls.session = json.loads((cls.case/'session.json').read_text())

    test_derivative_scale_and_asset_preflight_changes_are_rejected_before_tcp = \
        six.ValidatedEndpointEvidenceTests.test_derivative_scale_and_asset_preflight_changes_are_rejected_before_tcp

    def test_endpoint_checks_and_stream_storage_cover_every_selected_target(self):
        self.assertEqual([x['index'] for x in self.result['endpoint_geometry']], list(range(17)))
        for endpoint in self.result['endpoint_geometry']:
            self.assertGreaterEqual(endpoint['minimum_model_h_m'], -1e-5)
        self.assertLess(self.result['packets'], 4096)
        self.assertLess(self.result['samples'], 65536)
        self.assertEqual(self.session['max_duration_s'], 60)
        self.assertEqual(self.result['maximum_backtracking_steps'], 3)
        self.assertEqual(self.result['prediction_seed_resets_on_goal_change'], 0)
        self.assertEqual(self.result['prediction_seed_reset_before_target_indices'], [])
        self.assertEqual(self.result['maximum_nonlinear_restoration_steps'], 4)
        self.assertEqual(self.result['restoration_cost_increase_fraction'], .05)
        self.assertEqual(self.request['correction_projection_iterations'], 64)
        self.assertEqual(self.request['safe_distance_m'], .030)
        self.assertEqual(self.request['terminal_environment_clearance_m'], .030)

    def test_native_refuses_relaxed_clearance_or_changed_iteration_policy_before_tcp(self):
        for update in ({'safe_distance_m': .029}, {'terminal_environment_clearance_m': .029},
                       {'backtracking_steps': 0}, {'max_solver_iterations': 64},
                       {'prediction_max_iterations': 6}, {'nonlinear_restoration_steps': 5},
                       {'restoration_cost_increase_fraction': .1}):
            with self.subTest(update=update), tempfile.TemporaryDirectory() as temporary:
                output = Path(temporary)
                (output/'request.json').write_text(json.dumps(dict(self.request, **update)))
                result = subprocess.run([str(entry.BUILD/'c12b_first_goal'), str(output/'request.json'),
                    str(self.case/'session.json'), str(output), '--validate-only'],
                    env=entry.comm.runtime_environment(), stdout=subprocess.PIPE, stderr=subprocess.STDOUT, timeout=10)
                self.assertNotEqual(result.returncode, 0)
                data = json.loads((output/'result.json').read_text())
                self.assertFalse(data['prepared'] or data['tcp_connection_attempted'])

    def test_nonlinear_restoration_starts_only_in_last_target_and_keeps_complete_hard_audit(self):
        trace = self.result['trace']
        prefix = [x for x in trace if x['target_index'] < 16]
        self.assertTrue(all(x['nonlinear_restorations'] == 0 and not x['nonlinear_recovery_active'] for x in prefix))
        tail = [x for x in trace if x['target_index'] == 16]
        self.assertTrue(any(x['nonlinear_restorations'] > 0 for x in tail))
        self.assertTrue(any(x['nonlinear_recovery_active'] for x in tail))
        self.assertTrue(all(0 <= x['nonlinear_restorations'] <= 16 for x in tail))
        self.assertTrue(self.result['original_geometry_audit']['performed'] and self.result['original_geometry_audit']['passed'])
        self.assertTrue(all(x['work_ms'] <= x['effective_work_budget_ms'] for x in trace))
        self.assertFalse(any(a['work_ms'] > 16 and b['work_ms'] > 16 for a, b in zip(trace, trace[1:])))

    def test_recovery_ack_loss_does_not_commit_the_projected_performance_exception(self):
        import microi_mpc as codec
        from agilebot_mock_rpc import MockTrajectoryRpc
        from mock_agilebot_controller import MockAgilebotController
        trace = next(x for x in self.result['trace'] if x['recovery_accepted_without_descent'])
        fault_seq = trace['seq']
        server = MockAgilebotController(codec, fifo_size=self.expected_fifo_size, compact_recording=True,
                                        fault='drop_ack', fault_seq=fault_seq).start()
        rpc = MockTrajectoryRpc()
        rpc.enter_ready = lambda: server.connection_ready.wait(.25)
        rpc.exit_ready = lambda: server.stops > 0
        try:
            with tempfile.TemporaryDirectory() as temporary:
                output = Path(temporary)
                session = dict(self.session, controller_ip='127.0.0.1', tcp_port=server.port,
                               mock_use_rpc=True, rpc_port=rpc.port)
                (output/'request.json').write_text(json.dumps(self.request))
                (output/'session.json').write_text(json.dumps(session))
                with (output/'native.log').open('w') as log:
                    process = subprocess.run([str(entry.BUILD/'c12b_first_goal'), str(output/'request.json'),
                        str(output/'session.json'), str(output)], env=entry.comm.runtime_environment(),
                        stdout=log, stderr=subprocess.STDOUT, timeout=75)
                server.join()
                data = json.loads((output/'result.json').read_text())
                self.assertNotEqual(process.returncode, 0)
                self.assertFalse(data['passed'] or data['all_reached'] or data['native_passed'])
                self.assertIn('ACK', data['failure'])
                self.assertEqual(server.stops, 1)
                self.assertEqual(server.received_segments, fault_seq+1)
                self.assertEqual(server.acknowledged, list(range(fault_seq)))
                previous = self.result['wire'][fault_seq*16-1]
                for key in ('q', 'v', 'a'):
                    for actual, expected in zip(data['final_state'][key], previous[key]):
                        self.assertAlmostEqual(actual, expected, delta=2e-12)
                # Verify the failed payload is the normal run's valid projected
                # candidate. It reached the mock but must not become command state.
                failed = server.segments[-1]
                for offset, point in enumerate(failed['points']):
                    expected = self.result['wire'][fault_seq*16+offset]
                    for field, key in (('position', 'q'), ('velocity', 'v'), ('acceleration', 'a')):
                        self.assertEqual(point[field][:6], expected[key])
                (output/'fault_observation.json').write_text(json.dumps({
                    'fault_seq': fault_seq, 'valid_projected_packet_received': True,
                    'normal_candidate_used_performance_exception': True, 'failed_packet_committed': False,
                    'received_packets': server.received_segments, 'acknowledged_packets': len(server.acknowledged),
                    'protocol_stops': server.stops, 'scope': 'loopback command rollback; physical playback unknown'},
                    indent=2)+'\n')
                if os.environ.get('C12B_RECOVERY_FAULT_CASE_DIR'):
                    import shutil
                    shutil.copytree(output, os.environ['C12B_RECOVERY_FAULT_CASE_DIR'])
        finally:
            server.close()
            rpc.close()


@unittest.skipUnless(os.environ.get('C12B_ALL_VALIDATED_CASE'), 'set C12B_ALL_VALIDATED_CASE to endpoint validation')
class ValidatedEndpointEvidenceTests(unittest.TestCase):
    target_count = 17

    @classmethod
    def setUpClass(cls):
        cls.case = Path(os.environ['C12B_ALL_VALIDATED_CASE']).resolve()
        cls.result = json.loads((cls.case/'result.json').read_text())
        cls.request = json.loads((cls.case/'request.json').read_text())
        cls.session = json.loads((cls.case/'session.json').read_text())

    test_native_rejects_changed_later_target_and_unselected_counts_before_tcp = \
        six.SequenceEvidenceTests.test_native_rejects_changed_later_target_and_unselected_counts_before_tcp
    test_derivative_scale_and_asset_preflight_changes_are_rejected_before_tcp = \
        six.ValidatedEndpointEvidenceTests.test_derivative_scale_and_asset_preflight_changes_are_rejected_before_tcp
    test_mir_and_mpc_share_the_uniform_model_limits = \
        six.first.NativeEvidenceTests.test_mir_and_mpc_share_the_uniform_model_limits

    def test_all_endpoints_are_checked_without_claiming_a_complete_run(self):
        r = self.result
        self.assertTrue(r['prepared'] and r['validation_only'])
        self.assertFalse(r['passed'] or r['tcp_connection_attempted'] or r['physical_arrival_verified'])
        self.assertEqual([x['index'] for x in r['endpoint_geometry']], list(range(17)))
        for endpoint in r['endpoint_geometry']:
            self.assertGreaterEqual(endpoint['minimum_model_h_m'], -1e-5)
        self.assertEqual(r['maximum_scp_iterations'], 3)

    def test_native_requires_fresh_completed_reset_for_hardware_before_connection(self):
        with tempfile.TemporaryDirectory() as temporary:
            output = Path(temporary)
            session = dict(self.session, transport='agilebot', controller_ip=entry.comm.IP,
                           initial_command_source='stationary_servo_feedback')
            (output/'session.json').write_text(json.dumps(session))
            result = subprocess.run([str(entry.BUILD/'c12b_first_goal'), str(self.case/'request.json'),
                str(output/'session.json'), str(output), '--validate-only'], env=entry.comm.runtime_environment(),
                stdout=subprocess.PIPE, stderr=subprocess.STDOUT, timeout=10)
            self.assertNotEqual(result.returncode, 0)
            data = json.loads((output/'result.json').read_text())
            self.assertIn('start must come from the completed reset command', data['failure'])
            self.assertFalse(data['prepared'] or data['tcp_connection_attempted'])


@unittest.skipUnless(os.environ.get('C12B_ALL_REJECTED_CASE'), 'set C12B_ALL_REJECTED_CASE to the full-stream rejection')
class RejectedSequenceEvidenceTests(unittest.TestCase):
    expect_complete = False
    target_count = 17
    expected_limit_scales = {'velocity': .5, 'acceleration': 1., 'jerk': 1.}

    @classmethod
    def setUpClass(cls):
        cls.case = Path(os.environ['C12B_ALL_REJECTED_CASE']).resolve()
        cls.result = json.loads((cls.case/'result.json').read_text())
        cls.request = json.loads((cls.case/'request.json').read_text())
        cls.session = json.loads((cls.case/'session.json').read_text())

    test_all_sent_cubics_have_continuous_analytic_states_and_extrema_within_scaled_limits = \
        six.first.NativeEvidenceTests.test_all_sent_cubics_have_continuous_analytic_states_and_extrema_within_scaled_limits
    test_mir_and_mpc_share_the_uniform_model_limits = \
        six.first.NativeEvidenceTests.test_mir_and_mpc_share_the_uniform_model_limits

    def test_last_target_rejection_stops_without_sending_or_committing_the_failed_candidate(self):
        r = self.result
        self.assertFalse(r['passed'] or r['native_passed'] or r['all_reached'] or r['physical_arrival_verified'])
        self.assertEqual(r['targets'], entry.load_selected_targets(17)[1])
        self.assertEqual([x['index'] for x in r['reached_targets']], list(range(16)))
        self.assertEqual(r['active_target_index'], 16)
        self.assertIn('geometry', r['failure'])
        self.assertFalse(r['original_geometry_audit']['performed'])
        packets = json.loads((self.case/'packet_timing.json').read_text())
        self.assertEqual(r['packets'], r['cycles']+2)
        self.assertTrue(all(p['acknowledged'] and not p['last_fragment'] for p in packets))
        for key in ('q', 'v', 'a'):
            for committed, sent in zip(r['final_state'][key], r['wire'][-1][key]):
                self.assertAlmostEqual(committed, sent, delta=2e-12)
        mock = json.loads((self.case/'mock.json').read_text())
        self.assertFalse(mock['passed'])
        self.assertEqual(mock['stops'], 1)
        self.assertEqual(mock['queue_continuity']['gap_count'], 0)
        admission = r['queue_budget']['admissions'][-1]
        self.assertEqual(admission['seq'], packets[-1]['seq']+1)
        self.assertLess(r['failed_attempt']['work_ms'], admission['admitted_work_ms'])
        self.assertEqual(self.session['motion_limit_scales'], self.expected_limit_scales)


if __name__ == '__main__':
    unittest.main()

"""Six original targets share one cabinet stream and all transition checks."""
from contextlib import redirect_stdout
import gc
from io import StringIO
import json
import os
from pathlib import Path
import subprocess
import tempfile
import unittest
from unittest.mock import Mock, patch

import test_c12b_first_goal as first
import test_c12b_two_goals as two

entry = first.entry


class SelectionTests(unittest.TestCase):
    target_count = 6
    ready_flag = 'SIX_GOAL_HARDWARE_READY'
    def test_six_targets_keep_original_order_and_default_stays_first(self):
        task = json.loads(entry.TASK.read_text())
        start, targets = entry.load_selected_targets(6)
        self.assertEqual(start, task['start'])
        self.assertEqual(targets, [{k: t[k] for k in ('name', 'position')} for t in task['targets'][:6]])
        self.assertEqual([t['name'] for t in targets], [
            'original_goal', 'left_upper_outside', 'left_upper_inside',
            'left_lower_outside', 'left_lower_inside', 'left_back_outside'])
        self.assertEqual(entry.load_task(), (start, targets[0]))
        self.assertEqual(entry.motion_limit_scale(1), .5)
        self.assertEqual(entry.motion_limit_scale(2), .5)
        self.assertIsNone(entry.motion_limit_scale(6))
        self.assertEqual(entry.motion_limit_scales(6), {'velocity': .5, 'acceleration': 1., 'jerk': 1.})
        for count in (0, 3, 5, 7, 15, 18, True, '6', 6.0):
            with self.subTest(count=count), self.assertRaises(ValueError):
                entry.load_selected_targets(count)

    def test_unvalidated_six_goal_send_is_rejected_before_build_or_reads(self):
        with patch.object(entry, 'SIX_GOAL_HARDWARE_READY', False), \
                patch.object(entry, 'ensure_native') as build, patch.object(entry.comm, 'ReadOnlyWeb') as web:
            with self.assertRaises(SystemExit):
                entry.main(['--target-count', '6', '--mode', 'send'])
            build.assert_not_called()
            web.assert_not_called()

    def test_six_goal_send_rejects_research_queue_cap_before_reads(self):
        with patch.object(entry, 'SIX_GOAL_HARDWARE_READY', True), \
                patch.object(entry, 'ensure_native') as build, patch.object(entry.comm, 'ReadOnlyWeb') as web:
            with self.assertRaises(SystemExit):
                entry.main(['--target-count', '6', '--queued-work-cap-ms', '32', '--mode', 'send'])
            build.assert_not_called()
            web.assert_not_called()

    def test_hardware_keeps_reset_command_and_postchecks_only_final_target(self):
        start, targets = entry.load_selected_targets(self.target_count)
        with tempfile.TemporaryDirectory() as temporary:
            root = Path(temporary)
            output = root / 'run'
            (root / 'identity.json').write_text('{}')
            reset = first.EntryTests().reset_fixture(root)
            session = dict(targets=targets, target_count=self.target_count, initial_command_rad=start,
                           transport='recording', speed_scale=None, horizon=32,
                           motion_limit_scales=entry.motion_limit_scales(self.target_count), asset_preflight_scale=1.)
            web = Mock()
            web._request.return_value = []

            def launch(command, directory):
                saved = json.loads((directory / 'session.json').read_text())
                self.assertEqual(saved['transport'], 'agilebot')
                self.assertEqual(saved['initial_command_rad'], start)
                self.assertEqual(saved['initial_command_source'], 'completed_scene_reset_command')
                self.assertEqual(saved['targets'], targets)
                self.assertEqual(saved.get('queued_work_cap_ms', 0), 0)
                self.assertTrue(saved['allow_queue_overruns'])
                self.assertEqual(saved['motion_limit_scales'], entry.motion_limit_scales(self.target_count))
                self.assertNotIn('feedback_control', saved)
                (directory / 'result.json').write_text(json.dumps(
                    dict(native_passed=True, passed=False, tcp_opened=True)))
                return dict(returncode=0)

            with patch.object(entry, self.ready_flag, True), \
                    patch.object(entry, 'BUILD', root), \
                    patch.object(entry, 'ensure_native', return_value=root/'binary'), \
                    patch.object(entry, 'prepare', return_value=({}, session)) as prepare, \
                    patch.object(entry.comm, 'ReadOnlyWeb', return_value=web), \
                    patch.object(entry.comm, 'inspect', return_value={'read_only': True}), \
                    patch.object(entry.comm, 'check_model'), \
                    patch.object(entry.comm, 'stationary_feedback_start', return_value=(start, 1000., 1, {})), \
                    patch.object(entry, 'hardware_postcheck', return_value={'passed': True, 'errors': []}) as postcheck, \
                    patch.object(entry, 'launch_native', side_effect=launch), redirect_stdout(StringIO()):
                self.assertEqual(entry.main(['--target-count', str(self.target_count), '--mode', 'send',
                    '--reset-log', str(reset), '--output-dir', str(output)]), 0)
                prepare.assert_called_once_with(output, self.target_count)
                postcheck.assert_called_once_with(web, targets[-1]['position'])
                self.assertTrue(json.loads((output/'result.json').read_text())['physical_arrival_verified'])


@unittest.skipUnless(os.environ.get('C12B_SIX_GOAL_CASE'), 'set C12B_SIX_GOAL_CASE to a completed loopback')
class SequenceEvidenceTests(unittest.TestCase):
    target_count = 6
    expected_scp_iterations = 3
    fault_output_env = 'C12B_SIX_FAULT_CASE_DIR'
    expected_fifo_size = 5
    @classmethod
    def setUpClass(cls):
        cls.case = Path(os.environ['C12B_SIX_GOAL_CASE']).resolve()
        cls.result = json.loads((cls.case/'result.json').read_text())
        cls.request = json.loads((cls.case/'request.json').read_text())
        cls.session = json.loads((cls.case/'session.json').read_text())

    @classmethod
    def tearDownClass(cls):
        del cls.result, cls.request, cls.session
        gc.collect()

    test_all_sent_cubics_have_continuous_analytic_states_and_extrema_within_scaled_limits = \
        first.NativeEvidenceTests.test_all_sent_cubics_have_continuous_analytic_states_and_extrema_within_scaled_limits
    test_mir_and_mpc_share_the_uniform_model_limits = \
        first.NativeEvidenceTests.test_mir_and_mpc_share_the_uniform_model_limits
    test_complete_stream_spends_only_prior_acks_and_preserves_queue_reserve = \
        two.SequenceEvidenceTests.test_complete_stream_spends_only_prior_acks_and_preserves_queue_reserve
    test_absolute_send_drain_exit_chronology_covers_the_complete_stream = \
        first.NativeEvidenceTests.test_absolute_send_drain_exit_chronology_covers_the_complete_stream

    def test_all_selected_goals_and_transitions_complete_without_reconnect(self):
        r = self.result
        start, targets = entry.load_selected_targets(self.target_count)
        self.assertTrue(r['passed'] and r['native_passed'] and r['all_reached'])
        self.assertFalse(r['physical_arrival_verified'])  # A mock is never hardware evidence.
        self.assertEqual(r['target_count'], self.target_count)
        self.assertEqual(r['targets'], targets)
        self.assertEqual(r['initial_command_rad'], start)
        self.assertEqual(r['goal_rad'], targets[-1]['position'])
        self.assertEqual(r['feedback_control'], 'disabled')
        self.assertEqual([x['index'] for x in r['reached_targets']], list(range(self.target_count)))
        self.assertEqual([x['name'] for x in r['reached_targets']], [t['name'] for t in targets])
        packets = json.loads((self.case/'packet_timing.json').read_text())
        previous = 1  # Two startup holds precede the computed packets.
        for reached, target in zip(r['reached_targets'], targets):
            seq = reached['seq']
            self.assertGreater(seq, previous)
            point = r['wire'][(seq+1)*16-1]
            for key in ('q', 'v', 'a'):
                for sent, committed in zip(point[key], reached[key]):
                    self.assertAlmostEqual(sent, committed, delta=2e-12)
            self.assertLessEqual(max(abs(x-y) for x, y in zip(reached['q'], target['position'])), 1e-4)
            self.assertLessEqual(max(abs(x) for x in reached['v']), 2e-4)
            self.assertLessEqual(max(abs(x) for x in reached['a']), 1e-3)
            segment = r['trace'][previous-1:seq-1]
            self.assertEqual([d['target_index'] for d in segment], [reached['index']]*len(segment))
            self.assertEqual(sum(d['settled'] for d in segment), 1)
            if reached['index'] < self.target_count-1:
                self.assertFalse(point['last_fragment'])
                self.assertTrue(packets[seq]['acknowledged'])
            previous = seq
        self.assertEqual([p['seq'] for p in packets if p['last_fragment']], [packets[-1]['seq']])
        events = json.loads((self.case/'lifecycle.json').read_text())
        for event in ('connect_begin', 'enter_rpc_begin', 'exit_rpc_begin', 'disconnect_begin'):
            self.assertEqual(sum(e['event'] == event for e in events), 1)
        self.assertFalse(any(e['event'] == 'fifo_rpc_begin' for e in events))
        mock = json.loads((self.case/'mock.json').read_text())
        self.assertTrue(mock['passed'] and mock['played_before_disconnect'])
        self.assertEqual(mock['stops'], 0)
        self.assertEqual(mock['queue_continuity']['gap_count'], 0)
        self.assertEqual(r['original_geometry_audit']['samples'], r['samples'])
        self.assertTrue(r['original_geometry_audit']['passed'])
        self.assertEqual(r['provider']['domain_rejections'], 0)
        self.assertEqual(r['maximum_qp_iterations'], 12)
        self.assertEqual(r['maximum_scp_iterations'], self.expected_scp_iterations)
        self.assertEqual(r['horizon'], 32)
        self.assertEqual(r['prediction_horizon_s'], .512)
        self.assertEqual(r['nominal_work_budget_s'], .016)
        self.assertEqual(r['startup_hold_segments'], 2)

    def test_native_rejects_changed_later_target_and_unselected_counts_before_tcp(self):
        altered = json.loads(json.dumps(self.session['targets']))
        altered[-1]['position'][0] += .01
        swapped = json.loads(json.dumps(self.session['targets']))
        swapped[-2], swapped[-1] = swapped[-1], swapped[-2]
        for update in ({'target_count': 7}, {'target_count': True}, {'target_count': 2},
                       {'targets': altered}, {'targets': swapped}):
            with self.subTest(update=update), tempfile.TemporaryDirectory() as temporary:
                output = Path(temporary)
                (output/'request.json').write_text(json.dumps(self.request))
                (output/'session.json').write_text(json.dumps(dict(self.session, **update)))
                result = subprocess.run([str(entry.BUILD/'c12b_first_goal'), str(output/'request.json'),
                    str(output/'session.json'), str(output), '--validate-only'],
                    env=entry.comm.runtime_environment(), stdout=subprocess.PIPE, stderr=subprocess.STDOUT, timeout=10)
                self.assertNotEqual(result.returncode, 0)
                data = json.loads((output/'result.json').read_text())
                self.assertFalse(data['prepared'] or data['tcp_connection_attempted'])

    def test_ack_loss_at_last_goal_transition_cannot_commit_the_failed_packet(self):
        import microi_mpc as codec
        from agilebot_mock_rpc import MockTrajectoryRpc
        from mock_agilebot_controller import MockAgilebotController
        boundary = self.result['reached_targets'][-2]
        fault_seq = boundary['seq']+1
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
                    result = subprocess.run([str(entry.BUILD/'c12b_first_goal'), str(output/'request.json'),
                        str(output/'session.json'), str(output)], env=entry.comm.runtime_environment(),
                        stdout=log, stderr=subprocess.STDOUT, timeout=75)
                server.join()
                data = json.loads((output/'result.json').read_text())
                self.assertNotEqual(result.returncode, 0)
                self.assertFalse(data['all_reached'] or data['native_passed'] or data['passed'])
                self.assertEqual(data['reached_targets'], self.result['reached_targets'][:-1])
                self.assertEqual(data['final_state'], {k: boundary[k] for k in ('q', 'v', 'a')})
                self.assertIn('ACK', data['failure'])
                self.assertEqual(server.stops, 1)
                self.assertEqual(server.received_segments, fault_seq+1)
                self.assertEqual(server.acknowledged, list(range(fault_seq)))
                (output/'fault_observation.json').write_text(json.dumps({
                    'fault_seq': fault_seq, 'protocol_stops': server.stops,
                    'received_packets': server.received_segments,
                    'acknowledged_sequences': server.acknowledged,
                    'failed_packet_committed': False,
                    'scope': 'loopback host rollback; no physical stop certification'}, indent=2)+'\n')
                if os.environ.get(self.fault_output_env):
                    import shutil
                    shutil.copytree(output, os.environ[self.fault_output_env])
        finally:
            server.close()
            rpc.close()


@unittest.skipUnless(os.environ.get('C12B_SIX_REJECTED_CASES'), 'set C12B_SIX_REJECTED_CASES to six-goal failures')
class RejectedSequenceEvidenceTests(unittest.TestCase):
    def load_case(self, name):
        case = Path(os.environ['C12B_SIX_REJECTED_CASES']) / name
        return (json.loads((case/'result.json').read_text()),
                json.loads((case/'mock.json').read_text()),
                json.loads((case/'packet_timing.json').read_text()))

    def check_failed_sequence(self, result, mock, packets, scale=.6):
        self.assertFalse(result['passed'] or result['native_passed'] or result['all_reached'])
        self.assertFalse(result['physical_arrival_verified'])
        self.assertFalse(result['original_geometry_audit']['performed'])
        self.assertEqual(result['speed_scale'], scale)
        self.assertEqual(result['mir_limit_scale'], scale)
        self.assertEqual(result['mpc_limit_scale'], scale)
        self.assertEqual(result['target_count'], 6)
        self.assertEqual(result['targets'], entry.load_selected_targets(6)[1])
        self.assertEqual([event['index'] for event in result['reached_targets']], list(range(4)))
        self.assertEqual(result['active_target_index'], 4)
        self.assertEqual(mock['stops'], 1)
        self.assertEqual(mock['queue_continuity']['gap_count'], 0)
        self.assertTrue(all(p['acknowledged'] and not p['last_fragment'] for p in packets))
        for key in ('q', 'v', 'a'):
            for committed, sent in zip(result['final_state'][key], result['wire'][-1][key]):
                self.assertAlmostEqual(committed, sent, delta=2e-12)
        self.assertEqual(result['cycles']+2, result['packets'])
        self.assertEqual(mock['received_packets'], result['packets'])
        self.assertEqual(mock['acknowledged_packets'], result['packets'])
        self.assertEqual(packets[-1]['seq']+1, result['queue_budget']['admissions'][-1]['seq'])

    def test_short_queue_deadline_does_not_send_or_commit_the_failed_candidate(self):
        result, mock, packets = self.load_case('scale06_mock')
        self.check_failed_sequence(result, mock, packets)
        self.assertIn('deadline', result['failure'])
        admission = result['queue_budget']['admissions'][-1]
        self.assertLess(admission['admitted_work_ms'], 16)
        self.assertGreater(result['failed_attempt']['work_ms'], admission['admitted_work_ms'])

    def test_nonlinear_geometry_rejection_stays_failed_with_sufficient_queue(self):
        result, mock, packets = self.load_case('scale06_fifo16_mock')
        self.check_failed_sequence(result, mock, packets)
        self.assertIn('merit check rejected', result['failure'])
        self.assertLess(result['failed_attempt']['work_ms'],
                        result['queue_budget']['admissions'][-1]['admitted_work_ms'])
        self.assertEqual(result['maximum_scp_iterations'], 3)
        self.assertEqual(result['failed_attempt']['qp_calls'], 3)

    def test_point_seven_does_not_commit_or_ignore_the_rejected_geometry(self):
        result, mock, packets = self.load_case('scale07_mock')
        self.check_failed_sequence(result, mock, packets, scale=.7)
        self.assertIn('merit check rejected', result['failure'])
        self.assertLess(result['failed_attempt']['work_ms'],
                        result['queue_budget']['admissions'][-1]['admitted_work_ms'])
        self.assertEqual(result['maximum_qp_iterations'], 12)
        self.assertEqual(result['maximum_scp_iterations'], 3)
        self.assertEqual(mock['fifo_size'], 5)


@unittest.skipUnless(os.environ.get('C12B_SIX_VALIDATED_CASE'), 'set C12B_SIX_VALIDATED_CASE to endpoint validation')
class ValidatedEndpointEvidenceTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.case = Path(os.environ['C12B_SIX_VALIDATED_CASE']).resolve()
        cls.result = json.loads((cls.case/'result.json').read_text())
        cls.request = json.loads((cls.case/'request.json').read_text())
        cls.session = json.loads((cls.case/'session.json').read_text())

    test_native_rejects_changed_later_target_and_unselected_counts_before_tcp = \
        SequenceEvidenceTests.test_native_rejects_changed_later_target_and_unselected_counts_before_tcp

    def test_endpoint_checks_do_not_claim_complete_six_goal_or_hardware_readiness(self):
        result = self.result
        self.assertTrue(result['prepared'] and result['validation_only'])
        self.assertFalse(result['passed'] or result['tcp_connection_attempted'] or result['physical_arrival_verified'])
        self.assertIsNone(result['speed_scale'])
        self.assertEqual(result['motion_limit_scales'], entry.motion_limit_scales(6))
        self.assertEqual(result['asset_preflight_scale'], 1.)
        endpoints = result['endpoint_geometry']
        self.assertEqual([x['index'] for x in endpoints], list(range(6)))
        self.assertEqual([x['name'] for x in endpoints], [t['name'] for t in self.session['targets']])
        for endpoint in endpoints:
            self.assertGreaterEqual(endpoint['minimum_model_h_m'], -1e-5)
        self.assertEqual(result['maximum_qp_iterations'], 12)
        self.assertEqual(result['maximum_scp_iterations'], 3)
        self.assertEqual(result['startup_hold_segments'], 2)

    def test_derivative_scale_and_asset_preflight_changes_are_rejected_before_tcp(self):
        bad_scale = dict(self.session['motion_limit_scales'], acceleration=.5)
        updates = [{'motion_limit_scales': bad_scale}, {'speed_scale': .5}, {'asset_preflight_scale': .5}]
        for update in updates:
            with self.subTest(update=update), tempfile.TemporaryDirectory() as temporary:
                output = Path(temporary)
                (output/'session.json').write_text(json.dumps(dict(self.session, **update)))
                result = subprocess.run([str(entry.BUILD/'c12b_first_goal'), str(self.case/'request.json'),
                    str(output/'session.json'), str(output), '--validate-only'],
                    env=entry.comm.runtime_environment(), stdout=subprocess.PIPE, stderr=subprocess.STDOUT, timeout=10)
                self.assertNotEqual(result.returncode, 0)
                data = json.loads((output/'result.json').read_text())
                self.assertFalse(data['prepared'] or data['tcp_connection_attempted'])
        with tempfile.TemporaryDirectory() as temporary:
            output = Path(temporary)
            preflight = json.loads(Path(self.session['preflight_result']).read_text())
            preflight['joint_limits']['a_max'][0] *= .5
            path = output/'altered_preflight.json'
            path.write_text(json.dumps(preflight))
            session = dict(self.session, preflight_result=str(path), preflight_sha256=entry.comm.sha(path))
            (output/'session.json').write_text(json.dumps(session))
            result = subprocess.run([str(entry.BUILD/'c12b_first_goal'), str(self.case/'request.json'),
                str(output/'session.json'), str(output), '--validate-only'], env=entry.comm.runtime_environment(),
                stdout=subprocess.PIPE, stderr=subprocess.STDOUT, timeout=10)
            self.assertNotEqual(result.returncode, 0)
            data = json.loads((output/'result.json').read_text())
            self.assertIn('preflight bounds', data['failure'])
            self.assertFalse(data['prepared'] or data['tcp_connection_attempted'])


if __name__ == '__main__':
    unittest.main()

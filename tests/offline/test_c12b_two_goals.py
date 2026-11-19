"""The selected two-goal prefix shares one stream and preserves analytic state."""
from contextlib import redirect_stdout
from io import StringIO
import gc
import json
import os
from pathlib import Path
import shutil
import subprocess
import tempfile
import unittest
from unittest.mock import Mock, patch

import test_c12b_first_goal as first

entry = first.entry


class SelectionTests(unittest.TestCase):
    def test_selection_is_exact_prefix_and_default_stays_first_only(self):
        task = json.loads(entry.TASK.read_text())
        start, targets = entry.load_selected_targets(2)
        self.assertEqual(start, task['start'])
        self.assertEqual(targets, [{k:t[k] for k in ('name','position')} for t in task['targets'][:2]])
        self.assertEqual([t['name'] for t in targets], ['original_goal','left_upper_outside'])
        self.assertEqual(entry.load_task(), (start, targets[0]))
        for count in (0,3,True,'2',2.0):
            with self.subTest(count=count), self.assertRaises(ValueError):
                entry.load_selected_targets(count)

    def test_invalid_count_is_rejected_before_build_or_controller_reads(self):
        with patch.object(entry,'ensure_native') as build, patch.object(entry.comm,'ReadOnlyWeb') as web:
            with self.assertRaises(SystemExit):entry.main(['--target-count','3','--mode','send'])
            build.assert_not_called();web.assert_not_called()

    def test_unselected_queue_budgets_and_horizon_are_rejected_before_reads(self):
        for arguments in (['--target-count','2','--queued-work-cap-ms','80','--mode','send'],
                          ['--target-count','2','--queued-work-cap-ms','48','--mode','send'],
                          ['--target-count','2','--queued-work-cap-ms','32','--mode','send'],
                          ['--queued-work-cap-ms','32','--mode','mock'],
                          ['--target-count','2','--horizon','64','--mode','validate']):
            with self.subTest(arguments=arguments),patch.object(entry,'ensure_native') as build, \
                    patch.object(entry.comm,'ReadOnlyWeb') as web:
                with self.assertRaises(SystemExit):entry.main(arguments)
                build.assert_not_called();web.assert_not_called()

    def test_prepared_selection_keeps_second_goal_and_scene_command_without_hardware_reads(self):
        start,targets=entry.load_selected_targets(2)
        with tempfile.TemporaryDirectory() as temporary:
            root=Path(temporary);output=root/'run';(root/'identity.json').write_text('{}')
            session=dict(targets=targets, target_count=2, initial_command_rad=start, transport='recording', speed_scale=.5)
            def launch(command,directory):
                saved=json.loads((directory/'session.json').read_text())
                self.assertEqual(saved['targets'],targets)
                self.assertEqual(saved['initial_command_rad'],start)
                self.assertEqual(saved['transport'],'recording')
                (directory/'result.json').write_text(json.dumps(dict(native_passed=True,passed=True,tcp_opened=False)))
                return dict(returncode=0)
            with patch.object(entry,'BUILD',root),patch.object(entry,'ensure_native',return_value=root/'binary'), \
                    patch.object(entry,'prepare',return_value=({},session)) as prepare, \
                    patch.object(entry.comm,'ReadOnlyWeb') as web, \
                    patch.object(entry,'launch_native',side_effect=launch),redirect_stdout(StringIO()):
                self.assertEqual(entry.main(['--target-count','2','--mode','validate',
                                             '--output-dir',str(output)]),0)
                prepare.assert_called_once_with(output,2)
                web.assert_not_called()

    def test_plain_two_goal_send_is_rejected_until_complete_validation(self):
        with patch.object(entry,'TWO_GOAL_HARDWARE_READY',False), \
                patch.object(entry,'ensure_native') as build,patch.object(entry.comm,'ReadOnlyWeb') as web:
            with self.assertRaises(SystemExit):entry.main(['--target-count','2','--mode','send'])
            build.assert_not_called();web.assert_not_called()

    def test_selected_hardware_profile_uses_command_start_and_final_goal_postcheck(self):
        start,targets=entry.load_selected_targets(2)
        with tempfile.TemporaryDirectory() as temporary:
            root=Path(temporary);output=root/'run';(root/'identity.json').write_text('{}')
            reset=first.EntryTests().reset_fixture(root)
            session=dict(targets=targets,target_count=2,initial_command_rad=start,transport='recording',
                         speed_scale=.5,horizon=32)
            web=Mock();web._request.return_value=[]
            def launch(command,directory):
                saved=json.loads((directory/'session.json').read_text())
                self.assertEqual(saved['transport'],'agilebot')
                self.assertEqual(saved['initial_command_rad'],start)
                self.assertEqual(saved['initial_command_source'],'completed_scene_reset_command')
                self.assertEqual(saved['targets'],targets)
                self.assertEqual(saved.get('queued_work_cap_ms',0),0)
                self.assertTrue(saved['allow_queue_overruns'])
                self.assertNotIn('feedback_control',saved)
                (directory/'result.json').write_text(json.dumps(dict(native_passed=True,passed=False,tcp_opened=True)))
                return dict(returncode=0)
            with patch.object(entry,'TWO_GOAL_HARDWARE_READY',True), \
                    patch.object(entry,'BUILD',root),patch.object(entry,'ensure_native',return_value=root/'binary'), \
                    patch.object(entry,'prepare',return_value=({},session)) as prepare, \
                    patch.object(entry.comm,'ReadOnlyWeb',return_value=web), \
                    patch.object(entry.comm,'inspect',return_value={'read_only':True}), \
                    patch.object(entry.comm,'check_model'), \
                    patch.object(entry.comm,'stationary_feedback_start',return_value=(start,1000.,1,{})), \
                    patch.object(entry,'hardware_postcheck',return_value={'passed':True,'errors':[]}) as postcheck, \
                    patch.object(entry,'launch_native',side_effect=launch),redirect_stdout(StringIO()):
                self.assertEqual(entry.main(['--target-count','2','--mode','send',
                                             '--reset-log',str(reset),'--output-dir',str(output)]),0)
                prepare.assert_called_once_with(output,2)
                postcheck.assert_called_once_with(web,targets[-1]['position'])
                self.assertTrue(json.loads((output/'result.json').read_text())['physical_arrival_verified'])


@unittest.skipUnless(os.environ.get('C12B_TWO_GOAL_CASE'),'set C12B_TWO_GOAL_CASE to a completed two-goal loopback')
class SequenceEvidenceTests(unittest.TestCase):
    expected_fifo_size = 2
    @classmethod
    def setUpClass(cls):
        cls.case=Path(os.environ['C12B_TWO_GOAL_CASE']).resolve()
        cls.result=json.loads((cls.case/'result.json').read_text())
        cls.request=json.loads((cls.case/'request.json').read_text())
        cls.session=json.loads((cls.case/'session.json').read_text())

    @classmethod
    def tearDownClass(cls):
        del cls.result,cls.request,cls.session
        gc.collect()

    test_all_sent_cubics_have_continuous_analytic_states_and_extrema_within_scaled_limits = \
        first.NativeEvidenceTests.test_all_sent_cubics_have_continuous_analytic_states_and_extrema_within_scaled_limits
    test_mir_and_mpc_share_the_uniform_model_limits = \
        first.NativeEvidenceTests.test_mir_and_mpc_share_the_uniform_model_limits

    def test_both_goals_complete_in_order_without_reconnect_or_interior_final_fragment(self):
        r=self.result;start,targets=entry.load_selected_targets(2)
        self.assertTrue(r['passed'] and r['native_passed'] and r['all_reached'])
        self.assertEqual(r['target_count'],2);self.assertEqual(r['targets'],targets)
        self.assertEqual(r['group'],'open_loop');self.assertEqual(r['feedback_control'],'disabled')
        self.assertEqual(r['initial_command_rad'],start);self.assertEqual(r['goal_rad'],targets[-1]['position'])
        reached=r['reached_targets'];self.assertEqual([x['index'] for x in reached],[0,1])
        self.assertEqual([x['name'] for x in reached],[t['name'] for t in targets])
        boundary=reached[0]['seq'];wire=r['wire'];point=wire[(boundary+1)*16-1]
        for event,target in zip(reached,targets):
            self.assertLessEqual(max(abs(x-y) for x,y in zip(event['q'],target['position'])),1e-4)
            self.assertLessEqual(max(abs(x) for x in event['v']),2e-4)
            self.assertLessEqual(max(abs(x) for x in event['a']),1e-3)
        for key in ('q','v','a'):
            for sent,committed in zip(point[key],reached[0][key]):
                self.assertAlmostEqual(sent,committed,delta=2e-12)
        self.assertFalse(point['last_fragment'])
        first_cycles=boundary-r['trace'][0]['seq']+1
        self.assertEqual([x['target_index'] for x in r['trace']],
                         [0]*first_cycles+[1]*(len(r['trace'])-first_cycles))
        packets=json.loads((self.case/'packet_timing.json').read_text())
        self.assertTrue(packets[boundary]['acknowledged'])
        self.assertEqual([p['seq'] for p in packets if p['last_fragment']],[packets[-1]['seq']])
        events=json.loads((self.case/'lifecycle.json').read_text())
        for name in ('connect_begin','enter_rpc_begin','drain_begin','exit_rpc_begin','disconnect_begin'):
            self.assertEqual(sum(e['event']==name for e in events),1)
        by_name={e['event']:e for e in events}
        elapsed=(by_name['exit_rpc_begin']['time']['steady_ns']-packets[-1]['send_end']['steady_ns'])*1e-9
        self.assertGreaterEqual(elapsed,r['samples']*.001+.250)
        mock=json.loads((self.case/'mock.json').read_text())
        self.assertTrue(mock['passed'] and mock['played_before_disconnect'])
        self.assertEqual(mock['queue_continuity']['gap_count'],0)
        self.assertEqual(mock['acknowledged_packets'],r['packets']-1)
        self.assertTrue(r['original_geometry_audit']['passed'])
        self.assertEqual(r['original_geometry_audit']['samples'],r['samples'])
        self.assertEqual(r['horizon'],32);self.assertEqual(r['prediction_horizon_s'],.512)
        self.assertEqual(r['control_period_s'],.016)
        self.assertEqual(r['nominal_work_budget_s'],.016)
        self.assertEqual(r['non_ack_work_budget_s'],.016)
        self.assertEqual(r['startup_hold_segments'],2)
        self.assertTrue(r['allow_queue_overruns'])
        self.assertLessEqual(r['realtime_result']['max_work_ms'],32)
        self.assertEqual(r['nominal_work_overruns'],sum(x['work_ms']>16 for x in r['trace']))
        self.assertLessEqual(r['realtime_result']['max_ack_ms'],20)

    def test_complete_stream_spends_only_prior_acks_and_preserves_queue_reserve(self):
        r=self.result;budget=r['queue_budget']
        self.assertTrue(budget['enabled']);self.assertEqual(budget['work_cap_ms'],32)
        self.assertEqual(budget['startup_hold_segments'],2)
        self.assertEqual(budget['policy'],'per_cycle_headroom')
        packets=json.loads((self.case/'packet_timing.json').read_text())
        anchor=packets[0]['send_begin']['steady_ns']
        self.assertEqual(len(budget['admissions']),r['cycles'])
        self.assertEqual(len(budget['send_checks']),r['cycles'])
        for admission in budget['admissions']:
            now=admission['time']['steady_ns']
            samples=sum(p['samples'] for p in packets if p['acknowledged'] and p['ack_end']['steady_ns']<=now)
            expected=samples-(now-anchor)*1e-6*budget['consumption_rate_upper_assumption']-budget['clock_allowance_ms']
            self.assertAlmostEqual(admission['headroom_ms'],expected,delta=1e-8)
            work=min(32,expected-3-.5)
            self.assertAlmostEqual(admission['admitted_work_ms'],work,delta=1e-8)
            self.assertAlmostEqual(admission['required_ms'],work+3,delta=1e-8)
            self.assertTrue(admission['admitted']);self.assertGreater(expected,work+3)
        for sent in budget['send_checks']:
            self.assertTrue(sent['admitted']);self.assertGreater(sent['headroom_ms'],3)
        self.assertEqual(budget['acknowledged_samples'],16*(r['packets']-1))
        mock=json.loads((self.case/'mock.json').read_text())
        self.assertEqual(mock['fifo_size'],self.expected_fifo_size)
        self.assertLessEqual(mock['maximum_queue'],self.expected_fifo_size)

    def test_selection_cannot_reorder_change_or_expand_the_prefix_before_tcp(self):
        altered=json.loads(json.dumps(self.session['targets']));altered[-1]['position'][0]+=.01
        for update in ({'target_count':3},{'target_count':True},{'target_count':1},
                       {'targets':list(reversed(self.session['targets']))},{'targets':altered}):
            with self.subTest(update=update),tempfile.TemporaryDirectory() as temporary:
                output=Path(temporary)
                (output/'request.json').write_text(json.dumps(self.request))
                (output/'session.json').write_text(json.dumps(dict(self.session,**update)))
                result=subprocess.run([str(entry.BUILD/'c12b_first_goal'),str(output/'request.json'),
                    str(output/'session.json'),str(output),'--validate-only'],env=entry.comm.runtime_environment(),
                    stdout=subprocess.PIPE,stderr=subprocess.STDOUT,timeout=10)
                self.assertNotEqual(result.returncode,0)
                data=json.loads((output/'result.json').read_text())
                self.assertFalse(data['tcp_connection_attempted'] or data['prepared'])

    def test_ack_loss_on_first_second_goal_packet_cannot_commit_or_report_all_reached(self):
        import microi_mpc as codec
        from agilebot_mock_rpc import MockTrajectoryRpc
        from mock_agilebot_controller import MockAgilebotController
        boundary=self.result['reached_targets'][0]
        fault_seq=boundary['seq']+1
        guarded=bool(self.session.get('queued_work_cap_ms'))
        server=MockAgilebotController(codec,fifo_size=10 if guarded else 16,compact_recording=True,
                                     tcp_no_delay=guarded,fault='drop_ack',fault_seq=fault_seq).start()
        rpc=MockTrajectoryRpc();rpc.enter_ready=lambda:server.connection_ready.wait(.25)
        if guarded:rpc.fifo_size_callback=lambda value:setattr(server,'fifo_size',value)
        rpc.exit_ready=lambda:server.stops>0
        try:
            with tempfile.TemporaryDirectory() as temporary:
                output=Path(temporary)
                session=dict(self.session,transport='mock',controller_ip='127.0.0.1',tcp_port=server.port,
                             mock_use_rpc=True,rpc_port=rpc.port)
                (output/'request.json').write_text(json.dumps(self.request))
                (output/'session.json').write_text(json.dumps(session))
                with (output/'native.log').open('w') as log:
                    result=subprocess.run([str(entry.BUILD/'c12b_first_goal'),str(output/'request.json'),
                        str(output/'session.json'),str(output)],env=entry.comm.runtime_environment(),
                        stdout=log,stderr=subprocess.STDOUT,timeout=35)
                server.join();data=json.loads((output/'result.json').read_text())
                self.assertNotEqual(result.returncode,0)
                self.assertFalse(data['all_reached'] or data['native_passed'] or data['passed'])
                self.assertEqual(data['reached_targets'],[boundary])
                self.assertEqual(data['final_state'],{k:boundary[k] for k in ('q','v','a')})
                self.assertIn('ACK',data['failure'])
                self.assertEqual(server.stops,1)
                self.assertEqual(server.received_segments,fault_seq+1)
                self.assertEqual(server.acknowledged,list(range(fault_seq)))
                if os.environ.get('C12B_FAULT_CASE_DIR'):
                    shutil.copytree(output,Path(os.environ['C12B_FAULT_CASE_DIR']))
        finally:
            server.close();rpc.close()


@unittest.skipUnless(os.environ.get('C12B_QUEUED_CASE'),'set C12B_QUEUED_CASE to a guarded loopback diagnostic')
class GuardedBudgetEvidenceTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.case=Path(os.environ['C12B_QUEUED_CASE']).resolve()
        cls.result=json.loads((cls.case/'result.json').read_text())
        cls.request=json.loads((cls.case/'request.json').read_text())
        cls.session=json.loads((cls.case/'session.json').read_text())

    @classmethod
    def tearDownClass(cls):
        del cls.result,cls.request,cls.session
        gc.collect()

    def test_admissions_only_spend_previously_acknowledged_samples_and_elapsed_time(self):
        packets=json.loads((self.case/'packet_timing.json').read_text())
        budget=self.result['queue_budget'];self.assertTrue(budget['enabled'])
        anchor=packets[0]['send_begin']['steady_ns']
        for admission in budget['admissions']:
            now=admission['time']['steady_ns']
            samples=sum(p['samples'] for p in packets if p['acknowledged'] and p['ack_end']['steady_ns']<=now)
            expected=samples-(now-anchor)*1e-6*budget['consumption_rate_upper_assumption']-budget['clock_allowance_ms']
            self.assertAlmostEqual(admission['headroom_ms'],expected,delta=1e-8)
            self.assertAlmostEqual(admission['required_ms'],self.session['queued_work_cap_ms']+25,delta=1e-9)
            self.assertEqual(admission['admitted'],expected>admission['required_ms'])
        for sent in budget['send_checks']:
            if sent['admitted']:
                self.assertGreater(sent['headroom_ms'],25)
        self.assertEqual(budget['acknowledged_samples'],sum(p['samples'] for p in packets if p['acknowledged']))

    def test_solver_rejection_stays_failed_even_with_unused_queue_budget(self):
        r=self.result
        self.assertFalse(r['passed'] or r['native_passed'] or r['all_reached'])
        self.assertEqual(r['active_target_index'],1)
        self.assertEqual([e['name'] for e in r['reached_targets']],['original_goal'])
        self.assertIn('state-bound residual',r['failure'])
        self.assertLess(r['failed_attempt']['work_ms'],self.session['queued_work_cap_ms'])
        self.assertFalse(r['original_geometry_audit']['performed'])
        self.assertEqual(r['feedback_control'],'disabled')
        self.assertEqual(r['maximum_scp_iterations'],12)
        self.assertEqual(r['maximum_qp_iterations'],64)
        self.assertEqual(r['control_period_s'],.016)
        self.assertEqual(r['prediction_horizon_s'],.512)
        mock=json.loads((self.case/'mock.json').read_text())
        self.assertEqual(mock['stops'],1)
        self.assertEqual(mock['queue_continuity']['gap_count'],0)
        self.assertEqual(mock['received_packets'],r['packets'])
        self.assertEqual(mock['acknowledged_packets'],r['packets']) # failure: no final fragment
        self.assertTrue(mock['mock_ack_tcp_no_delay'])

    def test_native_cannot_bypass_offline_only_hardware_rejection(self):
        with tempfile.TemporaryDirectory() as temporary:
            output=Path(temporary)
            (output/'request.json').write_text(json.dumps(self.request))
            session=dict(self.session,transport='agilebot',controller_ip='10.27.1.2',tcp_port=5604)
            (output/'session.json').write_text(json.dumps(session))
            result=subprocess.run([str(entry.BUILD/'c12b_first_goal'),str(output/'request.json'),
                str(output/'session.json'),str(output),'--validate-only'],env=entry.comm.runtime_environment(),
                stdout=subprocess.PIPE,stderr=subprocess.STDOUT,timeout=5)
            self.assertNotEqual(result.returncode,0)
            data=json.loads((output/'result.json').read_text())
            self.assertFalse(data['tcp_connection_attempted'] or data['prepared'])
            self.assertIn('original two-packet startup and 16 ms work budget',data['failure'])


@unittest.skipUnless(os.environ.get('C12B_OPPORTUNISTIC_CASES'),'set C12B_OPPORTUNISTIC_CASES to bounded delay fixtures')
class OpportunisticEvidenceTests(unittest.TestCase):
    def load(self,kind):
        case=Path(os.environ['C12B_OPPORTUNISTIC_CASES'])/(kind+'_mock')
        return json.loads((case/'result.json').read_text()),json.loads((case/'mock.json').read_text())

    def test_single_overrun_is_accepted_only_with_admitted_headroom_and_preserves_commands(self):
        result,mock=self.load('single');normal,_=self.load('normal')
        self.assertTrue(result['passed'] and result['all_reached'] and mock['passed'])
        over=[t for t in result['trace'] if t['work_ms']>16]
        self.assertEqual(len(over),1);self.assertEqual(over[0]['seq'],20)
        self.assertGreater(over[0]['effective_work_budget_ms'],over[0]['work_ms'])
        self.assertLessEqual(over[0]['effective_work_budget_ms'],32)
        admission=next(a for a in result['queue_budget']['admissions'] if a['seq']==20)
        self.assertTrue(admission['admitted'])
        self.assertGreater(admission['headroom_ms'],over[0]['work_ms']+3)
        self.assertEqual(result['wire'],normal['wire'])
        self.assertEqual(result['reached_targets'],normal['reached_targets'])
        self.assertEqual(mock['queue_continuity']['gap_count'],0)

    def test_two_consecutive_overruns_stop_even_with_available_queue(self):
        result,mock=self.load('consecutive')
        self.assertFalse(result['passed'] or result['all_reached'])
        self.assertIn('consecutive nominal work overruns exceeded',result['failure'])
        self.assertTrue(all(t['work_ms']>16 for t in result['trace'][-2:]))
        self.assertEqual(mock['stops'],1)
        self.assertFalse(result['original_geometry_audit']['performed'])

    def test_expired_admission_cannot_send_or_commit_motion(self):
        result,mock=self.load('no_reserve')
        self.assertFalse(result['passed'] or result['all_reached'])
        self.assertIn('work admission',result['failure'])
        self.assertEqual(result['packets'],2);self.assertEqual(result['cycles'],0)
        self.assertEqual(result['final_state']['q'],result['initial_command_rad'])
        self.assertTrue(all(x==0 for k in ('v','a') for x in result['final_state'][k]))
        self.assertEqual(mock['stops'],1)


if __name__=='__main__':unittest.main()

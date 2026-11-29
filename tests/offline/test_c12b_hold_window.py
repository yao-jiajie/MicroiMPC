"""Native static-hold window tests; all network destinations are loopback."""
import json
import os
from pathlib import Path
import subprocess
import signal
import sys
import tempfile
import time
import unittest
from contextlib import redirect_stdout
from io import StringIO

ROOT=Path(__file__).resolve().parents[2]
sys.path.insert(0,str(ROOT/'example/python'))
sys.path.insert(0,str(ROOT/'tools/c12b_ack_replay'))
sys.path.insert(0,str(ROOT/'tests/offline'))
import c12b_hold_window as entry
from unittest.mock import patch

try:
    import microi_mpc as codec
    HAVE_CODEC=hasattr(codec,'decode_trajectory_segment')
except ImportError:HAVE_CODEC=False

BINARY=entry.BUILD/'native/c12b_hold_window'


class EntryGuards(unittest.TestCase):
    def test_default_validation_does_not_inspect_hardware(self):
        with patch.object(entry,'ensure_native',side_effect=RuntimeError('build only')) as build, \
                patch.object(entry.comm,'ReadOnlyWeb') as web:
            with self.assertRaisesRegex(RuntimeError,'build only'):entry.main([])
            build.assert_called_once();web.assert_not_called()

    def test_send_uses_automatic_rest_feedback_for_hold_only(self):
        q=[1.5,1.,-.7,.5,-.8,-.4]
        with tempfile.TemporaryDirectory() as temporary:
            out=Path(temporary)/'hold'
            def native(binary,request,directory):
                (directory/'result.json').write_text(json.dumps({'passed':True,'tcp_opened':True}))
                return 0
            with patch.object(entry,'ensure_native',return_value=BINARY), \
                    patch.object(entry.comm,'ReadOnlyWeb') as web, \
                    patch.object(entry.comm,'inspect',return_value={}), \
                    patch.object(entry.comm,'check_model'), \
                    patch.object(entry.first,'active_alarms',return_value=[]), \
                    patch.object(entry.comm,'stationary_feedback_start',return_value=(q,time.time(),1,{})), \
                    patch.object(entry.comm,'run_native',side_effect=native) as sender, \
                    patch.object(entry.first,'hardware_postcheck',return_value={'passed':True}), \
                    patch('builtins.input',side_effect=AssertionError('no manual start')),redirect_stdout(StringIO()):
                self.assertEqual(entry.main(['--mode','send','--output-dir',str(out)]),0)
                request=sender.call_args.args[1]
                self.assertEqual(request['start_rad'],q)
                self.assertEqual(request['operation'],'hold')
                self.assertEqual(request['ack_policy'],'packet20')
                self.assertNotIn('goal_rad',request)
                self.assertNotIn('controller_cache_frames',request)


@unittest.skipUnless(BINARY.exists() and HAVE_CODEC,'requires matching independent build and codec')
class WindowChecks(unittest.TestCase):
    def request(self):
        return {'schema':'microimpc.agilebot-comm-request.v1','operation':'hold','transport':'validate',
                'urdf':str(entry.comm.MODEL),'start_rad':json.loads((ROOT/'example/python/c12b_targets.json').read_text())['start'],
                'command_source':'offline_synthetic'}

    def run_case(self,request,server=None,rpc=None,validate=False):
        with tempfile.TemporaryDirectory() as temporary:
            out=Path(temporary);source=out/'request.json';source.write_text(json.dumps(request))
            command=[str(BINARY),str(source),str(out)]+(['--validate-only'] if validate else [])
            run=subprocess.run(command,env=entry.comm.runtime_environment(),stdout=subprocess.DEVNULL,
                               stderr=subprocess.PIPE,text=True,timeout=10)
            result=json.loads((out/'result.json').read_text());trace=json.loads((out/'packet_timing.json').read_text())
            if server:
                if not result['tcp_opened']:server.close()
                server.join()
        return run,result,trace

    def loopback(self,delays=None,fault=None,ack_policy='packet20',ack_period_s=0):
        from mock_window_controller import WindowController
        from agilebot_mock_rpc import MockTrajectoryRpc
        server=WindowController(codec,delays=delays,fault=fault,ack_period_s=ack_period_s).start()
        rpc=MockTrajectoryRpc();rpc.enter_ready=lambda:server.ready.wait(.25)
        request=self.request();request.update(transport='mock',controller_ip='127.0.0.1',tcp_port=server.port,ack_policy=ack_policy,
                                              mock_use_rpc=True,rpc_port=rpc.port)
        try:run,result,trace=self.run_case(request,server,rpc)
        finally:rpc.close()
        self.assertEqual(rpc.requests,[rpc.TABLE,rpc.ENTER,rpc.EXIT])
        self.assertFalse(rpc.fifo_size_requests)
        if ack_policy!='observe':self.assertLessEqual(result['maximum_unacknowledged_packets'],3)
        self.assertEqual(result['motion_packets_sent'],0)
        return run,result,trace,server

    def test_validation_cannot_open_tcp(self):
        run,result,trace=self.run_case(self.request(),validate=True)
        self.assertEqual(run.returncode,0,run.stderr);self.assertTrue(result['prepared'])
        self.assertFalse(result['tcp_opened']);self.assertEqual(trace,[])

    def test_motion_cache_and_address_overrides_are_rejected_before_stream(self):
        for change in ({'operation':'move'},{'goal_rad':[0]*6},{'controller_cache_frames':1},
                       {'controller_fifo_packets':3},{'start_rad':[100]*6},{'ack_policy':'unbounded'}):
            with self.subTest(change=change):
                request=self.request();request.update(change)
                run,result,_=self.run_case(request,validate=True)
                self.assertNotEqual(run.returncode,0);self.assertFalse(result['tcp_opened'])
        request=self.request();request.update(transport='mock',controller_ip='10.27.1.2',tcp_port=5604)
        run,result,_=self.run_case(request)
        self.assertNotEqual(run.returncode,0);self.assertFalse(result['tcp_opened'])

    def test_invalid_rest_feedback_is_refused_before_loopback_tcp(self):
        request=self.request();now=time.time()
        request.update(transport='mock',controller_ip='127.0.0.1',tcp_port=1,
                       command_source='stationary_servo_feedback_test_only',start_source='stationary-feedback',
                       start_observed_unix_s=now,control_status=2,feedback_initialization={})
        run,result,_=self.run_case(request)
        self.assertNotEqual(run.returncode,0);self.assertFalse(result['tcp_opened'])
        self.assertIn('ENGAGED_S',result['error'])

    def test_static_stream_completes_with_separate_ack_thread(self):
        run,result,trace,server=self.loopback()
        self.assertEqual(run.returncode,0,result)
        self.assertTrue(result['passed']);self.assertEqual(result['sent_packets'],63)
        self.assertEqual(result['acknowledged_packets'],62)
        self.assertLess(result['startup_packet_gap_ms'],16)
        self.assertEqual(len(server.gaps),0);self.assertTrue(server.played_before_close)
        self.assertTrue(all(t['ack_age_ms']<=20 for t in trace if t['acked']))

    def test_captured_waits_replayed_as_async_ack_delays(self):
        rows=[json.loads(v) for v in (ROOT/'example/python/output/c12b_comm_test/20261124_172113_242971/packets.jsonl').read_text().splitlines()]
        delays={r['seq']:r['ack_ms']*.001 for r in rows if r.get('ack_ok')}
        run,result,trace,server=self.loopback(delays=delays)
        self.assertEqual(run.returncode,0,result);self.assertTrue(result['passed'])
        self.assertEqual(len(server.gaps),0)
        self.assertTrue(all(t['ack_age_ms']<=20 for t in trace if t['acked']))

    def test_packet20_rejects_serial16_ack_queue(self):
        run,result,trace,server=self.loopback(ack_period_s=.016)
        self.assertNotEqual(run.returncode,0);self.assertFalse(result['passed'])
        self.assertTrue(result['stop_requested'] and result['stop_acknowledged'])
        self.assertEqual(result['acknowledged_packets'],1)
        self.assertIn('ACK seq=1',result['error'])

    def test_progress20_accepts_serial16_ack_queue_with_bounded_window(self):
        run,result,trace,server=self.loopback(ack_policy='progress20',ack_period_s=.016)
        self.assertEqual(run.returncode,0,result);self.assertTrue(result['passed'])
        self.assertEqual(result['sent_packets'],63);self.assertEqual(result['acknowledged_packets'],62)
        self.assertGreater(result['maximum_successful_ack_age_ms'],20)
        self.assertLessEqual(result['maximum_successful_ack_age_ms'],52)
        self.assertEqual(result['first_ack_budget_ms'],40)
        self.assertEqual(len(server.gaps),0);self.assertTrue(server.played_before_close)

    def test_progress20_still_rejects_stalled_ack_and_faults(self):
        cases=[(None,{1:.035},.016),(None,{0:.060},0),('drop_ack',None,0),
               ('wrong_ack',None,0),('controller_error',None,0),('disconnect',None,0)]
        for fault,delays,period in cases:
            with self.subTest(fault=fault,delays=delays):
                run,result,trace,server=self.loopback(delays=delays,fault=fault,
                    ack_policy='progress20',ack_period_s=period)
                self.assertNotEqual(run.returncode,0);self.assertFalse(result['passed'])
                self.assertTrue(result['stop_requested'])
                self.assertLessEqual(result['sent_packets']-result['acknowledged_packets'],3)
                if fault=='controller_error':self.assertIn('ERR:',result['error'])

    def test_progress20_caps_total_age_even_after_slow_first_ack(self):
        run,result,trace,server=self.loopback(delays={0:.036,1:.060,2:.060},ack_policy='progress20')
        self.assertNotEqual(run.returncode,0);self.assertFalse(result['passed'])
        self.assertEqual(result['acknowledged_packets'],1)
        self.assertIn('ACK seq=1',result['error'])
        self.assertGreater(trace[1]['ack_age_ms'],50)
        self.assertLess(trace[1]['ack_age_ms'],60)

    def test_observe_keeps_sending_despite_80ms_acks_and_over_three_pending(self):
        run,result,trace,server=self.loopback(delays={seq:.080 for seq in range(62)},ack_policy='observe')
        self.assertEqual(run.returncode,0,result);self.assertTrue(result['passed'])
        self.assertTrue(result['data_stream_completed'] and result['ack_supervision_passed'])
        self.assertFalse(result['ack_gates_sending'])
        self.assertIsNone(result['maximum_unacknowledged_allowed'])
        self.assertGreater(result['maximum_unacknowledged_packets'],3)
        self.assertGreater(result['maximum_successful_ack_age_ms'],52)
        self.assertEqual(result['sent_packets'],63);self.assertEqual(result['acknowledged_packets'],62)
        self.assertEqual(len(server.gaps),0);self.assertTrue(server.played_before_close)

    def test_observe_missing_all_acks_still_finishes_finite_stream_without_retry(self):
        # Suppress every non-final ACK, including seq0. Timing must not wait
        # for 20/40/52 ms or for the former three-packet pending count.
        run,result,trace,server=self.loopback(delays={seq:5. for seq in range(62)},ack_policy='observe')
        self.assertNotEqual(run.returncode,0);self.assertFalse(result['passed'])
        self.assertTrue(result['data_stream_completed'])
        self.assertEqual(result['sent_packets'],63);self.assertEqual(result['acknowledged_packets'],0)
        self.assertEqual(result['missing_data_ack_sequences'],list(range(62)))
        self.assertFalse(result['stop_requested'])
        self.assertEqual(len(server.gaps),0)

    def test_observe_missing_one_ack_records_gap_without_blocking_next_packets(self):
        run,result,trace,server=self.loopback(fault='drop_one_ack',ack_policy='observe')
        self.assertNotEqual(run.returncode,0);self.assertTrue(result['data_stream_completed'])
        self.assertEqual(result['sent_packets'],63);self.assertEqual(result['acknowledged_packets'],61)
        self.assertEqual(result['missing_data_ack_sequences'],[2])
        self.assertFalse(result['ack_supervision_passed']);self.assertFalse(result['stop_requested'])
        self.assertEqual(len(server.gaps),0)

    def test_observe_still_stops_on_protocol_errors_and_disconnects(self):
        for fault in ('wrong_ack','controller_error','disconnect'):
            with self.subTest(fault=fault):
                run,result,trace,server=self.loopback(fault=fault,ack_policy='observe')
                self.assertNotEqual(run.returncode,0);self.assertFalse(result['data_stream_completed'])
                self.assertTrue(result['stop_requested']);self.assertLess(result['sent_packets'],63)
                if fault=='controller_error':self.assertIn('ERR:',result['error'])

    def test_late_missing_wrong_ack_error_and_disconnect_stop_without_retry(self):
        for fault,delays in [(None,{2:.030}),('drop_ack',None),('wrong_ack',None),('controller_error',None),('disconnect',None)]:
            with self.subTest(fault=fault,delays=delays):
                run,result,trace,server=self.loopback(delays=delays,fault=fault)
                self.assertNotEqual(run.returncode,0);self.assertFalse(result['passed'])
                self.assertTrue(result['stop_requested'])
                self.assertLessEqual(result['sent_packets']-result['acknowledged_packets'],3)
                self.assertLessEqual(result['sent_packets'],5)
                if fault=='controller_error':self.assertIn('ERR: Error level triggered',result['error'])

    def test_interrupt_joins_reader_before_requesting_stop(self):
        self.interrupt_case('packet20')

    def test_observe_interrupt_with_missing_acks_joins_reader_before_stop(self):
        self.interrupt_case('observe',missing=True)

    def test_observe_missed_send_slot_stops_instead_of_catching_up(self):
        from mock_window_controller import WindowController
        from agilebot_mock_rpc import MockTrajectoryRpc
        server=WindowController(codec,delays={seq:5. for seq in range(62)}).start();rpc=MockTrajectoryRpc()
        rpc.enter_ready=lambda:server.ready.wait(.25)
        request=self.request();request.update(transport='mock',controller_ip='127.0.0.1',tcp_port=server.port,
            ack_policy='observe',mock_use_rpc=True,rpc_port=rpc.port)
        child=None
        try:
            with tempfile.TemporaryDirectory() as temporary:
                out=Path(temporary);source=out/'request.json';source.write_text(json.dumps(request))
                child=subprocess.Popen([str(BINARY),str(source),str(out)],env=entry.comm.runtime_environment(),
                    stdout=subprocess.DEVNULL,stderr=subprocess.DEVNULL,start_new_session=True)
                deadline=time.monotonic()+5
                while len(server.received)<4 and child.poll() is None and time.monotonic()<deadline:time.sleep(.002)
                self.assertGreaterEqual(len(server.received),4)
                os.killpg(child.pid,signal.SIGSTOP);time.sleep(.060);os.killpg(child.pid,signal.SIGCONT)
                self.assertNotEqual(child.wait(timeout=5),0)
                result=json.loads((out/'result.json').read_text())
                self.assertIn('missed a complete send slot',result['error'])
                self.assertTrue(result['stop_requested'] and result['stop_acknowledged'])
                self.assertFalse(result['data_stream_completed'])
            server.join()
        finally:
            if child and child.poll() is None:os.killpg(child.pid,signal.SIGKILL);child.wait()
            if not server.ready.is_set():server.close()
            rpc.close()

    def interrupt_case(self,policy,missing=False):
        from mock_window_controller import WindowController
        from agilebot_mock_rpc import MockTrajectoryRpc
        server=WindowController(codec,delays={seq:5. for seq in range(62)} if missing else None).start();rpc=MockTrajectoryRpc()
        rpc.enter_ready=lambda:server.ready.wait(.25)
        request=self.request();request.update(transport='mock',controller_ip='127.0.0.1',tcp_port=server.port,ack_policy=policy,
                                              mock_use_rpc=True,rpc_port=rpc.port)
        child=None
        try:
            with tempfile.TemporaryDirectory() as temporary:
                out=Path(temporary);source=out/'request.json';source.write_text(json.dumps(request))
                child=subprocess.Popen([str(BINARY),str(source),str(out)],env=entry.comm.runtime_environment(),
                                       stdout=subprocess.DEVNULL,stderr=subprocess.DEVNULL,start_new_session=True)
                deadline=time.monotonic()+5
                while len(server.received)<4 and child.poll() is None and time.monotonic()<deadline:time.sleep(.002)
                self.assertGreaterEqual(len(server.received),4)
                os.killpg(child.pid,signal.SIGINT)
                self.assertEqual(child.wait(timeout=5),130)
                result=json.loads((out/'result.json').read_text())
                self.assertTrue(result['stop_requested'] and result['stop_acknowledged'])
                if policy!='observe':self.assertLessEqual(result['maximum_unacknowledged_packets'],3)
                else:self.assertGreater(result['maximum_unacknowledged_packets'],3)
            server.join()
        finally:
            if child and child.poll() is None:os.killpg(child.pid,signal.SIGKILL);child.wait()
            if not server.ready.is_set():server.close()
            rpc.close()


if __name__=='__main__':unittest.main()

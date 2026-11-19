"""The first-goal entry cannot silently change targets or initialize from servo alone."""
from contextlib import redirect_stdout
import importlib.util
import itertools
from io import StringIO
import json
import math
import os
import signal
from pathlib import Path
import subprocess
import tempfile
import time
import unittest
from unittest.mock import Mock, patch
import xml.etree.ElementTree as ET

ROOT = Path(__file__).resolve().parents[2]
spec = importlib.util.spec_from_file_location('first_goal_entry', ROOT / 'example/python/c12b_first_goal.py')
entry = importlib.util.module_from_spec(spec)
spec.loader.exec_module(entry)


class EntryTests(unittest.TestCase):
    def test_motion_limit_scale_is_uniform_point_five(self):
        self.assertEqual(entry.SPEED, .5)

    def test_exact_original_first_target_and_scene_start(self):
        task = json.loads(entry.TASK.read_text())
        start, target = entry.load_task()
        self.assertEqual(start, task['start'])
        self.assertEqual(target, {k: task['targets'][0][k] for k in ('name', 'position')})
        self.assertNotEqual(start, target['position'])
        self.assertEqual(len(task['targets']), 17)

    def reset_fixture(self, root, **overrides):
        start, _ = entry.load_task()
        result = dict(passed=True, operation='reset', transport='agilebot', trajectory_rpc_exited=True,
                      stop_requested=False, goal_rad=start, sent_packets=1902, acknowledged_packets=1901)
        result.update(overrides)
        (root / 'result.json').write_text(json.dumps(result))
        (root / 'after_readonly.json').write_text(json.dumps(dict(servo_feedback_rad=start, control_status=1)))
        return root / 'result.json'

    def test_only_completed_physical_reset_is_an_accepted_start(self):
        with tempfile.TemporaryDirectory() as temporary:
            root = Path(temporary)
            self.assertEqual(entry.reset_command(self.reset_fixture(root))[0], entry.load_task()[0])
            for bad in (dict(passed=False), dict(transport='recording'), dict(stop_requested=True),
                        dict(trajectory_rpc_exited=False), dict(acknowledged_packets=1900), dict(goal_rad=[0]*6)):
                with self.subTest(bad=bad), self.assertRaises(ValueError):
                    entry.reset_command(self.reset_fixture(root, **bad))

    def test_reset_revalidation_needs_six_finite_matching_feedback_values(self):
        with tempfile.TemporaryDirectory() as temporary:
            root = Path(temporary)
            path = self.reset_fixture(root)
            for q in ([0]*5, [math.nan]*6, [v+.001 for v in entry.load_task()[0]]):
                (root / 'after_readonly.json').write_text(json.dumps(dict(servo_feedback_rad=q, control_status=1)))
                with self.subTest(q=q), self.assertRaises(ValueError):
                    entry.reset_command(path)

    def test_latest_failure_cannot_fall_back_to_an_older_reset(self):
        with tempfile.TemporaryDirectory() as temporary:
            repo = Path(temporary)
            directory = repo / 'example/python/output/c12b_reset'
            for name, passed in (('01', True), ('02', False)):
                root = directory / name
                root.mkdir(parents=True)
                self.reset_fixture(root, passed=passed)
            with patch.object(entry, 'REPO', repo), self.assertRaisesRegex(ValueError, '最近一次'):
                entry.reset_command()

    def test_default_is_offline_validation_and_does_not_read_hardware(self):
        start, target = entry.load_task()
        with tempfile.TemporaryDirectory() as temporary:
            root = Path(temporary)
            (root / 'identity.json').write_text('{}')
            output = root / 'run'
            session = dict(targets=[target], initial_command_rad=start, transport='recording', speed_scale=.5)

            def launch(command, output):
                self.assertIn('--validate-only', command)
                (output / 'result.json').write_text(json.dumps(dict(prepared=True, passed=False, tcp_opened=False)))
                return dict(returncode=0)

            with patch.object(entry, 'BUILD', root), patch.object(entry, 'ensure_native', return_value=root/'binary'), \
                    patch.object(entry, 'prepare', return_value=({}, session)), \
                    patch.object(entry, 'launch_native', side_effect=launch), \
                    patch.object(entry.comm, 'ReadOnlyWeb') as web, redirect_stdout(StringIO()):
                self.assertEqual(entry.main(['--output-dir', str(output)]), 0)
                web.assert_not_called()
                self.assertEqual(json.loads((output/'session.json').read_text())['transport'], 'recording')

    def test_fault_injection_cannot_select_real_hardware(self):
        with patch.object(entry, 'ensure_native') as build:
            with self.assertRaises(SystemExit):
                entry.main(['--mode', 'send', '--mock-fault', 'drop_ack'])
            build.assert_not_called()

    def test_send_uses_the_completed_command_and_feedback_only_for_revalidation(self):
        start, target = entry.load_task()
        for offset,ending_control,native_file in ((1e-6,1,True),(math.radians(.02),1,True),(1e-6,2,True),(1e-6,1,False)):
            with self.subTest(offset=offset,ending_control=ending_control,native_file=native_file), tempfile.TemporaryDirectory() as temporary:
                root = Path(temporary)
                reset = self.reset_fixture(root)
                (root/'identity.json').write_text('{}')
                output = root/'run'
                web = Mock()
                web.rpc.side_effect = lambda path: {'data': {'data': 0 if path.endswith('getRobotStatus') else ending_control if path.endswith('getCtrlStatus') else 1}}
                web._request.return_value = []
                session = dict(targets=[target], initial_command_rad=start, transport='recording', speed_scale=.5)

                def launch(command, directory):
                    saved = json.loads((directory/'session.json').read_text())
                    self.assertEqual(saved['initial_command_rad'], start)
                    self.assertEqual(saved['initial_command_source'], 'completed_scene_reset_command')
                    self.assertEqual(saved['reset_result_sha256'], entry.comm.sha(reset))
                    self.assertNotIn('feedback_control', saved)
                    if native_file:
                        (directory/'result.json').write_text(json.dumps(dict(prepared=True, native_passed=True, passed=False, tcp_opened=True)))
                    return dict(returncode=0 if native_file else 130)

                with patch.object(entry, 'BUILD', root), patch.object(entry, 'ensure_native', return_value=root/'binary'), \
                        patch.object(entry, 'prepare', return_value=({},session)), \
                        patch.object(entry.comm, 'ReadOnlyWeb', return_value=web), \
                        patch.object(entry.comm, 'inspect', return_value={'read_only':True}), \
                        patch.object(entry.comm, 'check_model'), \
                        patch.object(entry.comm, 'stationary_feedback_start', return_value=([v+offset for v in start], 1000., 1, {})), \
                        patch.object(entry.comm, 'feedback', return_value=target['position']), \
                        patch.object(entry, 'launch_native', side_effect=launch) as sender, \
                        patch.object(entry.time, 'sleep'), \
                        patch.object(entry.time, 'monotonic_ns', side_effect=itertools.count(1_000_000_000,50_000_000)), \
                        patch('builtins.input', side_effect=AssertionError('no manual angle input')), redirect_stdout(StringIO()):
                    command = ['--mode','send','--reset-log',str(reset),'--output-dir',str(output)]
                    if offset > math.radians(.01):
                        with self.assertRaisesRegex(ValueError, '偏离'):
                            entry.main(command)
                        sender.assert_not_called()
                    else:
                        expected=130 if not native_file else 0 if ending_control==1 else 1
                        self.assertEqual(entry.main(command), expected)
                        sender.assert_called_once()
                        final=json.loads((output/'result.json').read_text())
                        self.assertEqual(final['passed'],ending_control==1 and native_file)
                        self.assertEqual(final['physical_arrival_verified'],ending_control==1 and native_file)
                        if ending_control==2:self.assertIn('control=2',final['failure'])
                        if native_file:self.assertFalse(json.loads((output/'native_result.json').read_text())['passed'])
                        else:
                            self.assertTrue((output/'after_readonly.json').is_file())
                            self.assertIn('native result unavailable',final['failure'])

    def test_cancel_signals_owned_process_once_without_relaunch(self):
        child = Mock(pid=123)
        child.wait.side_effect = [KeyboardInterrupt, 0, 0]
        child.poll.side_effect = [None, 0]
        with tempfile.TemporaryDirectory() as temporary, \
                patch.object(entry.subprocess, 'Popen', return_value=child) as spawn, \
                patch.object(entry.os, 'killpg') as kill:
            result = entry.launch_native(['test'], Path(temporary))
            self.assertEqual(result, dict(returncode=130, cancelled=True, forced_termination=False))
            spawn.assert_called_once()
            kill.assert_called_once_with(123, entry.signal.SIGINT)


class HardwarePostcheckTests(unittest.TestCase):
    def observe(self, *, control=1, servo=1, robot=0, alarms=None, samples=None, read_error=False):
        goal=entry.load_task()[1]['position'];web=Mock()
        states={'getCtrlStatus':control,'getServoStatus':servo,'getRobotStatus':robot}
        web.rpc.side_effect=lambda path:{'data':{'data':states[path.rsplit('/',1)[-1]]}}
        web._request.side_effect=OSError('read failed') if read_error else None
        web._request.return_value=[] if alarms is None else alarms
        with patch.object(entry.comm,'feedback',side_effect=samples or [goal]*6), \
                patch.object(entry.time,'sleep'), \
                patch.object(entry.time,'monotonic_ns',side_effect=itertools.count(1_000_000_000,50_000_000)):
            report=entry.hardware_postcheck(web,goal)
        return report

    def test_normal_completion_requires_enabled_idle_stationary_target_and_no_alarms(self):
        report=self.observe()
        self.assertTrue(report['passed'])
        self.assertEqual(len(report['samples']),6)
        self.assertTrue(.5<=report['span_s']<=3)
        self.assertEqual(report['maximum_goal_error_deg'],0)

    def test_real_estop_result_overrides_software_success(self):
        report=self.observe(control=2,servo=3,alarms=[{'userCode':'Servo-2024'}])
        data={'passed':True,'native_passed':True,'all_reached':True,'failure':''}
        entry.finalize_hardware_result(data,report,0)
        self.assertFalse(data['passed'] or data['physical_arrival_verified'])
        self.assertTrue(data['all_reached'])
        self.assertIn('control=2',data['failure'])

    def test_every_bad_status_or_missing_alarm_read_rejects_completion(self):
        for kwargs in ({'control':2},{'servo':3},{'robot':1},{'control':True},
                       {'alarms':[{'userCode':'System-2001'}]},{'read_error':True}):
            with self.subTest(kwargs=kwargs):self.assertFalse(self.observe(**kwargs)['passed'])

    def test_target_error_motion_and_nonfinite_feedback_reject_completion(self):
        goal=entry.load_task()[1]['position'];offset=[x+math.radians(.02) for x in goal]
        for samples in ([offset]*6,[goal]*5+[offset],[[math.nan]*6]*6):
            with self.subTest(samples=samples):self.assertFalse(self.observe(samples=samples)['passed'])

    def test_postcheck_cannot_override_native_failure_or_launcher_cancellation(self):
        for native,code in ((False,0),(True,130)):
            data={'native_passed':native,'failure':'original failure' if not native else ''}
            entry.finalize_hardware_result(data,{'passed':True,'errors':[]},code)
            self.assertFalse(data['passed'])

    def test_postcheck_interruption_is_a_failure(self):
        web=Mock()
        web.rpc.side_effect=KeyboardInterrupt
        report=entry.hardware_postcheck(web,entry.load_task()[1]['position'])
        self.assertFalse(report['passed'])
        self.assertIn('postcheck interrupted',report['errors'])


@unittest.skipUnless(os.environ.get('C12B_FIRST_GOAL_CASE'), 'set C12B_FIRST_GOAL_CASE to a completed local case')
class NativeEvidenceTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.case = Path(os.environ['C12B_FIRST_GOAL_CASE']).resolve()
        cls.result = json.loads((cls.case/'result.json').read_text())
        cls.request = json.loads((cls.case/'request.json').read_text())
        cls.session = json.loads((cls.case/'session.json').read_text())

    @classmethod
    def tearDownClass(cls):
        # The complete 1 ms wire log contains many Python containers. Release
        # this audit data and collect outside subsequent timed cabinet mocks;
        # otherwise a full collection can delay their 20 ms ACK artificially.
        import gc
        del cls.result, cls.request, cls.session
        gc.collect()

    def test_loopback_completed_exactly_one_goal_with_open_loop_and_no_queue_gap(self):
        data, mock = self.result, json.loads((self.case/'mock.json').read_text())
        self.assertTrue(data['passed'])
        self.assertTrue(mock['passed'])
        self.assertEqual(data['group'], 'open_loop')
        self.assertEqual(data['feedback_control'], 'disabled')
        self.assertEqual(data['target_count'], 1)
        self.assertEqual(data['goal_rad'], entry.load_task()[1]['position'])
        self.assertTrue(data['trajectory_rpc_entered'] and data['trajectory_rpc_exited'])
        self.assertLessEqual(data['realtime_result']['max_work_ms'], 16)
        self.assertLessEqual(data['realtime_result']['max_ack_ms'], 20)
        self.assertEqual(data['realtime_result']['overruns'], 0)
        self.assertTrue(data['original_geometry_audit']['passed'])
        self.assertEqual(data['provider']['domain_rejections'], 0)
        self.assertEqual(data['provider']['maximum_self_rows_per_pose'], 12)
        self.assertEqual(data['provider']['initialized_query_workers'], 7)

    def test_mir_and_mpc_share_the_uniform_model_limits(self):
        scale = self.session['speed_scale']
        scales = self.session.get('motion_limit_scales', dict.fromkeys(('velocity', 'acceleration', 'jerk'), scale))
        expected_scales = getattr(self, 'expected_limit_scales',
                                  entry.motion_limit_scales(self.session.get('target_count', 1)))
        self.assertEqual(scales, expected_scales)
        for key in ('speed_scale', 'mir_limit_scale', 'mpc_limit_scale'):
            self.assertEqual(self.result[key], scale)
        if scale is None:
            for key in ('motion_limit_scales', 'mir_limit_scales', 'mpc_limit_scales'):
                self.assertEqual(self.result[key], scales)
        joints = [j for j in ET.parse(self.request['arm_urdf']).getroot().findall('joint')
                  if j.attrib['type'] not in ('fixed', 'floating')]
        for key, attribute in (('v_max', 'velocity'), ('a_max', 'acceleration'), ('jerk_max', 'jerk')):
            expected = [float(j.find('limit').attrib[attribute])*scales[attribute] for j in joints]
            for observed, bound in zip(self.result['joint_limits'][key], expected):
                self.assertAlmostEqual(observed, bound, delta=1e-12)

    def test_absolute_send_drain_exit_chronology_covers_the_complete_stream(self):
        packets=json.loads((self.case/'packet_timing.json').read_text())
        events=json.loads((self.case/'lifecycle.json').read_text())
        by_name={event['event']:event for event in events}
        last=packets[-1]
        self.assertEqual(len(packets),self.result['packets'])
        self.assertTrue(last['last_fragment'] and last['sent'])
        self.assertFalse(last['ack_requested'])
        last_send=last['send_end']['steady_ns']
        drained=by_name['drain_end']['time']['steady_ns']
        self.assertGreaterEqual((drained-last_send)*1e-9,self.result['samples']*.001+.250)
        self.assertLessEqual(drained,by_name['exit_rpc_begin']['time']['steady_ns'])
        self.assertLessEqual(by_name['exit_rpc_end']['time']['steady_ns'],by_name['disconnect_begin']['time']['steady_ns'])
        self.assertGreaterEqual(self.result['playout']['waited_s'],0)
        self.assertTrue(self.result['playout']['passed'])
        for packet in packets:
            self.assertLessEqual(packet['send_begin']['steady_ns'],packet['send_end']['steady_ns'])
            if packet['ack_requested']:
                self.assertTrue(packet['acknowledged'])
                self.assertLessEqual(packet['send_end']['steady_ns'],packet['ack_end']['steady_ns'])

    def test_all_sent_cubics_have_continuous_analytic_states_and_extrema_within_scaled_limits(self):
        q = self.result['initial_command_rad']
        goal = self.result['goal_rad']
        v, a = [0.]*6, [0.]*6
        joints = [j for j in ET.parse(self.request['arm_urdf']).getroot().findall('joint')
                  if j.attrib['type'] not in ('fixed', 'floating')]
        limits = [j.find('limit').attrib for j in joints]
        scale = self.session['speed_scale']
        scales = self.session.get('motion_limit_scales', dict.fromkeys(('velocity', 'acceleration', 'jerk'), scale))
        self.assertEqual(self.result['speed_scale'], scale)
        wire = self.result['wire']
        self.assertEqual(len(wire) % 16, 0)
        for packet in range(len(wire)//16):
            points = wire[packet*16:(packet+1)*16]
            jerk = [(points[-1]['a'][i]-a[i])/.016 for i in range(6)]
            for k, point in enumerate(points, 1):
                self.assertEqual(point['seq'], packet)
                # The transport labels samples by a zero-based wire index;
                # each moving value is the analytic cubic's next 1 ms state.
                self.assertAlmostEqual(point['time_s'], (packet*16+k-1)*.001, delta=1e-10)
                self.assertEqual(point['last_fragment'],
                                 getattr(self, 'expect_complete', True) and packet == len(wire)//16-1)
                t = k*.001
                for i in range(6):
                    self.assertAlmostEqual(point['q'][i], q[i]+v[i]*t+a[i]*t*t/2+jerk[i]*t**3/6, delta=2e-12)
                    self.assertAlmostEqual(point['v'][i], v[i]+a[i]*t+jerk[i]*t*t/2, delta=2e-12)
                    # setCommandState encodes derivatives in position history.
                    # Its two subtractions amplify position rounding by T^-2.
                    # Keep the physical acceleration bound below unchanged.
                    acceleration_roundoff = max(2e-12, 2*math.ulp(max(1., abs(q[i])))/.016**2)
                    self.assertAlmostEqual(point['a'][i], a[i]+jerk[i]*t, delta=acceleration_roundoff)
            for i, limit in enumerate(limits):
                j = jerk[i]
                self.assertLessEqual(abs(j), float(limit['jerk'])*scales['jerk']+1e-8)
                times = [0., .016]
                if abs(j) > 1e-14:
                    times.append(-a[i]/j)
                    discriminant = a[i]*a[i]-2*j*v[i]
                    if discriminant >= 0:
                        times.extend([(-a[i]+math.sqrt(discriminant))/j, (-a[i]-math.sqrt(discriminant))/j])
                elif abs(a[i]) > 1e-14:
                    times.append(-v[i]/a[i])
                for t in times:
                    if not 0 <= t <= .016:
                        continue
                    position = q[i]+v[i]*t+a[i]*t*t/2+j*t**3/6
                    velocity = v[i]+a[i]*t+j*t*t/2
                    acceleration = a[i]+j*t
                    self.assertGreaterEqual(position, float(limit['lower'])-1e-9)
                    self.assertLessEqual(position, float(limit['upper'])+1e-9)
                    self.assertLessEqual(abs(velocity), float(limit['velocity'])*scales['velocity']+1e-9)
                    self.assertLessEqual(abs(acceleration), float(limit['acceleration'])*scales['acceleration']+1e-9)
            q, v, a = (points[-1][key] for key in ('q','v','a'))
        if getattr(self, 'expect_complete', True):
            self.assertLessEqual(max(abs(x-y) for x,y in zip(q,goal)), 1e-4)
            self.assertLessEqual(max(abs(x) for x in v), 2e-4)
            self.assertLessEqual(max(abs(x) for x in a), 1e-3)

    def test_native_refuses_second_target_altered_geometry_and_feedback_before_tcp(self):
        cases = []
        s = dict(self.session, targets=self.session['targets']*2)
        cases.append((self.request, s))
        cases.append((dict(self.request, safe_distance_m=.001), self.session))
        cases.append((dict(self.request, feedback_control={'mode':'closed_loop'}), self.session))
        cases.append((dict(self.request, initial_command_rad=[0]*6), self.session))
        cases.append((self.request, dict(self.session, preflight_sha256='0'*64)))
        cases.append((self.request, dict(self.session, speed_scale=.1)))
        cases.append((self.request, dict(self.session, transport='agilebot',
                                        initial_command_source='stationary_servo_feedback')))
        cases.append((self.request, dict(self.session, transport='agilebot',
                                        initial_command_source='completed_scene_reset_command', revalidated_unix_s=0)))
        for request, session in cases:
            with self.subTest(keys=set(request)^set(self.request)), tempfile.TemporaryDirectory() as temporary:
                output = Path(temporary)
                (output/'request.json').write_text(json.dumps(request))
                (output/'session.json').write_text(json.dumps(session))
                result = subprocess.run([str(entry.BUILD/'c12b_first_goal'), str(output/'request.json'),
                    str(output/'session.json'), str(output), '--validate-only'], env=entry.comm.runtime_environment(),
                    stdout=subprocess.PIPE, stderr=subprocess.STDOUT, timeout=10)
                self.assertNotEqual(result.returncode, 0)
                data = json.loads((output/'result.json').read_text())
                self.assertFalse(data['prepared'])
                self.assertFalse(data['tcp_connection_attempted'])
                self.assertFalse(data['tcp_opened'])

    def test_ack_loss_and_disconnect_do_not_commit_or_retry_the_first_motion_packet(self):
        import microi_mpc as codec
        from agilebot_mock_rpc import MockTrajectoryRpc
        from mock_agilebot_controller import MockAgilebotController
        for fault in ('drop_ack', 'disconnect'):
            with self.subTest(fault=fault), tempfile.TemporaryDirectory() as temporary:
                directory = Path(temporary)
                server = MockAgilebotController(codec, fault=fault, fault_seq=2, fifo_size=2).start()
                rpc = MockTrajectoryRpc()
                rpc.enter_ready = lambda: server.connection_ready.wait(.25)
                # RPC and trajectory TCP are independent; allow exit after
                # this fixture deliberately closes the trajectory connection.
                rpc.exit_ready = server.connection_ready.is_set
                session = dict(self.session, controller_ip='127.0.0.1', tcp_port=server.port,
                               mock_use_rpc=True, rpc_port=rpc.port)
                (directory/'request.json').write_text(json.dumps(self.request))
                (directory/'session.json').write_text(json.dumps(session))
                try:
                    result = subprocess.run([str(entry.BUILD/'c12b_first_goal'), str(directory/'request.json'),
                        str(directory/'session.json'), str(directory)], env=entry.comm.runtime_environment(),
                        stdout=subprocess.PIPE, stderr=subprocess.STDOUT, timeout=20)
                    server.join()
                    data = json.loads((directory/'result.json').read_text())
                    self.assertNotEqual(result.returncode, 0)
                    self.assertFalse(data['passed'])
                    self.assertIn('ACK', data['failure'])
                    self.assertEqual(data['cycles'], 0)
                    self.assertEqual(data['final_state'], dict(q=entry.load_task()[0], v=[0.]*6, a=[0.]*6))
                    self.assertEqual(server.received_segments, 3)
                    self.assertEqual(server.acknowledged, [0, 1])
                    self.assertEqual(server.stops, 1 if fault == 'drop_ack' else 0)
                    self.assertTrue(data['trajectory_rpc_exited'])
                    self.assertEqual(rpc.requests, [rpc.TABLE, rpc.ENTER, rpc.EXIT])
                finally:
                    server.close()
                    rpc.close()

    def test_cancellation_during_final_playout_sends_stop_and_rejects_success(self):
        import microi_mpc as codec
        from agilebot_mock_rpc import MockTrajectoryRpc
        from mock_agilebot_controller import MockAgilebotController
        with tempfile.TemporaryDirectory() as temporary:
            directory=Path(temporary)
            server=MockAgilebotController(codec,fifo_size=16,compact_recording=True).start()
            rpc=MockTrajectoryRpc();rpc.enter_ready=lambda:server.connection_ready.wait(.25)
            rpc.exit_ready=lambda:server.stops>0 or server.playback_complete()
            session=dict(self.session,controller_ip='127.0.0.1',tcp_port=server.port,mock_use_rpc=True,rpc_port=rpc.port)
            (directory/'request.json').write_text(json.dumps(self.request))
            (directory/'session.json').write_text(json.dumps(session))
            with (directory/'native.log').open('w') as log:
                process=subprocess.Popen([str(entry.BUILD/'c12b_first_goal'),str(directory/'request.json'),
                    str(directory/'session.json'),str(directory)],env=entry.comm.runtime_environment(),stdout=log,stderr=subprocess.STDOUT)
                try:
                    pending=False;deadline=time.monotonic()+35
                    while time.monotonic()<deadline and process.poll() is None:
                        try:
                            events=json.loads((directory/'lifecycle.json').read_text())
                            pending=any(e['event']=='drain_begin' for e in events) and not any(e['event']=='drain_end' for e in events)
                        except (OSError,ValueError):pass
                        if pending:break
                        time.sleep(.02)
                    self.assertTrue(pending,'native did not reach cancellable final play-out')
                    process.send_signal(signal.SIGINT);process.wait(timeout=10);server.join()
                    data=json.loads((directory/'result.json').read_text())
                    self.assertNotEqual(process.returncode,0)
                    self.assertFalse(data['passed'] or data['native_passed'] or data['playout']['passed'])
                    self.assertIn('cancelled during',data['failure'])
                    self.assertEqual(data['wire'],self.result['wire'])
                    self.assertEqual(server.stops,1)
                    self.assertTrue(data['trajectory_rpc_exited'])
                finally:
                    if process.poll() is None:
                        process.kill();process.wait()
                    server.close();rpc.close()


if __name__ == '__main__':
    unittest.main()

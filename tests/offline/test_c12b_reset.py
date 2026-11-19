"""Scene reset uses a separate request, bounded MIR states and an explicit send mode."""
import csv
from contextlib import redirect_stderr, redirect_stdout
import importlib.util
from io import StringIO
import json
import math
from pathlib import Path
import subprocess
import sys
import tempfile
import time
import unittest
from unittest.mock import Mock, patch

REPO = Path(__file__).resolve().parents[2]
spec = importlib.util.spec_from_file_location("c12b_reset_entry", REPO / "example/python/c12b_reset.py")
entry = importlib.util.module_from_spec(spec)
spec.loader.exec_module(entry)
comm = entry.comm
BINARY = comm.BUILD / "agilebot_comm_test"


class EntryChecks(unittest.TestCase):
    def test_default_requires_an_explicit_offline_start_without_hardware(self):
        with patch.object(comm, "ensure_native") as build, patch.object(comm, "ReadOnlyWeb") as web:
            with self.assertRaisesRegex(ValueError, "默认不发送"):
                entry.main([])
            build.assert_not_called()
            web.assert_not_called()

    def test_send_cannot_reuse_offline_coordinates(self):
        with patch.object(comm, "ensure_native") as build, patch.object(comm, "ReadOnlyWeb") as web:
            with self.assertRaisesRegex(ValueError, "仅供录制"):
                entry.main(["--mode", "send", "--start-deg", "0,0,0,0,0,0"])
            build.assert_not_called()
            web.assert_not_called()

    def test_goal_is_the_scene_start_in_radians(self):
        configured = json.loads(entry.TARGET_FILE.read_text())
        self.assertEqual(entry.scene_start(), configured["start"])
        self.assertNotEqual(entry.scene_start(), configured["targets"][0]["position"])

    def automatic_send(self, *, moving=False, bad_status=None, native_code=0):
        """Exercise the real feedback gate with mocked read-only RPCs and sender."""
        profile = json.loads((REPO / "assets/robot_models/agilebot_c12b_v3/source/hardware_profile.json").read_text())
        profile['control_status'] = 1
        q = [math.radians(v) for v in (22.038062, 74.928461, -139.435879, -10.847753, 92.235071, 2.261794)]
        web = Mock()
        web._request.return_value = [{'userCode': 'Servo-2024', 'description': 'motion state switch timeout*'}]
        web.rpc.side_effect = lambda path: {'data': {'data': bad_status[1] if bad_status and path.endswith(bad_status[0])
                                                    else 0 if path.endswith('getRobotStatus') else 1}}
        samples = [q[:]] * 6 + [q[:]]
        if moving:
            samples[5] = [v + math.radians(.02) for v in q]
        with tempfile.TemporaryDirectory() as temporary:
            root = Path(temporary)
            (root / 'identity.json').write_text('{}')
            with patch.object(comm, 'BUILD', root), patch.object(comm, 'ensure_native', return_value=BINARY), \
                    patch.object(comm, 'ReadOnlyWeb', return_value=web), patch.object(comm, 'inspect', return_value=profile), \
                    patch.object(comm, 'feedback', side_effect=samples), patch.object(comm.time, 'sleep'), \
                    patch.object(comm.time, 'time', side_effect=[1000 + i*.11 for i in range(7)]), \
                    patch('builtins.input', side_effect=AssertionError('automatic reset must not prompt')), \
                    patch.object(comm, 'live_start', side_effect=AssertionError('must use automatic feedback')), \
                    patch.object(comm, 'run_native', return_value=native_code) as sender, \
                    redirect_stdout(StringIO()), redirect_stderr(StringIO()):
                args = ['--mode', 'send', '--output-dir', str(root / 'run')]
                if moving or bad_status:
                    with self.assertRaises(ValueError):
                        entry.main(args)
                    sender.assert_not_called()
                    return None
                self.assertEqual(entry.main(args), native_code)
                request = sender.call_args.args[1]
                self.assertEqual(request['start_rad'], q)
                self.assertEqual(request['command_source'], 'stationary_servo_feedback_scene_reset')
                self.assertEqual(request['start_source'], 'stationary-feedback')
                self.assertIsNone(request['command_observed_unix_s'])
                self.assertEqual(request['start_observed_unix_s'], 1000.55)
                self.assertEqual(request['feedback_initialization']['samples'][-1]['q_rad'], q)
                self.assertEqual(len(request['feedback_initialization']['samples']), 6)
                self.assertEqual(request['goal_rad'], entry.scene_start())
                self.assertEqual(request['transport'], 'agilebot')
                self.assertEqual(sender.call_args.kwargs, {'timeout_s': 150})
                after = json.loads((root / 'run/after_readonly.json').read_text())
                if native_code:
                    self.assertEqual(after['active_alarms'], web._request.return_value)
                    web._request.assert_called_once_with('/active_alarm_server',
                        {'cmd': 'get_unreset_errors', 'param': {'type': 'ALL', 'language': 'zh-CN'}})
                else:
                    web._request.assert_not_called()
                return request

    def test_send_automatically_checks_feedback_without_manual_input(self):
        self.automatic_send()

    def test_send_failure_saves_read_only_alarms_without_retry(self):
        self.automatic_send(native_code=1)

    def test_send_rejects_moving_or_non_idle_feedback_before_native_sender(self):
        self.automatic_send(moving=True)
        for status in (('getCtrlStatus', 2), ('getServoStatus', 2), ('getRobotStatus', 1)):
            with self.subTest(status=status):
                self.automatic_send(bad_status=status)


try:
    import microi_mpc as codec
    HAVE_CODEC = hasattr(codec, "decode_trajectory_segment")
except ImportError:
    HAVE_CODEC = False


@unittest.skipUnless(BINARY.is_file() and HAVE_CODEC, "build and load the matching C++ communication prefix")
class NativeChecks(unittest.TestCase):
    def request(self):
        goal = entry.scene_start()
        start = [q + (-1 if i % 2 else 1) * .002 for i, q in enumerate(goal)]
        return {"schema": "microimpc.agilebot-scene-reset-request.v1", "operation": "reset",
                "transport": "recording", "urdf": str(comm.MODEL), "target_file": str(entry.TARGET_FILE),
                "start_rad": start, "goal_rad": goal, "wire_profile": "native16",
                "send_schedule": "paced", "ack_timeout_ms": 20}

    def feedback_request(self):
        request = self.request()
        observed = time.time() - .1
        status = {'control': 1, 'servo': 1, 'robot': 0}
        samples = [{'observed_unix_s': observed - (5-i)*.11, 'q_rad': request['start_rad'][:]} for i in range(6)]
        request.update(command_source='stationary_servo_feedback_scene_reset', start_source='stationary-feedback',
                       start_observed_unix_s=observed, command_observed_unix_s=None, control_status=1,
                       feedback_initialization={'rest_status_before': status.copy(), 'rest_status_after': status.copy(),
                                                'samples': samples})
        return request

    def run_case(self, request, server=None):
        with tempfile.TemporaryDirectory() as temporary:
            output = Path(temporary)
            source = output / "request.json"
            source.write_text(json.dumps(request))
            completed = subprocess.run(["bash", str(REPO / "build-deps/run_microimpc.sh"), str(BINARY),
                                        str(source), str(output)], env=comm.runtime_environment(),
                                       capture_output=True, text=True, timeout=20)
            result = json.loads((output / "result.json").read_text())
            csv_path = output / "command_1ms.csv"
            with csv_path.open() if csv_path.is_file() else open('/dev/null') as stream:
                rows = [{key: float(value) for key, value in row.items()} for row in csv.DictReader(stream)]
        if server is not None:
            if not result["tcp_opened"]:
                server.close()
            server.join()
        return completed.returncode, result, rows, completed.stderr

    def test_six_axis_plan_is_bounded_and_ends_at_the_scene_start_at_rest(self):
        request = self.request()
        code, result, rows, error = self.run_case(request)
        self.assertEqual(code, 0, error + str(result))
        self.assertEqual(result['operation'], 'reset')
        self.assertFalse(result['tcp_opened'])
        self.assertFalse(result['collision_checked'])
        self.assertFalse(result['mpc_used'])
        self.assertEqual(result['goal_rad'], entry.scene_start())
        self.assertEqual(len(rows), result['samples'])
        self.assertLess(result['duration_s'], 60)
        self.assertEqual(result['acknowledged_packets'], result['sent_packets'] - 1)
        for i,row in enumerate(rows):
            self.assertAlmostEqual(row['time_s'], i*.001, places=12)
            for j in range(6):
                q = row[f'q{j+1}']
                low,high = sorted((request['start_rad'][j], request['goal_rad'][j]))
                self.assertGreaterEqual(q, low - 1e-10)
                self.assertLessEqual(q, high + 1e-10)
                for prefix,cap in (('v',5),('a',10),('j',50)):
                    self.assertLessEqual(abs(row[f'{prefix}{j+1}']), math.radians(cap) + 1e-9)
                if i < 1008:
                    self.assertAlmostEqual(q, request['start_rad'][j], places=12)
                self.assertAlmostEqual(rows[-1][f'q{j+1}'], request['goal_rad'][j], places=10)
                self.assertAlmostEqual(rows[-1][f'v{j+1}'], 0, places=10)
                self.assertAlmostEqual(rows[-1][f'a{j+1}'], 0, places=10)

    def test_reset_rejects_wrong_goal_source_or_weakened_wire_settings_before_tcp(self):
        for overrides in ({'goal_rad':[0]*6}, {'operation':'move'}, {'wire_profile':'sdk10'},
                          {'send_schedule':'burst'}, {'ack_timeout_ms':100},
                          {'command_source':'stationary_servo_feedback_test_only'}):
            with self.subTest(overrides=overrides):
                request = self.request()
                request.update(overrides, transport='agilebot', controller_ip='10.27.1.2', tcp_port=5604)
                code,result,_,_ = self.run_case(request)
                self.assertNotEqual(code, 0)
                self.assertFalse(result['tcp_opened'])
                self.assertFalse(result['trajectory_rpc_entered'])
                self.assertEqual(result['sent_packets'], 0)

    def test_reset_rejects_invalid_automatic_feedback_evidence_before_tcp(self):
        def drift(r): r['feedback_initialization']['samples'][0]['q_rad'][0] += math.radians(.02)
        def start(r): r['start_rad'][0] += .001
        def span(r): r['feedback_initialization']['samples'] = r['feedback_initialization']['samples'][-2:]
        def state(r): r['feedback_initialization']['rest_status_after']['robot'] = 1
        def age(r): r['start_observed_unix_s'] -= 40
        def missing(r): del r['feedback_initialization']
        def source(r): r['start_source'] = 'manual-command'
        for change in (drift, start, span, state, age, missing, source):
            with self.subTest(change=change.__name__):
                request = self.feedback_request()
                change(request)
                request.update(transport='mock', controller_ip='127.0.0.1', tcp_port=1)
                code, result, _, _ = self.run_case(request)
                self.assertNotEqual(code, 0)
                self.assertFalse(result['tcp_opened'])
                self.assertEqual(result['sent_packets'], 0)

    def test_reset_feedback_source_cannot_initialize_the_micro_move_path(self):
        request = self.feedback_request()
        request.update(schema='microimpc.agilebot-comm-request.v1', operation='move', axis=6, delta_deg=.2,
                       transport='mock', controller_ip='127.0.0.1', tcp_port=1)
        code, result, _, _ = self.run_case(request)
        self.assertNotEqual(code, 0)
        self.assertFalse(result['tcp_opened'])
        self.assertEqual(result['sent_packets'], 0)

    def test_out_of_limit_start_is_rejected(self):
        for axis,value in ((1,9),(0,9)):
            request=self.request()
            request['start_rad'][axis]=value
            code,result,_,_=self.run_case(request)
            self.assertNotEqual(code,0)
            self.assertFalse(result['tcp_opened'])
            self.assertEqual(result['sent_packets'],0)

    def large_reset_request(self):
        request = self.request()
        request['start_rad'] = [math.radians(x) for x in
            (92.174829, -8.534228, 71.887234, -2.820583, -1.396136, 206.509514)]
        return request

    def test_large_absolute_reset_stops_at_subtargets_and_keeps_original_goal(self):
        request = self.large_reset_request()
        code, result, rows, error = self.run_case(request)
        self.assertEqual(code, 0, error + str(result))
        self.assertTrue(result['passed'])
        self.assertEqual(result['reset_segment_count'], 2)
        self.assertEqual(result['goal_rad'], entry.scene_start())
        self.assertFalse(result['tcp_opened'])
        self.assertLess(result['duration_s'], 60)
        self.assertLessEqual(result['maximum_test_limit_ratio'], 1 + 1e-8)
        segments = result['reset_segments']
        self.assertEqual(segments[0]['start_rad'], request['start_rad'])
        self.assertEqual(segments[0]['goal_rad'], segments[1]['start_rad'])
        self.assertEqual(segments[-1]['goal_rad'], request['goal_rad'])
        for segment in segments:
            self.assertLessEqual(segment['maximum_displacement_deg'], 180 + 1e-10)
            first, last = segment['first_sample_index'], segment['last_sample_index']
            for j in range(6):
                self.assertAlmostEqual(rows[first-1][f'q{j+1}'], segment['start_rad'][j], places=10)
                self.assertAlmostEqual(rows[last][f'q{j+1}'], segment['goal_rad'][j], places=10)
                for prefix in ('v', 'a'):
                    self.assertAlmostEqual(rows[first-1][f'{prefix}{j+1}'], 0, places=10)
                    self.assertAlmostEqual(rows[last][f'{prefix}{j+1}'], 0, places=10)
        for i, row in enumerate(rows):
            self.assertAlmostEqual(row['time_s'], i*.001, places=12)
            for j in range(6):
                low, high = sorted((request['start_rad'][j], request['goal_rad'][j]))
                self.assertGreaterEqual(row[f'q{j+1}'], low-1e-10)
                self.assertLessEqual(row[f'q{j+1}'], high+1e-10)
                for prefix, cap in (('v',5),('a',10),('j',50)):
                    self.assertLessEqual(abs(row[f'{prefix}{j+1}']), math.radians(cap)+1e-9)
                if i:
                    for state, cap in (('q',5),('v',10),('a',50)):
                        self.assertLessEqual(abs(row[f'{state}{j+1}']-rows[i-1][f'{state}{j+1}']),
                                             .001*math.radians(cap)+1e-9)
        self.assertAlmostEqual(math.degrees(rows[-1]['q6']), -32.637968, places=5)

    def test_large_reset_keeps_sixty_second_total_duration_guard(self):
        request = self.request()
        request['start_rad'][0] = -6.0
        code, result, _, _ = self.run_case(request)
        self.assertNotEqual(code, 0)
        self.assertIn('sixty seconds', result['error'])
        self.assertFalse(result['tcp_opened'])
        self.assertEqual(result['sent_packets'], 0)

    def test_large_reset_ack_failure_stops_without_starting_another_stream(self):
        from mock_agilebot_controller import MockAgilebotController
        server = MockAgilebotController(codec, fault='drop_ack', fault_seq=63, fifo_size=2,
                                       compact_recording=True).start()
        request = self.large_reset_request()
        request.update(transport='mock', controller_ip='127.0.0.1', tcp_port=server.port)
        code, result, _, _ = self.run_case(request, server)
        self.assertNotEqual(code, 0)
        self.assertEqual(result['reset_segment_count'], 2)
        self.assertEqual(result['sent_packets'], 64)
        self.assertEqual(result['acknowledged_packets'], 63)
        self.assertTrue(result['stop_requested'])
        self.assertEqual(server.stops, 1)
        self.assertEqual(server.received_segments, 64)

    def test_old_communication_schema_cannot_request_a_large_reset(self):
        request=self.request()
        request.update(schema='microimpc.agilebot-comm-request.v1',operation='move',axis=6,delta_deg=3)
        code,result,_,_=self.run_case(request)
        self.assertNotEqual(code,0)
        self.assertIn('|delta|<=0.5',result['error'])
        self.assertEqual(result['sent_packets'],0)

    def test_loopback_reset_and_early_ack_failure(self):
        from mock_agilebot_controller import MockAgilebotController
        for fault in (None,'drop_ack'):
            with self.subTest(fault=fault):
                server=MockAgilebotController(codec,fault=fault,fault_seq=3,fifo_size=2).start()
                request=self.request()
                request.update(transport='mock',controller_ip='127.0.0.1',tcp_port=server.port)
                code,result,_,error=self.run_case(request,server)
                if fault is None:
                    self.assertEqual(code,0,error+str(result))
                    self.assertTrue(result['passed'])
                    self.assertTrue(server.played_before_disconnect)
                else:
                    self.assertNotEqual(code,0)
                    self.assertEqual(result['motion_packets_sent'],0)
                    self.assertTrue(result['stop_requested'])
                    self.assertTrue(result['stop_acknowledged'])

    def test_automatic_feedback_reset_over_loopback(self):
        from mock_agilebot_controller import MockAgilebotController
        server = MockAgilebotController(codec, fifo_size=2).start()
        request = self.feedback_request()
        request.update(transport='mock', controller_ip='127.0.0.1', tcp_port=server.port)
        code, result, _, error = self.run_case(request, server)
        self.assertEqual(code, 0, error + str(result))
        self.assertEqual(result['start_basis'], 'stationary_servo_feedback_scene_reset')
        self.assertFalse(result['previous_command_continuity_verified'])
        self.assertFalse(result['physical_arrival_verified'])
        self.assertTrue(server.played_before_disconnect)
        for segment in server.segments[:63]:
            for point in segment['points']:
                self.assertEqual(point['position'][:6], request['start_rad'])
                self.assertTrue(all(v == 0 for field in ('velocity', 'acceleration') for v in point[field]))
        self.assertEqual(result['goal_rad'], entry.scene_start())


if __name__ == '__main__':
    unittest.main()

"""Bounded communication test: precomputed states and real C++ loopback wire."""
import importlib.util
import ast
import json
import math
import os
from pathlib import Path
import signal
import struct
import subprocess
import sys
import tempfile
import time
import unittest
from unittest.mock import Mock, patch

REPO = Path(__file__).resolve().parents[2]
spec = importlib.util.spec_from_file_location("c12b_comm_entry", REPO / "example/python/c12b_comm_test.py")
entry = importlib.util.module_from_spec(spec)
spec.loader.exec_module(entry)
BINARY = entry.BUILD / "agilebot_comm_test"


class EntryChecks(unittest.TestCase):
    def test_degree_input_is_explicit_and_finite(self):
        self.assertAlmostEqual(entry.parse_degrees("0，0,0,0,0,180")[5], math.pi)
        for value in ("0,0,0,0,0", "0,0,0,0,0,1,2", "0,0,0,0,0,nan"):
            with self.assertRaises(ValueError):
                entry.parse_degrees(value)

    def test_invalid_amplitude_never_builds_or_inspects(self):
        with patch.object(entry, "ensure_native") as build, patch.object(entry, "inspect") as inspect:
            for value in ("nan", "0", ".51"):
                with self.assertRaises(ValueError):
                    entry.main(["--mode", "move", "--delta-deg", value])
            build.assert_not_called()
            inspect.assert_not_called()

    def test_live_cannot_reuse_recording_start(self):
        with patch.object(entry, "ensure_native") as build:
            with self.assertRaisesRegex(ValueError, "交互终端"):
                entry.main(["--mode", "move", "--start-deg", "0,0,0,0,0,0"])
            build.assert_not_called()

    def test_sdk_profile_rejects_motion_before_build_or_inspection(self):
        with patch.object(entry, "ensure_native") as build, patch.object(entry, "inspect") as inspect:
            for mode in ("recording", "move"):
                with self.assertRaisesRegex(ValueError, "仅用于静止保持"):
                    entry.main(["--mode", mode, "--wire-profile", "sdk10"])
            build.assert_not_called()
            inspect.assert_not_called()

    def test_live_requires_terminal_and_never_uses_feedback_as_start(self):
        web = Mock()
        with patch.object(entry.sys.stdin, "isatty", return_value=False):
            with self.assertRaisesRegex(ValueError, "不会从反馈"):
                entry.live_start(web)
        web.rpc.assert_not_called()

    def test_moving_or_mismatched_feedback_refuses_send(self):
        for samples in (([0.] * 6, [.001] * 6), ([.1] * 6, [.1] * 6)):
            with patch.object(entry.sys.stdin, "isatty", return_value=True), patch("builtins.input", return_value="0,0,0,0,0,0"), \
                    patch.object(entry, "feedback", side_effect=samples), patch.object(entry.time, "sleep"):
                with self.assertRaises(ValueError):
                    entry.live_start(Mock())

    def test_non_engaged_controller_is_not_enabled_by_test(self):
        web = Mock()
        web.rpc.return_value = {"data": {"data": 2}}
        with patch.object(entry.sys.stdin, "isatty", return_value=True), patch("builtins.input", return_value="0,0,0,0,0,0"), \
                patch.object(entry, "feedback", return_value=[0.] * 6), patch.object(entry.time, "sleep"):
            with self.assertRaisesRegex(ValueError, "本工具不解除急停"):
                entry.live_start(web)
        web.rpc.assert_called_once_with("/rpc/controller/getCtrlStatus")

    def test_automatic_feedback_start_reads_full_precision_without_prompt(self):
        web = Mock()
        web.rpc.side_effect = lambda path: {"data": {"data": 0 if path.endswith('getRobotStatus') else 1}}
        q = [math.radians(v) for v in (22.03748, 74.92909, -139.43655, -10.85052, 92.23592, 1.8623)]
        with patch('builtins.input', side_effect=AssertionError('must not prompt')), \
                patch.object(entry, 'feedback', return_value=q), patch.object(entry.time, 'sleep'), \
                patch.object(entry.time, 'time', side_effect=[1000 + i * .11 for i in range(6)]):
            start, observed, control, evidence = entry.stationary_feedback_start(web)
        self.assertEqual(start, q)
        self.assertEqual(observed, 1000.55)
        self.assertEqual(control, 1)
        self.assertEqual(len(evidence['samples']), 6)
        self.assertEqual(evidence['maximum_joint_drift_rad'], 0)
        self.assertEqual(web.rpc.call_count, 6)

    def test_automatic_feedback_rejects_drift_or_non_idle_states(self):
        for bad_method, bad_value in (('getCtrlStatus', 2), ('getServoStatus', 2), ('getRobotStatus', 1), (None, None)):
            with self.subTest(method=bad_method):
                web = Mock()
                web.rpc.side_effect = lambda path: {'data': {'data': bad_value if bad_method and path.endswith(bad_method)
                                                           else 0 if path.endswith('getRobotStatus') else 1}}
                with patch.object(entry, 'feedback', side_effect=[[0.] * 6] * 5 + [[.001] * 6]), \
                        patch.object(entry.time, 'sleep'), \
                        patch.object(entry.time, 'time', side_effect=[1000 + i * .11 for i in range(6)]):
                    with self.assertRaises(ValueError):
                        entry.stationary_feedback_start(web)

    def test_recording_cannot_select_automatic_hardware_reads(self):
        with patch.object(entry, 'ensure_native') as build, patch.object(entry, 'inspect') as inspect:
            with self.assertRaisesRegex(ValueError, '录制不读取机器人'):
                entry.main(['--start-source', 'stationary-feedback'])
            build.assert_not_called()
            inspect.assert_not_called()

    def test_invalid_diagnostic_ack_budget_never_builds_or_reads_hardware(self):
        with patch.object(entry, 'ensure_native') as build, patch.object(entry, 'inspect') as inspect:
            for timeout in ('nan', '0', '19', '201'):
                with self.assertRaisesRegex(ValueError, '20～200 ms'):
                    entry.main(['--ack-timeout-ms', timeout])
            build.assert_not_called()
            inspect.assert_not_called()


try:
    import microi_mpc as codec
    HAVE_CODEC = hasattr(codec, "decode_trajectory_segment")
except ImportError:
    HAVE_CODEC = False


@unittest.skipUnless(BINARY.is_file() and HAVE_CODEC, "build the independent communication test and load matching codec")
class NativeChecks(unittest.TestCase):
    def request(self, *, moving=True):
        return {"schema": "microimpc.agilebot-comm-request.v1", "transport": "recording",
                "operation": "move" if moving else "hold", "urdf": str(entry.MODEL),
                "start_rad": [0, .2, 0, 0, 0, .1], "axis": 6, "delta_deg": .2}

    def feedback_request(self):
        request = self.request()
        observed = time.time() - .3
        status = {'control': 1, 'servo': 1, 'robot': 0}
        samples = [{'observed_unix_s': observed - (5 - i) * .11, 'q_rad': request['start_rad'][:]} for i in range(6)]
        request.update({'command_source': 'stationary_servo_feedback_test_only',
                        'start_source': 'stationary-feedback', 'start_observed_unix_s': observed,
                        'command_observed_unix_s': None, 'control_status': 1,
                        'feedback_initialization': {'rest_status_before': status.copy(), 'rest_status_after': status.copy(),
                                                    'samples': samples}})
        return request

    def run_case(self, request, server=None, interrupt=False):
        with tempfile.TemporaryDirectory() as temporary:
            output = Path(temporary)
            file = output / "request.json"
            file.write_text(json.dumps(request))
            command = ["bash", str(REPO / "build-deps/run_microimpc.sh"), str(BINARY), str(file), str(output)]
            process = subprocess.Popen(command, env=entry.runtime_environment(), stdout=subprocess.PIPE,
                                       stderr=subprocess.PIPE, start_new_session=True)
            if interrupt:
                deadline = time.monotonic() + 5
                while server.received_segments < 8 and process.poll() is None and time.monotonic() < deadline:
                    time.sleep(.01)
                os.killpg(process.pid, signal.SIGINT)
            stdout, stderr = process.communicate(timeout=20)
            result = json.loads((output / "result.json").read_text())
            rows = (output / "command_1ms.csv").read_text().splitlines() if (output / "command_1ms.csv").exists() else []
            capture = output / "first_packet.bin"
            self.first_packet_capture = capture.read_bytes() if capture.exists() else None
            self.packet_trace = [json.loads(row) for row in (output / 'packets.jsonl').read_text().splitlines()]
        if server is not None:
            if not result["tcp_opened"]:
                server.close()
            server.join()
        return process.returncode, result, rows, stderr.decode()

    def test_precomputed_motion_and_hold_are_bounded(self):
        for moving in (False, True):
            code, result, rows, error = self.run_case(self.request(moving=moving))
            self.assertEqual(code, 0, error + str(result))
            self.assertFalse(result["tcp_opened"])
            self.assertEqual(result["sent_packets"], result["planned_packets"])
            self.assertEqual(result["acknowledged_packets"], result["sent_packets"] - 1)
            self.assertEqual(len(rows) - 1, result["samples"])
            parsed = [[float(v) for v in row.split(",")] for row in rows[1:]]
            self.assertEqual(parsed[0][1:7], self.request()["start_rad"])
            for i, row in enumerate(parsed):
                self.assertAlmostEqual(row[0], i * .001, places=12)
                self.assertEqual(row[1:6], self.request()["start_rad"][:5])
                self.assertGreaterEqual(row[6], .1 - 1e-10)
                self.assertLessEqual(row[6], .1 + math.radians(.2) + 1e-10)
            self.assertAlmostEqual(parsed[-1][6], .1 + (math.radians(.2) if moving else 0), places=10)
            self.assertTrue(all(abs(v) < 1e-10 for v in parsed[-1][7:19]))

    def test_default_launcher_is_offline_and_reports_success_without_missing_result_warning(self):
        completed = subprocess.run([sys.executable, str(REPO / "example/python/c12b_comm_test.py")],
                                   capture_output=True, text=True, timeout=30)
        self.assertEqual(completed.returncode, 0, completed.stderr)
        self.assertNotIn("未生成结果", completed.stderr)
        self.assertIn('"tcp_opened": false', completed.stdout)

    def test_oversized_and_out_of_limit_requests_are_rejected_offline(self):
        for overrides in ({"delta_deg": 1}, {"axis": 7}, {"axis": 2.5}, {"start_rad": [0, 9, 0, 0, 0, 0]},
                          {"wire_profile": "unknown"}, {"wire_profile": "sdk10"},
                          {"ack_timeout_ms": 201}, {"send_schedule": "unknown"}):
            request = self.request()
            request.update(overrides)
            code, result, _, _ = self.run_case(request)
            self.assertNotEqual(code, 0)
            self.assertFalse(result["tcp_opened"])
            self.assertEqual(result["sent_packets"], 0)

    def test_first_packet_matches_independent_vendor_protobuf_when_available(self):
        vendor = REPO / "build-deps/c12b-comm/vendor-reference/extracted/Agilebot/IR/A/controller_proto_pb2/message_type/motion_trajectory_pb2.py"
        if not vendor.is_file():
            self.skipTest("optional official SDK descriptor is not downloaded")
        try:
            from google.protobuf import descriptor_pool, message_factory
        except ImportError:
            self.skipTest("independent protobuf runtime unavailable")
        tree = ast.parse(vendor.read_text())
        serialized = next(node.value.args[0].value for node in tree.body
                          if isinstance(node, ast.Assign) and any(isinstance(t, ast.Name) and t.id == "DESCRIPTOR" for t in node.targets))
        pool = descriptor_pool.DescriptorPool()
        pool.AddSerializedFile(serialized)
        segment_type = message_factory.MessageFactory(pool).GetPrototype(pool.FindMessageTypeByName("MessageType.TrajectorySegment"))
        for profile, count in (("native16", 16), ("sdk10", 10)):
            with self.subTest(profile=profile):
                request = self.request(moving=False)
                request["wire_profile"] = profile
                code, result, rows, _ = self.run_case(request)
                self.assertEqual(code, 0, str(result))
                packet = self.first_packet_capture
                self.assertEqual(struct.unpack('!I', packet[:4])[0], len(packet) - 4)
                parsed = segment_type.FromString(packet[4:])
                self.assertTrue(parsed.IsInitialized())
                expected = segment_type(total_points=count, seq=0, last_fragment=0)
                expected.trajectory_time_stamp.sec = expected.trajectory_time_stamp.nsec = 0
                for i in range(count):
                    point = expected.point_list.data.add()
                    point.time_from_start.sec = 0
                    point.time_from_start.nsec = 0 if profile == "sdk10" else i * 1000000
                    point.position_list.data.extend(request["start_rad"])
                    for field in (point.velocity_list, point.acceleration_list, point.effort_list):
                        field.data.extend([0.] * 6)
                    point.signal_list.data.add(port=-1, value=0)
                self.assertEqual(packet[4:], expected.SerializeToString())
                self.assertEqual(result['first_packet_bytes'], len(packet))
                # Zero wire timestamps do not change the analytic sample axis.
                self.assertEqual(len(rows) - 1, result['samples'])
                for i, row in enumerate(rows[1:]):
                    values = [float(x) for x in row.split(',')]
                    self.assertAlmostEqual(values[0], i * .001, places=12)
                    self.assertEqual(values[1:7], request['start_rad'])
                    self.assertTrue(all(x == 0 for x in values[7:]))

    def wire_case(self, fault=None, interrupt=False, rpc=None, wire_profile="native16", auto_start=False, fault_seq=3,
                  send_schedule="burst", fifo_size=256, hold=False, ack_timeout_ms=20):
        from mock_agilebot_controller import MockAgilebotController
        # Protocol tests queue the whole short precomputed command. FIFO
        # backpressure and plant timing are covered by the separate mock tests.
        server = MockAgilebotController(codec, fault=fault, fault_seq=fault_seq, fifo_size=fifo_size,
                                       points_per_segment=10 if wire_profile == "sdk10" else 16).start()
        request = self.feedback_request() if auto_start else self.request(moving=fault is None and not interrupt and wire_profile == "native16" and not hold)
        request.update({"transport": "mock", "controller_ip": "127.0.0.1", "tcp_port": server.port,
                        "wire_profile": wire_profile, "send_schedule": send_schedule, "ack_timeout_ms": ack_timeout_ms})
        if rpc is not None:
            rpc.enter_ready = lambda: server.connection_ready.wait(.1)
            rpc.exit_ready = lambda: not server.connection_closed.wait(.05)
            request.update({"mock_use_rpc": True, "rpc_port": rpc.port})
        return self.run_case(request, server, interrupt), server

    def test_two_packet_prefill_paces_subsequent_packets(self):
        for profile, period in (('native16', 16), ('sdk10', 10)):
            with self.subTest(profile=profile):
                (code, result, _, error), server = self.wire_case(wire_profile=profile, send_schedule='paced',
                                                               fifo_size=2, hold=True)
                self.assertEqual(code, 0, error + str(result))
                self.assertTrue(result['send_pacing_active'])
                self.assertEqual(result['startup_prefill_packets'], 2)
                self.assertEqual(result['send_pacing_clock'], 'fixed_epoch_after_prefill')
                self.assertTrue(all(row['send_interval_ms'] > 0 for row in self.packet_trace[2:]))
                self.assertGreaterEqual(self.packet_trace[-1]['send_elapsed_ms'],
                                        (len(self.packet_trace) - 2) * period - 2)
                self.assertEqual(result['maximum_ack_ms'], max(row['ack_ms'] for row in self.packet_trace if 'ack_ms' in row))
                self.assertEqual(result['motion_packets_sent'], 0)
                self.assertTrue(server.played_before_disconnect)
                second = self.packet_trace[1]['send_elapsed_ms']
                for row in self.packet_trace[2:]:
                    due = second + (row['seq']-1)*period
                    self.assertAlmostEqual(row['scheduled_send_elapsed_ms'], due, places=5)
                    self.assertAlmostEqual(row['send_release_lateness_ms'], row['send_elapsed_ms']-due, places=5)
                    self.assertGreaterEqual(row['send_release_lateness_ms'], 0)
                    self.assertLess(row['send_release_lateness_ms'], period)

    def test_stop_drains_late_data_ack_and_requires_separate_stop_ack(self):
        for fault in ('late_ack', 'late_ack_coalesced', 'late_ack_no_stop_ack'):
            with self.subTest(fault=fault):
                (code, result, _, _), server = self.wire_case(fault, fault_seq=19)
                self.assertNotEqual(code, 0)
                self.assertEqual(result['acknowledged_packets'], 19)
                self.assertEqual(result['sent_packets'], 20)
                self.assertEqual(result['motion_packets_sent'], 0)
                self.assertGreaterEqual(result['maximum_ack_ms'], 0)
                self.assertEqual(result['stop_acknowledged'], fault != 'late_ack_no_stop_ack', str(result))
                self.assertEqual(server.stops, 1)

    def test_diagnostic_ack_budget_still_reports_over_20ms(self):
        (code, result, _, error), server = self.wire_case('late_ack', fault_seq=19, ack_timeout_ms=100)
        self.assertEqual(code, 0, error + str(result))
        self.assertEqual(result['ack_timeout_ms'], 100)
        self.assertGreater(result['maximum_ack_ms'], 20)
        self.assertGreaterEqual(result['ack_over_20ms'], 1)
        self.assertEqual(result['motion_packets_sent'], 0)
        self.assertEqual(server.stops, 0)

    def test_automatic_feedback_stream_keeps_startup_hold_before_micro_motion(self):
        for fault in (None, 'drop_ack', 'disconnect'):
            with self.subTest(fault=fault):
                (code, result, _, error), server = self.wire_case(fault, auto_start=True, fault_seq=0)
                self.assertEqual(result['start_basis'], 'stationary_servo_feedback_test_only')
                self.assertFalse(result['previous_command_continuity_verified'])
                if fault is None:
                    self.assertEqual(code, 0, error + str(result))
                    self.assertGreater(result['motion_packets_sent'], 0)
                    for segment in server.segments[:63]:
                        for point in segment['points']:
                            self.assertEqual(point['position'][:6], result['start_rad'])
                            self.assertTrue(all(v == 0 for field in ('velocity', 'acceleration') for v in point[field]))
                    self.assertAlmostEqual(server.segments[-1]['points'][-1]['position'][5],
                                           result['start_rad'][5] + math.radians(.2), places=10)
                else:
                    self.assertNotEqual(code, 0)
                    self.assertEqual(server.received_segments, 1)
                    self.assertEqual(result['motion_packets_sent'], 0)
                    self.assertEqual(result['acknowledged_packets'], 0)

    def test_automatic_feedback_evidence_rejected_before_socket_connect(self):
        def alter_start(request): request['start_rad'] = [.01] * 6
        def alter_drift(request): request['feedback_initialization']['samples'][0]['q_rad'] = [.001] * 6
        def alter_span(request): request['feedback_initialization']['samples'] = request['feedback_initialization']['samples'][-2:]
        def alter_state(request): request['feedback_initialization']['rest_status_after']['robot'] = 1
        def alter_age(request): request['start_observed_unix_s'] -= 40
        for change, error in ((alter_start, 'differs'), (alter_drift, 'feedback moved'), (alter_span, 'rest observations'),
                              (alter_state, 'ROBOT_IDLE'), (alter_age, '<=30 s')):
            with self.subTest(change=change.__name__):
                request = self.feedback_request()
                change(request)
                request.update({'transport': 'mock', 'controller_ip': '127.0.0.1', 'tcp_port': 1})
                code, result, _, _ = self.run_case(request)
                self.assertNotEqual(code, 0)
                self.assertIn(error, result['error'])
                self.assertFalse(result['tcp_opened'])
                self.assertEqual(result['sent_packets'], 0)

    def test_rpc_mode_enter_and_exit_surround_wire(self):
        from agilebot_mock_rpc import MockTrajectoryRpc
        rpc = MockTrajectoryRpc()
        try:
            (code, result, _, error), server = self.wire_case(rpc=rpc)
        finally:
            rpc.close()
        self.assertEqual(code, 0, error + str(result))
        self.assertTrue(result["trajectory_rpc_entered"])
        self.assertTrue(result["trajectory_rpc_exited"])
        self.assertEqual(rpc.requests, [rpc.TABLE, rpc.ENTER, rpc.EXIT])
        self.assertTrue(server.played_before_disconnect)

    def test_sdk_hold_wire_preserves_rest_and_stops_without_retry_on_fault(self):
        from agilebot_mock_rpc import MockTrajectoryRpc
        for fault in (None, "drop_ack", "disconnect"):
            with self.subTest(fault=fault):
                rpc = MockTrajectoryRpc()
                try:
                    (code, result, _, error), server = self.wire_case(fault, rpc=rpc, wire_profile="sdk10")
                finally:
                    rpc.close()
                self.assertEqual(result['wire_profile'], 'sdk10')
                self.assertEqual(result['points_per_packet'], 10)
                self.assertEqual(result['samples'], 1010)
                self.assertEqual(result['planned_packets'], 101)
                for seq, segment in enumerate(server.segments):
                    self.assertEqual(segment['seq'], seq)
                    self.assertEqual(segment['total_points'], 10)
                    for point in segment['points']:
                        self.assertEqual(point['time_from_start_s'], 0)
                        self.assertEqual(point['position'][:6], self.request()['start_rad'])
                        self.assertTrue(all(x == 0 for x in point['position'][6:]))
                        self.assertTrue(all(x == 0 for field in ('velocity', 'acceleration') for x in point[field]))
                if fault is None:
                    self.assertEqual(code, 0, error + str(result))
                    self.assertEqual(result['acknowledged_packets'], 100)
                    self.assertTrue(server.segments[-1]['last_fragment'])
                    self.assertTrue(server.played_before_disconnect)
                    self.assertTrue(result['trajectory_rpc_exited'])
                else:
                    self.assertNotEqual(code, 0)
                    self.assertEqual(server.received_segments, 4)
                    self.assertTrue(result['stop_requested'])
                    self.assertEqual(result['stop_acknowledged'], fault == 'drop_ack')

    def test_rpc_rejection_cannot_send_and_exit_rejection_is_reported(self):
        from agilebot_mock_rpc import MockTrajectoryRpc
        for entering in (True, False):
            rpc = MockTrajectoryRpc(reject_enter=entering, reject_exit=not entering)
            try:
                (code, result, _, _), server = self.wire_case(rpc=rpc)
            finally:
                rpc.close()
            self.assertNotEqual(code, 0)
            self.assertFalse(result["passed"])
            self.assertFalse(result["trajectory_rpc_exited"])
            if entering:
                self.assertFalse(result["tcp_opened"])
                self.assertEqual(result["sent_packets"], 0)
                self.assertEqual(rpc.requests, [rpc.TABLE, rpc.ENTER])
            else:
                self.assertTrue(result["trajectory_rpc_entered"])
                self.assertFalse(result["stop_acknowledged"])
                self.assertEqual(server.stops, 0, str(result))

    def test_successful_wire_has_monotone_1ms_states_and_final_fragment(self):
        (code, result, _, error), server = self.wire_case()
        self.assertEqual(code, 0, error + str(result))
        self.assertEqual(server.stops, 0)
        self.assertTrue(server.played_before_disconnect)
        self.assertTrue(server.segments[-1]["last_fragment"])
        self.assertFalse(result["physical_arrival_verified"])
        self.assertEqual(len(server.acknowledged), result["acknowledged_packets"])
        previous = None
        for seq, segment in enumerate(server.segments):
            self.assertEqual(segment["seq"], seq)
            for i, point in enumerate(segment["points"]):
                self.assertAlmostEqual(point["time_from_start_s"], (seq * 16 + i) * .001, places=12)
                if previous is not None:
                    self.assertLess(abs(point["position"][5] - previous["position"][5]), math.radians(1) * .001 + 1e-10)
                previous = point

    def test_ack_faults_stop_once_without_retrying_packets(self):
        for fault in ("drop_ack", "wrong_ack", "disconnect"):
            (code, result, _, _), server = self.wire_case(fault)
            self.assertNotEqual(code, 0)
            self.assertFalse(result["passed"])
            self.assertTrue(result["stop_requested"])
            self.assertGreaterEqual(result["failed_ack_ms"], 0)
            self.assertEqual(server.received_segments, 4)
            if fault != "disconnect":
                self.assertTrue(result["stop_acknowledged"])
                self.assertEqual(server.stops, 1)

    def test_interrupt_requests_stop_and_keeps_result(self):
        (code, result, _, _), server = self.wire_case(interrupt=True)
        self.assertEqual(code, 130)
        self.assertFalse(result["passed"])
        self.assertTrue(result["stop_requested"])
        self.assertTrue(result["stop_acknowledged"])
        self.assertEqual(server.stops, 1)


if __name__ == "__main__":
    unittest.main()

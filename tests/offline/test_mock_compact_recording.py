"""Audit recording must not change plant samples, feedback or ACK semantics."""
import gc
import json
from pathlib import Path
import struct
import sys
import unittest
from unittest.mock import patch

sys.path.insert(0, str(Path(__file__).resolve().parents[2]/'tools'))
from mock_agilebot_controller import MockAgilebotController
from mock_servo import MockServo
from test_feedback_closed_loop import validate_plant_recording, feedback_send_timing_summary


class Codec:
    @staticmethod
    def encode_feedback(q, v, t):
        return struct.pack('!7d', *q, *v, t)

    @staticmethod
    def decode_trajectory_segment(payload):
        return json.loads(payload)

    @staticmethod
    def encode_stop_segment():
        return b'stop'


def segment(seq, last=False):
    return {'seq': seq, 'total_points': 16, 'last_fragment': last,
            'points': [{'time_from_start_s': (seq*16+i+1)*.001,
                        # Match the SDK's padded storage, not only active axes.
                        'position': [.2+.001*(seq*16+i), -.1, .3, 0., 0., 0.],
                        'velocity': [.001, 0., 0., 0., 0., 0.],
                        'acceleration': [0., 0., 0., 0., 0., 0.]}
                       for i in range(16)]}


class Clock:
    now = 0.

    def is_set(self):
        return self.now >= .110

    def wait(self, duration):
        self.now += duration


class Datagram:
    def __init__(self):
        self.payloads = []

    def __enter__(self):
        return self

    def __exit__(self, *args):
        pass

    def sendto(self, payload, address):
        self.payloads.append((payload, address))


class Connection(Datagram):
    def __init__(self, frames):
        super().__init__()
        self.frames = frames

    def settimeout(self, timeout):
        pass

    def recv(self, size):
        part, self.frames = self.frames[:size], self.frames[size:]
        return part

    def sendall(self, payload):
        self.payloads.append(payload)


class Listener(Datagram):
    def __init__(self, connection):
        self.connection = connection

    def bind(self, address):
        pass

    def listen(self, count):
        pass

    def settimeout(self, timeout):
        pass

    def getsockname(self):
        return '127.0.0.1', 12345

    def accept(self):
        return self.connection, ('127.0.0.1', 12346)


class MockCompactRecording(unittest.TestCase):
    def run_servo(self, compact, fault, *, diagnostic_timing=False, clock=None):
        clock, udp = clock or Clock(), Datagram()
        with patch('mock_servo.threading.Thread.start'), patch('mock_servo.socket.socket', return_value=udp), \
                patch('mock_servo.time.monotonic', side_effect=lambda: clock.now):
            servo = MockServo(Codec(), ('127.0.0.1', 12345), [.2, -.1, .3],
                              compact_recording=compact, input_delay_ms=2, noise_rad=1e-5,
                              diagnostic_timing=diagnostic_timing,
                              bias=[.003, 0., 0.], disturbance_rad=.0005,
                              disturbance_after_s=.02, fault=fault, fault_after_s=.03)
            servo.closed = clock
            for seq in range(6):
                servo.append(segment(seq, seq==5), (seq*16+1)*.001)
            servo._run()
            if servo.error:
                raise servo.error
            return servo.report(), udp.payloads

    def test_exact_plant_and_feedback_with_all_faults(self):
        enabled, thresholds = gc.isenabled(), gc.get_threshold()
        for fault in (None, 'freeze', 'clock_jump', 'malformed', 'drop', 'drop_some', 'duplicates', 'reorder'):
            with self.subTest(fault=fault):
                compact, feedback = self.run_servo(True, fault)
                objects, old_feedback = self.run_servo(False, fault)
                self.assertEqual(compact.pop('recording'), 'numeric_doubles')
                self.assertEqual(objects.pop('recording'), 'python_objects')
                self.assertEqual(compact, objects)
                self.assertEqual(feedback, old_feedback)
                self.assertGreater(len(compact['actual_samples']), 100)
                for index, point in enumerate(compact['actual_samples']):
                    self.assertEqual(point['time_s'], index*.001)
                    self.assertEqual(len(point['q']), 3)
                    self.assertEqual(len(point['command_q']), 3 if index==0 else 6)
        self.assertEqual((gc.isenabled(), gc.get_threshold()), (enabled, thresholds))

    def test_wire_recording_preserves_ack_stop_and_retention(self):
        for retain in (True, False):
            for fault in (None, 'wrong_ack', 'drop_ack', 'disconnect'):
                results = []
                for compact in (False, True):
                    packets = [json.dumps(segment(seq, seq==5)).encode() for seq in range(6)]
                    wire = b''.join(struct.pack('!I', len(p))+p for p in packets)
                    wire += struct.pack('!I', 0xffffffff)+Codec.encode_stop_segment()
                    connection = Connection(wire)
                    with patch('mock_agilebot_controller.socket.socket', return_value=Listener(connection)), \
                            patch('mock_agilebot_controller.time.monotonic', side_effect=iter(range(100))):
                        mock = MockAgilebotController(Codec(), fault=fault, fault_seq=3,
                                                     retain_segments=retain, compact_recording=compact)
                        mock._run()
                        if mock.error:
                            raise mock.error
                        results.append((mock.segments, mock.acknowledged, mock.stops,
                                        mock.received_segments, connection.payloads))
                with self.subTest(retain=retain, fault=fault):
                    self.assertEqual(results[0], results[1])
                    self.assertEqual(bool(results[0][0]), retain)
                    if fault is None:
                        self.assertEqual(results[0][1], list(range(5)))
                        self.assertEqual(results[0][2:4], (1, 6))

    def test_audit_rejects_malformed_time_or_axis_layout(self):
        plant, _ = self.run_servo(True, None)
        validate_plant_recording(plant, 3)
        for field, value in (('time_s', -1.), ('q', [0.]), ('v', [float('nan')]*3), ('command_q', [])):
            bad = dict(plant)
            bad['actual_samples'] = [dict(point) for point in plant['actual_samples']]
            bad['actual_samples'][20][field] = value
            with self.subTest(field=field), self.assertRaises(ValueError):
                validate_plant_recording(bad, 3)

    def test_ack_publication_delays_preserve_packets_and_omit_final_ack(self):
        packets=[json.dumps(segment(seq,seq==2)).encode() for seq in range(3)]
        wire=b''.join(struct.pack('!I',len(p))+p for p in packets)
        connection=Connection(wire+struct.pack('!I',0xffffffff)+Codec.encode_stop_segment())
        with patch('mock_agilebot_controller.socket.socket',return_value=Listener(connection)), \
                patch('mock_agilebot_controller.time.monotonic',side_effect=iter(range(100))), \
                patch('mock_agilebot_controller.time.sleep') as sleep:
            mock=MockAgilebotController(Codec(),ack_delays_s={0:.003,1:.009,2:.099})
            mock._run()
        self.assertIsNone(mock.error)
        self.assertEqual([call.args[0] for call in sleep.call_args_list],[.003,.009])
        self.assertEqual(mock.acknowledged,[0,1])
        self.assertEqual(mock.received_segments,3);self.assertEqual(mock.stops,1)
        self.assertEqual(connection.payloads,[b'ACK0',b'ACK1',b'ACK'])

    def test_ack_delay_fixture_rejects_invalid_values_before_listening(self):
        for bad in ({True:.001},{-1:.001},{0:-.001},{0:float('nan')},{0:float('inf')},
                    {0:.101},{0:True},{0:'0.001'}):
            with self.subTest(bad=bad),patch('mock_agilebot_controller.socket.socket') as socket:
                with self.assertRaises(ValueError):MockAgilebotController(Codec(),ack_delays_s=bad)
                socket.assert_not_called()

    def test_short_queue_gap_is_visible_below_legacy_underflow_threshold(self):
        for arrivals, count in (([0., .010, .020, .080], 0), ([0., .018, .019, .080], 1)):
            packets = [json.dumps(segment(seq, seq==2)).encode() for seq in range(3)]
            connection = Connection(b''.join(struct.pack('!I', len(p))+p for p in packets))
            with patch('mock_agilebot_controller.socket.socket', return_value=Listener(connection)), \
                    patch('mock_agilebot_controller.time.monotonic', side_effect=arrivals):
                mock = MockAgilebotController(Codec())
                mock._run()
            self.assertIsNone(mock.error)
            self.assertEqual(mock.queue_underflows, 0)
            report = mock.continuity_report()
            self.assertEqual(report['gap_count'], count)
            self.assertAlmostEqual(report['maximum_gap_ms'], 2. if count else 0.)
            self.assertEqual(mock.acknowledged, [0, 1])
            self.assertTrue(mock.played_before_disconnect)

    def test_udp_send_diagnostics_preserve_bytes_and_detect_source_delay(self):
        ordinary, feedback = self.run_servo(True, None)
        timed, timed_feedback = self.run_servo(True, None, diagnostic_timing=True)
        self.assertEqual(ordinary['actual_samples'],timed['actual_samples'])
        self.assertEqual(feedback,timed_feedback)
        points=timed['feedback_timing']['sent_samples']
        self.assertEqual(len(points),len(feedback))
        for record,(payload,_) in zip(points,feedback):
            self.assertAlmostEqual(record['scheduled_send_s'],struct.unpack('!7d',payload)[-1]+.002)
            self.assertGreaterEqual(record['sent_s'],record['scheduled_send_s'])
        class DelayedClock(Clock):
            delayed=False
            def wait(self, duration):
                super().wait(duration)
                if self.now>=.02 and not self.delayed:
                    self.delayed=True
                    self.now+=.060
        delayed,_=self.run_servo(True,None,diagnostic_timing=True,clock=DelayedClock())
        self.assertGreater(delayed['feedback_timing']['maximum_send_lateness_ms'],50)
        self.assertGreaterEqual(delayed['feedback_timing']['maximum_tick_backlog'],60)

    def test_shutdown_send_delay_is_not_a_control_window_delay(self):
        plant={'measurement_delay_s':.002,'feedback_timing':{
            'enabled':True,'maximum_send_lateness_ms':500.,'sent_samples':[
                {'scheduled_send_s':.002,'sent_s':.003},
                {'scheduled_send_s':.018,'sent_s':.020},
                {'scheduled_send_s':1.,'sent_s':1.5}]}}
        summary=feedback_send_timing_summary(plant,[{'time_s':.015}])
        self.assertEqual(summary['maximum_send_lateness_ms'],500.)
        window=summary['through_transmitted_tail']
        self.assertEqual(window['packets'],2)
        self.assertAlmostEqual(window['maximum_send_lateness_ms'],2.)
        self.assertIsNone(feedback_send_timing_summary(plant,[])['through_transmitted_tail'])


if __name__ == '__main__':
    unittest.main()

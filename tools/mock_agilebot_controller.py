"""Loopback-only cabinet model for C++ TCP/ACK integration tests.

The bounded FIFO defaults to sixteen 1 ms samples per segment. An optional
independent synthetic servo supplies UDP measurements. No cabinet stop-motion
model is claimed by either component.
"""
from collections import deque
import gc
import math
import socket
import struct
import threading
import time


class MockAgilebotController:
    def __init__(self, codec, *, fault=None, fault_seq=3, fifo_size=2, diagnostic_timing=False,
                 retain_segments=True, servo=None, compact_recording=False, points_per_segment=16,
                 connection_timeout_s=5, tcp_no_delay=False, ack_delays_s=None,
                 startup_ack_after_packets=1):
        if type(points_per_segment) is not int or not 1 <= points_per_segment <= 50:
            raise ValueError('points_per_segment must be an integer in 1..50')
        self.points_per_segment = points_per_segment
        if type(startup_ack_after_packets) is not int or startup_ack_after_packets not in (1,2):
            raise ValueError('startup ACK fixture requires one or two packets')
        # Opt-in fixture only: hold initial ACKs until both startup packets
        # arrive. This does not claim a particular cabinet firmware policy.
        self.startup_ack_after_packets = startup_ack_after_packets
        self.startup_deferred_acks = []
        self.connection_timeout_s = connection_timeout_s
        self.tcp_no_delay = tcp_no_delay
        # Explicit loopback timing fixture; omitted sequences add no delay.
        # Delays hold ACK publication after admission, not trajectory playback.
        self.ack_delays_s = dict(ack_delays_s or {})
        if any(type(seq) is not int or seq < 0 or type(delay) not in (int,float) or
               not math.isfinite(delay) or not 0 <= delay <= .1
               for seq,delay in self.ack_delays_s.items()):
            raise ValueError('ACK delays require nonnegative integer sequences and finite 0..100 ms delays')
        self.codec = codec
        self.servo = servo
        self.fault = fault
        self.fault_seq = fault_seq
        self.fifo_size = fifo_size
        self._segments = []
        self.compact_recording = compact_recording
        self.retain_segments = retain_segments
        self.received_segments = 0
        self.acknowledged = []
        self.stops = 0
        self.queue_underflows = 0
        self.queue_gap_count = 0
        self.maximum_queue_gap_s = 0.
        self.total_queue_gap_s = 0.
        self.queue_gap_events = []
        self.max_queue = 0
        self.played_before_disconnect = False
        self.playback_deadline_monotonic_s = None
        self.error = None
        self.connection_ready = threading.Event()
        self.connection_closed = threading.Event()
        self.peer_reset = False
        self.closing = False
        self.diagnostic_timing = diagnostic_timing
        self.active_seq = -1
        self.delayed_ack_seq = None
        self.gc_started = 0
        self.gc_pause_max_ms = 0.0
        self.gc_events = []
        self.queue_sleep_lateness_max_ms = 0.0
        self.queue_sleep_events = []
        self.decode_max_ms = 0.0
        self.listener = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        self.listener.bind(('127.0.0.1', 0))
        self.listener.listen(1)
        self.listener.settimeout(120)
        self.port = self.listener.getsockname()[1]
        self.thread = threading.Thread(target=self._run, daemon=True)

    def start(self):
        if self.diagnostic_timing:
            gc.callbacks.append(self._gc_timing)
        self.thread.start()
        return self

    def continuity_report(self):
        return {'gap_count':self.queue_gap_count, 'maximum_gap_ms':1000*self.maximum_queue_gap_s,
                'total_gap_ms':1000*self.total_queue_gap_s, 'events':self.queue_gap_events,
                'scope':'every positive playback gap between admitted segments, including sub-4-ms gaps; initial start/final drain excluded'}

    def playback_complete(self):
        return self.playback_deadline_monotonic_s is not None and time.monotonic() >= self.playback_deadline_monotonic_s

    def join(self):
        self.thread.join(timeout=10)
        if self.thread.is_alive():
            raise AssertionError('mock cabinet did not close')
        if self.error:
            raise self.error

    def close(self):
        self.closing = True
        if self.servo is not None:
            self.servo.close()
        if self.diagnostic_timing:
            try:
                gc.callbacks.remove(self._gc_timing)
            except ValueError:
                pass
        try:
            self.listener.shutdown(socket.SHUT_RDWR)
        except OSError:
            pass
        self.listener.close()

    def _gc_timing(self, phase, info):
        if phase == 'start':
            self.gc_started = time.monotonic_ns()
        elif self.gc_started:
            elapsed = (time.monotonic_ns()-self.gc_started)*1e-6
            self.gc_pause_max_ms = max(self.gc_pause_max_ms, elapsed)
            if elapsed > 1.0 and len(self.gc_events) < 16:
                self.gc_events.append({'seq':self.active_seq,'generation':info['generation'],'pause_ms':elapsed})
            self.gc_started = 0

    def timing_report(self):
        return {'gc_pause_max_ms':self.gc_pause_max_ms,'gc_events':self.gc_events,
                'queue_sleep_lateness_max_ms':self.queue_sleep_lateness_max_ms,
                'queue_sleep_events':self.queue_sleep_events,'decode_max_ms':self.decode_max_ms,
                'recording':'wire_payloads' if self.compact_recording else 'python_objects'}

    @property
    def segments(self):
        if not self.compact_recording:
            return self._segments
        # The decoder and all protocol checks still run before every ACK.
        # Only the retained audit representation is changed. Normally expanded
        # after join, outside the online test and plant's timing.
        return [self.codec.decode_trajectory_segment(payload) for payload in self._segments[:]]

    @staticmethod
    def _read(connection, count):
        data = bytearray()
        while len(data) < count:
            part = connection.recv(count-len(data))
            if not part:
                if not data:
                    return None
                raise AssertionError('partial TCP frame')
            data.extend(part)
        return bytes(data)

    def _run(self):
        pending = deque()
        last_play_time = None
        try:
            with self.listener:
                connection, _ = self.listener.accept()
                self.connection_ready.set()
                with connection:
                    if self.tcp_no_delay:
                        connection.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
                    connection.settimeout(self.connection_timeout_s)
                    while True:
                        header = self._read(connection, 4)
                        if header is None:
                            self.played_before_disconnect = last_play_time is not None and time.monotonic() >= last_play_time
                            break
                        size = struct.unpack('!I', header)[0]
                        if size == 0xffffffff:
                            payload = self._read(connection, len(self.codec.encode_stop_segment()))
                            assert payload == self.codec.encode_stop_segment()
                            self.stops += 1
                            pending.clear()
                            if self.delayed_ack_seq is not None:
                                connection.sendall(f'ACK{self.delayed_ack_seq}ACK'.encode())
                                self.acknowledged.append(self.delayed_ack_seq)
                                self.delayed_ack_seq = None
                            elif self.fault != 'late_ack_no_stop_ack':
                                connection.sendall(b'ACK')
                            continue
                        assert 0 < size < 1 << 20
                        payload = self._read(connection, size)
                        assert payload is not None
                        decode_started = time.monotonic_ns() if self.diagnostic_timing else 0
                        segment = self.codec.decode_trajectory_segment(payload)
                        if self.diagnostic_timing:
                            self.decode_max_ms = max(self.decode_max_ms,(time.monotonic_ns()-decode_started)*1e-6)
                        self.active_seq = segment['seq']
                        assert segment['total_points'] == self.points_per_segment and len(segment['points']) == self.points_per_segment
                        assert segment['seq'] == self.received_segments, 'non-monotone sequence / retry'
                        self.received_segments += 1
                        if self.retain_segments:
                            self._segments.append(payload if self.compact_recording else segment)
                        now = time.monotonic()
                        while pending and pending[0] <= now:
                            pending.popleft()
                        if len(pending) >= self.fifo_size:
                            time.sleep(max(0, pending[0]-now))
                            if self.diagnostic_timing:
                                lateness = 1000*(time.monotonic()-pending[0])
                                self.queue_sleep_lateness_max_ms = max(self.queue_sleep_lateness_max_ms,lateness)
                                if lateness>1 and len(self.queue_sleep_events)<16:
                                    self.queue_sleep_events.append({'seq':self.active_seq,'lateness_ms':lateness})
                            pending.popleft()
                            now = time.monotonic()
                        if last_play_time is not None and now > last_play_time:
                            gap = now-last_play_time
                            self.queue_gap_count += 1
                            self.maximum_queue_gap_s = max(self.maximum_queue_gap_s, gap)
                            self.total_queue_gap_s += gap
                            if len(self.queue_gap_events) < 64:
                                self.queue_gap_events.append({'seq':segment['seq'], 'gap_ms':1000*gap})
                            if gap > .004:
                                self.queue_underflows += 1
                        segment_s = self.points_per_segment * .001
                        last_play_time = max(now, last_play_time if last_play_time is not None else now) + segment_s
                        self.playback_deadline_monotonic_s = last_play_time
                        pending.append(last_play_time)
                        if self.servo is not None:
                            self.servo.append(segment,last_play_time-segment_s)
                        self.max_queue = max(self.max_queue, len(pending))
                        if segment['last_fragment']:
                            continue  # Cabinet does not ACK the final fragment.
                        if segment['seq'] == self.fault_seq:
                            if self.fault in ('controller_error','split_controller_error'):
                                if self.fault=='split_controller_error':
                                    connection.sendall(b'ER')
                                    time.sleep(.001)
                                    connection.sendall(b'R: Error level triggered')
                                else:
                                    connection.sendall(b'ERR: Error level triggered')
                                break
                            if self.fault=='coalesced_controller_error':
                                connection.sendall(f"ACK{segment['seq']}ERR: Error level triggered".encode())
                                self.acknowledged.append(segment['seq'])
                                continue
                            if self.fault in ('late_ack', 'late_ack_no_stop_ack'):
                                time.sleep(.030)
                            if self.fault == 'late_ack_coalesced':
                                # Delay this data ACK until the subsequent stop
                                # frame, then publish both tokens in one write.
                                self.delayed_ack_seq = segment['seq']
                                continue
                            if self.fault == 'drop_ack':
                                continue
                            if self.fault == 'wrong_ack':
                                connection.sendall(f"ACK{segment['seq']+10}".encode())
                                continue
                            if self.fault == 'disconnect':
                                break
                        delay = self.ack_delays_s.get(segment['seq'],0)
                        if delay:
                            time.sleep(delay)
                        if segment['seq'] < self.startup_ack_after_packets:
                            self.startup_deferred_acks.append(segment['seq'])
                            if len(self.startup_deferred_acks) < self.startup_ack_after_packets:
                                continue
                            connection.sendall(''.join(f'ACK{seq}' for seq in self.startup_deferred_acks).encode())
                            self.acknowledged.extend(self.startup_deferred_acks)
                            self.startup_deferred_acks.clear()
                            continue
                        connection.sendall(f"ACK{segment['seq']}".encode())
                        self.acknowledged.append(segment['seq'])
        except ConnectionResetError:
            # The native caller can abort with unread ACKs after a reported
            # failure. Preserve that event instead of losing the run report.
            self.peer_reset = True
        except BaseException as error:
            if not self.closing:
                self.error = error
        finally:
            self.connection_closed.set()
            if self.diagnostic_timing:
                try:
                    gc.callbacks.remove(self._gc_timing)
                except ValueError:
                    pass

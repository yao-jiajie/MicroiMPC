"""Independent localhost plant: first-order command response and UDP measurements.

Uses the transmitted analytic state as input. No optimizer or observer output
is used to generate the plant state. This is not a physical C12A model.
"""
from collections import deque
from array import array
import math
import random
import socket
import threading
import time


class MockServo:
    def __init__(self, codec, address, initial, *, time_constant_s=.008, bias=None,
                 measurement_delay_s=.002, noise_rad=0., seed=7,
                 input_delay_ms=0, fault=None, fault_after_s=.15,
                 disturbance_rad=0., disturbance_after_s=.15, compact_recording=True,
                 diagnostic_timing=False):
        if address[0] != '127.0.0.1':
            raise ValueError('mock feedback is localhost only')
        if not .001 <= time_constant_s <= .2 or measurement_delay_s < 0:
            raise ValueError('invalid mock servo timing')
        self.codec, self.address = codec, address
        self.tau, self.delay, self.noise = time_constant_s, measurement_delay_s, noise_rad
        self.initial = list(initial)
        self.bias = list(bias or [0.]*len(initial))
        self.input_delay_ms = int(input_delay_ms)
        self.fault, self.fault_after = fault, fault_after_s
        self.disturbance, self.disturbance_after = disturbance_rad, disturbance_after_s
        self.rng = random.Random(seed)
        self.lock = threading.Lock()
        self.pending = {}
        self.origin = None
        self.final_tick = None
        self.closed = threading.Event()
        self.thread = threading.Thread(target=self._run, name='mock_servo', daemon=True)
        # Keep the long 1 ms audit trace out of the GC's live container graph.
        # Numeric doubles preserve the observations exactly; expand only when
        # requested by the post-run auditor. Object recording remains available
        # for equivalence and paired mock timing checks.
        self.compact_recording = compact_recording
        self._actual = array('d') if compact_recording else []
        self.diagnostic_timing = diagnostic_timing
        self._feedback_timing = array('d')
        self.maximum_tick_backlog = 0
        self.maximum_send_lateness_s = 0.
        self.delivered = 0
        self.error = None
        self.schedule_mismatch_ms = 0.
        self.thread.start()

    def append(self, segment, play_begin):
        points = segment['points']
        with self.lock:
            first = points[0]['time_from_start_s']
            if self.origin is None:
                self.origin = play_begin-first
            self.schedule_mismatch_ms = max(self.schedule_mismatch_ms,
                abs(play_begin-(self.origin+first))*1000)
            for point in points:
                tick = round(point['time_from_start_s']*1000)
                self.pending[tick] = point
            if segment['last_fragment']:
                self.final_tick = round(points[-1]['time_from_start_s']*1000)

    def close(self):
        self.closed.set()
        self.thread.join(timeout=3)
        if self.thread.is_alive():
            raise AssertionError('mock servo did not join')
        if self.error:
            raise self.error

    def _record_actual(self, physical_time, actual, velocity, command):
        if self.compact_recording:
            # The codec exposes kMaxAxes storage, while the plant integrates
            # only active axes. Startup holds can have a shorter command list.
            self._actual.extend((physical_time, len(command), *actual, *velocity, *command))
        else:
            self._actual.append({'time_s': physical_time, 'q': actual, 'v': velocity,
                                 'command_q': command})

    @property
    def actual(self):
        if not self.compact_recording:
            return self._actual
        # Copy once under the GIL, then materialize an independent snapshot.
        values = self._actual[:]
        axes = len(self.initial)
        result = []
        i = 0
        while i < len(values):
            command_axes = int(values[i+1])
            end = i+2+2*axes+command_axes
            result.append({'time_s': values[i], 'q': list(values[i+2:i+2+axes]),
                           'v': list(values[i+2+axes:i+2+2*axes]),
                           'command_q': list(values[i+2+2*axes:end])})
            i = end
        return result

    def report(self):
        return {'model': 'independent first-order plant with optional input delay and output disturbance',
                'time_constant_s': self.tau, 'measurement_delay_s': self.delay,
                'input_delay_ms': self.input_delay_ms, 'bias_rad': self.bias,
                'noise_rad': self.noise, 'fault': self.fault,
                'fault_after_s': self.fault_after, 'disturbance_rad': self.disturbance,
                'disturbance_after_s': self.disturbance_after,
                'delivered': self.delivered, 'threads_joined': not self.thread.is_alive(),
                'schedule_mismatch_ms': self.schedule_mismatch_ms,
                'recording': 'numeric_doubles' if self.compact_recording else 'python_objects',
                'feedback_timing': {
                    'enabled': self.diagnostic_timing,
                    'maximum_tick_backlog': self.maximum_tick_backlog,
                    'maximum_send_lateness_ms': self.maximum_send_lateness_s*1000,
                    'sent_samples': [{'scheduled_send_s':self._feedback_timing[i],
                                      'sent_s':self._feedback_timing[i+1]}
                                     for i in range(0,len(self._feedback_timing),2)],
                    'scope': 'mock UDP due/send clock relative to origin; fault payload timestamps can differ'},
                'actual_samples': self.actual}

    def _run(self):
        try:
            with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as udp:
                z = list(self.initial)
                zero = [0.]*len(z)
                command = {'position': list(z), 'velocity': zero[:], 'acceleration': zero[:]}
                inputs = deque([command]*(self.input_delay_ms+2), maxlen=self.input_delay_ms+2)
                tick = 0
                transit = deque()
                frozen = None
                previous_payload = None
                while not self.closed.is_set():
                    with self.lock:
                        origin = self.origin
                    now = time.monotonic()
                    if origin is None:
                        self.closed.wait(.0005)
                        continue
                    last_tick = math.floor((now-origin)*1000)
                    if self.diagnostic_timing:
                        self.maximum_tick_backlog = max(self.maximum_tick_backlog,last_tick-tick+1)
                    while tick <= last_tick and not self.closed.is_set():
                        with self.lock:
                            point = self.pending.pop(tick, None)
                        if point is not None:
                            command = point
                        inputs.append(command)
                        previous, current = inputs[0], inputs[1]
                        if tick:
                            # Independent convolution in a local polynomial
                            # basis, derived from the transmitted endpoint a.
                            h = .001
                            decay = math.exp(-h/self.tau)
                            for j in range(len(z)):
                                jerk = (current['acceleration'][j]-previous['acceleration'][j])/h
                                # RK4 with four substeps avoids sharing the
                                # observer's exact propagation implementation.
                                q, v, a = previous['position'][j], previous['velocity'][j], previous['acceleration'][j]
                                def rhs(t, value):
                                    return (q+v*t+a*t*t/2+jerk*t*t*t/6-value)/self.tau
                                dt=h/4
                                for sub in range(4):
                                    t=sub*dt
                                    k1=rhs(t,z[j]); k2=rhs(t+dt/2,z[j]+dt*k1/2)
                                    k3=rhs(t+dt/2,z[j]+dt*k2/2); k4=rhs(t+dt,z[j]+dt*k3)
                                    z[j]+=dt*(k1+2*k2+2*k3+k4)/6
                        physical_time=tick*.001
                        disturbance=0.
                        disturbance_velocity=0.
                        if physical_time>self.disturbance_after:
                            phase=(physical_time-self.disturbance_after)/.02
                            disturbance=self.disturbance*(1-math.exp(-phase))
                            disturbance_velocity=self.disturbance/.02*math.exp(-phase)
                        actual=[z[j]+self.bias[j]+(disturbance if j==0 else 0.) for j in range(len(z))]
                        velocity=[(current['position'][j]-z[j])/self.tau+
                                  (disturbance_velocity if j==0 else 0.) for j in range(len(z))]
                        self._record_actual(physical_time, actual, velocity, command['position'])
                        measured=[q+self.rng.gauss(0,self.noise) for q in actual]
                        payload=self.codec.encode_feedback(measured,velocity,physical_time)
                        if self.fault=='freeze' and physical_time>=self.fault_after:
                            if frozen is None: frozen=payload
                            payload=frozen
                        elif self.fault=='clock_jump' and physical_time>=self.fault_after:
                            payload=self.codec.encode_feedback(measured,velocity,physical_time+10)
                        elif self.fault=='malformed' and physical_time>=self.fault_after:
                            payload=b'\x0a\x01\xff'
                        drop = (self.fault=='drop' and physical_time>=self.fault_after) or (
                            self.fault=='drop_some' and physical_time>=self.fault_after and tick%5==0)
                        if not drop:
                            transit.append((origin+physical_time+self.delay,payload))
                            if self.fault=='duplicates':transit.append((origin+physical_time+self.delay,payload))
                            if self.fault=='reorder' and previous_payload is not None:
                                transit.append((origin+physical_time+self.delay,previous_payload))
                        previous_payload = payload
                        tick+=1
                    now=time.monotonic()
                    while transit and transit[0][0]<=now:
                        due,payload=transit.popleft();udp.sendto(payload,self.address);self.delivered+=1
                        if self.diagnostic_timing:
                            sent=time.monotonic()
                            self._feedback_timing.extend((due-origin,sent-origin))
                            self.maximum_send_lateness_s = max(self.maximum_send_lateness_s,sent-due)
                    self.closed.wait(.00025)
        except BaseException as error:
            self.error=error

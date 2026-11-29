"""Loopback NNG REP fixture for the native trajectory entry/exit handshake."""
import ctypes
import socket
import struct
import threading

from agilebot_hardware import _NngSocket, one_field


def varint(value):
    result = bytearray()
    while value >= 128:
        result.append((value & 127) | 128)
        value >>= 7
    result.append(value)
    return bytes(result)


def integer(tag, value):
    return varint(tag << 3) + varint(value)


def message(tag, data):
    return varint((tag << 3) | 2) + varint(len(data)) + data


def response(data, *, scalar=False):
    envelope = message(1, integer(1, 0) + integer(3, 0)) + message(2, integer(1, 3))
    # ResponseMessageType.Uint64 stores its sole status/data at field 3;
    # RpcTable uses a separate error at 3 and the table at 4.
    return envelope + (message(3, data) if scalar else message(3, integer(1, 0)) + message(4, data))


class MockTrajectoryRpc:
    TABLE, ENTER, EXIT = 0x4FA5, 87244, 26793
    FIFO = 0x5F1F0

    def __init__(self, *, reject_enter=False, reject_exit=False, fifo_size_expected=10, reject_fifo=False):
        self.reject_enter = reject_enter
        self.reject_exit = reject_exit
        self.reject_fifo = reject_fifo
        self.fifo_size_expected = fifo_size_expected
        self.fifo_size_requests = []
        self.requests = []
        self.enter_ready = None
        self.exit_ready = None
        self.fifo_size_callback = None
        self.error = None
        self.closing = False
        self.library = ctypes.CDLL('libnng.so')
        for name, arguments in {
            'nng_rep0_open': [ctypes.POINTER(_NngSocket)],
            'nng_socket_set_ms': [_NngSocket, ctypes.c_char_p, ctypes.c_int32],
            'nng_listen': [_NngSocket, ctypes.c_char_p, ctypes.c_void_p, ctypes.c_int],
            'nng_send': [_NngSocket, ctypes.c_void_p, ctypes.c_size_t, ctypes.c_int],
            'nng_recv': [_NngSocket, ctypes.c_void_p, ctypes.POINTER(ctypes.c_size_t), ctypes.c_int],
            'nng_close': [_NngSocket],
        }.items():
            getattr(self.library, name).argtypes = arguments
        with socket.socket() as probe:
            probe.bind(('127.0.0.1', 0))
            self.port = probe.getsockname()[1]
        self.socket = _NngSocket()
        self.check(self.library.nng_rep0_open(ctypes.byref(self.socket)))
        self.check(self.library.nng_socket_set_ms(self.socket, b'recv-timeout', 100))
        self.check(self.library.nng_socket_set_ms(self.socket, b'send-timeout', 100))
        self.check(self.library.nng_listen(self.socket, f'ws://127.0.0.1:{self.port}'.encode(), None, 0))
        self.thread = threading.Thread(target=self.run, daemon=True)
        self.thread.start()

    @staticmethod
    def check(code):
        if code:
            raise OSError(f'NNG fixture error {code}')

    def run(self):
        try:
            while not self.closing:
                buf = ctypes.create_string_buffer(1 << 20)
                size = ctypes.c_size_t(len(buf))
                code = self.library.nng_recv(self.socket, buf, ctypes.byref(size), 0)
                if code == 5:  # NNG_ETIMEDOUT
                    continue
                if self.closing:
                    return
                self.check(code)
                request = buf.raw[:size.value]
                method = struct.unpack('<I', request[:4])[0]
                body = request[4:]
                assert method in (self.TABLE, self.ENTER, self.EXIT, self.FIFO), 'unexpected state-changing RPC'
                assert method != self.FIFO or self.fifo_size_callback is not None, 'FIFO RPC requires explicit fixture opt-in'
                self.requests.append(method)
                if method == self.TABLE:
                    entries = b''
                    methods = [('/rpc/motion_control/axis_group/enterTrajectoryControl', self.ENTER),
                               ('/rpc/motion_control/axis_group/exitTrajectory', self.EXIT)]
                    if self.fifo_size_callback is not None:
                        methods.append(('/rpc/motion_control/axis_group/setTrajectoryControlFifoSize', self.FIFO))
                    for path, value in methods:
                        item = message(1, path.encode()) + integer(2, value)
                        entries += message(1, item)
                    data = entries
                else:
                    argument = one_field(one_field(body, 3, 2), 1, 0)
                    if method == self.FIFO:
                        assert argument == self.fifo_size_expected, 'unexpected requested FIFO size'
                        self.fifo_size_requests.append(argument)
                        if not self.reject_fifo:
                            self.fifo_size_callback(argument)
                    else:
                        assert argument == 0, 'SDK trajectory mode argument must be zero'
                    rejected = ((method == self.ENTER and self.reject_enter) or
                                (method == self.EXIT and self.reject_exit) or
                                (method == self.FIFO and self.reject_fifo))
                    if method == self.ENTER and self.enter_ready is not None:
                        rejected = rejected or not self.enter_ready()
                    if method == self.EXIT and self.exit_ready is not None:
                        rejected = rejected or not self.exit_ready()
                    data = integer(1, 123 if rejected else 0)
                reply = ctypes.create_string_buffer(struct.pack('<I', method) + response(data, scalar=method != self.TABLE))
                self.check(self.library.nng_send(self.socket, reply, len(reply) - 1, 0))
        except BaseException as error:
            if not self.closing:
                self.error = error

    def close(self):
        self.closing = True
        self.library.nng_close(self.socket)
        self.thread.join(timeout=2)
        if self.thread.is_alive():
            raise AssertionError('NNG fixture did not stop')
        if self.error:
            raise self.error

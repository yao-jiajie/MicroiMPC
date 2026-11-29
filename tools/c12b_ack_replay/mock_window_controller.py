"""Loopback-only static hold model with ACK publication on another thread.

Independent ACK publication is explicit: delays are synthetic and do not
claim cabinet buffering, internal forwarding or stop-motion behaviour.
"""
from collections import deque
import socket
import struct
import threading
import time


class WindowController:
    def __init__(self,codec,*,delays=None,fault=None,fault_seq=2,ack_period_s=0):
        self.codec=codec;self.delays=delays or {};self.fault=fault;self.fault_seq=fault_seq
        self.ack_period_s=ack_period_s;self.last_ack_due=None
        self.listener=socket.socket();self.listener.bind(('127.0.0.1',0));self.listener.listen(1)
        self.listener.settimeout(10);self.port=self.listener.getsockname()[1]
        self.ready=threading.Event();self.closed=threading.Event();self.condition=threading.Condition()
        self.pending=deque();self.halted=False;self.done=False;self.error=None
        self.received=[];self.acknowledged=[];self.stops=0;self.playback_end=None
        self.gaps=[];self.maximum_queue=0;self.q=None;self.played_before_close=False
        self.thread=threading.Thread(target=self.run,daemon=True)

    def start(self):self.thread.start();return self

    @staticmethod
    def read(conn,count):
        data=bytearray()
        while len(data)<count:
            part=conn.recv(count-len(data))
            if not part:
                if not data:return None
                raise AssertionError('partial frame')
            data.extend(part)
        return bytes(data)

    def publish(self,conn):
        try:
            while True:
                with self.condition:
                    if self.done:return
                    if not self.pending:
                        self.condition.wait(.01);continue
                    due,seq=self.pending[0]
                    if due>time.monotonic():
                        self.condition.wait(min(.01,due-time.monotonic()));continue
                    self.pending.popleft()
                    if self.halted:continue
                    number=seq+10 if self.fault=='wrong_ack' and seq==self.fault_seq else seq
                    conn.sendall(f'ACK{number}'.encode());self.acknowledged.append(seq)
        except (OSError,ConnectionError):
            if not self.done and not self.halted:self.error='ACK publisher lost connection'

    def run(self):
        worker=None;queue=deque()
        try:
            with self.listener:
                conn,_=self.listener.accept();self.ready.set()
                with conn:
                    conn.settimeout(10);conn.setsockopt(socket.IPPROTO_TCP,socket.TCP_NODELAY,1)
                    worker=threading.Thread(target=self.publish,args=(conn,),daemon=True);worker.start()
                    while True:
                        prefix=self.read(conn,4)
                        if prefix is None:
                            self.played_before_close=self.playback_end is not None and time.monotonic()>=self.playback_end
                            break
                        size=struct.unpack('!I',prefix)[0]
                        if size==0xffffffff:
                            assert self.read(conn,len(self.codec.encode_stop_segment()))==self.codec.encode_stop_segment()
                            with self.condition:
                                self.stops+=1;self.halted=True;self.pending.clear();conn.sendall(b'ACK')
                            continue
                        assert 0<size<1<<20
                        packet=self.codec.decode_trajectory_segment(self.read(conn,size))
                        seq=packet['seq'];assert seq==len(self.received)
                        assert packet['total_points']==len(packet['points'])==16
                        for point in packet['points']:
                            q=point['position'][:6]
                            if self.q is None:self.q=q
                            assert q==self.q
                            assert all(v==0 for key in ('velocity','acceleration') for v in point[key])
                        self.received.append(packet)
                        now=time.monotonic()
                        while queue and queue[0]<=now:queue.popleft()
                        if len(queue)==3:
                            time.sleep(max(0,queue[0]-now));now=time.monotonic();queue.popleft()
                        if self.playback_end is not None and now>self.playback_end:self.gaps.append((seq,now-self.playback_end))
                        self.playback_end=max(now,self.playback_end or now)+.016
                        queue.append(self.playback_end);self.maximum_queue=max(self.maximum_queue,len(queue))
                        if seq==self.fault_seq:
                            if self.fault=='disconnect':break
                            if self.fault=='controller_error':
                                conn.sendall(b'ERR: Error level triggered');break
                        if packet['last_fragment']:continue
                        if self.fault=='drop_ack' and seq>=self.fault_seq:continue
                        if self.fault=='drop_one_ack' and seq==self.fault_seq:continue
                        with self.condition:
                            due=now+self.delays.get(seq,0)
                            if self.ack_period_s:
                                due=max(now,self.last_ack_due or now)+self.ack_period_s+self.delays.get(seq,0)
                            if self.pending:due=max(due,self.pending[-1][0])
                            self.last_ack_due=due
                            self.pending.append((due,seq));self.condition.notify_all()
        except ConnectionResetError:
            pass
        except Exception as e:self.error=str(e)
        finally:
            with self.condition:self.done=True;self.condition.notify_all()
            if worker:worker.join(1)
            self.closed.set()

    def close(self):
        self.done=True
        try:self.listener.shutdown(socket.SHUT_RDWR)
        except OSError:pass
        self.listener.close()

    def join(self):
        self.thread.join(12)
        if self.thread.is_alive():raise AssertionError('loopback did not exit')
        if self.error:raise AssertionError(self.error)

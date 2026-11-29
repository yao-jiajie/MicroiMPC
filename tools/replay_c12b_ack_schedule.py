#!/usr/bin/env python3
"""Offline hold-stream timing model. Never connects to a controller.

Host write completion is used as a hypothetical admission time. The model
does not expose cabinet occupancy, core-1 forwarding or actual playback.
"""
import argparse
import hashlib
import json
from pathlib import Path
import re

ROOT = Path(__file__).resolve().parents[1]


def gaps(admissions, period=.016):
    end = None
    events = []
    for seq, admitted in enumerate(admissions):
        if end is not None and admitted > end + 1e-10:
            events.append({'seq':seq,'gap_ms':1000*(admitted-end)})
        end = max(admitted, end if end is not None else admitted) + period
    return {'count':len(events),'total_ms':sum(e['gap_ms'] for e in events),
            'maximum_ms':max((e['gap_ms'] for e in events),default=0),'events':events}


def candidate(durations, reply_lags, overheads, mode):
    now = 0.
    second = None
    admissions = []
    replies = []
    maximum_pending = 0
    for seq, duration in enumerate(durations):
        if seq >= 2:
            now = max(now, second + (seq-1)*.016)
        now += overheads[seq]
        if mode == 'window3' and seq >= 3:
            now = max(now, replies[seq-3])
        maximum_pending = max(maximum_pending,1+sum(t>now for t in replies))
        started = now
        now += duration
        admissions.append(now)
        replies.append(max(now+reply_lags[seq], replies[-1] if replies else now))
        if seq == 1:
            second = started
        if mode == 'serial' or (mode == 'prefill2' and seq >= 1):
            now = max(now,replies[-1])
    return {'gap_proxy':gaps(admissions),'maximum_unacknowledged_packets':maximum_pending,
            'maximum_send_to_visible_ack_ms':1000*max(t-s for t,s in zip(replies,admissions)),
            'admissions_ms':[1000*t for t in admissions]}


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--trace',type=Path,default=ROOT/'build-deps/hardware-checks/c12b_hold_failure_20261124_172113/host_tcp_trace.log')
    p.add_argument('--output',type=Path,default=ROOT/'build-deps/c12b-ack-replay/schedule.json')
    a=p.parse_args()
    writes=[];acks={}
    for line in a.trace.read_text().splitlines():
        if ':5604' not in line:continue
        stamp=re.match(r'\d+\s+(\d+\.\d+)',line)
        if not stamp:continue
        t=float(stamp[1]);duration=re.search(r'<([0-9.]+)>$',line)
        size=re.search(r' = (\d+)',line)
        if 'sendto(' in line and 'MSG_NOSIGNAL' in line and size and int(size[1])>4000:
            writes.append((t,t+float(duration[1])))
        ack=re.search(r'recvfrom\(.*?, "ACK(\d+)"',line)
        if ack:acks[int(ack[1])]=t
    count=len(acks)
    assert count>=2 and sorted(acks)==list(range(count)) and len(writes)>=count
    writes=writes[:count];origin=writes[0][0]
    durations=[end-start for start,end in writes]
    lags=[max(0,acks[i]-end) for i,(_,end) in enumerate(writes)]
    # Retain observed iteration overhead outside ACK waits and scheduled sleeps.
    epoch=writes[1][0]
    overhead=[0.]+[max(0,start-max(acks[i-1],epoch+(i-1)*.016 if i>=2 else origin))
                       for i,(start,_) in enumerate(writes) if i]
    variants={mode:candidate(durations,lags,overhead,mode) for mode in ('serial','prefill2','window3')}
    assert variants['window3']['maximum_unacknowledged_packets']<=3
    # Analytic sanity case: 19 ms replies cannot create a two-packet prefill
    # when the second send waits for the first reply.
    test={m:candidate([0.]*5,[.019]*5,[0.]*5,m) for m in variants}
    assert test['serial']['gap_proxy']['count']>0
    assert test['prefill2']['gap_proxy']['count']==0 and test['window3']['gap_proxy']['count']==0
    result={'schema':'microimpc.c12b-ack-schedule-model.v1','date':'2026-11-24',
            'scope':'offline deterministic model; not cabinet occupancy or a hardware repair validation',
            'assumptions':['write completion approximates admission; playback starts immediately at 1 ms/sample',
                           'observed host receive lag reused as synthetic ACK availability lag',
                           'ordered ACKs; no injected cabinet ERR or internal forwarding stall',
                           'only ACK0 through the last observed successful ACK are modeled'],
            'successful_ack_packets':count,'period_ms':16,'source_trace_sha256':hashlib.sha256(a.trace.read_bytes()).hexdigest(),
            'captured_schedule_gap_proxy':gaps([end-origin for _,end in writes]),
            'variants':variants,'unit_sanity_checks_passed':True,
            'active_hardware_entry_modified':False,'hardware_connections_opened':False}
    a.output.parent.mkdir(parents=True,exist_ok=True)
    a.output.write_text(json.dumps(result,ensure_ascii=False,indent=2,allow_nan=False)+'\n')
    print(json.dumps({'captured_proxy':result['captured_schedule_gap_proxy'],
                      'variants':{k:{x:v[x] for x in ('gap_proxy','maximum_unacknowledged_packets','maximum_send_to_visible_ack_ms')} for k,v in variants.items()}},indent=2))


if __name__=='__main__':main()

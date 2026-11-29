#!/usr/bin/env python3
"""Replay recorded ACK timestamps through both queue clock models; no sockets."""
import argparse
import hashlib
import json
from pathlib import Path
import subprocess
import sys

ROOT=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT/'tools'))
from c12b_dangerous_hardware import BUILD,finalize_hardware_result

def ref(path):
    h=hashlib.sha256()
    with path.open('rb') as f:
        for block in iter(lambda:f.read(1024*1024),b''):h.update(block)
    return {'path':str(path.relative_to(ROOT)),'sha256':h.hexdigest()}

def replay(source,output,plot=False):
    read=lambda name:json.loads((source/name).read_text())
    result=read('native_result.json');packets=read('packet_timing.json');admissions=result['queue_budget']['admissions']
    origin=packets[0]['send_begin']['steady_ns'];acked=0;rows=[];rate=result['queue_budget']['consumption_rate_upper_assumption']
    assert result['failure']=='prediction batch deadline' and rate==1.001
    for item in admissions:
        at=item['time']['steady_ns']
        while acked<len(packets) and packets[acked]['acknowledged'] and packets[acked]['ack_end']['steady_ns']<=at:
            assert packets[acked]['seq']==acked and packets[acked]['samples']==16;acked+=1
        elapsed=(at-origin)*1e-9;nominal=.016*acked-elapsed-.005
        old=.016*acked-rate*elapsed-.005
        assert abs(1000*old-item['headroom_ms'])<1e-6
        work=lambda headroom:max(0,min(.032,headroom-.0035)) if headroom>=.0045 else 0
        assert work(nominal)>=item['admitted_work_ms']*.001-1e-9
        rows.append({'seq':item['seq'],'elapsed_s':elapsed,'old_headroom_ms':1000*old,
            'nominal_headroom_ms':1000*nominal,'old_budget_ms':item['admitted_work_ms'],
            'nominal_budget_ms':1000*work(nominal)})
    native_check=BUILD/'native/queue_clock_checks'
    data={'origin_ns':origin,'packets':[{'seq':p['seq'],'samples':p['samples'],'ack_ns':p['ack_end']['steady_ns']}
        for p in packets if p['acknowledged']],'admissions':admissions}
    output.mkdir(parents=True,exist_ok=True)
    path=output/'replay_input.json';path.write_text(json.dumps(data,indent=2)+'\n')
    checked=subprocess.run([str(native_check),str(path)],text=True,capture_output=True,check=True)
    (output/'native_checks.log').write_text(checked.stdout+checked.stderr)
    physical=json.loads(json.dumps(result));finalize_hardware_result(physical,read('after_readonly.json'),1)
    assert physical['physical_stop_verified'] and not physical['task_completed'] and not physical['passed']
    summary={'schema':'microimpc.c12b-nominal-queue-clock-replay.v1','date':'2026-11-24','passed':True,
        'robot_transport_opened':False,'scope':'timestamp counterfactual only; no cabinet playback telemetry or clock synchronization measurement',
        'assumption':'nominal host/trajectory time rate 1.0; fixed 5 ms engineering reserve; independent-clock drift is not certified',
        'acknowledged_packets':acked,'admissions_checked':len(rows),'last_admission':rows[-1],
        'old_extra_clock_debit_ms':1000*(rate-1)*rows[-1]['elapsed_s'],
        'recomputed_hardware_flags':{k:physical[k] for k in ('passed','native_passed','task_completed','physical_stop_verified','hardware_postcheck_passed')},
        'sources':[ref(source/name) for name in ('native_result.json','packet_timing.json','after_readonly.json')],
        'native_checker':ref(native_check),'replay_tool':ref(Path(__file__)),
        'rows':rows}
    if plot:
        import matplotlib
        matplotlib.use('Agg')
        import matplotlib.pyplot as plt
        fig,axes=plt.subplots(2,1,figsize=(10,6),sharex=True,layout='constrained')
        times=[r['elapsed_s'] for r in rows]
        for key,label,color in [('old','Old: 1.001 consumption assumption','tab:orange'),
                                ('nominal','Fixed: nominal host timeline','tab:blue')]:
            axes[0].plot(times,[r[f'{key}_headroom_ms'] for r in rows],label=label,color=color,linewidth=.7)
            axes[1].plot(times,[r[f'{key}_budget_ms'] for r in rows],label=label,color=color,linewidth=.7)
        axes[0].set(ylabel='Estimated queue reserve (ms)',title='Recorded cabinet ACK replay (estimates, not measured occupancy)')
        axes[1].set(ylabel='Admitted work budget (ms)',xlabel='Host time since first write (s)')
        axes[0].legend();axes[1].axhline(16,color='gray',linestyle='--',linewidth=.8)
        for ax in axes:ax.grid(alpha=.25)
        fig.savefig(output/'queue_clock_replay.png',dpi=160);plt.close(fig)
    (output/'report.json').write_text(json.dumps(summary,ensure_ascii=False,indent=2)+'\n')
    print(json.dumps({k:summary[k] for k in ('passed','acknowledged_packets','admissions_checked','last_admission','recomputed_hardware_flags')},ensure_ascii=False))
    return summary

def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--source',type=Path,default=ROOT/'example/python/output/c12b_dangerous_goals/20261124_144917_480554')
    p.add_argument('--output-dir',type=Path,default=BUILD/'hardware_log_replay')
    p.add_argument('--plot',action='store_true');a=p.parse_args();replay(a.source.resolve(),a.output_dir.resolve(),a.plot)

if __name__=='__main__':main()

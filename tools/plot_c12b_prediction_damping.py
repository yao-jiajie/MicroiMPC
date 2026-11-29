#!/usr/bin/env python3
"""Export command-time forecast and cost diagnostics as a standalone figure."""
import argparse
from pathlib import Path
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from run_c12b_tail_damping_tuning import read

def plot(case,output):
    r=read(case/'result.json');d=r['forecast_damping_trace'];trace=r['trace']
    t=np.arange(len(d))*.016;weights=np.array([p['weight'] for p in d])
    fig,axes=plt.subplots(4,1,figsize=(12,9),sharex=True,layout='constrained')
    axes[0].plot(t,weights*1e4,lw=.8,color='#a35400');axes[0].set_ylabel('Damping weight\n(x 1e-4)')
    axes[1].plot(t,[p['endpoint_error'] for p in d],lw=.8);axes[1].set_ylabel('Forecast endpoint\ngoal error (rad)')
    axes[2].plot(t,[p['horizon_span'] for p in d],lw=.8,label='Full horizon span')
    axes[2].plot(t,[p['tail_span'] for p in d],lw=.8,label='Last 8 knots span')
    axes[2].axhline(.03,color='grey',lw=.7,ls='--');axes[2].set_yscale('symlog',linthresh=.001)
    axes[2].set_ylim(bottom=0)
    axes[2].set_ylabel('Max axis span (rad)');axes[2].legend(loc='upper right',fontsize=8)
    axes[3].plot(t,[p['work_ms'] for p in trace],lw=.5)
    axes[3].axhline(16,color='grey',ls='--',lw=.7,label='16 ms')
    axes[3].axhline(32,color='#b33b3b',ls=':',lw=.8,label='32 ms')
    axes[3].set_ylabel('Full work (ms)');axes[3].set_xlabel('Command trajectory time (s)')
    axes[3].legend(loc='upper right',fontsize=8)
    for i in range(len(d)):
        if i==0 or d[i]['target_index']!=d[i-1]['target_index']:
            for ax in axes:ax.axvline(t[i],color='grey',lw=.5,alpha=.3)
            axes[0].text(t[i],1.02,str(d[i]['target_index']+1),transform=axes[0].get_xaxis_transform(),fontsize=7)
    mode='queued offline' if r.get('timing_mode')=='queued_32ms' else 'offline convergence only'
    fig.suptitle(f'Prediction-driven damping: {mode}; accepted {len(r["segments"])}/{r["target_count"]-r.get("initial_target_index",17)} targets')
    for ax in axes:ax.grid(True,lw=.4,alpha=.3)
    output.parent.mkdir(parents=True,exist_ok=True);fig.savefig(output,dpi=160);plt.close(fig)

if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('case',type=Path);p.add_argument('output',type=Path)
    a=p.parse_args();plot(a.case,a.output)

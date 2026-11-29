#!/usr/bin/env python3
"""Draw measured target TCP positions and orientation triads (not a path)."""
import argparse
import json
from pathlib import Path
import sys
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
import numpy as np

ROOT=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT/'tools'))
from run_c12b_spatial_targets import TASK
from design_c12b_dangerous_layout import validate_layout

def main():
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('--targets',type=Path,default=TASK)
    p.add_argument('--output',type=Path,default=ROOT/'build-deps/c12b-dangerous-layout/layout_preview.png')
    a=p.parse_args();task=json.loads(a.targets.read_text());validate_layout(task)
    fig=plt.figure(figsize=(10,8),layout='constrained');ax=fig.add_subplot(projection='3d')
    xyz=np.array([t['world_tcp_m'] for t in task['targets'][17:]])
    points=ax.scatter(*xyz.T,c=np.arange(18,28),cmap='plasma',s=55,depthshade=False)
    for i,t in enumerate(task['targets'][17:]):
        origin=np.array(t['world_tcp_m']);r=np.array(t['world_rotation'])
        ax.text(*(origin+[.012,.012,.012]),str(i+18),fontsize=11,weight='bold')
        for j,color in enumerate(('red','green','blue')):
            ax.quiver(*origin,*(r[:,j]*.065),color=color,arrow_length_ratio=.22,linewidth=1.5)
    ax.set(xlabel='Base X (m): left / right',ylabel='Base Y (m): front / back',zlabel='Base Z (m): down / up',
        title='10 unsafe goal TCP poses: position and orientation\nRed / green / blue: local TCP X / Y / Z (not executed paths)')
    center=(xyz.max(axis=0)+xyz.min(axis=0))/2;half=(xyz.max(axis=0)-xyz.min(axis=0)).max()/2+.10
    ax.set_xlim(center[0]-half,center[0]+half);ax.set_ylim(center[1]-half,center[1]+half);ax.set_zlim(center[2]-half,center[2]+half)
    ax.set_box_aspect((1,1,1));ax.view_init(elev=24,azim=-65)
    fig.colorbar(points,ax=ax,shrink=.55,pad=.06,label='Goal index',ticks=range(18,28))
    a.output.parent.mkdir(parents=True,exist_ok=True);fig.savefig(a.output,dpi=170);plt.close(fig)
    print(a.output)

if __name__=='__main__':main()

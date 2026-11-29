#!/usr/bin/env python3
"""Offline simulation/replay for alternating C12B dangerous targets. No send mode."""
import argparse
from pathlib import Path
import subprocess
import sys

ROOT=Path(__file__).resolve().parents[2]

def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--mode',choices=('simulate','replay'),default='replay')
    p.add_argument('--output-dir',type=Path,help='new simulation directory, or an existing replay directory')
    p.add_argument('--speed',type=float,default=2.)
    a=p.parse_args()
    script='run_c12b_spatial_targets.py' if a.mode=='simulate' else 'replay_c12b_spatial_targets.py'
    command=[sys.executable,str(ROOT/'tools'/script)]
    if a.output_dir:command+=['--output-dir' if a.mode=='simulate' else '--case',str(a.output_dir)]
    if a.mode=='replay':command+=['--speed',str(a.speed)]
    raise SystemExit(subprocess.call(command,cwd=ROOT))

if __name__=='__main__':main()

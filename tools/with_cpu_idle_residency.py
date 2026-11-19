#!/usr/bin/env python3
"""Bounded, measured SCHED_IDLE residency experiment around one local command."""
import argparse
import hashlib
import json
import os
from pathlib import Path
import select
import subprocess
import time


def sha(path):
    return hashlib.sha256(Path(path).read_bytes()).hexdigest()


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--tool',type=Path,required=True)
    parser.add_argument('--cpus',required=True)
    parser.add_argument('--report',type=Path,required=True)
    parser.add_argument('--timeout-s',type=float,default=240)
    parser.add_argument('command',nargs=argparse.REMAINDER)
    args=parser.parse_args()
    command=args.command[1:] if args.command[:1]==['--'] else args.command
    if not command or not 1<=args.timeout_s<=590:parser.error('supply a command and timeout in 1..590 seconds')
    cpus=[int(x) for x in args.cpus.split(',')]
    if not cpus or len(cpus)>8 or len(cpus)!=len(set(cpus)) or not set(cpus)<=os.sched_getaffinity(0):
        parser.error('select 1..8 distinct permitted CPUs')
    report=args.report.resolve();report.parent.mkdir(parents=True,exist_ok=True)
    worker_report=report.with_name(report.stem+'_workers.json')
    started=time.monotonic()
    warm=subprocess.Popen([str(args.tool.resolve()),args.cpus,str(args.timeout_s+5),str(worker_report)],
                          stdin=subprocess.PIPE,stdout=subprocess.PIPE,stderr=subprocess.PIPE,text=True)
    code=None
    alive_at_end=False
    try:
        readable,_,_=select.select([warm.stdout],[],[],5)
        line=warm.stdout.readline().strip() if readable else ''
        if line!=f'READY SCHED_IDLE {len(cpus)}':
            raise RuntimeError('residency workers did not verify policy/affinity: '+line)
        code=subprocess.run(command,timeout=args.timeout_s).returncode
        alive_at_end=warm.poll() is None
    finally:
        # No worker survives the benchmark or an exception in this parent.
        warm.stdin.close()
        try:warm.wait(timeout=5)
        except subprocess.TimeoutExpired:
            warm.terminate();warm.wait(timeout=5)
        result={'scope':'additional SCHED_IDLE CPU residency; not controller work or a hardware real-time guarantee',
                'tool':str(args.tool.resolve()),'tool_sha256':sha(args.tool),'command':command,
                'command_returncode':code,'residency_returncode':warm.returncode,'elapsed_seconds':time.monotonic()-started,
                'residency_alive_at_command_end':alive_at_end,
                'worker_report':json.loads(worker_report.read_text()) if worker_report.exists() else None}
        report.write_text(json.dumps(result,indent=2)+'\n')
    if warm.returncode:raise RuntimeError('residency worker failed: '+warm.stderr.read())
    if not alive_at_end:raise RuntimeError('residency ended before the benchmark command')
    return code


if __name__=='__main__':
    raise SystemExit(main())

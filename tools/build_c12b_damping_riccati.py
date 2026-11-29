#!/usr/bin/env python3
"""Private same-cost damping overlay with cross-term Riccati metric/hints."""
import argparse
import json
from pathlib import Path
import shlex
import subprocess
import sys

ROOT=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT/'tools'))
from run_c12b_damping_latency import verify_base,entry,environment,replace_once


def solver_source(source):
    source=replace_once(source,'#include "damping_feedback_cost.h"',
        '#include "damping_feedback_cost.h"\n#include "damping_riccati.h"')
    source=replace_once(source,'detail::JointLqrCurvature curvature;','experiment::DampingLqrCurvature curvature;')
    assert source.count('config.hpipm_riccati_metric && !damping_cost.enabled()')==3
    source=source.replace('config.hpipm_riccati_metric && !damping_cost.enabled()','config.hpipm_riccati_metric')
    needle='''                    const double input_weight=2*(track ? config.weight_track_jerk : config.weight_jerk)*
                        T*T*scale[j]*scale[j];'''
    source=replace_once(source,needle,needle[:-1]+'''+
                        (track && damping_cost.enabled()?2*damping_cost.weight*scale[j]*scale[j]:0);''')
    needle='''                        if(k)q.diagonal()<<wp[k-1],wv[k-1],wa[k-1];
                        return q;
                    },[&](int){return input_weight;});'''
    source=replace_once(source,needle,'''                        if(k)q.diagonal()<<wp[k-1],wv[k-1],wa[k-1];
                        if(track && damping_cost.enabled() && k<N)
                        {
                            const Eigen::Vector3d c(0,damping_cost.velocity_gain,damping_cost.acceleration_gain);
                            q.noalias()+=2*damping_cost.weight*c*c.transpose();
                        }
                        return q;
                    },[&](int){return input_weight;},[&](int)->Eigen::RowVector3d
                    {
                        if(track && damping_cost.enabled())return {0,2*damping_cost.weight*scale[j]*damping_cost.velocity_gain,
                            2*damping_cost.weight*scale[j]*damping_cost.acceleration_gain};
                        return Eigen::RowVector3d::Zero();
                    });''')
    return source


def build(output,base):
    identity=verify_base(base);product=entry.comm.PRODUCT_BUILD/'product-build'
    output.mkdir(parents=True,exist_ok=False);generated=output/'source';generated.mkdir();overlay=output/'overlay';overlay.mkdir()
    source=generated/'hpipm_solver.cpp';source.write_text(solver_source((base/'source/hpipm_solver.cpp').read_text()))
    commands=json.loads((product/'compile_commands.json').read_text())
    command=next(c for c in commands if c['file']==str(ROOT/'src/mpc/hpipm_solver.cpp') and 'microi_mpc_shared.dir' in c['command'])
    args=shlex.split(command['command']);args[args.index('-c')+1]=str(source);args[args.index('-o')+1]=str(overlay/'hpipm_solver.o')
    args+=['-I'+str(ROOT/'src/mpc'),'-I'+str(ROOT/'tools/c12b_stop_regularization')]
    link=shlex.split((product/'CMakeFiles/microi_mpc_shared.dir/link.txt').read_text())
    link[link.index('CMakeFiles/microi_mpc_shared.dir/src/mpc/hpipm_solver.cpp.o')]=str(overlay/'hpipm_solver.o')
    link[link.index('-o')+1]=str(overlay/'libmicroi_mpc.so')
    with (output/'build.log').open('w') as log:
        subprocess.run(args,cwd=product,stdout=log,stderr=subprocess.STDOUT,check=True)
        subprocess.run(link,cwd=product,stdout=log,stderr=subprocess.STDOUT,check=True)
    with (output/'cost_checks.log').open('w') as log:
        subprocess.run([str(base/'native/cost_checks')],env=environment(overlay),stdout=log,stderr=subprocess.STDOUT,check=True)
    assert entry.comm.verify(entry.comm.PRODUCT_BUILD)['product_sha256']==identity['base_product_sha256']
    files=[Path(__file__),source,overlay/'libmicroi_mpc.so',ROOT/'tools/c12b_stop_regularization/damping_riccati.h']
    manifest={'base_directory':str(base.relative_to(ROOT)),'base_identity_sha256':entry.comm.sha(base/'identity.json'),
        'base_product_sha256':identity['base_product_sha256'],'files':[{'path':str(p.relative_to(ROOT)),'sha256':entry.comm.sha(p)} for p in files]}
    (output/'identity.json').write_text(json.dumps(manifest,indent=2)+'\n')


def main():
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('--output-dir',type=Path,required=True)
    p.add_argument('--base',type=Path,default=ROOT/'build-deps/c12b-damping-cost');args=p.parse_args()
    build(args.output_dir.resolve(),args.base.resolve())


if __name__=='__main__':main()

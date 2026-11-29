#!/usr/bin/env python3
"""Independent uniform QP-cap trials with unchanged forecast damping/hard gates."""
import argparse
from pathlib import Path
import run_c12b_terminal_damping as base
import run_c12b_forecast_latency as lean


def driver_source(source):
    source = lean.driver_source(source)
    needle = '        auto config=experiment::targetSequenceConfig(request);'
    source = base.replace(source, needle, needle + '''
        const int qp_cap=session.value("qp_iteration_cap",16);
        require(qp_cap==12 || qp_cap==16 || qp_cap==20,"uniform QP trial supports 12, 16 or 20");
        config.mpc.max_solver_iterations=qp_cap;''')
    source = base.replace(source, '{"native_qp_cap",20}', '{"native_qp_cap",qp_cap}')
    source = base.replace(source, '{"qp_cap",20}', '{"qp_cap",qp_cap}')
    needle = '        future.cbf.prediction.near_stationary_cost_tolerance=.0002;'
    source = base.replace(source, needle, needle + '''
        require(config.mpc.max_solver_iterations==qp_cap && future.mpc.max_solver_iterations==qp_cap,
            "uniform QP cap did not reach both controllers");
        out["qp_iteration_trial"]={{"sealed_request_cap",request.at("max_solver_iterations")},
            {"effective_safe_cap",config.mpc.max_solver_iterations},
            {"effective_danger_cap",future.mpc.max_solver_iterations},
            {"safe_checkpoint",config.mpc.hpipm_primal_check_after},
            {"safe_check_interval",config.mpc.hpipm_primal_check_interval},
            {"danger_checkpoint",future.mpc.hpipm_primal_check_after}};''')
    return source


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('--build', action='store_true')
    p.add_argument('--output-dir', type=Path, default=base.ROOT/'build-deps/c12b-forecast-qp16-20261125')
    p.add_argument('--label')
    p.add_argument('--qp-cap', type=int, choices=[12,16,20], default=16)
    p.add_argument('--store-forecasts', action='store_true')
    p.add_argument('--tail-only', action='store_true')
    p.add_argument('--algorithm-only', action='store_true')
    a = p.parse_args(); base.BUILD = a.output_dir.resolve()
    if a.build:
        base.build(driver_transform=driver_source,
                   reuse_runtime=base.ROOT/'build-deps/c12b-forecast-lean-latency-v2-20261125')
        path=base.BUILD/'identity.json'; identity=base.read(path)
        identity['features']['uniform_qp_iteration_cap']=True
        identity['features']['supported_qp_caps']=[12,16,20]
        for f in [Path(__file__),Path(lean.__file__),base.ROOT/'tools/c12b_tail_damping/prediction_damping.h']:
            identity['files'][str(f.relative_to(base.ROOT))]=base.sha(f)
        base.write(path,identity)
    if a.label:
        features=base.read(base.BUILD/'identity.json')['features']
        assert features.get('uniform_qp_iteration_cap')
        if a.qp_cap not in features.get('supported_qp_caps',[16,20]):
            raise ValueError('selected sealed binary does not support the requested QP cap')
        old=base.fixed.write
        def write(path,value):
            if Path(path).name=='session.json':
                value.update(qp_iteration_cap=a.qp_cap,store_forecasts=a.store_forecasts,
                             latency_initialization='original')
            old(path,value)
        base.fixed.write=write
        try:
            base.run(a.label,'terminal',.0002,.25,False,release_on_progress=False,
                     include_safe_prefix=not a.tail_only,algorithm_only=a.algorithm_only)
        finally:base.fixed.write=old


if __name__=='__main__':
    main()

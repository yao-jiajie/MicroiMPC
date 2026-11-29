#!/usr/bin/env python3
"""Record-only forecast latency trials: lean logging and guarded QP initialization."""
import argparse
from pathlib import Path
import run_c12b_terminal_damping as base
import run_c12b_prediction_damping as prediction


def driver_source(source):
    source = prediction.driver_source(source)
    # This build links the original geometry runtime, without phase timers.
    source = base.replace(source,
        '        std::vector<experiment::TerminalCycleTiming> performance;performance.reserve(kMaximumCycles+1);', '')
    source = base.replace(source,
        '                    experiment::TerminalCycleTimer cycle_profile(performance,*provider,cycle_committed,began,seq,target_index);', '')
    source = base.replace(source, '                    cycle_profile.sample.selection_ms=1000*elapsed(selecting);', '')
    source = base.replace(source, '                    cycle_profile.sample.ack_ms=ack_ms;', '')
    source = base.replace(source, '''        out["performance_trace"]=Json::array();
        for(const auto& p:performance)out["performance_trace"].push_back(experiment::terminalTimingJson(p));''', '')
    needle = '        const bool algorithm_only=session.value("algorithm_only",false);'
    source = base.replace(source, needle, needle + '''
        const bool store_forecasts=session.value("store_forecasts",false);
        const std::string initialization=session.value("latency_initialization",std::string("original"));
        require(initialization=="original" || initialization=="scp_hot" || initialization=="mu003" || initialization=="row_scan" || initialization=="condense16",
            "unsupported bounded initialization trial");''')
    needle = '        future.cbf.prediction.near_stationary_cost_tolerance=.0002;'
    source = base.replace(source, needle, needle + '''
        if(initialization=="scp_hot")
        {
            future.mpc.hpipm_dual_warm_start=true;
            future.mpc.hpipm_scp_hot_start=true;
            future.mpc.hpipm_scp_hot_start_max_violation=.001;
        }
        if(initialization=="mu003")future.mpc.hpipm_mu0=.03;
        if(initialization=="row_scan")future.mpc.hpipm_column_repair_scan=true;
        if(initialization=="condense16")future.mpc.hpipm_condensed_horizon=16;
        out["latency_trial"]={{"initialization",initialization},{"store_forecasts",store_forecasts},
            {"fine_phase_timers",false},{"qp_cap",future.mpc.max_solver_iterations},
            {"dual_warm_start",future.mpc.hpipm_dual_warm_start},
            {"scp_hot_start",future.mpc.hpipm_scp_hot_start},{"mu0",future.mpc.hpipm_mu0},
            {"column_repair_scan",future.mpc.hpipm_column_repair_scan},
            {"condensed_horizon",future.mpc.hpipm_condensed_horizon},
            {"full_work_timing","includes forecast feature processing and commit; excludes ACK"}};''')
    source = base.replace(source,
        'std::vector<PredictionRow> predictions;predictions.reserve(kMaximumCycles);',
        'std::vector<PredictionRow> predictions;if(store_forecasts)predictions.reserve(kMaximumCycles);')
    needle = '                    PredictionRow record;'
    source = base.replace(source, needle, '''                    if(store_forecasts)
                    {
''' + needle)
    needle = '                    auto forecast_sample=forecast_damping.observe(*forecast,'
    source = base.replace(source, needle, '''                    predictions.push_back(std::move(record));
                    }
''' + needle)
    source = base.replace(source,
        '                    forecast_metrics.push_back(forecast_sample);\n                    predictions.push_back(std::move(record));',
        '''                    forecast_metrics.push_back(forecast_sample);
                    trace.back().work_ms=1000*elapsed(began)-ack_ms;
                    trace.back().cycle_ms=1000*elapsed(began);''')
    needle = '        static_assert(sizeof(double)==8 && std::numeric_limits<double>::is_iec559,"IEEE float64 required");'
    source = base.replace(source, needle, '        if(store_forecasts)\n        {\n' + needle)
    needle = '        out["forecast_damping"]={{"evidence_source","previous successfully committed accepted MPC forecast"},'
    source = base.replace(source, needle, '        }\n' + needle)
    needle = '        out["prediction_capture"]["detector_enabled"]=true;'
    source = base.replace(source, needle, '''        if(!store_forecasts)out["prediction_capture"]={{"enabled",false},{"scope","online feature extraction only; no full-horizon archive"}};
''' + needle)
    return source


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('--build', action='store_true')
    p.add_argument('--output-dir', type=Path, default=base.ROOT/'build-deps/c12b-forecast-lean-latency-v2-20261125')
    p.add_argument('--reuse-runtime-from', type=Path)
    p.add_argument('--label')
    p.add_argument('--store-forecasts', action='store_true')
    p.add_argument('--initialization', choices=['original', 'scp_hot', 'mu003', 'row_scan', 'condense16'], default='original')
    p.add_argument('--include-safe-prefix', action='store_true')
    p.add_argument('--algorithm-only', action='store_true')
    a = p.parse_args(); base.BUILD = a.output_dir.resolve()
    if a.build:
        base.build(driver_transform=driver_source,
                   reuse_runtime=a.reuse_runtime_from.resolve() if a.reuse_runtime_from else None)
        path = base.BUILD/'identity.json'; identity = base.read(path)
        identity['features']['lean_forecast_latency'] = True
        for f in [Path(__file__), base.ROOT/'tools/c12b_tail_damping/prediction_damping.h',
                  base.ROOT/'tools/run_c12b_prediction_damping.py',
                  base.ROOT/'tools/run_c12b_prediction_capture.py']:
            identity['files'][str(f.relative_to(base.ROOT))] = base.sha(f)
        base.write(path, identity)
    if a.label:
        assert base.read(base.BUILD/'identity.json')['features'].get('lean_forecast_latency')
        old = base.fixed.write
        def write(path, value):
            if Path(path).name == 'session.json':
                value.update(store_forecasts=a.store_forecasts, latency_initialization=a.initialization)
            old(path, value)
        base.fixed.write = write
        try:
            base.run(a.label, 'terminal', .0002, .25, False, release_on_progress=False,
                     include_safe_prefix=a.include_safe_prefix, algorithm_only=a.algorithm_only)
        finally:
            base.fixed.write = old


if __name__ == '__main__':
    main()

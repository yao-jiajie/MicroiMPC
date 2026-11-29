#!/usr/bin/env python3
"""Exact reuse of unclipped Hessian directions inside one hard-row repair call."""
import argparse
from pathlib import Path
import run_c12b_terminal_damping as base
import run_c12b_forecast_latency as lean


def solver_source(source):
    source = base.replace(source, '#include <Eigen/Dense>', '#include <Eigen/Dense>\n#include <array>\n#include <cstring>')
    needle = '    namespace { thread_local DampingFeedbackCost selected_damping; }'
    source = base.replace(source, needle, needle + '''
    thread_local int metric_cache_mode=0;
    thread_local std::array<std::uint64_t,3> metric_cache_counts{};
    void setMetricDirectionCache(int mode)
    {
        if(mode<0 || mode>2)throw std::invalid_argument("unknown metric direction cache mode");
        metric_cache_mode=mode;metric_cache_counts={};
    }
    std::array<std::uint64_t,3> metricDirectionCacheCounts(){return metric_cache_counts;}''')
    needle = '        Eigen::MatrixXd polish_direction, polish_gradient;'
    source = base.replace(source, needle, needle + '''
        struct MetricDirection
        {
            int stage=-1, axis=-1, row=-1;double sign=0;
            Eigen::MatrixXd direction;
        };
        std::array<MetricDirection,32> metric_directions;
''')
    needle = '                polish_gradient = Eigen::MatrixXd::Zero(N,n);'
    source = base.replace(source, needle, needle + '''
                for(auto& cached:metric_directions)cached.direction=Eigen::MatrixXd::Zero(N,n);''')
    needle = '''        {
            bool packed_rows = false;
            for (int iteration = 0; iteration < maximum_iterations; ++iteration)'''
    source = base.replace(source, needle, '''        {
            // Every key is valid only in this call: fixed affine C/D, fixed
            // Hessian metric and fixed dimensions. Nothing survives a new QP,
            // cost change or geometry relinearization.
            int directions_used=0;
            bool packed_rows = false;
            for (int iteration = 0; iteration < maximum_iterations; ++iteration)''')
    needle = '''                bool weighted=metric && metric->valid;
                if(weighted)'''
    source = base.replace(source, needle, '''                bool weighted=metric && metric->valid;
                int direction_hit=-1;
                if(weighted && experiment::metric_cache_mode)
                    for(int index=0;index<directions_used;++index)
                    {
                        const auto& cached=metric_directions[index];
                        if(cached.stage==stage_index && cached.axis==state_axis && cached.row==general_row && cached.sign==sign)
                        {direction_hit=index;break;}
                    }
                const bool reused_direction=weighted && direction_hit>=0 && experiment::metric_cache_mode==2;
                if(reused_direction)
                {
                    polish_gradient=polish_direction;
                    polish_direction=metric_directions[direction_hit].direction;
                    ++experiment::metric_cache_counts[0];
                }
                else if(weighted)''')
    needle = '''                // Components already blocked by the original jerk box cannot'''
    source = base.replace(source, needle, '''                if(weighted && experiment::metric_cache_mode && !reused_direction)
                {
                    if(direction_hit>=0)
                    {
                        const auto& cached=metric_directions[direction_hit].direction;
                        if(std::memcmp(cached.data(),polish_direction.data(),N*n*sizeof(double)))
                            throw std::runtime_error("Hessian direction shadow mismatch");
                        ++experiment::metric_cache_counts[2];
                    }
                    else if(directions_used<int(metric_directions.size()))
                    {
                        auto& cached=metric_directions[directions_used++];cached.stage=stage_index;
                        cached.axis=state_axis;cached.row=general_row;cached.sign=sign;
                        cached.direction=polish_direction;++experiment::metric_cache_counts[1];
                    }
                }
''' + needle)
    return source


def driver_source(source):
    source = lean.driver_source(source)
    needle = 'namespace microi_mpc::experiment {void setQp20CorrectionPolicy(bool,bool) noexcept;}'
    source = base.replace(source, needle, needle + '''
namespace microi_mpc::experiment {
void setMetricDirectionCache(int);
std::array<std::uint64_t,3> metricDirectionCacheCounts();
}''')
    needle = '        const bool store_forecasts=session.value("store_forecasts",false);'
    source = base.replace(source, needle, needle + '''
        const int metric_direction_mode=session.value("metric_direction_mode",0);
        experiment::setMetricDirectionCache(metric_direction_mode);''')
    needle = '        out["native_passed"]=complete && drained && exited && resources && out.value("failure",std::string{}).empty();'
    source = base.replace(source, needle, '''        const auto direction_counts=experiment::metricDirectionCacheCounts();
        out["metric_direction_cache"]={{"mode",metric_direction_mode},{"hits",direction_counts[0]},
            {"stored",direction_counts[1]},{"shadow_verified",direction_counts[2]},
            {"scope","unclipped direction, exact row/side inside one fixed-metric affine repair call"}};
''' + needle)
    return source


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('--build', action='store_true')
    p.add_argument('--output-dir', type=Path, default=base.ROOT/'build-deps/c12b-hessian-direction-cache-20261125')
    p.add_argument('--label')
    p.add_argument('--reuse-runtime-from', type=Path)
    p.add_argument('--mode', choices=['off','shadow','exact'], default='shadow')
    p.add_argument('--store-forecasts', action='store_true')
    p.add_argument('--initialization', choices=['original','scp_hot','mu003','row_scan','condense16'], default='original')
    p.add_argument('--include-safe-prefix', action='store_true')
    p.add_argument('--algorithm-only', action='store_true')
    a = p.parse_args(); base.BUILD = a.output_dir.resolve()
    if a.build:
        original = base.solver_source
        base.solver_source = lambda s: solver_source(original(s))
        try: base.build(driver_transform=driver_source,
                        reuse_runtime=a.reuse_runtime_from.resolve() if a.reuse_runtime_from else None)
        finally: base.solver_source = original
        path = base.BUILD/'identity.json'; identity = base.read(path)
        identity['features']['metric_direction_cache'] = True
        for f in [Path(__file__),Path(lean.__file__),base.ROOT/'tools/c12b_tail_damping/prediction_damping.h']:
            identity['files'][str(f.relative_to(base.ROOT))] = base.sha(f)
        base.write(path, identity)
    if a.label:
        assert base.read(base.BUILD/'identity.json')['features'].get('metric_direction_cache')
        old = base.fixed.write
        def write(path,value):
            if Path(path).name == 'session.json':
                value.update(store_forecasts=a.store_forecasts,latency_initialization=a.initialization,
                             metric_direction_mode={'off':0,'shadow':1,'exact':2}[a.mode])
            old(path,value)
        base.fixed.write = write
        try: base.run(a.label,'terminal',.0002,.25,False,release_on_progress=False,
                      include_safe_prefix=a.include_safe_prefix,algorithm_only=a.algorithm_only)
        finally: base.fixed.write = old


if __name__ == '__main__':
    main()

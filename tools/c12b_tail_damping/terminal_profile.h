#pragma once
#include "experimental_bspline_provider.h"
#include <microi_mpc/mpc/hpipm_solver.h>
#include <nlohmann/json.hpp>
#include <chrono>
#include <sys/resource.h>
#include <time.h>

namespace microi_mpc::experiment
{
    struct TerminalFlowTiming
    {
        double current_geometry_ms=0, prediction_geometry_ms=0, qp_chain_ms=0, initial_rollout_ms=0;
        int geometry_evaluations=0, qp_rounds=0;
    };
    TerminalFlowTiming& terminalFlowTiming() noexcept;
    struct TerminalPhaseTimer
    {
        double& accumulator;
        std::chrono::steady_clock::time_point begin=std::chrono::steady_clock::now();
        ~TerminalPhaseTimer(){accumulator+=std::chrono::duration<double,std::milli>(std::chrono::steady_clock::now()-begin).count();}
    };
    struct TerminalCycleTiming
    {
        std::uint32_t seq=0;std::size_t target=0;
        double work_ms=0, cpu_ms=0, selection_ms=0, ack_ms=0;
        double ipm_ms=0, assembly_ms=0, metric_repair_ms=0, geometry_projection_ms=0;
        double pool_cpu_ms=0, pool_wall_ms=0;
        std::uint64_t ipm_calls=0, ipm_iterations=0, refinements=0, voluntary=0, involuntary=0, minor_faults=0;
        bool committed=false;TerminalFlowTiming flow;
    };
    inline double terminalCpuMs() noexcept
    {timespec t{};clock_gettime(CLOCK_THREAD_CPUTIME_ID,&t);return 1000.*t.tv_sec+1e-6*t.tv_nsec;}
    struct TerminalCycleTimer
    {
        std::vector<TerminalCycleTiming>& output;BsplineProvider& provider;bool& committed;
        std::chrono::steady_clock::time_point begin;
        mpc::HpipmDiagnostics hp=mpc::hpipmDiagnostics();
        BsplineProvider::Timing pool;
        double cpu=terminalCpuMs();rusage usage{};
        TerminalCycleTiming sample;
        TerminalCycleTimer(std::vector<TerminalCycleTiming>& o,BsplineProvider& p,bool& c,
            std::chrono::steady_clock::time_point b,std::uint32_t seq,std::size_t target)
            :output(o),provider(p),committed(c),begin(b),pool(p.timing())
        {sample.seq=seq;sample.target=target;terminalFlowTiming()={};getrusage(RUSAGE_THREAD,&usage);}
        ~TerminalCycleTimer()
        {
            sample.work_ms=std::chrono::duration<double,std::milli>(std::chrono::steady_clock::now()-begin).count()-sample.ack_ms;
            sample.cpu_ms=terminalCpuMs()-cpu;sample.committed=committed;sample.flow=terminalFlowTiming();
            const auto after=mpc::hpipmDiagnostics();const auto workers=provider.timing();rusage end{};getrusage(RUSAGE_THREAD,&end);
            sample.ipm_ms=after.ipm_ms-hp.ipm_ms;sample.assembly_ms=after.assembly_ms-hp.assembly_ms;
            sample.metric_repair_ms=after.seed_repair_ms-hp.seed_repair_ms;
            sample.geometry_projection_ms=after.geometry_projection_ms-hp.geometry_projection_ms;
            sample.ipm_calls=after.ipm_calls-hp.ipm_calls;sample.ipm_iterations=after.ipm_iterations-hp.ipm_iterations;
            sample.refinements=after.constraint_refinements-hp.constraint_refinements;
            sample.pool_cpu_ms=1000*(workers.critical_cpu-pool.critical_cpu);
            sample.pool_wall_ms=1000*(workers.batch_wall-pool.batch_wall);
            sample.voluntary=end.ru_nvcsw-usage.ru_nvcsw;sample.involuntary=end.ru_nivcsw-usage.ru_nivcsw;
            sample.minor_faults=end.ru_minflt-usage.ru_minflt;output.push_back(sample);
        }
    };
    inline nlohmann::json terminalTimingJson(const TerminalCycleTiming& p)
    {
        return {{"seq",p.seq},{"target_index",p.target},{"committed",p.committed},
            {"work_ms",p.work_ms},{"main_cpu_ms",p.cpu_ms},{"selection_ms",p.selection_ms},
            {"current_geometry_ms",p.flow.current_geometry_ms},{"prediction_geometry_ms",p.flow.prediction_geometry_ms},
            {"initial_rollout_ms",p.flow.initial_rollout_ms},{"qp_chain_ms",p.flow.qp_chain_ms},
            {"geometry_evaluations",p.flow.geometry_evaluations},{"qp_rounds",p.flow.qp_rounds},
            {"ipm_ms",p.ipm_ms},{"assembly_ms",p.assembly_ms},{"seed_repair_ms",p.metric_repair_ms},
            {"geometry_projection_ms",p.geometry_projection_ms},{"ipm_calls",p.ipm_calls},
            {"ipm_iterations",p.ipm_iterations},{"refinements",p.refinements},
            {"pool_critical_cpu_ms",p.pool_cpu_ms},{"pool_batch_wall_ms",p.pool_wall_ms},
            {"main_voluntary_switches",p.voluntary},{"main_involuntary_switches",p.involuntary},
            {"main_minor_faults",p.minor_faults}};
    }
}

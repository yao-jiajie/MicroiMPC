#include "hpipm_replay_json.h"
#include <iostream>
#include <stdexcept>

using namespace microi_mpc;
int main()
{
    try
    {
        mpc::HpipmReplayProblem problem;
        auto& config=problem.config;
        config.qp_backend=mpc::QpBackend::kHpipm;config.horizon=3;config.dt=.1;
        config.hpipm_primal_polish_iterations=32;config.hpipm_capped_hessian_repair=true;
        config.hpipm_column_repair_scan=config.hpipm_speed_mode=true;
        config.hpipm_geometry_backoff_m=1e-5;config.hpipm_primal_check_after=3;
        config.hpipm_inset_tolerance_fraction=.2;config.max_solver_iterations=80;
        auto& cbf=problem.cbf;
        cbf.enabled=cbf.prediction.enabled=cbf.prediction.compact_qp=true;
        cbf.prediction.accept_primal_feasible_qp=true;cbf.prediction.correction_projection_iterations=16;
        cbf.max_rows=1;cbf.prediction.segment_samples=2;
        auto& limits=problem.limits;limits.dof=1;
        limits.position_min[0]=-10;limits.position_max[0]=10;
        limits.velocity_max[0]=limits.acceleration_max[0]=10;limits.jerk_max[0]=2;
        problem.trust_region_rad=1;problem.normalized_seed.resize(3);problem.reference.resize(3);
        for(auto& sample:problem.reference)sample.position[0]=.0001;
        problem.geometry.resize(6);
        for(auto& knot:problem.geometry)
        {
            cbf::CbfRow row;row.h=.002;row.grad[0]=-1;row.active=true;row.pair_key="round_trip";
            knot.rows={row};
        }
        const auto encoded=experiment::replayJson(problem);
        const auto restored=experiment::replayProblem(encoded);
        if(experiment::replayJson(restored)!=encoded ||
           restored.config.hpipm_primal_polish_iterations!=32 ||
           restored.config.hpipm_primal_check_after!=3 ||
           !restored.config.hpipm_speed_mode || !restored.config.hpipm_capped_hessian_repair ||
           !restored.cbf.prediction.accept_primal_feasible_qp ||
           restored.cbf.prediction.correction_projection_iterations!=16)
            throw std::runtime_error("replay dropped recovery/initialization settings");
        const auto valid=mpc::HpipmSolver::validate(restored.config,restored.cbf);
        if(!valid)throw std::runtime_error(valid.message);
        mpc::HpipmSolver original(config,limits,cbf),roundtrip(restored.config,restored.limits,restored.cbf);
        const auto first=original.replay(problem),second=roundtrip.replay(restored);
        if(!first || !second)throw std::runtime_error(first.message+" / "+second.message);
        if(first.value.predicted_jerks!=second.value.predicted_jerks ||
           first.value.predicted_knots!=second.value.predicted_knots ||
           first.value.solver_iterations!=second.value.solver_iterations)
            throw std::runtime_error("replay changed the solver proposal");
        auto terminal=encoded;terminal["cbf"]["terminal_rest"]=true;
        if(!experiment::replayProblem(terminal).cbf.prediction.terminal_rest)
            throw std::runtime_error("replay dropped terminal hard equality");
        std::cout<<"HPIPM replay retains recovery, stopping and hard-terminal settings\n";
        return 0;
    }
    catch(const std::exception& error){std::cerr<<error.what()<<'\n';return 1;}
}

#include "target_sequence_config.h"
#include "realtime_profile.h"
#include <microi_mpc/mpc/hpipm_solver.h>
#include <microi_mpc/safety/analytic_limits.h>
#include <iostream>

using namespace microi_mpc;
using Json = nlohmann::json;

void require(bool ok, const std::string& why)
{
    if (!ok) throw std::runtime_error(why);
}

int main()
{
    try
    {
        Json request{{"bspline_row_capacity",30},{"safe_distance_m",.03}};
        require(experiment::predictionMotionCacheSlots(request)==129,"default logical cache capacity changed");
        for(const auto& mode : {"disabled","observe","closed_loop"})
            for(int samples : {4,8,16})
            {
                auto dual=request;
                dual["feedback_control"]={{"mode",mode}};
                dual["segment_samples"]=samples;
                const int roles=std::string(mode)=="closed_loop"?2:1;
                require(experiment::predictionMotionCacheSlots(dual)==std::size_t(32*samples*roles+1),
                        "logical cache capacity omits sampling density or actual trajectory");
            }
        require(experiment::targetSequenceConfig(request).cbf.prediction.segment_samples==4,"default sampling changed");
        auto execution=request;
        execution["feedback_control"]={{"mode","closed_loop"},{"execution_segment_samples",16}};
        require(experiment::predictionMotionCacheSlots(execution)==281,"first execution samples omitted from cache capacity");
        const auto dense_first=experiment::predictionSamplingSummary(32,4,.016,16,2);
        require(dense_first.at("future_geometry_poses")==140 && dense_first.at("total_future_geometry_poses")==280 &&
                dense_first.at("first_segment_geometry_spacing_s")==.001,"first execution sampling report is inaccurate");
        for(int invalid : {-1,0,1,3,5,17})
        {
            auto bad=request;bad["segment_samples"]=invalid;
            bool rejected=false;
            try {experiment::targetSequenceConfig(bad);} catch(const std::invalid_argument&){rejected=true;}
            require(rejected,"invalid independent sampling accepted");
        }
        for(int samples : {4,8,16})
        {
            request["segment_samples"]=samples;
            const auto configured=experiment::targetSequenceConfig(request);
            require(configured.cbf.prediction.segment_samples==samples && configured.mpc.horizon==32 &&
                    configured.control_period==.016,"sampling changed physical horizon");
            robot_model::JointLimit limits;
            limits.dof=1;limits.position_min[0]=-10;limits.position_max[0]=10;
            limits.velocity_max[0]=limits.acceleration_max[0]=10;limits.jerk_max[0]=2;
            mpc::MpcConfig config;config.qp_backend=mpc::QpBackend::kHpipm;
            config.horizon=3;config.dt=1;config.weight_tracking=1000;config.weight_jerk=.001;
            config.weight_terminal_velocity=config.weight_terminal_acceleration=0;
            config.solver_eps_abs=config.solver_eps_rel=1e-10;config.max_solver_iterations=80;
            config.hpipm_constraint_generation=true;config.hpipm_constraint_margin_m=0;
            config.hpipm_column_repair_scan=true;config.hpipm_primal_polish_iterations=32;
            cbf::CbfConfig cbf;cbf.enabled=cbf.prediction.enabled=true;cbf.max_rows=1;
            cbf.prediction.segment_samples=samples;cbf.prediction.compact_qp=true;
            cbf.prediction.accept_primal_feasible_qp=true;
            cbf.prediction.tolerance_m=1e-9;
            estimation::StateEstimator estimator(config.dt);estimator.reset({});
            reference::ReferenceBuffer reference;JointPosition goal{};goal[0]=1;
            reference.setSetpoint(goal,config.horizon);
            std::vector<mpc::GeometryKnot> geometry(config.horizon*samples);
            for(auto& sample:geometry)
            {
                cbf::CbfRow row;row.active=true;row.h=10;row.grad[0]=-1;row.pair_key="wide_wall";
                sample.rows.push_back(row);
            }
            // First interior probe is at 1/S. Its mixed row is exactly u[0] <= .1;
            // omitting this row produces a much larger first jerk.
            const double tau=config.dt/samples;
            geometry[config.horizon].rows[0].h=.1;
            geometry[config.horizon].rows[0].grad[0]=-6/(tau*tau*tau);
            geometry[config.horizon].rows[0].pair_key="first_interior_probe";
            mpc::HpipmSolver solver(config,limits,cbf);
            const auto solved=solver.solve(estimator,reference,0,geometry,2);
            require(bool(solved),"dense solve: "+solved.message);
            require(solved.value.predicted_jerks[0][0] <= .1000001,"first dense interior row was omitted");
            JointPosition q{},v{},a{};
            for(int k=0;k<config.horizon;++k)
            {
                const auto u=solved.value.predicted_jerks[k];
                require(safety::checkCubicSegment(limits,q,v,a,u,config.dt).valid,"dense analytic box failure");
                for(int probe=1;probe<=samples;++probe)
                {
                    const auto index=probe==samples ? k : config.horizon+k*(samples-1)+probe-1;
                    const double t=config.dt*probe/samples;
                    const double position=q[0]+v[0]*t+a[0]*t*t/2+u[0]*t*t*t/6;
                    const auto& knot=geometry[index];
                    for(const auto& row:knot.rows)
                        require(row.h+row.grad[0]*(position-knot.anchor[0])>=-1e-8,"dense affine row violation");
                }
                q=solved.value.predicted_knots[k];v=solved.value.predicted_velocities[k];
                a=solved.value.predicted_accelerations[k];
            }
            for(auto& sample:geometry)sample.rows.clear();
            const auto removed=solver.solve(estimator,reference,0,geometry,2);
            require(bool(removed),"dense contact removal: "+removed.message);
            require(removed.value.predicted_jerks[0][0]>.15,"removed dense contact remained active");
            std::cout<<samples<<"N: configured density, mixed interior hard row, complete affine/analytic checks and removal passed\n";
        }
    }
    catch(const std::exception& error){std::cerr<<error.what()<<'\n';return 1;}
}

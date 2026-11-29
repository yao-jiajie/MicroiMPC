#include "damping_feedback_cost.h"
#include <microi_mpc/mpc/hpipm_solver.h>
#include <Eigen/Dense>
#include <iostream>
#include <limits>

using namespace microi_mpc;
void require(bool good,const char* message) { if(!good)throw std::runtime_error(message); }

void check(double weight,double ka,double kv,double shift,bool hints)
{
    experiment::DampingFeedbackCostScope scope({weight,ka,kv});
    mpc::HpipmReplayProblem p;
    p.config.qp_backend=mpc::QpBackend::kHpipm;p.config.reference_mode=mpc::ReferenceMode::kPSF;
    p.config.horizon=8;p.config.dt=.1;p.config.max_solver_iterations=100;
    p.config.solver_eps_abs=p.config.solver_eps_rel=1e-10;
    p.config.weight_tracking=20;p.config.weight_track_velocity=2;
    p.config.weight_track_acceleration=.5;p.config.weight_track_jerk=.2;
    p.config.hpipm_acceleration_cost_shift=shift;
    p.config.hpipm_constraint_generation=hints;p.config.hpipm_lqr_row_hint=hints;
    p.config.hpipm_riccati_metric=hints;
    p.limits.dof=1;p.limits.position_min[0]=-100;p.limits.position_max[0]=100;
    p.limits.velocity_max[0]=p.limits.acceleration_max[0]=p.limits.jerk_max[0]=100;
    p.cbf.enabled=p.cbf.prediction.enabled=true;p.cbf.max_rows=1;p.cbf.prediction.segment_samples=1;
    p.cbf.prediction.compact_qp=hints;
    const auto valid=mpc::HpipmSolver::validate(p.config,p.cbf);require(bool(valid),valid.message.c_str());
    p.position[0]=.2;p.velocity[0]=.1;p.acceleration[0]=-.2;
    p.timed_reference=true;p.trust_region_rad=50;
    const int n=p.config.horizon;const double dt=p.config.dt;
    p.geometry.resize(n);p.normalized_seed.resize(n);
    for(int k=0;k<n;++k)
    {
        reference::NominalState r;const double t=(k+1)*dt;
        r.position[0]=.2+.3*t+.4*t*t;r.velocity[0]=.3+.8*t;r.acceleration[0]=.8;
        p.reference.push_back(r);p.geometry[k].anchor[0]=.2;
    }
    mpc::HpipmSolver solver(p.config,p.limits,p.cbf);
    auto result=solver.replay(p);require(bool(result),result.message.c_str());
    Eigen::MatrixXd dq(n,n),dv(n,n),da(n,n),g=Eigen::MatrixXd::Identity(n,n);
    Eigen::VectorXd fq(n),fv(n),fa(n),rq(n),rv(n),ra(n),free_residual(n);
    for(int k=0;k<n;++k)
    {
        const double t=(k+1)*dt;
        fq[k]=.2+.1*t-.1*t*t;fv[k]=.1-.2*t;fa[k]=-.2;
        rq[k]=p.reference[k].position[0];rv[k]=p.reference[k].velocity[0];ra[k]=.8;
        free_residual[k]=ka*(-.2)+kv*(.1-.2*k*dt);
        for(int u=0;u<n;++u)
        {
            double q=0,v=0,a=0;
            for(int s=0;s<=k;++s)
            {
                const double j=s==u?1.:0.;
                q+=v*dt+a*dt*dt/2+j*dt*dt*dt/6;v+=a*dt+j*dt*dt/2;a+=j*dt;
            }
            dq(k,u)=q;dv(k,u)=v;da(k,u)=a;
        }
        if(k>0)g.row(k)+=ka*da.row(k-1)+kv*dv.row(k-1);
    }
    const double wv=2*dt*dt,wa=.5*dt*dt,wj=.2*dt*dt;
    Eigen::MatrixXd h=20*dq.transpose()*dq+wv*dv.transpose()*dv+wa*da.transpose()*da+
        wj*Eigen::MatrixXd::Identity(n,n)+weight*g.transpose()*g;
    Eigen::VectorXd linear=20*dq.transpose()*(fq-rq)+wv*dv.transpose()*(fv-rv)+wa*da.transpose()*(fa-ra)+
        weight*g.transpose()*free_residual;
    Eigen::VectorXd optimum=-h.ldlt().solve(linear);
    double value=0,previous_v=.1,previous_a=-.2;
    for(int k=0;k<n;++k)
    {
        const auto& r=result.value;
        const double j=r.predicted_jerks[k][0],q=r.predicted_knots[k][0],
            v=r.predicted_velocities[k][0],a=r.predicted_accelerations[k][0];
        require(std::abs(j-optimum[k])<2e-5,"cross-cost OCP-QP differs from independent dense optimum");
        value+=20*std::pow(q-rq[k],2)+wv*std::pow(v-rv[k],2)+wa*std::pow(a-ra[k],2)+wj*j*j+
            weight*std::pow(j+ka*previous_a+kv*previous_v,2);
        previous_v=v;previous_a=a;
    }
    require(std::abs(value-result.value.objective_value)<1e-9,"native objective omits or misindexes damping");
}

int main()
{
    try
    {
        int comparisons=0;
        for(double weight:{0.,.0001,.001,.01,.1})
            for(double shift:{0.,.4})
                for(bool hints:{false,true}) {check(weight,20,100,shift,hints);++comparisons;}
        check(.001,10,25,.4,true);++comparisons;
        require(!experiment::currentDampingFeedbackCost().enabled(),"scope leaked");
        for(double invalid:{-1.,std::numeric_limits<double>::quiet_NaN(),std::numeric_limits<double>::infinity()})
            for(int component=0;component<3;++component)
            {
                experiment::DampingFeedbackCost d{.001,20,100};
                if(component==0)d.weight=invalid;
                else if(component==1)d.acceleration_gain=invalid;
                else d.velocity_gain=invalid;
                bool rejected=false;
                try {experiment::DampingFeedbackCostScope scope(d);}catch(const std::invalid_argument&){rejected=true;}
                require(rejected,"invalid damping parameter accepted");
            }
        std::cout<<comparisons<<" dense/OCP cross-cost comparisons and scope/invalid-input checks passed\n";
    }
    catch(const std::exception& e) {std::cerr<<e.what()<<'\n';return 1;}
}

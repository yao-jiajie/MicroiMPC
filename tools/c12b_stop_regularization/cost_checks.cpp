#include "absolute_derivative_cost.h"
#include <microi_mpc/mpc/hpipm_solver.h>
#include <Eigen/Dense>
#include <iostream>
#include <limits>

using namespace microi_mpc;
void require(bool good,const char* message) { if(!good)throw std::runtime_error(message); }

void check(double lv,double la)
{
    experiment::AbsoluteDerivativeCostScope scope({lv,la});
    mpc::HpipmReplayProblem p;
    p.config.qp_backend=mpc::QpBackend::kHpipm;p.config.reference_mode=mpc::ReferenceMode::kPSF;
    p.config.horizon=8;p.config.dt=.1;p.config.max_solver_iterations=100;
    p.config.solver_eps_abs=p.config.solver_eps_rel=1e-10;
    p.config.weight_tracking=20;p.config.weight_track_velocity=2;
    p.config.weight_track_acceleration=.5;p.config.weight_track_jerk=.2;
    p.limits.dof=1;p.limits.position_min[0]=-100;p.limits.position_max[0]=100;
    p.limits.velocity_max[0]=p.limits.acceleration_max[0]=p.limits.jerk_max[0]=100;
    p.cbf.enabled=p.cbf.prediction.enabled=true;p.cbf.max_rows=1;p.cbf.prediction.segment_samples=1;
    p.position[0]=.2;p.velocity[0]=.1;p.acceleration[0]=-.2;
    p.timed_reference=true;p.trust_region_rad=50;
    const int n=p.config.horizon;const double dt=p.config.dt;
    p.geometry.resize(n);p.normalized_seed.resize(n);
    for(int k=0;k<n;++k)
    {
        reference::NominalState r;double t=(k+1)*dt;
        r.position[0]=.2+.3*t+.4*t*t;r.velocity[0]=.3+.8*t;r.acceleration[0]=.8;
        p.reference.push_back(r);p.geometry[k].anchor[0]=.2;
    }
    mpc::HpipmSolver solver(p.config,p.limits,p.cbf);
    auto result=solver.replay(p);require(bool(result),result.message.c_str());
    // Independent dense least-squares solution of the physical cost, including
    // the unchanged MIR cross terms. Bounds are deliberately inactive here.
    Eigen::MatrixXd dq(n,n),dv(n,n),da(n,n);
    Eigen::VectorXd fq(n),fv(n),fa(n),rq(n),rv(n),ra(n);
    for(int k=0;k<n;++k)
    {
        double t=(k+1)*dt;fq[k]=.2+.1*t-.1*t*t;fv[k]=.1-.2*t;fa[k]=-.2;
        rq[k]=p.reference[k].position[0];rv[k]=p.reference[k].velocity[0];ra[k]=.8;
        for(int u=0;u<n;++u)
        {
            double q=0,v=0,a=0;
            for(int s=0;s<=k;++s)
            {double j=s==u?1.:0.;q+=v*dt+a*dt*dt/2+j*dt*dt*dt/6;v+=a*dt+j*dt*dt/2;a+=j*dt;}
            dq(k,u)=q;dv(k,u)=v;da(k,u)=a;
        }
    }
    double wv=2*dt*dt,wa=.5*dt*dt,wj=.2*dt*dt;
    Eigen::MatrixXd h=20*dq.transpose()*dq+(wv+lv)*dv.transpose()*dv+(wa+la)*da.transpose()*da+
        wj*Eigen::MatrixXd::Identity(n,n);
    Eigen::VectorXd g=20*dq.transpose()*(fq-rq)+wv*dv.transpose()*(fv-rv)+wa*da.transpose()*(fa-ra)+
        lv*dv.transpose()*fv+la*da.transpose()*fa;
    Eigen::VectorXd optimum=-h.ldlt().solve(g);
    double value=0;
    for(int k=0;k<n;++k)
    {
        const auto& r=result.value;double j=r.predicted_jerks[k][0],q=r.predicted_knots[k][0],
            v=r.predicted_velocities[k][0],a=r.predicted_accelerations[k][0];
        require(std::abs(j-optimum[k])<2e-5,"OCP-QP differs from independent dense minimizer");
        value+=20*std::pow(q-rq[k],2)+wv*std::pow(v-rv[k],2)+wa*std::pow(a-ra[k],2)+
            wj*j*j+lv*v*v+la*a*a;
    }
    require(std::abs(value-result.value.objective_value)<1e-9,"reported objective omits physical regularization");
}

int main()
{
    try
    {
        for(auto cost:{experiment::AbsoluteDerivativeCost{0,0},{.1,0},{0,.01},{.1,.01},{1,.1}})
            check(cost.velocity,cost.acceleration);
        require(!experiment::currentAbsoluteDerivativeCost().enabled(),"scope leaked");
        for(double invalid:{-1.,std::numeric_limits<double>::quiet_NaN(),std::numeric_limits<double>::infinity()})
        {
            bool rejected=false;
            try {experiment::AbsoluteDerivativeCostScope scope({invalid,0});}catch(const std::invalid_argument&){rejected=true;}
            require(rejected,"invalid regularization accepted");
        }
        std::cout<<"Five dense/OCP cost comparisons and scope/invalid-input checks passed\n";
    }
    catch(const std::exception& e) {std::cerr<<e.what()<<'\n';return 1;}
}

#include <gtest/gtest.h>
#include <cmath>
#include <random>
#include <atomic>
#include <thread>
#include <mutex>
#include "microi_mpc/estimation/servo_feedback.h"
#include "microi_mpc/mpc/feedback_mpc_solver.h"
#include "microi_mpc/safety/analytic_limits.h"
#include "../src/mpc/feedback_lqr.h"
#include "../src/mpc/feedback_row_pack.h"

using namespace microi_mpc;

TEST(JointLqr, CachedThreeStateDirectionsAndReferencesMatchIndependentCondensedQuadratics)
{
    std::mt19937 random(713);
    std::normal_distribution<double> normal;
    for(int count:{1,8,32}) for(double scale:{1.,60.,100.}) for(double input_weight:{0.,.01})
    {
        constexpr double dt=.016;
        Eigen::Matrix3d a=Eigen::Matrix3d::Identity();a(0,1)=dt;a(0,2)=dt*dt/2;a(1,2)=dt;
        const Eigen::Vector3d b(scale*dt*dt*dt/6,scale*dt*dt/2,scale*dt);
        std::vector<Eigen::Matrix3d> q(count+1,Eigen::Matrix3d::Identity());q[0].setZero();q.back()*=3;
        mpc::detail::JointLqrCurvature curvature;
        curvature.initialize(count,a,b,[&](int k){return q[k];},[&](int){return input_weight;});
        Eigen::MatrixXd h=Eigen::MatrixXd::Identity(count,count)*input_weight;
        std::vector<Eigen::MatrixXd> response(count+1,Eigen::MatrixXd::Zero(3,count));
        for(int k=1;k<=count;++k)
        {
            for(int t=0;t<k;++t)
            {
                const double m=k-t;
                response[k](0,t)=scale*std::pow(dt,3)*(3*m*m-3*m+1)/6;
                response[k](1,t)=scale*dt*dt*(2*m-1)/2;
                response[k](2,t)=scale*dt;
            }
            h.noalias()+=response[k].transpose()*q[k]*response[k];
        }
        Eigen::LDLT<Eigen::MatrixXd> factor(h);
        for(int round=0;round<3;++round)
        {
            std::vector<Eigen::Vector3d> linear(count+1,Eigen::Vector3d::Zero());
            Eigen::VectorXd r(count),g(count),actual(count),inverse(count);
            for(int k=0;k<count;++k){r[k]=normal(random);g[k]=normal(random);}
            Eigen::VectorXd condensed=r;
            for(int k=1;k<=count;++k)
            {
                for(int j=0;j<3;++j)linear[k][j]=normal(random);
                condensed.noalias()+=response[k].transpose()*linear[k];
            }
            bool clipped=false;
            ASSERT_TRUE(curvature.solve([&](int k){return linear[k];},[&](int k){return r[k];},
                [&](int k,double u){actual[k]=u;},clipped,false));
            const Eigen::VectorXd expected=factor.solve(-condensed);
            EXPECT_LE((actual-expected).norm(),1e-7*(1+expected.norm()));
            EXPECT_LE((h*actual+condensed).norm(),1e-7*(1+condensed.norm()));
            ASSERT_TRUE(curvature.solve([](int)->Eigen::Vector3d{return Eigen::Vector3d::Zero();},
                [&](int k){return -g[k];},[&](int k,double u){inverse[k]=u;},clipped,false));
            EXPECT_LE((h*inverse-g).norm(),1e-7*(1+g.norm()));
            EXPECT_GT(g.dot(inverse),0);EXPECT_FALSE(clipped);
        }
    }
}

TEST(JointLqr, SingularCurvatureCannotPublishAnUnverifiedDirection)
{
    mpc::detail::JointLqrCurvature curvature;
    curvature.initialize(3,Eigen::Matrix3d::Identity(),Eigen::Vector3d::Ones(),
        [](int)->Eigen::Matrix3d{return Eigen::Matrix3d::Zero();},[](int){return 0.;});
    bool clipped=false;int published=0;
    EXPECT_FALSE(curvature.solve([](int)->Eigen::Vector3d{return Eigen::Vector3d::Ones();},
        [](int){return 1.;},[&](int,double){++published;},clipped,false));
    EXPECT_EQ(published,0);
}

TEST(FeedbackMpc, PoseRowPackingRetainsNativeCoefficientsAndAdjacentRows)
{
    std::mt19937 random(92);
    std::normal_distribution<double> normal;
    for(int axes:{1,6,12}) for(int rows:{1,37}) for(bool state_present:{false,true})
    {
        std::vector<double> gradients(axes),native_scale(4*axes),jerks(axes);
        std::array<double,4> state;
        for(auto& x:gradients)x=normal(random);
        for(auto& x:native_scale)x=std::abs(normal(random))+.001;
        for(auto& x:jerks)x=std::abs(normal(random))+1;
        for(auto& x:state)x=normal(random);
        state[3]=0;
        const double input=.000003,scale=100;
        const int selected=rows/2;
        std::vector<double> c(4*axes*rows,123),d(axes*rows,123);
        mpc::detail::packFeedbackPoseRow(axes,rows,selected,gradients.data(),state,input,
            native_scale.data(),jerks.data(),scale,state_present ? c.data() : nullptr,d.data());
        for(int column=0;column<4*axes;++column) for(int row=0;row<rows;++row)
        {
            const double expected=state_present && row==selected ?
                (gradients[column%axes]*state[column/axes])*native_scale[column]*scale : 123;
            EXPECT_DOUBLE_EQ(c[column*rows+row],expected);
        }
        for(int column=0;column<axes;++column) for(int row=0;row<rows;++row)
        {
            const double expected=row==selected ? gradients[column]*(input*jerks[column])*scale : 123;
            EXPECT_DOUBLE_EQ(d[column*rows+row],expected);
        }
    }
}

TEST(FeedbackMpc, CachedRiccatiCurvatureMatchesFreshPassForChangingLinearTerms)
{
    using M=Eigen::Matrix4d;
    using V=Eigen::Vector4d;
    M a=M::Identity();
    a(0,1)=.2; a(1,2)=.1; a(3,0)=.1; a(3,3)=.8;
    V b; b<<.02,.05,.1,.001;
    std::mt19937 random(93);
    std::normal_distribution<double> normal;
    for(const int count:{1,8,32})
    {
        std::vector<M> costs(count+1,M::Identity());
        costs[0].setZero();
        costs.back()*=3;
        std::vector<double> input_cost(count,.01);
        mpc::detail::FeedbackLqrCurvature cached;
        cached.initialize(count,a,b,[&](int k){return costs[k];},[&](int k){return input_cost[k];});
        for(int round=0;round<6;++round)
        {
            std::vector<V> linear(count+1,V::Zero());
            std::vector<double> input_linear(count), expected(count), actual(count), affine(count);
            for(int k=1;k<=count;++k) for(int r=0;r<4;++r) linear[k][r]=normal(random);
            for(auto& value:input_linear) value=.01*normal(random);
            M p=costs.back();
            V l=linear.back();
            std::vector<Eigen::RowVector4d> gains(count);
            for(int k=count-1;k>=0;--k)
            {
                const double g=input_cost[k]+b.dot(p*b);
                const Eigen::RowVector4d cross=b.transpose()*p*a;
                const double rhs=input_linear[k]+b.dot(l);
                gains[k]=-cross/g;
                affine[k]=-rhs/g;
                l=(linear[k]+a.transpose()*l-cross.transpose()*(rhs/g)).eval();
                p=(costs[k]+a.transpose()*p*a-cross.transpose()*cross/g).eval();
                p=(.5*(p+p.transpose())).eval();
            }
            V x=V::Zero();
            bool expected_clipped=false, actual_clipped=false;
            for(int k=0;k<count;++k)
            {
                const double raw=gains[k].dot(x)+affine[k];
                expected_clipped|=std::abs(raw)>1;
                expected[k]=std::clamp(raw,-1.0,1.0);
                x=(a*x+b*expected[k]).eval();
            }
            ASSERT_TRUE(cached.solve([&](int k){return linear[k];},[&](int k){return input_linear[k];},
                                    [&](int k,double u){actual[k]=u;},actual_clipped));
            EXPECT_EQ(expected_clipped,actual_clipped);
            for(int k=0;k<count;++k) EXPECT_DOUBLE_EQ(expected[k],actual[k]);
        }
    }
    mpc::detail::FeedbackLqrCurvature invalid;
    invalid.initialize(2,M::Identity(),V::Zero(),[](int){return M::Zero().eval();},[](int){return 0.;});
    bool clipped=false;
    EXPECT_FALSE(invalid.solve([](int){return V::Zero().eval();},[](int){return 0.;},[](int,double){},clipped));
}

TEST(FeedbackMpc, UnclippedRiccatiDirectionSolvesTheCondensedHessianSystem)
{
    using M=Eigen::Matrix4d;
    using V=Eigen::Vector4d;
    const double t=.016,tau=.008,decay=std::exp(-t/tau),one=-std::expm1(-t/tau);
    const double m1=t-tau*one,m2=t*t/2-tau*t+tau*tau*one;
    const double m3=t*t*t/6-tau*t*t/2+tau*tau*t-tau*tau*tau*one;
    M a=M::Identity();a(0,1)=1;a(0,2)=.5;a(1,2)=1;
    a.row(3)<<one,m1/t,m2/(t*t),decay;
    M q=M::Zero();q(3,3)=40;
    const double wv=4*t*t/(tau*tau);
    q(0,0)+=wv;q(3,3)+=wv;q(0,3)-=wv;q(3,0)-=wv;q(2,2)=1/(t*t);
    std::mt19937 random(94);std::normal_distribution<double> normal;
    for(int count:{1,8,32}) for(double jerk:{2.,70.,1000.})
    {
        V b;b<<t*t*t/6,t*t*t/2,t*t*t,m3;b*=jerk;
        const double r=2e-12*jerk*jerk;
        mpc::detail::FeedbackLqrCurvature recursion;
        recursion.initialize(count,a,b,[&](int k){return k ? q : M::Zero().eval();},[&](int){return r;});
        Eigen::MatrixXd response=Eigen::MatrixXd::Zero(4,count),h=Eigen::MatrixXd::Zero(count,count);
        for(int k=0;k<count;++k)
        {
            response=(a*response).eval();response.col(k)+=b;
            h.noalias()+=response.transpose()*q*response;
            h(k,k)+=r;
        }
        for(int trial=0;trial<4;++trial)
        {
            Eigen::VectorXd gradient(count),direction(count);
            for(int k=0;k<count;++k)gradient[k]=normal(random);
            bool clipped=false;
            ASSERT_TRUE(recursion.solve([](int){return V::Zero().eval();},
                [&](int k){return -gradient[k];},[&](int k,double u){direction[k]=u;},clipped,false));
            EXPECT_FALSE(clipped);
            const Eigen::VectorXd expected=h.ldlt().solve(gradient);
            EXPECT_LT((h*direction-gradient).lpNorm<Eigen::Infinity>(),1e-7*std::max(1.,gradient.lpNorm<Eigen::Infinity>()));
            EXPECT_LT((direction-expected).norm(),1e-7*std::max(1.,expected.norm()));
            EXPECT_GT(gradient.dot(direction),0);
        }
    }
}

TEST(ServoFeedback, ExactCubicResponseAgreesWithIndependentRk4)
{
    const double tau = .008, T = .016, q = .2, v = .3, a = -.4, j = 7;
    double z = .19;
    const int steps = 1600;
    const double h = T / steps;
    auto rhs = [&](double t, double value) { return (q + v * t + a * t * t / 2 + j * t * t * t / 6 - value) / tau; };
    for (int i = 0; i < steps; ++i)
    {
        double t = i * h, k1 = rhs(t, z), k2 = rhs(t + h / 2, z + h * k1 / 2), k3 = rhs(t + h / 2, z + h * k2 / 2),
               k4 = rhs(t + h, z + h * k3);
        z += h * (k1 + 2 * k2 + 2 * k3 + k4) / 6;
    }
    EXPECT_NEAR(estimation::servoCubic(.19, q, v, a, j, T, tau), z, 1e-13);
}

TEST(ServoFeedback, HistoryPreservesTimestampZeroAndCubicContinuity)
{
    estimation::AnalyticCommandHistory history(1);
    estimation::AnalyticCommandSegment hold;
    hold.duration_s = .015;
    ASSERT_TRUE(history.append(hold));
    hold.begin_s = .015;
    hold.duration_s = .016;
    ASSERT_TRUE(history.append(hold));
    estimation::AnalyticCommandSegment move;
    move.begin_s = .031;
    move.duration_s = .016;
    move.jerk[0] = 2;
    ASSERT_TRUE(history.append(move));
    auto q = history.at(.032);
    ASSERT_TRUE(q);
    EXPECT_NEAR(q.value.q[0], 2 * std::pow(.001, 3) / 6, 1e-18);
    EXPECT_FALSE(history.at(-.001));
    EXPECT_FALSE(history.at(.048));
    move.begin_s = .047;
    EXPECT_FALSE(history.append(move));
}

TEST(ServoFeedback, ObservesBiasWithoutReplacingCommandAndPredictsQueuedPrefix)
{
    estimation::ServoFeedbackConfig config;
    config.model_id = "test";
    estimation::AnalyticCommandHistory history(1);
    estimation::AnalyticCommandSegment segment;
    segment.duration_s = .2;
    segment.jerk[0] = 2;
    ASSERT_TRUE(history.append(segment));
    estimation::ServoFeedbackObserver observer(config, 1, {});
    for (int i = 0; i <= 100; ++i)
    {
        const double t = i * .001;
        auto command = history.at(t);
        ASSERT_TRUE(command);
        transport::JointFeedback sample;
        sample.time_stamp = transport::secondsToTrajTime(t);
        const double z = estimation::servoCubic(0, 0, 0, 0, 2, t, .008);
        sample.position[0] = z + .003;
        sample.velocity[0] = (command.value.q[0] - z) / .008;
        sample.has_velocity = true;
        auto result = observer.update(sample, history);
        ASSERT_TRUE(result) << result.message;
    }
    auto snapshot = observer.atTail(history, .003);
    ASSERT_TRUE(snapshot) << snapshot.message;
    EXPECT_NEAR(snapshot.value.bias[0], .003, 1e-6);
    EXPECT_NEAR(snapshot.value.position[0], estimation::servoCubic(0, 0, 0, 0, 2, .2, .008) + .003, 1e-6);
    EXPECT_GT(snapshot.value.fixed_prefix.size(), 90u);
    EXPECT_NEAR(history.at(.2).value.q[0], 2 * std::pow(.2, 3) / 6, 1e-15);
    EXPECT_FALSE(observer.atTail(history, .051));
}

TEST(ServoFeedback, InvalidObservationDoesNotMutateEstimator)
{
    estimation::ServoFeedbackConfig config;
    estimation::AnalyticCommandHistory history(1);
    estimation::AnalyticCommandSegment s;
    s.duration_s = .1;
    ASSERT_TRUE(history.append(s));
    estimation::ServoFeedbackObserver observer(config, 1, {});
    transport::JointFeedback sample;
    sample.time_stamp = transport::secondsToTrajTime(.001);
    ASSERT_TRUE(observer.update(sample, history));
    const auto updates = observer.updates();
    EXPECT_FALSE(observer.update(sample, history));
    sample.time_stamp = transport::secondsToTrajTime(.002);
    sample.position[0] = NAN;
    EXPECT_FALSE(observer.update(sample, history));
    EXPECT_EQ(observer.updates(), updates);
    sample.position[0] = 1;
    EXPECT_FALSE(observer.update(sample, history));
    EXPECT_EQ(observer.updates(), updates);
}

TEST(ServoFeedback, CalibratedVelocityAndBiasNoiseDoNotCreateFalseMotionAtRest)
{
    estimation::ServoFeedbackConfig config;
    config.velocity_noise_rad_s = .0001;
    config.bias_walk_rad_sqrt_s = .000001;
    estimation::AnalyticCommandHistory history(1);
    estimation::AnalyticCommandSegment s;
    s.duration_s = .5;
    ASSERT_TRUE(history.append(s));
    estimation::ServoFeedbackObserver observer(config, 1, {});
    std::mt19937 random(7);
    std::normal_distribution<double> noise(0, .00001);
    for (int i = 1; i <= 500; ++i)
    {
        transport::JointFeedback sample;
        sample.time_stamp = transport::secondsToTrajTime(i * .001);
        sample.position[0] = noise(random);
        sample.has_velocity = true;
        ASSERT_TRUE(observer.update(sample, history));
    }
    auto state = observer.atTail(history, .001);
    ASSERT_TRUE(state) << state.message;
    EXPECT_LT(std::abs(state.value.velocity[0]), .00001);
    EXPECT_LT(std::abs(state.value.bias[0]), .000005);
}

namespace
{
    robot_model::JointLimit limits()
    {
        robot_model::JointLimit l;
        l.dof = 1;
        l.position_min[0] = -10;
        l.position_max[0] = 10;
        l.velocity_max[0] = 10;
        l.acceleration_max[0] = 10;
        l.jerk_max[0] = 2;
        return l;
    }
    reference::ReferenceBuffer makeReference(double goal, int n)
    {
        reference::ReferenceBuffer result;
        std::vector<reference::NominalState> states(n);
        for (auto& s : states) s.position[0] = goal;
        result.setStateReference(std::move(states));
        return result;
    }
}  // namespace

TEST(FeedbackMpc, ActualStateChangesJerkWithSameCommandAndReference)
{
    mpc::MpcConfig c;
    c.horizon = 6;
    c.dt = .1;
    c.weight_tracking = 20;
    c.weight_track_velocity = 2;
    c.weight_track_acceleration = .5;
    estimation::ServoFeedbackConfig f;
    f.time_constant_s = .08;
    f.geometry_margin_m = 0;
    mpc::FeedbackMpcSolver solver(c, limits(), f, 1, 1);
    estimation::ServoPredictionState a;
    a.valid = true;
    auto ref = makeReference(0, c.horizon);
    auto anchor = solver.rollout({}, a, {});
    auto baseline = solver.solve({}, a, ref, 0, anchor, {}, 1);
    ASSERT_TRUE(baseline) << baseline.message;
    a.internal_position[0] = a.position[0] = .01;
    anchor = solver.rollout({}, a, {});
    auto changed = solver.solve({}, a, ref, 0, anchor, {}, 1);
    ASSERT_TRUE(changed) << changed.message;
    EXPECT_NEAR(baseline.value.command.next_jerk[0], 0, 1e-8);
    EXPECT_LT(changed.value.command.next_jerk[0], -.001);
    EXPECT_NEAR(changed.value.command.next_command[0], changed.value.command.next_jerk[0] * std::pow(c.dt, 3) / 6,
                1e-12);
}

TEST(FeedbackMpc, IndependentStageAssemblyMatchesSerialAndRejectsIncompleteExecutors)
{
    auto l=limits();l.dof=2;
    for(int j=0;j<2;++j)
    {l.position_min[j]=-2;l.position_max[j]=2;l.velocity_max[j]=2;l.acceleration_max[j]=2;l.jerk_max[j]=20;}
    mpc::MpcConfig c;c.horizon=8;c.dt=.016;c.weight_tracking=20;
    c.hpipm_state_scaling=true;c.hpipm_constraint_generation=true;c.hpipm_constraint_margin_m=0;
    estimation::ServoFeedbackConfig f;f.geometry_margin_m=0;f.qp_factored_geometry=true;
    f.qp_lqr_seed=true;f.qp_warm_start=true;
    estimation::ServoPredictionState state;state.valid=true;
    auto ref=makeReference(.1,c.horizon);
    mpc::FeedbackGeometrySample sample;sample.stage=7;sample.offset_s=c.dt;sample.actual=true;
    cbf::CbfRow row;row.active=true;row.h=.00001;row.grad[0]=-1;row.grad[1]=.2;
    sample.geometry.rows={row};
    mpc::FeedbackMpcSolver serial(c,l,f,1,1);
    const auto anchor=serial.rollout({},state,{});
    const auto expected=serial.solve({},state,ref,0,anchor,{sample},1);
    ASSERT_TRUE(expected)<<expected.message;
    f.qp_parallel_rows=true;
    for(bool concurrent:{false,true})
    {
        mpc::FeedbackMpcSolver solver(c,l,f,1,1);
        std::size_t dispatches=0;
        solver.setStageExecutor([&](std::size_t count,const mpc::FeedbackStageTask& task)
        {
            ++dispatches;
            if(!concurrent) {for(std::size_t i=count;i-->0;)task(i);return;}
            std::atomic<std::size_t> next{0};std::exception_ptr error;std::mutex mutex;
            const auto work=[&]
            {
                for(auto i=next.fetch_add(1);i<count;i=next.fetch_add(1))
                    try {task(i);} catch(...) {std::lock_guard<std::mutex> lock(mutex);error=std::current_exception();}
            };
            std::thread background(work);work();background.join();
            if(error)std::rethrow_exception(error);
        });
        const auto result=solver.solve({},state,ref,0,anchor,{sample},1);
        ASSERT_TRUE(result)<<result.message;
        EXPECT_GT(dispatches,0u);
        EXPECT_TRUE(solver.validateProposal({},state,result.value));
        EXPECT_GT(solver.diagnostics().parallel_row_batches,0);
        for(int k=0;k<c.horizon;++k)for(int j=0;j<l.dof;++j)
            EXPECT_DOUBLE_EQ(result.value.command.predicted_jerks[k][j],expected.value.command.predicted_jerks[k][j]);
    }
    for(int bad:{0,1,2,3})
    {
        mpc::FeedbackMpcSolver solver(c,l,f,1,1);
        if(bad)solver.setStageExecutor([bad](std::size_t count,const mpc::FeedbackStageTask& task)
        {
            if(bad==1)for(std::size_t i=0;i+1<count;++i)task(i);
            if(bad==2){task(0);task(0);}
            if(bad==3){task(0);throw std::runtime_error("test executor exception");}
        });
        EXPECT_FALSE(solver.solve({},state,ref,0,anchor,{sample},1));
    }
}

TEST(FeedbackMpc, DenseExecutionGridAndTailKeepTheirCompleteStageRowsAcrossNativeViews)
{
    for(bool factored:{false,true}) for(int condensed:{0,2})
    {
        mpc::MpcConfig c; c.horizon=4; c.dt=.016; c.weight_tracking=20;
        c.hpipm_state_scaling=true; c.hpipm_constraint_generation=false;
        estimation::ServoFeedbackConfig f;
        f.geometry_margin_m=0; f.execution_segment_samples=16;
        f.qp_factored_geometry=factored; f.qp_condensed_horizon=condensed;
        mpc::FeedbackMpcSolver solver(c,limits(),f,4,2);
        estimation::ServoPredictionState state; state.valid=true;
        auto ref=makeReference(.00001,c.horizon);
        auto anchor=solver.rollout({},state,{});
        std::vector<mpc::FeedbackGeometrySample> geometry;
        for(int k=0;k<c.horizon;++k)
        {
            const int count=k==0 ? 16 : 4;
            for(int sample=1;sample<=count;++sample) for(bool actual:{false,true})
            {
                mpc::FeedbackGeometrySample point;
                point.stage=k; point.offset_s=c.dt*sample/count; point.actual=actual;
                for(int sign:{-1,1})
                {
                    cbf::CbfRow row; row.active=true; row.grad[0]=sign;
                    row.h=.0001; point.geometry.rows.push_back(row);
                }
                geometry.push_back(std::move(point));
            }
        }
        auto result=solver.solve({},state,ref,0,anchor,geometry,1);
        ASSERT_TRUE(result)<<result.message;
        EXPECT_TRUE(solver.validateProposal({},state,result.value));
        // Rebuild a different native view, then restore every original row.
        auto reduced=geometry; reduced.resize(32);
        ASSERT_TRUE(solver.solve({},state,ref,0,anchor,reduced,1));
        result=solver.solve({},state,ref,0,anchor,geometry,1);
        ASSERT_TRUE(result)<<result.message;
        EXPECT_TRUE(solver.validateProposal({},state,result.value));
        auto overflow=geometry;
        for(auto point:geometry) if(point.stage==1)
        { overflow.push_back(std::move(point)); break; }
        EXPECT_FALSE(solver.solve({},state,ref,0,anchor,overflow,1));
    }
}

TEST(FeedbackMpc, FeasibleCheckpointRestoresInfeasibleAnchorBeforeCostComparison)
{
    mpc::MpcConfig config;
    config.horizon = 4; config.dt = .1;
    config.weight_tracking = 20;
    config.hpipm_primal_polish_iterations = 32;
    int baseline_iterations = 0;
    for(bool allow_restoration : {false, true})
    {
        estimation::ServoFeedbackConfig feedback;
        feedback.qp_warm_start = true;
        feedback.qp_primal_check_after = 2;
        feedback.qp_geometry_row_scale = 1000;
        feedback.qp_feasibility_proposals = allow_restoration;
        mpc::FeedbackMpcSolver solver(config, limits(), feedback, 1, 1);
        estimation::ServoPredictionState state; state.valid = true;
        const auto anchor = solver.rollout({},state,{});
        const auto reference = makeReference(0,config.horizon);
        EXPECT_EQ(solver.objective(anchor,state,reference,0),0);
        mpc::FeedbackGeometrySample sample;
        sample.offset_s = config.dt;
        cbf::CbfRow row; row.active = true; row.grad[0] = 1;
        row.h = -.0001; row.pair_key = "restoration_lower_wall";
        sample.geometry.rows = {row};
        const auto result = solver.solve({},state,reference,0,anchor,{sample},1);
        ASSERT_TRUE(result) << result.message;
        EXPECT_TRUE(solver.validateProposal({},state,result.value));
        // Every feasible point costs more than the zero-cost infeasible seed.
        EXPECT_GT(solver.objective(result.value,state,reference,0),0);
        EXPECT_GE(result.value.command.predicted_knots.front()[0],.0001-1e-8);
        const auto diagnostics = solver.diagnostics();
        if(allow_restoration)
        {
            EXPECT_GT(diagnostics.infeasible_anchor_proposals,0);
            EXPECT_GT(diagnostics.primal_early_stops,0);
            EXPECT_LT(result.value.command.solver_iterations,feedback.maximum_qp_iterations);
            EXPECT_LT(result.value.command.solver_iterations,baseline_iterations);
            EXPECT_FALSE(result.value.command.solver_converged);
        }
        else
        {
            EXPECT_EQ(diagnostics.infeasible_anchor_proposals,0);
            EXPECT_EQ(diagnostics.primal_early_stops,0);
            baseline_iterations = result.value.command.solver_iterations;
            EXPECT_GT(baseline_iterations,feedback.qp_primal_check_after);
            EXPECT_TRUE(result.value.command.solver_converged || baseline_iterations == feedback.maximum_qp_iterations);
        }
    }
}

TEST(FeedbackMpc, EightOriginalRowHintsAvoidAFullScanRefinement)
{
    mpc::MpcConfig config; config.horizon = 1; config.dt = .1;
    config.weight_tracking = 1000; config.weight_jerk = 1e-6;
    config.weight_track_velocity = config.weight_track_acceleration = 0;
    config.weight_terminal_velocity = config.weight_terminal_acceleration = 0;
    config.hpipm_constraint_generation = true; config.hpipm_constraint_margin_m = 0;
    estimation::ServoFeedbackConfig feedback; feedback.qp_lqr_seed = true;
    feedback.qp_geometry_row_scale = 10000;
    estimation::ServoPredictionState state; state.valid = true;
    const auto ref = makeReference(1,config.horizon);
    mpc::FeedbackGeometrySample sample; sample.offset_s = config.dt;
    const double maximum_position = 2*std::pow(config.dt,3)/6;
    for(int i=0;i<8;++i)
    {
        cbf::CbfRow row; row.active = true; row.grad[0] = -std::ldexp(1.,-i);
        row.h = (0.8-0.1*i)*maximum_position*(-row.grad[0]);
        row.pair_key = "hint_"+std::to_string(i); sample.geometry.rows.push_back(row);
    }
    for(bool hint : {false,true})
    {
        config.hpipm_lqr_row_hint = hint;
        mpc::FeedbackMpcSolver solver(config,limits(),feedback,1,8);
        const auto anchor = solver.rollout({},state,{});
        const auto result = solver.solve({},state,ref,0,anchor,{sample},1);
        ASSERT_TRUE(result) << result.message;
        EXPECT_TRUE(solver.validateProposal({},state,result.value));
        EXPECT_LE(result.value.command.predicted_knots.front()[0],.1*maximum_position+1e-8);
        if(hint)
        {
            EXPECT_EQ(solver.diagnostics().constraint_refinements,0);
            EXPECT_GE(solver.diagnostics().selected_rows,8);
        }
        else EXPECT_GT(solver.diagnostics().constraint_refinements,0);
    }
}

TEST(FeedbackMpc, JointMetricSeedRepairHandlesCoupledPlanesAndDuplicateRows)
{
    auto l=limits(); l.dof=2;
    for(int j=0;j<2;++j)
    { l.position_min[j]=-2; l.position_max[j]=2; l.velocity_max[j]=2; l.acceleration_max[j]=2; l.jerk_max[j]=2; }
    mpc::MpcConfig config; config.horizon=1; config.dt=.2;
    config.weight_tracking=20;
    for(bool riccati : {false,true}) for(bool joint : {false,true})
    {
        estimation::ServoFeedbackConfig feedback;
        feedback.qp_joint_row_repair=joint;
        feedback.qp_riccati_metric=riccati;
        feedback.qp_seed_repair_budget=8;
        feedback.qp_warm_start=true; feedback.qp_primal_check_after=2;
        feedback.qp_feasibility_proposals=true;
        mpc::FeedbackMpcSolver solver(config,l,feedback,1,3);
        estimation::ServoPredictionState state; state.valid=true;
        const auto anchor=solver.rollout({},state,{});
        mpc::FeedbackGeometrySample sample; sample.offset_s=config.dt;
        cbf::CbfRow a; a.active=true; a.h=-.0001; a.grad[0]=1; a.pair_key="lower";
        cbf::CbfRow b=a; b.h=.00005; b.grad[0]=-1; b.grad[1]=.05; b.pair_key="coupled";
        cbf::CbfRow duplicate=a; duplicate.h*=2; duplicate.grad[0]*=2; duplicate.pair_key="scaled_duplicate";
        sample.geometry.rows={a,b,duplicate};
        const auto result=solver.solve({},state,makeReference(0,1),0,anchor,{sample},1);
        ASSERT_TRUE(result) << result.message;
        EXPECT_TRUE(solver.validateProposal({},state,result.value));
        const auto& q=result.value.command.predicted_knots.front();
        EXPECT_GE(q[0],.0001-1e-7);
        EXPECT_GE(-q[0]+.05*q[1],-.00005-1e-7);
        if(riccati)
        {
            EXPECT_GT(solver.diagnostics().metric_riccati_directions,0);
            EXPECT_EQ(solver.diagnostics().metric_dense_directions,0);
        }
        else EXPECT_GT(solver.diagnostics().metric_dense_directions,0);
        if(joint)
        {
            EXPECT_EQ(solver.diagnostics().seed_repair_successes,1);
            EXPECT_EQ(solver.diagnostics().seed_repair_projections,2);
        }
        else EXPECT_EQ(solver.diagnostics().seed_repair_successes,0);
    }
}

TEST(FeedbackMpc, RestorationCheckpointRespectsKnownFeasibleIncumbentObjective)
{
    mpc::MpcConfig config;config.horizon=1;config.dt=.2;config.weight_tracking=20;
    double baseline_cost=0;
    for(bool guarded:{false,true})
    {
        estimation::ServoFeedbackConfig f;
        f.qp_joint_row_repair=true;f.qp_seed_repair_budget=8;
        f.qp_warm_start=true;f.qp_primal_check_after=2;f.qp_feasibility_proposals=true;
        f.merit_tail_clearance_reserve=guarded;f.qp_geometry_row_scale=1000;
        mpc::FeedbackMpcSolver solver(config,limits(),f,1,1);
        estimation::ServoPredictionState state;state.valid=true;
        const auto anchor=solver.rollout({},state,{});
        mpc::FeedbackGeometrySample sample;sample.offset_s=config.dt;
        cbf::CbfRow row;row.active=true;row.grad[0]=1;row.h=-.0001;row.pair_key="incumbent_bound";
        sample.geometry.rows={row};
        const auto reference=makeReference(0,1);
        const auto result=solver.solve({},state,reference,0,anchor,{sample},1);
        ASSERT_TRUE(result)<<result.message;
        EXPECT_TRUE(solver.validateProposal({},state,result.value));
        EXPECT_EQ(solver.diagnostics().seed_repair_successes,1);
        const double cost=solver.objective(result.value,state,reference,0);
        if(!guarded) baseline_cost=cost;
        else
        {
            // In this scalar problem H-metric projection is exactly the
            // boundary jerk 6*d/T^3, independently of the objective scale.
            std::vector<JointPosition> boundary(1);boundary[0][0]=6*.0001/std::pow(config.dt,3);
            const double incumbent=solver.objective(solver.rollout({},state,boundary),state,reference,0);
            EXPECT_LE(cost,incumbent+1.1e-8*std::max(1.,std::abs(incumbent)));
            EXPECT_LT(cost,baseline_cost);
        }
    }
}

TEST(FeedbackMpc, JointMetricRepairCannotAcceptInconsistentRowsOrInputBounds)
{
    for(bool conflict_with_input : {false,true})
    {
        mpc::MpcConfig config; config.horizon=1; config.dt=.1;
        config.hpipm_primal_polish_iterations=32;
        estimation::ServoFeedbackConfig feedback;
        feedback.qp_joint_row_repair=true; feedback.qp_seed_repair_budget=8;
        feedback.qp_primal_check_after=2; feedback.qp_feasibility_proposals=true;
        mpc::FeedbackMpcSolver solver(config,limits(),feedback,1,2);
        estimation::ServoPredictionState state; state.valid=true;
        const auto anchor=solver.rollout({},state,{});
        mpc::FeedbackGeometrySample sample; sample.offset_s=config.dt;
        cbf::CbfRow a; a.active=true; a.h=conflict_with_input ? -.001 : -.0001;
        a.grad[0]=1; a.pair_key="lower"; sample.geometry.rows={a};
        if(!conflict_with_input)
        { a.h=0; a.grad[0]=-1; a.pair_key="upper"; sample.geometry.rows.push_back(a); }
        const auto result=solver.solve({},state,makeReference(0,1),0,anchor,{sample},1);
        EXPECT_FALSE(result);
        EXPECT_EQ(solver.diagnostics().seed_repair_successes,0);
        EXPECT_LE(solver.diagnostics().seed_repair_projections,8);
        EXPECT_LE(solver.diagnostics().repair_projections,32);
        // No partial correction is written into the supplied command/anchor.
        EXPECT_EQ(anchor.command.next_command[0],0);
    }
}

TEST(FeedbackMpc, JointMetricSeedRepairIncludesAnActiveJerkBox)
{
    auto l=limits(); l.dof=2;
    for(int j=0;j<2;++j)
    { l.position_min[j]=-2; l.position_max[j]=2; l.velocity_max[j]=2; l.acceleration_max[j]=2; l.jerk_max[j]=2; }
    mpc::MpcConfig config; config.horizon=1; config.dt=.2;
    estimation::ServoFeedbackConfig feedback;
    feedback.qp_joint_row_repair=true; feedback.qp_seed_repair_budget=8;
    feedback.qp_primal_check_after=2; feedback.qp_feasibility_proposals=true;
    mpc::FeedbackMpcSolver solver(config,l,feedback,1,1);
    estimation::ServoPredictionState state; state.valid=true;
    const auto anchor=solver.rollout({},state,{});
    mpc::FeedbackGeometrySample sample; sample.offset_s=config.dt;
    cbf::CbfRow row; row.active=true; row.h=-.00275; row.grad[0]=1; row.grad[1]=.05;
    row.pair_key="coupled_at_input_box"; sample.geometry.rows={row};
    const auto result=solver.solve({},state,makeReference(0,1),0,anchor,{sample},1);
    ASSERT_TRUE(result) << result.message;
    EXPECT_EQ(solver.diagnostics().seed_repair_successes,1);
    EXPECT_EQ(solver.diagnostics().seed_repair_projections,2);
    EXPECT_TRUE(solver.validateProposal({},state,result.value));
    for(int j=0;j<2;++j) EXPECT_LE(std::abs(result.value.command.next_jerk[j]),l.jerk_max[j]);
    const auto& q=result.value.command.predicted_knots.front();
    EXPECT_GE(q[0]+.05*q[1],.00275-1e-7);
}

TEST(FeedbackMpc, JointMetricSeedRepairDropsAnUnnecessaryActivePlane)
{
    auto l=limits(); l.dof=2;
    for(int j=0;j<2;++j)
    { l.position_min[j]=-2; l.position_max[j]=2; l.velocity_max[j]=2; l.acceleration_max[j]=2; l.jerk_max[j]=2; }
    mpc::MpcConfig config; config.horizon=1; config.dt=.2;
    estimation::ServoFeedbackConfig feedback;
    feedback.qp_joint_row_repair=true; feedback.qp_seed_repair_budget=8;
    feedback.qp_primal_check_after=2; feedback.qp_feasibility_proposals=true;
    mpc::FeedbackMpcSolver solver(config,l,feedback,1,2);
    estimation::ServoPredictionState state; state.valid=true;
    const auto anchor=solver.rollout({},state,{});
    mpc::FeedbackGeometrySample sample; sample.offset_s=config.dt;
    // Scaling selects the first plane initially. At the true metric
    // projection onto the second, the first is strictly inactive.
    cbf::CbfRow a; a.active=true; a.h=-.01; a.grad[0]=100; a.pair_key="initial_plane";
    cbf::CbfRow b; b.active=true; b.h=-.0003; b.grad[0]=b.grad[1]=1; b.pair_key="final_plane";
    sample.geometry.rows={a,b};
    const auto result=solver.solve({},state,makeReference(0,1),0,anchor,{sample},1);
    ASSERT_TRUE(result) << result.message;
    EXPECT_EQ(solver.diagnostics().seed_repair_successes,1);
    EXPECT_EQ(solver.diagnostics().seed_repair_projections,3);
    EXPECT_TRUE(solver.validateProposal({},state,result.value));
    const auto& q=result.value.command.predicted_knots.front();
    EXPECT_GE(q[0],.0001-1e-7); EXPECT_GE(q[0]+q[1],.0003-1e-7);
}

TEST(FeedbackMpc, ActualClearanceRowConstrainsJerkThroughServoDynamics)
{
    mpc::MpcConfig c;
    c.horizon = 3;
    c.dt = .1;
    c.weight_tracking = 20;
    c.weight_track_velocity = 2;
    c.weight_track_acceleration = .5;
    estimation::ServoFeedbackConfig f;
    f.time_constant_s = .04;
    f.geometry_margin_m = 0;
    mpc::FeedbackMpcSolver solver(c, limits(), f, 1, 1);
    estimation::ServoPredictionState state;
    state.valid = true;
    auto ref = makeReference(.5, c.horizon);
    auto anchor = solver.rollout({}, state, {});
    auto free = solver.solve({}, state, ref, 0, anchor, {}, 1);
    ASSERT_TRUE(free) << free.message;
    const double gain = estimation::servoCubic(0, 0, 0, 0, 1, c.dt, f.time_constant_s);
    cbf::CbfRow row;
    row.active = true;
    row.grad[0] = -1;
    row.h = gain * .1;
    mpc::FeedbackGeometrySample sample;
    sample.actual = true;
    sample.offset_s = c.dt;
    sample.geometry.rows = {row};
    auto limited = solver.solve({}, state, ref, 0, anchor, {sample}, 1);
    ASSERT_TRUE(limited) << limited.message;
    EXPECT_GT(free.value.command.next_jerk[0], .15);
    EXPECT_LE(limited.value.command.next_jerk[0], .10001);
    EXPECT_LE(limited.value.internal_position[0][0], gain * .1 + 1e-9);
}

TEST(FeedbackMpc, SmallAbsoluteTargetReducesTheUnscaledTrackingObjective)
{
    auto l = limits();
    l.jerk_max[0] = 20;
    mpc::MpcConfig c;
    c.horizon = 32;
    c.dt = .016;
    c.weight_tracking = 20;
    c.weight_track_velocity = 2;
    c.weight_track_acceleration = .5;
    estimation::ServoFeedbackConfig f;
    f.geometry_margin_m = 0;
    mpc::FeedbackMpcSolver solver(c, l, f, 4, 1);
    estimation::CommandState initial;
    initial.q[0] = 2.23518;
    estimation::ServoPredictionState state;
    state.valid = true;
    state.internal_position = state.position = initial.q;
    auto ref = makeReference(initial.q[0] + .0005, c.horizon);
    auto anchor = solver.rollout(initial, state, {});
    auto solved = solver.solve(initial, state, ref, 0, anchor, {}, .1);
    ASSERT_TRUE(solved) << solved.message;
    EXPECT_LT(solver.objective(solved.value, state, ref, 0), solver.objective(anchor, state, ref, 0));
}

TEST(FeedbackMpc, FeasibleIterationCapStillPassesEveryOriginalHardCheck)
{
    mpc::MpcConfig c;
    c.horizon = 3;
    c.dt = .1;
    estimation::ServoFeedbackConfig f;
    f.maximum_qp_iterations = 1;
    f.geometry_margin_m = 0;
    mpc::FeedbackMpcSolver solver(c, limits(), f, 1, 1);
    estimation::ServoPredictionState state;
    state.valid = true;
    auto ref = makeReference(0, c.horizon);
    auto anchor = solver.rollout({}, state, {});
    auto feasible = solver.solve({}, state, ref, 0, anchor, {}, 1);
    ASSERT_TRUE(feasible) << feasible.message;
    EXPECT_EQ(feasible.value.command.solver_status, 1);
    EXPECT_FALSE(feasible.value.command.solver_converged);
    EXPECT_NEAR(feasible.value.command.next_jerk[0], 0, 1e-10);
    cbf::CbfRow impossible;
    impossible.active = true;
    impossible.h = -1;
    impossible.grad[0] = 0;
    mpc::FeedbackGeometrySample sample;
    sample.offset_s = .1;
    sample.geometry.rows = {impossible};
    auto rejected = solver.solve({}, state, ref, 0, anchor, {sample}, 1);
    EXPECT_FALSE(rejected);
}

TEST(FeedbackMpc, DampedProposalMustRetainAllLastQpRowsAndItsAnalyticState)
{
    mpc::MpcConfig c;
    c.horizon = 3;
    c.dt = .1;
    c.weight_tracking = 20;
    estimation::ServoFeedbackConfig f;
    f.geometry_margin_m = 0;
    mpc::FeedbackMpcSolver solver(c, limits(), f, 1, 1);
    estimation::ServoPredictionState state;
    state.valid = true;
    auto ref = makeReference(.5, c.horizon);
    auto anchor = solver.rollout({}, state, {});
    cbf::CbfRow row;
    row.active = true;
    row.grad[0] = -1;
    row.h = 1e-5;
    mpc::FeedbackGeometrySample sample;
    sample.actual = true;
    sample.offset_s = .1;
    sample.geometry.rows = {row};
    auto solved = solver.solve({}, state, ref, 0, anchor, {sample}, 1);
    ASSERT_TRUE(solved) << solved.message;
    auto jerks = solved.value.command.predicted_jerks;
    for (auto& jerk : jerks) jerk[0] *= .5;
    auto damped = solver.rollout({}, state, jerks);
    ASSERT_TRUE(solver.validateProposal({}, state, damped));
    auto nonfinite = damped;
    nonfinite.command.predicted_knots[0][0] = NAN;
    EXPECT_FALSE(solver.validateProposal({}, state, nonfinite));
    auto violating = solver.rollout({}, state, std::vector<JointPosition>(3, JointPosition{}));
    violating.command.predicted_jerks[0][0] = 2;
    violating = solver.rollout({}, state, violating.command.predicted_jerks);
    EXPECT_FALSE(solver.validateProposal({}, state, violating));
    state.version = 1;
    EXPECT_FALSE(solver.validateProposal({}, state, damped));
}

TEST(FeedbackMpc, RiccatiSeedMatchesFullQpWhenAllHardLimitsAreInactive)
{
    mpc::MpcConfig c;
    c.horizon = 8;
    c.dt = .1;
    c.weight_tracking = 20;
    c.weight_track_velocity = 2;
    c.weight_track_acceleration = .5;
    estimation::ServoFeedbackConfig f;
    f.time_constant_s = .08;
    f.geometry_margin_m = 0;
    estimation::ServoPredictionState state;
    state.valid = true;
    auto ref = makeReference(.0001, c.horizon);
    mpc::FeedbackMpcSolver baseline(c, limits(), f, 1, 1);
    auto anchor = baseline.rollout({}, state, {});
    auto full = baseline.solve({}, state, ref, 0, anchor, {}, 1);
    ASSERT_TRUE(full) << full.message;
    f.qp_lqr_seed = true;
    mpc::FeedbackMpcSolver fast(c, limits(), f, 1, 1);
    auto solved = fast.solve({}, state, ref, 0, anchor, {}, 1);
    ASSERT_TRUE(solved) << solved.message;
    EXPECT_TRUE(solved.value.command.solver_converged);
    EXPECT_EQ(fast.diagnostics().lqr_accepts, 1);
    EXPECT_EQ(fast.diagnostics().ipm_calls, 0);
    EXPECT_NEAR(fast.objective(solved.value, state, ref, 0), baseline.objective(full.value, state, ref, 0), 1e-10);
    EXPECT_NEAR(solved.value.command.next_jerk[0], full.value.command.next_jerk[0], 1e-5);
}

TEST(FeedbackMpc, AcceleratedProposalCannotBypassAnActualCollisionRow)
{
    mpc::MpcConfig c;
    c.horizon = 8;
    c.dt = .1;
    c.weight_tracking = 20;
    estimation::ServoFeedbackConfig f;
    f.geometry_margin_m = 0;
    f.qp_lqr_seed = f.qp_warm_start = true;
    f.qp_primal_check_after = 1;
    mpc::FeedbackMpcSolver solver(c, limits(), f, 1, 1);
    estimation::ServoPredictionState state;
    state.valid = true;
    auto ref = makeReference(.5, c.horizon);
    auto anchor = solver.rollout({}, state, {});
    cbf::CbfRow row;
    row.active = true;
    row.grad[0] = -1;
    row.h = 1e-6;
    mpc::FeedbackGeometrySample sample;
    sample.actual = true;
    sample.offset_s = .1;
    sample.geometry.rows = {row};
    auto solved = solver.solve({}, state, ref, 0, anchor, {sample}, 1);
    ASSERT_TRUE(solved) << solved.message;
    EXPECT_LE(solved.value.internal_position.front()[0], 1e-6 + 1e-7);
    EXPECT_TRUE(solver.validateProposal({}, state, solved.value));
    EXPECT_EQ(solver.diagnostics().lqr_accepts, 0);
    EXPECT_GE(solver.diagnostics().ipm_calls, 1);
    row.grad[0] = 0;
    row.h = -1;
    sample.geometry.rows = {row};
    EXPECT_FALSE(solver.solve({}, state, ref, 0, anchor, {sample}, 1));
}

TEST(FeedbackMpc, CheckpointDirectionCanBeRestrictedToTheFullFeasibleSet)
{
    auto l = limits();
    l.velocity_max[0] = 1;
    l.acceleration_max[0] = 2;
    l.jerk_max[0] = 20;
    mpc::MpcConfig c;
    c.horizon = 32;
    c.dt = .016;
    c.weight_tracking = 20;
    c.weight_track_velocity = 2;
    c.weight_track_acceleration = .5;
    estimation::ServoFeedbackConfig f;
    f.geometry_margin_m = 0;
    f.qp_warm_start = true;
    f.qp_primal_check_after = 4;
    mpc::FeedbackMpcSolver solver(c, l, f, 4, 1);
    estimation::ServoPredictionState state;
    state.valid = true;
    auto reference = makeReference(.3, c.horizon);
    auto anchor = solver.rollout({}, state, {});
    auto solved = solver.solve({}, state, reference, 0, anchor, {}, .1);
    ASSERT_TRUE(solved) << solved.message;
    EXPECT_EQ(solver.diagnostics().primal_early_stops, 1);
    EXPECT_EQ(solver.diagnostics().continuations, 0);
    EXPECT_EQ(solved.value.command.solver_iterations, 4);
    EXPECT_FALSE(solved.value.command.solver_converged);
    EXPECT_TRUE(solver.validateProposal({}, state, solved.value));
    EXPECT_LT(solver.objective(solved.value, state, reference, 0), solver.objective(anchor, state, reference, 0));
}

TEST(FeedbackMpc, BoundedRepairRetainsFullHardChecksWhenShiftedSeedIsNotFeasible)
{
    for (double sign : {-1., 1.})
    for (bool joint : {false,true})
    {
        auto l = limits();
        l.velocity_max[0] = 1;
        l.acceleration_max[0] = 2;
        l.jerk_max[0] = 20;
        mpc::MpcConfig c;
        c.horizon = 32;
        c.dt = .016;
        c.weight_tracking = 20;
        c.weight_track_velocity = 2;
        c.weight_track_acceleration = .5;
        c.hpipm_primal_polish_iterations = 32;
        c.hpipm_speed_mode = true;
        estimation::ServoFeedbackConfig f;
        f.qp_warm_start = true;
        f.qp_primal_check_after = 4;
        f.qp_joint_row_repair = joint;
        f.geometry_margin_m = 0;
        mpc::FeedbackMpcSolver solver(c, l, f, 4, 1);
        estimation::CommandState initial;
        initial.v[0] = sign * .8;
        initial.a[0] = sign * 1.8;
        estimation::ServoPredictionState state;
        state.valid = true;
        state.internal_position[0] = state.position[0] = -f.time_constant_s * initial.v[0];
        auto reference = makeReference(sign * .3, c.horizon);
        auto anchor = solver.rollout(initial, state, {});
        EXPECT_GT(std::abs(anchor.command.predicted_velocities.back()[0]), l.velocity_max[0]);
        auto solved = solver.solve(initial, state, reference, 0, anchor, {}, .5);
        ASSERT_TRUE(solved) << solved.message;
        EXPECT_TRUE(solver.validateProposal(initial, state, solved.value));
        EXPECT_LT(solver.objective(solved.value, state, reference, 0), solver.objective(anchor, state, reference, 0));
        EXPECT_LE(solved.value.command.solver_iterations, f.maximum_qp_iterations);
        EXPECT_LE(solver.diagnostics().repair_projections,32);
    }
}

TEST(FeedbackMpc, ConstraintGenerationRestoresAnInitiallyOmittedHardRow)
{
    mpc::MpcConfig c;
    c.horizon = 6;
    c.dt = .1;
    c.weight_tracking = 20;
    c.hpipm_constraint_generation = true;
    c.hpipm_constraint_margin_m = .005;
    c.hpipm_constraint_max_refinements = 1;
    estimation::ServoFeedbackConfig f;
    f.geometry_margin_m = 0;
    mpc::FeedbackMpcSolver solver(c, limits(), f, 1, 1);
    estimation::ServoPredictionState state;
    state.valid = true;
    auto ref = makeReference(.5, c.horizon);
    auto anchor = solver.rollout({}, state, {});
    cbf::CbfRow row;
    row.active = true;
    row.h = .01;
    row.grad[0] = -1;
    mpc::FeedbackGeometrySample sample;
    sample.stage = c.horizon - 1;
    sample.offset_s = c.dt;
    sample.geometry.rows = {row};
    auto solved = solver.solve({}, state, ref, 0, anchor, {sample}, 1);
    ASSERT_TRUE(solved) << solved.message;
    EXPECT_LE(solved.value.command.predicted_knots.back()[0], .01 + 1e-7);
    EXPECT_GE(solver.diagnostics().constraint_refinements, 1);
    EXPECT_TRUE(solver.validateProposal({}, state, solved.value));
    // With no refinement budget the exact full hard problem is still solved.
    c.hpipm_constraint_max_refinements = 0;
    mpc::FeedbackMpcSolver full(c, limits(), f, 1, 1);
    auto fallback = full.solve({}, state, ref, 0, anchor, {sample}, 1);
    ASSERT_TRUE(fallback) << fallback.message;
    EXPECT_GE(full.diagnostics().full_fallbacks, 1);
    EXPECT_LE(fallback.value.command.predicted_knots.back()[0], .01 + 1e-7);
}

TEST(FeedbackMpc, NativeViewReuseMatchesFreshSolvesAcrossChangingProblems)
{
    for (int mode = 0; mode < 3; ++mode)
    for (int initialization : {-1,0,1,2,3})
    {
        mpc::MpcConfig c;
        c.horizon=4;c.dt=.1;c.weight_tracking=20;
        c.weight_track_velocity=2;c.weight_track_acceleration=.5;c.weight_track_jerk=.001;
        c.hpipm_state_scaling=mode!=0;
        estimation::ServoFeedbackConfig f;
        f.geometry_margin_m=0;f.qp_warm_start=true;f.qp_mask_redundant_sides=true;
        f.qp_factored_geometry=mode!=0;f.qp_velocity_coordinates=mode==1;
        f.qp_slack_initialization=initialization;
        if (mode==2) f.qp_condensed_horizon=2;
        mpc::FeedbackMpcSolver persistent(c,limits(),f,1,2);
        const int row_counts[]{1,1,0,0,2,2,1};
        for (int cycle=0;cycle<7;++cycle)
        {
            estimation::CommandState initial;
            initial.q[0]=cycle*.0001;
            estimation::ServoPredictionState state;
            state.valid=true;state.version=cycle+1;state.internal_position=initial.q;
            state.bias[0]=cycle%2 ? .0002 : -.0002;
            state.position[0]=state.internal_position[0]+state.bias[0];
            auto ref=makeReference(cycle%2 ? -.04 : .04,c.horizon);
            auto anchor=persistent.rollout(initial,state,{});
            mpc::FeedbackGeometrySample sample;
            sample.stage=3;sample.offset_s=c.dt;sample.actual=cycle%2;
            sample.geometry.anchor=sample.actual ? state.position : initial.q;
            for (int r=0;r<row_counts[cycle];++r)
            {
                cbf::CbfRow row;row.active=true;row.h=.005+.001*r;
                row.grad[0]=((r+cycle)%2) ? 1 : -1;
                row.pair_key="new_contact_"+std::to_string(cycle)+"_"+std::to_string(r);
                sample.geometry.rows.push_back(row);
            }
            mpc::FeedbackMpcSolver fresh(c,limits(),f,1,2);
            auto baseline_feedback=f; baseline_feedback.qp_slack_initialization=2;
            mpc::FeedbackMpcSolver baseline(c,limits(),baseline_feedback,1,2);
            auto a=persistent.solve(initial,state,ref,0,anchor,{sample},1);
            auto b=fresh.solve(initial,state,ref,0,anchor,{sample},1);
            auto standard=baseline.solve(initial,state,ref,0,anchor,{sample},1);
            ASSERT_TRUE(a)<<a.message;ASSERT_TRUE(b)<<b.message;
            ASSERT_TRUE(standard)<<standard.message;
            EXPECT_TRUE(persistent.validateProposal(initial,state,a.value));
            EXPECT_TRUE(fresh.validateProposal(initial,state,b.value));
            EXPECT_TRUE(baseline.validateProposal(initial,state,standard.value));
            EXPECT_NEAR(persistent.objective(a.value,state,ref,0),fresh.objective(b.value,state,ref,0),1e-8);
            // Initializers can finish at different finite KKT iterates. Check
            // their original objective and hard feasibility; workspace reuse
            // must still match a fresh solve with the identical initializer.
            EXPECT_NEAR(persistent.objective(a.value,state,ref,0),baseline.objective(standard.value,state,ref,0),1e-8);
            for(int k=0;k<c.horizon;++k)
                EXPECT_NEAR(a.value.command.predicted_jerks[k][0],b.value.command.predicted_jerks[k][0],1e-6);
        }
        EXPECT_GE(persistent.diagnostics().native_view_creates,3);
        EXPECT_GE(persistent.diagnostics().native_view_reuses,2);
    }
}

TEST(FeedbackMpc, InvalidSlackInitializationIsRejected)
{
    for(int initialization : {-2,4})
    {
        estimation::ServoFeedbackConfig feedback;
        feedback.qp_slack_initialization=initialization;
        EXPECT_THROW({mpc::FeedbackMpcSolver solver({},limits(),feedback,1,1);},std::invalid_argument);
    }
    estimation::ServoFeedbackConfig feedback;
    feedback.qp_slack_initialization=3;
    EXPECT_THROW({mpc::FeedbackMpcSolver solver({},limits(),feedback,1,1);},std::invalid_argument);
}

TEST(FeedbackMpc, ExecutionSamplesRetainOriginalTimesAndAreBounded)
{
    mpc::MpcConfig config; config.horizon=2; config.dt=.016;
    for(int count : {-1,3,7,17})
    {
        estimation::ServoFeedbackConfig feedback; feedback.execution_segment_samples=count;
        EXPECT_THROW({mpc::FeedbackMpcSolver solver(config,limits(),feedback,4,1);},std::invalid_argument);
    }
    config.dt=.02;
    estimation::ServoFeedbackConfig feedback; feedback.execution_segment_samples=16;
    EXPECT_THROW({mpc::FeedbackMpcSolver solver(config,limits(),feedback,4,1);},std::invalid_argument);
}

TEST(FeedbackMpc, FreshInteriorRequiresFeasibleCurrentNativeRows)
{
    for(bool infeasible : {false,true})
    {
        mpc::MpcConfig config; config.horizon=3; config.dt=.1;
        estimation::ServoFeedbackConfig feedback;
        feedback.qp_warm_start=true; feedback.qp_slack_initialization=3;
        feedback.qp_mask_redundant_sides=true;
        mpc::FeedbackMpcSolver solver(config,limits(),feedback,1,1);
        estimation::ServoPredictionState state; state.valid=true;
        const auto anchor=solver.rollout({},state,{});
        mpc::FeedbackGeometrySample sample; sample.offset_s=config.dt;
        cbf::CbfRow row; row.active=true; row.grad[0]=1;
        row.h=infeasible ? -.0001 : .01; row.pair_key="initializer_feasibility";
        sample.geometry.rows={row};
        const auto result=solver.solve({},state,makeReference(.05,3),0,anchor,{sample},1);
        ASSERT_TRUE(result)<<result.message;
        EXPECT_TRUE(solver.validateProposal({},state,result.value));
        if(infeasible)
        {
            EXPECT_EQ(solver.diagnostics().fresh_interior_starts,0);
            EXPECT_GT(solver.diagnostics().fresh_interior_fallbacks,0);
        }
        else
        {
            EXPECT_GT(solver.diagnostics().fresh_interior_starts,0);
            EXPECT_EQ(solver.diagnostics().fresh_interior_fallbacks,0);
        }
    }
}

TEST(FeedbackMpc, DynamicsReachableEmptyRowSkipsNativeIterations)
{
    mpc::MpcConfig config; config.horizon=3; config.dt=.016;
    estimation::ServoFeedbackConfig feedback;
    mpc::FeedbackMpcSolver solver(config,limits(),feedback,1,1);
    estimation::ServoPredictionState state; state.valid=true;
    const auto anchor=solver.rollout({},state,{});
    mpc::FeedbackGeometrySample sample; sample.offset_s=.001;
    cbf::CbfRow row; row.active=true; row.h=-.001; row.grad[0]=1; row.pair_key="unreachable_first_ms";
    sample.geometry.rows={row};
    const auto result=solver.solve({},state,makeReference(0,3),0,anchor,{sample},1);
    EXPECT_FALSE(result); EXPECT_EQ(result.code,ErrorCode::kInfeasible);
    EXPECT_NE(result.message.find("reachable row infeasible"),std::string::npos);
    EXPECT_EQ(solver.diagnostics().ipm_calls,0);
}

TEST(FeedbackMpc, InternalClearanceGuardTightensCommandAndActualRows)
{
    for(bool actual : {false,true})
    for(double backoff : {0.,.0001})
    {
        mpc::MpcConfig config; config.horizon=3; config.dt=.1;
        config.hpipm_geometry_backoff_m=backoff;
        estimation::ServoFeedbackConfig feedback; feedback.geometry_margin_m=0;
        mpc::FeedbackMpcSolver solver(config,limits(),feedback,1,1);
        estimation::ServoPredictionState state; state.valid=true;
        const auto anchor=solver.rollout({},state,{});
        mpc::FeedbackGeometrySample sample; sample.offset_s=config.dt; sample.actual=actual;
        cbf::CbfRow row; row.active=true; row.h=.0002; row.grad[0]=-1; row.pair_key="inner_clearance_guard";
        sample.geometry.rows={row};
        const auto result=solver.solve({},state,makeReference(.5,3),0,anchor,{sample},1);
        ASSERT_TRUE(result)<<result.message;
        EXPECT_TRUE(solver.validateProposal({},state,result.value));
        const double position=actual ? result.value.internal_position[0][0] : result.value.command.predicted_knots[0][0];
        EXPECT_GE(row.h-position,backoff-1e-7);
        EXPECT_GT(position,.0002-backoff-1e-6);
    }
}

TEST(FeedbackMpc, TailAffineGuardPreservesFirstSegmentAndDetectsUnreachableTail)
{
    for(double guard : {0.,.0001})
    {
        mpc::MpcConfig config; config.horizon=2; config.dt=.016;
        estimation::ServoFeedbackConfig feedback;
        feedback.execution_segment_samples=16; feedback.qp_tail_clearance_guard_m=guard;
        mpc::FeedbackMpcSolver solver(config,limits(),feedback,4,1);
        estimation::ServoPredictionState state; state.valid=true;
        const auto anchor=solver.rollout({},state,{});
        std::vector<mpc::FeedbackGeometrySample> samples(2);
        for(int k=0;k<2;++k)
        {
            samples[k].stage=k; samples[k].offset_s=config.dt;
            cbf::CbfRow row; row.active=true; row.h=.000005; row.grad[0]=-1;
            row.pair_key="tail_guard_wall"; samples[k].geometry.rows={row};
        }
        const auto result=solver.solve({},state,makeReference(0,2),0,anchor,samples,1);
        if(guard)
        {
            EXPECT_FALSE(result); EXPECT_NE(result.message.find("stage=1"),std::string::npos);
            EXPECT_EQ(solver.diagnostics().ipm_calls,0);
        }
        else {ASSERT_TRUE(result)<<result.message; EXPECT_TRUE(solver.validateProposal({},state,result.value));}
    }
}

TEST(FeedbackMpc, ReferenceHintAddsARequiredOriginalRowBeforeRefinement)
{
    mpc::MpcConfig c;
    c.horizon = 6;
    c.dt = .1;
    c.weight_tracking = 20;
    c.hpipm_constraint_generation = true;
    c.hpipm_constraint_margin_m = .005;
    c.hpipm_reference_row_hint = true;
    estimation::ServoFeedbackConfig f;
    f.geometry_margin_m = 0;
    mpc::FeedbackMpcSolver solver(c, limits(), f, 1, 1);
    estimation::ServoPredictionState state;
    state.valid = true;
    auto ref = makeReference(.5, c.horizon);
    auto anchor = solver.rollout({}, state, {});
    cbf::CbfRow row;
    row.active = true;
    row.h = .01;
    row.grad[0] = -1;
    mpc::FeedbackGeometrySample sample;
    sample.stage = c.horizon - 1;
    sample.offset_s = c.dt;
    sample.geometry.rows = {row};
    auto solved = solver.solve({}, state, ref, 0, anchor, {sample}, 1);
    ASSERT_TRUE(solved) << solved.message;
    EXPECT_EQ(solver.diagnostics().constraint_refinements, 0);
    EXPECT_EQ(solver.diagnostics().full_fallbacks, 0);
    EXPECT_LE(solved.value.command.predicted_knots.back()[0], .01 + 1e-7);
    EXPECT_TRUE(solver.validateProposal({}, state, solved.value));
    // The hint changes only initial row selection. The unguided solver
    // recovers the same hard wall through the full omitted-row scan.
    c.hpipm_reference_row_hint = false;
    mpc::FeedbackMpcSolver original(c, limits(), f, 1, 1);
    auto unguided = original.solve({}, state, ref, 0, anchor, {sample}, 1);
    ASSERT_TRUE(unguided) << unguided.message;
    EXPECT_GT(original.diagnostics().constraint_refinements, 0);
    EXPECT_NEAR(original.objective(unguided.value, state, ref, 0),
                solver.objective(solved.value, state, ref, 0), 1e-7);
}

TEST(FeedbackMpc, QuadraticHintAddsARequiredOriginalRowBeforeRefinement)
{
    mpc::MpcConfig c;
    c.horizon = 6; c.dt = .1; c.weight_tracking = 20;
    c.hpipm_constraint_generation = true;
    c.hpipm_lqr_row_hint = true;
    estimation::ServoFeedbackConfig f;
    f.qp_lqr_seed = true; f.qp_factored_geometry = true; f.geometry_margin_m = 0;
    mpc::FeedbackMpcSolver solver(c, limits(), f, 1, 1);
    estimation::ServoPredictionState state;
    state.valid = true;
    auto reference = makeReference(.5, c.horizon);
    auto anchor = solver.rollout({}, state, {});
    cbf::CbfRow wall;
    wall.active = true; wall.h = .01; wall.grad[0] = -1;
    mpc::FeedbackGeometrySample sample;
    sample.stage = 5; sample.offset_s = c.dt; sample.geometry.rows = {wall};
    auto solved = solver.solve({}, state, reference, 0, anchor, {sample}, 1);
    ASSERT_TRUE(solved) << solved.message;
    EXPECT_EQ(solver.diagnostics().constraint_refinements, 0);
    EXPECT_EQ(solver.diagnostics().full_fallbacks, 0);
    EXPECT_EQ(solver.diagnostics().lqr_accepts, 0);
    EXPECT_LE(solved.value.command.predicted_knots.back()[0], .01 + 1e-7);
    EXPECT_TRUE(solver.validateProposal({}, state, solved.value));
}

TEST(FeedbackMpc, PositiveStateScalingPreservesThePhysicalProblem)
{
    mpc::MpcConfig c;
    c.horizon = 8;
    c.dt = .1;
    c.weight_tracking = 20;
    c.weight_track_velocity = 2;
    c.weight_track_acceleration = .5;
    estimation::ServoFeedbackConfig f;
    f.geometry_margin_m = 0;
    estimation::ServoPredictionState state;
    state.valid = true;
    auto reference = makeReference(.1, c.horizon);
    mpc::FeedbackMpcSolver original(c, limits(), f, 2, 1);
    auto anchor = original.rollout({}, state, {});
    cbf::CbfRow row;
    row.active = true;
    row.h = .02;
    row.grad[0] = -1;
    mpc::FeedbackGeometrySample sample;
    sample.stage = 4;
    sample.offset_s = .05;
    sample.actual = true;
    sample.geometry.rows = {row};
    auto a = original.solve({}, state, reference, 0, anchor, {sample}, 1);
    ASSERT_TRUE(a) << a.message;
    c.hpipm_state_scaling = true;
    mpc::FeedbackMpcSolver scaled(c, limits(), f, 2, 1);
    auto b = scaled.solve({}, state, reference, 0, anchor, {sample}, 1);
    ASSERT_TRUE(b) << b.message;
    EXPECT_TRUE(scaled.validateProposal({}, state, b.value));
    EXPECT_NEAR(scaled.objective(b.value, state, reference, 0), original.objective(a.value, state, reference, 0), 1e-7);
    EXPECT_NEAR(b.value.command.next_jerk[0], a.value.command.next_jerk[0], 1e-4);
    f.qp_geometry_row_scale = 1000;
    f.qp_mask_redundant_sides = true;
    mpc::FeedbackMpcSolver rows(c, limits(), f, 2, 1);
    auto d = rows.solve({}, state, reference, 0, anchor, {sample}, 1);
    ASSERT_TRUE(d) << d.message;
    EXPECT_TRUE(rows.validateProposal({}, state, d.value));
    EXPECT_NEAR(rows.objective(d.value, state, reference, 0), original.objective(a.value, state, reference, 0), 1e-7);
    EXPECT_GT(rows.diagnostics().masked_sides, 0);
}

TEST(FeedbackMpc, FactoredRowsPreserveMixedRoleHardProblemsAndFullScans)
{
    auto l = limits();
    l.dof = 3;
    for (int j = 0; j < 3; ++j)
    {
        l.position_min[j] = -2; l.position_max[j] = 2;
        l.velocity_max[j] = 1; l.acceleration_max[j] = 2; l.jerk_max[j] = 20;
    }
    for (int mode = 0; mode < 4; ++mode)
    {
        mpc::MpcConfig c;
        c.horizon = 8; c.dt = .1; c.weight_tracking = 20;
        c.hpipm_state_scaling = true;
        c.hpipm_constraint_generation = mode != 0;
        c.hpipm_reference_row_hint = mode == 2;
        c.hpipm_constraint_margin_m = .003;
        estimation::ServoFeedbackConfig f;
        f.geometry_margin_m = 0;
        f.qp_geometry_row_scale = 100;
        f.qp_mask_redundant_sides = true;
        f.qp_warm_start = true;
        if (mode == 3) f.qp_primal_check_after = 2;
        mpc::FeedbackMpcSolver dense(c, l, f, 2, 3);
        f.qp_factored_geometry = true;
        mpc::FeedbackMpcSolver factored(c, l, f, 2, 3);
        f.qp_velocity_coordinates = true;
        mpc::FeedbackMpcSolver velocity(c, l, f, 2, 3);
        estimation::CommandState initial;
        initial.v[0] = .03; initial.a[1] = -.02;
        estimation::ServoPredictionState state;
        state.valid = true;
        state.internal_position[0] = -f.time_constant_s * initial.v[0];
        auto anchor = dense.rollout(initial, state, {});
        reference::ReferenceBuffer ref;
        std::vector<reference::NominalState> states(c.horizon);
        for (auto& r : states) { r.position[0] = .15; r.position[1] = -.12; r.position[2] = .08; }
        ref.setStateReference(std::move(states));
        std::vector<mpc::FeedbackGeometrySample> samples;
        auto command = initial;
        auto z = state.internal_position;
        for (int k = 0; k < c.horizon; ++k)
        {
            for (double t : {.05, .1})
                for (bool actual : {false, true})
                {
                    mpc::FeedbackGeometrySample s;
                    s.stage = k; s.offset_s = t; s.actual = actual;
                    const auto at = estimation::commandAt({0, c.dt, command.q, command.v, command.a, {}}, t);
                    for (int j = 0; j < 3; ++j)
                        s.geometry.anchor[j] = actual ? estimation::servoCubic(z[j], command.q[j], command.v[j],
                            command.a[j], 0, t, f.time_constant_s) : at.q[j];
                    cbf::CbfRow wall;
                    wall.active = true; wall.h = .012; wall.grad[0] = -1; wall.grad[1] = .2;
                    s.geometry.rows.push_back(wall);
                    wall.h = .018; wall.grad = {}; wall.grad[1] = 1; wall.grad[2] = -.1;
                    s.geometry.rows.push_back(wall);
                    wall.active = false; wall.h = -100;
                    s.geometry.rows.push_back(wall);
                    samples.push_back(std::move(s));
                }
            command = {anchor.command.predicted_knots[k], anchor.command.predicted_velocities[k],
                       anchor.command.predicted_accelerations[k]};
            z = anchor.internal_position[k];
        }
        auto a = dense.solve(initial, state, ref, 0, anchor, samples, 1);
        auto b = factored.solve(initial, state, ref, 0, anchor, samples, 1);
        auto transformed = velocity.solve(initial, state, ref, 0, anchor, samples, 1);
        ASSERT_TRUE(a) << a.message;
        ASSERT_TRUE(b) << b.message;
        ASSERT_TRUE(transformed) << transformed.message;
        EXPECT_TRUE(velocity.validateProposal(initial, state, transformed.value));
        if (mode != 3)
            EXPECT_NEAR(dense.objective(a.value, state, ref, 0), velocity.objective(transformed.value, state, ref, 0), 1e-7);
        else
            EXPECT_LE(velocity.objective(transformed.value, state, ref, 0), velocity.objective(anchor, state, ref, 0));
        EXPECT_TRUE(dense.validateProposal(initial, state, a.value));
        EXPECT_TRUE(factored.validateProposal(initial, state, b.value));
        EXPECT_NEAR(dense.objective(a.value, state, ref, 0), factored.objective(b.value, state, ref, 0), 1e-7);
        for (int j = 0; j < 3; ++j) EXPECT_NEAR(a.value.command.next_jerk[j], b.value.command.next_jerk[j], 1e-4);
        std::vector<JointPosition> forbidden(c.horizon);
        for (auto& jerk : forbidden) jerk[0] = .5;
        auto invalid = factored.rollout(initial, state, forbidden);
        auto rejected = factored.validateProposal(initial, state, invalid);
        EXPECT_FALSE(rejected);
        EXPECT_NE(rejected.message.find("affine"), std::string::npos);
        EXPECT_FALSE(dense.validateProposal(initial, state, invalid));
        EXPECT_FALSE(velocity.validateProposal(initial, state, invalid));
        for (int condensed : {1,3,4})
        {
            f.qp_condensed_horizon = condensed;
            mpc::FeedbackMpcSolver small(c, l, f, 2, 3);
            auto proposal = small.solve(initial, state, ref, 0, anchor, samples, 1);
            ASSERT_TRUE(proposal) << proposal.message << " condensed=" << condensed << " mode=" << mode;
            EXPECT_TRUE(small.validateProposal(initial, state, proposal.value));
            EXPECT_FALSE(small.validateProposal(initial, state, invalid));
            EXPECT_GT(small.diagnostics().condensing_ms, 0);
            EXPECT_GT(small.diagnostics().expansion_ms, 0);
            if (mode != 3)
                EXPECT_NEAR(dense.objective(a.value, state, ref, 0), small.objective(proposal.value, state, ref, 0), 1e-7);
            else
                EXPECT_LE(small.objective(proposal.value, state, ref, 0), small.objective(anchor, state, ref, 0));
            // Recreate a different compact native shape in the same arena.
            auto second = small.solve(initial, state, ref, 0, anchor, {}, 1);
            ASSERT_TRUE(second) << second.message;
            EXPECT_TRUE(small.validateProposal(initial, state, second.value));
        }
    }
}

TEST(FeedbackMpc, VelocityCoordinatesRetainInternalPositionAndActualVelocityLimits)
{
    auto l = limits();
    l.position_min[0] = -.1; l.position_max[0] = .1;
    l.velocity_max[0] = .3; l.acceleration_max[0] = 1; l.jerk_max[0] = 20;
    mpc::MpcConfig c;
    c.horizon = 12; c.dt = .04; c.weight_tracking = 20;
    c.weight_track_velocity = 2; c.weight_track_acceleration = .005;
    estimation::ServoFeedbackConfig f;
    f.geometry_margin_m = 0;
    f.position_uncertainty_rad = .0005;
    estimation::ServoPredictionState state;
    state.valid = true;
    state.bias[0] = .08;
    const auto ref = makeReference(.2, c.horizon);
    for (bool scaled : {false, true})
        for (bool generation : {false, true})
        {
            c.hpipm_state_scaling = scaled;
            c.hpipm_constraint_generation = generation;
            f.qp_velocity_coordinates = false;
            mpc::FeedbackMpcSolver original(c, l, f, 1, 1);
            const auto anchor = original.rollout({}, state, {});
            auto a = original.solve({}, state, ref, 0, anchor, {}, 1);
            f.qp_velocity_coordinates = true;
            f.qp_warm_start = true;
            f.qp_mask_redundant_sides = true;
            mpc::FeedbackMpcSolver transformed(c, l, f, 1, 1);
            auto b = transformed.solve({}, state, ref, 0, anchor, {}, 1);
            ASSERT_TRUE(a) << a.message;
            ASSERT_TRUE(b) << b.message;
            EXPECT_TRUE(transformed.validateProposal({}, state, b.value));
            EXPECT_NEAR(original.objective(a.value, state, ref, 0), transformed.objective(b.value, state, ref, 0), 1e-7);
            for (int k = 0; k < c.horizon; ++k)
            {
                EXPECT_LE(b.value.internal_position[k][0] + state.bias[0], l.position_max[0] - f.position_uncertainty_rad + 1e-7);
                EXPECT_LE(std::abs((b.value.command.predicted_knots[k][0] - b.value.internal_position[k][0]) / f.time_constant_s),
                          l.velocity_max[0] + 1e-7);
            }
            EXPECT_NEAR(b.value.internal_position.back()[0], .0195, 1e-5);
            f.qp_condensed_horizon = 3;
            mpc::FeedbackMpcSolver condensed(c, l, f, 1, 1);
            auto compact = condensed.solve({}, state, ref, 0, anchor, {}, 1);
            ASSERT_TRUE(compact) << compact.message;
            EXPECT_TRUE(condensed.validateProposal({}, state, compact.value));
            EXPECT_NEAR(original.objective(a.value, state, ref, 0), condensed.objective(compact.value, state, ref, 0), 1e-7);
            for (int k = 0; k < c.horizon; ++k)
            {
                EXPECT_LE(compact.value.internal_position[k][0] + state.bias[0], l.position_max[0] - f.position_uncertainty_rad + 1e-7);
                EXPECT_LE(std::abs((compact.value.command.predicted_knots[k][0] - compact.value.internal_position[k][0]) / f.time_constant_s),
                          l.velocity_max[0] + 1e-7);
            }
            f.qp_condensed_horizon = 0;
            auto forbidden = transformed.rollout({}, state, std::vector<JointPosition>(c.horizon, JointPosition{2.0}));
            auto rejected = transformed.validateProposal({}, state, forbidden);
            EXPECT_FALSE(rejected);
        }
}

TEST(FeedbackMpc, SeedRepairUsesTheFrozenFullProblemAndCannotAcceptAnImpossibleRow)
{
    auto l = limits();
    l.jerk_max[0] = 20;
    mpc::MpcConfig c;
    c.horizon = 8; c.dt = .1; c.weight_tracking = 20;
    c.hpipm_state_scaling = true;
    c.hpipm_constraint_generation = true;
    c.hpipm_primal_polish_iterations = 32;
    estimation::ServoFeedbackConfig f;
    f.geometry_margin_m = 0;
    f.qp_warm_start = true; f.qp_primal_check_after = 2;
    f.qp_seed_repair_budget = 8;
    f.qp_factored_geometry = true;
    f.qp_velocity_coordinates = true;
    mpc::FeedbackMpcSolver solver(c, l, f, 1, 1);
    estimation::ServoPredictionState state;
    state.valid = true;
    const auto anchor = solver.rollout({}, state, {});
    const auto ref = makeReference(.1, c.horizon);
    mpc::FeedbackGeometrySample sample;
    sample.stage = 7; sample.offset_s = c.dt; sample.actual = true;
    cbf::CbfRow row;
    row.active = true; row.h = -.01; row.grad[0] = 1;
    sample.geometry.rows = {row};
    auto result = solver.solve({}, state, ref, 0, anchor, {sample}, 1);
    ASSERT_TRUE(result) << result.message;
    EXPECT_TRUE(solver.validateProposal({}, state, result.value));
    EXPECT_GT(solver.diagnostics().seed_repair_projections, 0);
    EXPECT_EQ(solver.diagnostics().seed_repair_successes, 1);
    EXPECT_GE(result.value.internal_position.back()[0], .01 - 1e-7);
    // The next solve must discard the previous feasible seed. This row
    // cannot be satisfied by any jerk within its physical first-step box.
    sample.stage = 0; sample.actual = false;
    sample.geometry.rows[0].h = -.1;
    auto impossible = solver.solve({}, state, ref, 0, anchor, {sample}, 1);
    EXPECT_FALSE(impossible);
    EXPECT_FALSE(solver.validateProposal({}, state, result.value));
    EXPECT_EQ(solver.diagnostics().seed_repair_successes, 1);
    EXPECT_LE(solver.diagnostics().seed_repair_projections, 2 * f.qp_seed_repair_budget);
    f.qp_seed_repair_budget = 9;
    EXPECT_THROW((mpc::FeedbackMpcSolver(c, l, f, 1, 1)), std::invalid_argument);
    f.qp_seed_repair_budget = 0; f.qp_condensed_horizon = c.horizon + 1;
    EXPECT_THROW((mpc::FeedbackMpcSolver(c, l, f, 1, 1)), std::invalid_argument);
}

TEST(FeedbackMpc, RowHintsFollowAbsolutePredictionTimeAndFreshContactIdentity)
{
    mpc::MpcConfig c;
    c.horizon = 6;
    c.dt = .1;
    c.weight_tracking = 20;
    c.hpipm_constraint_generation = true;
    estimation::ServoFeedbackConfig f;
    f.qp_reuse_rows = true;
    f.geometry_margin_m = 0;
    mpc::FeedbackMpcSolver solver(c, limits(), f, 1, 1);
    estimation::ServoPredictionState state;
    state.valid = true;
    auto ref = makeReference(.5, c.horizon);
    auto anchor = solver.rollout({}, state, {});
    cbf::CbfRow row;
    row.active = true;
    row.h = .01;
    row.grad[0] = -1;
    row.pair_key = "hint_wall";
    mpc::FeedbackGeometrySample sample;
    sample.stage = 5; sample.offset_s = c.dt; sample.geometry.rows = {row};
    auto first = solver.solve({}, state, ref, 0, anchor, {sample}, 1);
    ASSERT_TRUE(first) << first.message;
    const auto refinements = solver.diagnostics().constraint_refinements;
    ASSERT_GT(refinements, 0);
    auto repeated = solver.solve({}, state, ref, 0, anchor, {sample}, 1);
    ASSERT_TRUE(repeated) << repeated.message;
    EXPECT_EQ(solver.diagnostics().constraint_refinements, refinements);
    EXPECT_GT(solver.diagnostics().row_hint_matches, 0);
    state.tail_time_s = c.dt;
    --sample.stage;
    auto shifted = solver.solve({}, state, ref, 0, anchor, {sample}, 1);
    ASSERT_TRUE(shifted) << shifted.message;
    EXPECT_EQ(solver.diagnostics().constraint_refinements, refinements);
    const auto matches = solver.diagnostics().row_hint_matches;
    sample.geometry.rows[0].pair_key = "different_wall";
    auto changed = solver.solve({}, state, ref, 0, anchor, {sample}, 1);
    ASSERT_TRUE(changed) << changed.message;
    EXPECT_EQ(solver.diagnostics().row_hint_matches, matches);
    EXPECT_GT(solver.diagnostics().constraint_refinements, refinements);
    EXPECT_TRUE(solver.validateProposal({}, state, changed.value));
}

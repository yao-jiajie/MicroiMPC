#include "microi_mpc/mpc/feedback_mpc_solver.h"
#include "microi_mpc/safety/analytic_limits.h"
#include <Eigen/Dense>
#include "feedback_lqr.h"
#include "feedback_row_pack.h"
#include <algorithm>
#include <atomic>
#include <array>
#include <chrono>
#include <cmath>
#include <numeric>
#include <stdexcept>
#include <sstream>
#include <unordered_set>
#ifdef __linux__
#include <sys/resource.h>
#include <time.h>
#endif
extern "C"
{
#include <blasfeo_d_blas.h>
#include <hpipm_d_ocp_qp.h>
#include <hpipm_d_ocp_qp_dim.h>
#include <hpipm_d_ocp_qp_ipm.h>
#include <hpipm_d_ocp_qp_sol.h>
#include <hpipm_d_part_cond.h>
}

namespace microi_mpc::mpc
{
    namespace
    {
        struct ThreadWork
        {
            double seconds = 0;
            std::uint64_t voluntary = 0, involuntary = 0;
            bool valid = false;
            static ThreadWork read() noexcept
            {
#ifdef __linux__
                rusage r{};
                timespec cpu{};
                if (!getrusage(RUSAGE_THREAD,&r) && !clock_gettime(CLOCK_THREAD_CPUTIME_ID,&cpu))
                    return {cpu.tv_sec+cpu.tv_nsec*1e-9,
                            std::uint64_t(r.ru_nvcsw),std::uint64_t(r.ru_nivcsw),true};
#endif
                return {};
            }
        };
        void recordThreadWork(const ThreadWork& begin, const ThreadWork& end, double& cpu_ms,
                              std::uint64_t& voluntary, std::uint64_t& involuntary,
                              std::uint64_t& failures) noexcept
        {
            if (!begin.valid || !end.valid) { ++failures; return; }
            cpu_ms += 1000*(end.seconds-begin.seconds);
            voluntary += end.voluntary-begin.voluntary;
            involuntary += end.involuntary-begin.involuntary;
        }
    }
    struct FeedbackMpcSolver::Impl
    {
        MpcConfig config;
        robot_model::JointLimit limits;
        estimation::ServoFeedbackConfig feedback;
        int n, N, nx, ng, S;
        double T, tau;
        d_ocp_qp_dim dim{};
        d_ocp_qp qp{};
        d_ocp_qp_sol solution{};
        d_ocp_qp_ipm_arg arg{};
        d_ocp_qp_ipm_ws workspace{};
        std::vector<char> dim_mem, qp_mem, sol_mem, arg_mem, ws_mem;
        int condensed_N = 0;
        d_ocp_qp_dim condensed_dim{};
        d_ocp_qp condensed_qp{};
        d_ocp_qp_sol condensed_solution{};
        d_ocp_qp_ipm_ws condensed_workspace{};
        d_part_cond_qp_arg cond_arg{};
        d_part_cond_qp_ws cond_workspace{};
        std::vector<int> blocks;
        std::vector<char> condensed_dim_mem, condensed_qp_mem, condensed_sol_mem, condensed_ws_mem, cond_arg_mem, cond_ws_mem;
        Eigen::MatrixXd A, B, native_A, native_B;
        Eigen::VectorXd native_scale;
        Eigen::VectorXd input_lo, input_hi, native_zero;
        std::vector<int> idx_x, idx_u;
        std::vector<int> native_row_counts;
        struct Stage
        {
            Eigen::MatrixXd Q, R;
            // Geometry assembly and row screening traverse joint columns of
            // one contact at a time. Native HPIPM receives packed column views.
            Eigen::Matrix<double, Eigen::Dynamic, Eigen::Dynamic, Eigen::RowMajor> C, D;
            struct PoseBasis
            {
                std::array<double, 4> state{};
                double input = 0;
                int first = 0, count = 0;
                JointPosition lower{}, upper{};
            };
            Eigen::Matrix<double, Eigen::Dynamic, Eigen::Dynamic, Eigen::RowMajor> gradients;
            std::vector<PoseBasis> bases;
            std::vector<int> row_basis;
            Eigen::VectorXd q, r, lo, hi, xlo, xhi;
            Eigen::MatrixXd native_Q;
            Eigen::VectorXd native_q, native_xlo, native_xhi;
            std::vector<double> packed_C, packed_D, packed_lo, packed_hi;
            std::vector<double> lower_mask, upper_mask, packed_lower_mask, packed_upper_mask;
            std::vector<std::uint64_t> keys;
            std::vector<int> selected;
            std::vector<int> eligible;
            std::vector<unsigned char> initial_rows;
            std::vector<unsigned char> retained;
            int used = 0;
            std::uint64_t row_masked_sides=0, build_hint_matches=0;
            int geometry_rows=0;
            double row_cpu_ms=0;
            bool row_cpu_valid=false;
        };
        std::vector<Stage> stages;
        std::vector<detail::FeedbackLqrCurvature> lqr_curvature;
        FeedbackStageExecutor stage_executor;
        std::vector<Eigen::VectorXd> reachable_lower,reachable_upper;
        std::vector<Result<void>> stage_errors;
        std::vector<std::vector<const FeedbackGeometrySample*>> stage_geometry;
        std::unique_ptr<std::atomic<unsigned char>[]> stage_visits;
        FeedbackQpDiagnostics diagnostics;
        estimation::CommandState assembled_initial;
        JointPosition assembled_internal{}, assembled_bias{};
        std::uint64_t assembled_version = 0;
        bool assembled_ready = false;
        std::vector<Eigen::VectorXd> free_states;
        int refinement_depth = 0;
        int checkpoint_repair_remaining = 0;
        bool force_full_rows = false;
        const FeedbackTrajectory* refinement_seed = nullptr;
        std::optional<FeedbackTrajectory> feasible_seed;
        std::unordered_set<std::uint64_t> previous_rows, current_rows;
        long double row_epoch = 0;
        bool row_epoch_valid = false;
        struct MetricAxis { Eigen::LDLT<Eigen::MatrixXd> factor; };
        std::vector<MetricAxis> metric;
        bool metric_ready = false, metric_valid = false;
        struct JointRepairScratch
        {
            static constexpr int capacity = 16;
            Eigen::MatrixXd inputs, base;
            std::vector<Eigen::VectorXd> states;
            Eigen::VectorXd values, adjoint;
            std::array<Eigen::MatrixXd, capacity> gradients, directions;
        } joint_repair;
        const char* joint_repair_stop = "not used";
        int joint_repair_planes = 0;

        bool createCondensed(bool allocate)
        {
            d_part_cond_qp_compute_dim(&dim, blocks.data(), &condensed_dim);
            if (allocate)
            {
                condensed_qp_mem.resize(d_ocp_qp_memsize(&condensed_dim));
                condensed_sol_mem.resize(d_ocp_qp_sol_memsize(&condensed_dim));
                condensed_ws_mem.resize(d_ocp_qp_ipm_ws_memsize(&condensed_dim, &arg));
                cond_ws_mem.resize(d_part_cond_qp_ws_memsize(&dim, blocks.data(), &condensed_dim, &cond_arg));
            }
            if (d_ocp_qp_memsize(&condensed_dim) > condensed_qp_mem.size() ||
                d_ocp_qp_sol_memsize(&condensed_dim) > condensed_sol_mem.size() ||
                d_ocp_qp_ipm_ws_memsize(&condensed_dim, &arg) > condensed_ws_mem.size() ||
                d_part_cond_qp_ws_memsize(&dim, blocks.data(), &condensed_dim, &cond_arg) > cond_ws_mem.size()) return false;
            d_ocp_qp_create(&condensed_dim, &condensed_qp, condensed_qp_mem.data());
            d_ocp_qp_set_all_zero(&condensed_qp);
            d_ocp_qp_sol_create(&condensed_dim, &condensed_solution, condensed_sol_mem.data());
            d_ocp_qp_ipm_ws_create(&condensed_dim, &arg, &condensed_workspace, condensed_ws_mem.data());
            d_part_cond_qp_ws_create(&dim, blocks.data(), &condensed_dim, &cond_arg, &cond_workspace, cond_ws_mem.data());
            return true;
        }
        void condenseGuess()
        {
            // HPIPM packs the original inputs in reverse time order within
            // each block; the surviving state is the block's first state.
            // Only primal values are reused, never stale contact duals.
            int first = 0;
            for (int block = 0; block <= condensed_N; ++block)
            {
                const int last = first + blocks[block] - (block < condensed_N ? 1 : 0);
                int input = 0;
                for (int k = last; k >= first; --k)
                {
                    std::copy_n(solution.ux[k].pa, dim.nu[k], condensed_solution.ux[block].pa + input);
                    input += dim.nu[k];
                }
                std::copy_n(solution.ux[first].pa + dim.nu[first], dim.nx[first], condensed_solution.ux[block].pa + input);
                first += blocks[block];
            }
        }

        double stateCoefficient(int k, int row, int column) const
        {
            const auto& s = stages[k];
            if (!feedback.qp_factored_geometry || s.row_basis[row] < 0) return s.C(row, column);
            return s.gradients(row, column % n) * s.bases[s.row_basis[row]].state[column / n];
        }
        double inputCoefficient(int k, int row, int column) const
        {
            const auto& s = stages[k];
            if (!feedback.qp_factored_geometry || s.row_basis[row] < 0) return s.D(row, column);
            return s.gradients(row, column) * (s.bases[s.row_basis[row]].input * limits.jerk_max[column]);
        }
        void rowValues(int k, const Eigen::VectorXd& state, const Eigen::VectorXd& input,
                       Eigen::Ref<Eigen::VectorXd> values) const
        {
            const auto& s = stages[k];
            values.setZero();
            if (!feedback.qp_factored_geometry)
            {
                if (k) values.noalias() = s.C.topRows(s.used) * state;
                if (k < N) values.noalias() += s.D.topRows(s.used) * input;
                return;
            }
            if (k) values.head(n).noalias() = s.C.topRows(n) * state;
            std::array<double, constants::kMaxAxes> pose{};
            for (const auto& b : s.bases)
            {
                if (!b.count) continue;
                for (int j = 0; j < n; ++j)
                {
                    pose[j] = k ? b.state[0] * state[j] + b.state[1] * state[n + j] +
                                      b.state[2] * state[2 * n + j] + b.state[3] * state[3 * n + j] : 0;
                    if (k < N) pose[j] += (b.input * limits.jerk_max[j]) * input[j];
                }
                values.segment(b.first, b.count).noalias() = s.gradients.middleRows(b.first, b.count) *
                    Eigen::Map<const Eigen::VectorXd>(pose.data(), n);
            }
        }

        Result<void> scanRollout(const FeedbackTrajectory& result) const
        {
            // Internal candidates come directly from rollout(). The public
            // validator checks external state-sequence consistency first.
            const auto& p = *this;
            using Out = Result<void>;
            if (!assembled_ready) return Out::failure(ErrorCode::kInvalidArgument, "feedback QP is not assembled");
            const auto& jerks = result.command.predicted_jerks;
            auto c = p.assembled_initial;
            for (int k = 0; k < p.N; ++k)
            {
                for (int j = 0; j < p.n; ++j)
                    if (!std::isfinite(result.command.predicted_knots[k][j]) ||
                        !std::isfinite(result.command.predicted_velocities[k][j]) ||
                        !std::isfinite(result.command.predicted_accelerations[k][j]) ||
                        !std::isfinite(result.internal_position[k][j]))
                        return Out::failure(ErrorCode::kInvalidArgument, "nonfinite feedback proposal state");
                for (int j = 0; j < p.n; ++j)
                    if (!std::isfinite(jerks[k][j]) || std::abs(jerks[k][j]) > p.limits.jerk_max[j])
                        return Out::failure(ErrorCode::kLimitViolation, "feedback proposal jerk exceeds physical limits");
                auto check = safety::checkCubicSegment(p.limits, c.q, c.v, c.a, jerks[k], p.T);
                if (!check.valid)
                    return Out::failure(ErrorCode::kLimitViolation, "feedback full-horizon segment " + std::to_string(k + 1) + ": " + check.message());
                c = {result.command.predicted_knots[k], result.command.predicted_velocities[k],
                     result.command.predicted_accelerations[k]};
            }
            // Scan every original row/box, not only the native working set.
            Eigen::VectorXd delta(p.nx), input(p.n);
            std::vector<double> row_buffer(p.ng);
            for (int k = 0; k <= p.N; ++k)
            {
                delta.setZero(); input.setZero();
                const auto& f = p.free_states[k];
                for (int j = 0; j < p.n; ++j)
                {
                    if (k < p.N) input[j] = jerks[k][j] / p.limits.jerk_max[j];
                    if (k)
                    {
                        delta[j] = result.command.predicted_knots[k - 1][j] - f[j];
                        delta[p.n + j] = p.T * result.command.predicted_velocities[k - 1][j] - f[p.n + j];
                        delta[2 * p.n + j] = p.T * p.T * result.command.predicted_accelerations[k - 1][j] - f[2 * p.n + j];
                        delta[3 * p.n + j] = result.internal_position[k - 1][j] - f[3 * p.n + j];
                    }
                }
                const auto& s = p.stages[k];
                Eigen::Map<Eigen::VectorXd> rows(row_buffer.data(), s.used);
                rows.setZero();
                p.rowValues(k, delta, input, rows);
                if (k && ((delta.array() < s.xlo.array() - 1e-7).any() || (delta.array() > s.xhi.array() + 1e-7).any()))
                    for (int j = 0; j < p.nx; ++j)
                        if (delta[j] < s.xlo[j] - 1e-7 || delta[j] > s.xhi[j] + 1e-7)
                        {
                            std::ostringstream reason;
                            reason << "feedback state-box scan stage=" << k << " block=" << j / p.n
                                   << " joint=" << j % p.n << " violation="
                                   << std::max(s.xlo[j] - delta[j], delta[j] - s.xhi[j]);
                            return Out::failure(ErrorCode::kInfeasible, reason.str());
                        }
                if ((rows.array() < s.lo.head(s.used).array() - 1e-7).any() ||
                    (rows.array() > s.hi.head(s.used).array() + 1e-7).any())
                    for (int r = 0; r < s.used; ++r)
                        if (rows[r] < s.lo[r] - 1e-7 || rows[r] > s.hi[r] + 1e-7)
                        {
                            std::ostringstream reason;
                            reason << "feedback full affine scan stage=" << k << " row=" << r
                                   << " violation=" << std::max(s.lo[r] - rows[r], rows[r] - s.hi[r])
                                   << " unit=" << (k && r < p.n ? "rad/s" : "m");
                            return Out::failure(ErrorCode::kInfeasible, reason.str());
                        }
            }
            return Out::success();
        }

        void prepareMetric()
        {
            if (metric_ready) return;
            metric_ready = true;
            metric.resize(n);
            metric_valid = true;
            for (int j = 0; j < n; ++j)
            {
                const int index[4]{j, n + j, 2 * n + j, 3 * n + j};
                Eigen::Matrix4d a;
                Eigen::Vector4d b;
                for (int r = 0; r < 4; ++r)
                {
                    b[r] = B(index[r], j);
                    for (int c = 0; c < 4; ++c) a(r, c) = A(index[r], index[c]);
                }
                Eigen::MatrixXd response = Eigen::MatrixXd::Zero(4, N);
                Eigen::MatrixXd hessian = Eigen::MatrixXd::Zero(N, N);
                for (int k = 1; k <= N; ++k)
                {
                    response = (a * response).eval();
                    response.col(k - 1) += b;
                    Eigen::Matrix4d q;
                    for (int r = 0; r < 4; ++r)
                        for (int c = 0; c < 4; ++c) q(r, c) = stages[k].Q(index[r], index[c]);
                    hessian.noalias() += response.transpose() * q * response;
                    hessian(k - 1, k - 1) += stages[k - 1].R(j, j);
                }
                metric[j].factor.compute(hessian);
                metric_valid &= metric[j].factor.info() == Eigen::Success &&
                                (metric[j].factor.vectorD().array() > 0).all();
            }
        }

        void metricDirection(const Eigen::MatrixXd& gradient,Eigen::MatrixXd& direction)
        {
            for(int j=0;j<n;++j)
            {
                bool ignored=false;
                const bool applied=feedback.qp_riccati_metric &&
                    lqr_curvature[j].solve([](int){return Eigen::Vector4d::Zero().eval();},
                        [&](int k){return -gradient(k,j);},
                        [&](int k,double u){direction(k,j)=u;},ignored,false);
                if(applied) ++diagnostics.metric_riccati_directions;
                else
                {
                    direction.col(j)=metric[j].factor.solve(gradient.col(j));
                    ++diagnostics.metric_dense_directions;
                }
            }
        }

        Result<void> runStages(const std::function<Result<void>(int)>& task)
        {
            if(feedback.qp_parallel_rows)
            {
                for(int k=0;k<=N;++k) stage_visits[k].store(0,std::memory_order_relaxed);
                try
                {
                    stage_executor(N+1,[&](std::size_t index)
                    {
                        if(index>std::size_t(N)) throw std::runtime_error("parallel feedback stage index overflow");
                        unsigned char expected=0;
                        if(!stage_visits[index].compare_exchange_strong(expected,1))
                            throw std::runtime_error("parallel feedback stage executed twice");
                        const auto cpu=ThreadWork::read();
                        stage_errors[index]=task(int(index));
                        const auto end=ThreadWork::read();
                        auto& stage=stages[index];
                        stage.row_cpu_valid=cpu.valid && end.valid;
                        stage.row_cpu_ms=stage.row_cpu_valid ? 1000*(end.seconds-cpu.seconds) : 0;
                        stage_visits[index].store(2,std::memory_order_release);
                    });
                }
                catch(const std::exception& error)
                { return Result<void>::failure(ErrorCode::kSolverFailed,std::string("parallel feedback row executor: ")+error.what()); }
                ++diagnostics.parallel_row_batches;
                for(int k=0;k<=N;++k)
                {
                    if(stage_visits[k].load(std::memory_order_acquire)!=2)
                        return Result<void>::failure(ErrorCode::kSolverFailed,"parallel feedback row executor omitted a stage");
                    const auto& result=stage_errors[k];
                    if(!result) return Result<void>::failure(result.code,result.message);
                    diagnostics.parallel_row_worker_cpu_ms+=stages[k].row_cpu_ms;
                    if(!stages[k].row_cpu_valid) ++diagnostics.cpu_counter_failures;
                }
            }
            else for(int k=0;k<=N;++k)
            {
                const auto result=task(k);
                if(!result) return Result<void>::failure(result.code,result.message);
            }
            return Result<void>::success();
        }
        // Dual active-set projection onto a small subset of original hard
        // halfspaces. Each new plane comes from a full affine/input scan;
        // dependent planes, capacity or budget exhaustion merely return a
        // proposal to the unchanged full validator and native IPM continuation.
        void repairJoint(std::vector<JointPosition>& jerks, int& remaining)
        {
            auto& w = joint_repair;
            constexpr int cap = JointRepairScratch::capacity;
            using SmallMatrix = Eigen::Matrix<double,cap,cap>;
            using SmallVector = Eigen::Matrix<double,cap,1>;
            SmallMatrix gram = SmallMatrix::Identity();
            SmallVector rhs = SmallVector::Zero(), lambda = rhs;
            std::array<bool,cap> active{};
            std::array<std::array<int,5>,cap> identities{};
            int count = 0;
            joint_repair_stop="budget";
            joint_repair_planes=0;
            for(int k=0;k<N;++k)
                for(int j=0;j<n;++j) w.base(k,j) = jerks[k][j]/limits.jerk_max[j];
            w.inputs = w.base;
            while(remaining > 0)
            {
                w.states[0].setZero();
                for(int k=0;k<N;++k)
                    w.states[k+1].noalias() = A*w.states[k]+B*w.inputs.row(k).transpose();
                int knot=-1, axis=-1, row=-1, input_axis=-1;
                double largest=1e-12, sign=1, bound=0;
                const auto consider = [&](int k,int x,int r,int u,double value,double lo,double hi)
                {
                    const double residual=std::max(lo-value,value-hi);
                    if(residual > largest)
                    {
                        largest=residual; knot=k; axis=x; row=r; input_axis=u;
                        sign=lo-value >= value-hi ? 1 : -1;
                        bound=sign > 0 ? lo : -hi;
                    }
                };
                for(int k=0;k<=N;++k)
                {
                    const auto& s=stages[k];
                    if(k) for(int j=0;j<nx;++j)
                        consider(k,j,-1,-1,w.states[k][j],s.xlo[j],s.xhi[j]);
                    if(k<N) for(int j=0;j<n;++j)
                        consider(k,-1,-1,j,w.inputs(k,j),-1,1);
                    auto values=w.values.head(s.used);
                    const Eigen::VectorXd u=k<N ? w.inputs.row(k).transpose().eval() : Eigen::VectorXd::Zero(n);
                    rowValues(k,w.states[k],u,values);
                    for(int r=0;r<s.used;++r) consider(k,-1,r,-1,values[r],s.lo[r],s.hi[r]);
                }
                if(knot<0 || !std::isfinite(largest)) { joint_repair_stop="scan complete or nonfinite"; break; }
                const std::array<int,5> identity{knot,axis,row,input_axis,int(sign)};
                int added=0;
                while(added<count && identities[added]!=identity) ++added;
                if(added==count)
                {
                    if(count==cap) { joint_repair_stop="plane capacity"; break; }
                    auto& g=w.gradients[count]; auto& d=w.directions[count];
                    g.setZero(); w.adjoint.setZero();
                    if(input_axis>=0) g(knot,input_axis)=sign;
                    else
                    {
                        if(axis>=0) w.adjoint[axis]=sign;
                        else
                        {
                            if(knot) for(int j=0;j<nx;++j) w.adjoint[j]=sign*stateCoefficient(knot,row,j);
                            if(knot<N) for(int j=0;j<n;++j) g(knot,j)=sign*inputCoefficient(knot,row,j);
                        }
                        for(int k=knot-1;k>=0;--k)
                        {
                            g.row(k).noalias()=w.adjoint.transpose()*B;
                            w.adjoint=(A.transpose()*w.adjoint).eval();
                        }
                    }
                    metricDirection(g,d);
                    const double norm=g.cwiseProduct(d).sum();
                    if(!d.allFinite() || !std::isfinite(norm) || norm<=1e-300)
                    { joint_repair_stop="invalid metric direction"; break; }
                    const double scale=std::sqrt(norm);
                    rhs[count]=(bound-g.cwiseProduct(w.base).sum()+2e-12)/scale;
                    g/=scale; d/=scale;
                    for(int j=0;j<=count;++j)
                        gram(count,j)=gram(j,count)=g.cwiseProduct(w.directions[j]).sum();
                    identities[count]=identity; ++count; joint_repair_planes=count;
                }
                // A violated plane already active at the equality solution
                // indicates roundoff/dependence; continuing IPM is preferable.
                if(active[added]) { joint_repair_stop="active plane residual"; break; }
                active[added]=true;
                bool solved=false;
                while(remaining>0)
                {
                    std::array<int,cap> indices{}; int size=0;
                    for(int j=0;j<count;++j) if(active[j]) indices[size++]=j;
                    if(!size) { solved=true; break; }
                    SmallMatrix system=SmallMatrix::Identity();
                    SmallVector target=SmallVector::Zero();
                    for(int r=0;r<size;++r)
                    {
                        target[r]=rhs[indices[r]];
                        for(int c=0;c<size;++c) system(r,c)=gram(indices[r],indices[c]);
                    }
                    --remaining;
                    Eigen::LDLT<SmallMatrix> factor(system);
                    if(factor.info()!=Eigen::Success || (factor.vectorD().array()<=1e-12).any())
                    { joint_repair_stop="dependent planes"; break; }
                    const SmallVector z=factor.solve(target);
                    if(!z.allFinite() || (system*z-target).cwiseAbs().maxCoeff()>1e-9*(1+target.cwiseAbs().maxCoeff()))
                    { joint_repair_stop="small-system residual"; break; }
                    double step=1;
                    for(int j=0;j<size;++j) if(z[j]<=0)
                    {
                        const double old=lambda[indices[j]];
                        if(old-z[j]>0) step=std::min(step,old/(old-z[j]));
                    }
                    for(int j=0;j<size;++j) lambda[indices[j]]+=step*(z[j]-lambda[indices[j]]);
                    if(step==1 && (z.head(size).array()>0).all()) { solved=true; break; }
                    for(int j=0;j<size;++j) if(lambda[indices[j]]<=1e-14)
                    { lambda[indices[j]]=0; active[indices[j]]=false; }
                }
                if(!solved) break;
                w.inputs=w.base;
                for(int j=0;j<count;++j) w.inputs.noalias()+=lambda[j]*w.directions[j];
                if(!w.inputs.allFinite()) { w.inputs=w.base; joint_repair_stop="nonfinite inputs"; break; }
            }
            for(int k=0;k<N;++k)
                for(int j=0;j<n;++j) jerks[k][j]=std::clamp(w.inputs(k,j),-1.,1.)*limits.jerk_max[j];
        }

        // Bounded hard-row projection in jerk coordinates. State components
        // are never patched; every update is propagated through A/B again.
        void repair(std::vector<JointPosition>& jerks, int& remaining)
        {
            if (remaining <= 0) return;
            prepareMetric();
            if(feedback.qp_joint_row_repair && metric_valid) { repairJoint(jerks,remaining); return; }
            Eigen::MatrixXd inputs(N, n), direction(N, n), gradient(N, n);
            for (int k = 0; k < N; ++k)
                for (int j = 0; j < n; ++j) inputs(k, j) = jerks[k][j] / limits.jerk_max[j];
            std::vector<Eigen::VectorXd> states(N + 1, Eigen::VectorXd::Zero(nx));
            constexpr double allowance = 1e-12;
            while (remaining > 0)
            {
                for (int k = 0; k < N; ++k) states[k + 1].noalias() = A * states[k] + B * inputs.row(k).transpose();
                int knot = -1, axis = -1, row = -1;
                double largest = allowance, sign = 1;
                const auto consider = [&](int k, int state_axis, int general, double value, double lo, double hi)
                {
                    const double residual = std::max(lo - value, value - hi);
                    if (residual > largest)
                    {
                        largest = residual; knot = k; axis = state_axis; row = general;
                        sign = lo - value >= value - hi ? 1 : -1;
                    }
                };
                for (int k = 0; k <= N; ++k)
                {
                    const auto& s = stages[k];
                    if (k)
                        for (int j = 0; j < nx; ++j) consider(k, j, -1, states[k][j], s.xlo[j], s.xhi[j]);
                    Eigen::VectorXd values = Eigen::VectorXd::Zero(s.used);
                    const Eigen::VectorXd u = k < N ? inputs.row(k).transpose().eval() : Eigen::VectorXd::Zero(n);
                    rowValues(k, states[k], u, values);
                    for (int r = 0; r < s.used; ++r) consider(k, -1, r, values[r], s.lo[r], s.hi[r]);
                }
                if (knot < 0 || !std::isfinite(largest)) break;
                gradient.setZero();
                Eigen::VectorXd adjoint = Eigen::VectorXd::Zero(nx);
                if (axis >= 0) adjoint[axis] = sign;
                else
                {
                    if (knot)
                        for (int j = 0; j < nx; ++j) adjoint[j] = sign * stateCoefficient(knot, row, j);
                    if (knot < N)
                        for (int j = 0; j < n; ++j) gradient(knot, j) = sign * inputCoefficient(knot, row, j);
                }
                for (int k = knot - 1; k >= 0; --k)
                {
                    gradient.row(k).noalias() = adjoint.transpose() * B;
                    adjoint = (A.transpose() * adjoint).eval();
                }
                direction = gradient;
                if (metric_valid)
                    metricDirection(gradient,direction);
                const auto clipBlocked = [&]
                {
                    for (int k = 0; k < N; ++k)
                        for (int j = 0; j < n; ++j)
                            if ((inputs(k, j) <= -1 && direction(k, j) < 0) ||
                                (inputs(k, j) >= 1 && direction(k, j) > 0)) direction(k, j) = 0;
                };
                clipBlocked();
                double norm = gradient.cwiseProduct(direction).sum();
                if (!direction.allFinite() || !std::isfinite(norm) || norm <= 1e-300)
                {
                    direction = gradient;
                    clipBlocked();
                    norm = gradient.cwiseProduct(direction).sum();
                }
                if (!std::isfinite(norm) || norm <= 1e-300) break;
                const double step = (largest + 2 * allowance) / norm;
                if (!std::isfinite(step)) break;
                inputs = (inputs + step * direction).cwiseMax(-1).cwiseMin(1);
                --remaining;
            }
            for (int k = 0; k < N; ++k)
                for (int j = 0; j < n; ++j) jerks[k][j] = inputs(k, j) * limits.jerk_max[j];
        }
        Impl(MpcConfig c, robot_model::JointLimit l, estimation::ServoFeedbackConfig f, int samples, int rows)
            : config(c),
              limits(l),
              feedback(std::move(f)),
              n(l.dof),
              N(c.horizon),
              nx(4 * n),
              ng(2 * samples * rows + n),
              S(samples),
              T(c.dt),
              tau(feedback.time_constant_s)
        {
            if (n <= 0 || n > int(constants::kMaxAxes) || N <= 0 || samples <= 0 || rows <= 0 || !std::isfinite(tau) ||
                tau <= 0 || feedback.qp_primal_check_after < 0 ||
                feedback.qp_primal_check_after >= feedback.maximum_qp_iterations ||
                !std::isfinite(feedback.qp_geometry_row_scale) || feedback.qp_geometry_row_scale < 1 ||
                feedback.qp_geometry_row_scale > 1e6)
                throw std::invalid_argument("invalid augmented feedback QP dimensions");
            if (feedback.qp_seed_repair_budget < 0 || feedback.qp_seed_repair_budget > 8)
                throw std::invalid_argument("feedback seed repair budget must be in 0..8");
            if(!std::isfinite(config.hpipm_geometry_backoff_m) || config.hpipm_geometry_backoff_m<0 ||
               config.hpipm_geometry_backoff_m>.001)
                throw std::invalid_argument("feedback geometry backoff must be within 0..1 mm");
            const int execution_samples=feedback.execution_segment_samples;
            if(execution_samples && (execution_samples<samples || execution_samples>16 ||
                execution_samples%samples || std::abs(T/execution_samples-.001)>1e-12))
                throw std::invalid_argument("feedback execution samples must retain the original grid and use 1 ms within 1..16 samples");
            if(execution_samples>samples)
            {
                ng+=2*(execution_samples-samples)*rows;
                S=execution_samples;
            }
            if(!std::isfinite(feedback.qp_tail_clearance_guard_m) || feedback.qp_tail_clearance_guard_m<0 ||
               feedback.qp_tail_clearance_guard_m>.001 ||
               (feedback.qp_tail_clearance_guard_m>0 && !execution_samples))
                throw std::invalid_argument("feedback tail clearance guard needs 0..1 mm and explicit 1 ms execution samples");
            if(feedback.qp_slack_initialization < -1 || feedback.qp_slack_initialization > 3)
                throw std::invalid_argument("feedback slack initialization must be -1, 0, 1, 2 or 3");
            if(feedback.qp_slack_initialization==3 && !feedback.qp_warm_start)
                throw std::invalid_argument("fresh feedback interior requires a warm primal");
            if (feedback.qp_condensed_horizon < 0 || feedback.qp_condensed_horizon > N)
                throw std::invalid_argument("feedback condensed horizon must be in 0..N");
#ifndef MICROI_MPC_HPIPM_HAS_HOT_START
            if (feedback.qp_primal_check_after)
                throw std::invalid_argument("feedback checkpoint requires modern HPIPM initialization");
            if(feedback.qp_slack_initialization >= 0)
                throw std::invalid_argument("feedback slack initialization override requires modern HPIPM");
#endif
            for (int j = 0; j < n; ++j)
                if (!std::isfinite(limits.jerk_max[j]) || limits.jerk_max[j] <= 0)
                    throw std::invalid_argument("feedback QP requires positive finite jerk limits");
            dim_mem.resize(d_ocp_qp_dim_memsize(N));
            d_ocp_qp_dim_create(N, &dim, dim_mem.data());
            stages.resize(N + 1);
            free_states.assign(N + 1, Eigen::VectorXd::Zero(nx));
            reachable_lower.assign(N+1,Eigen::VectorXd::Zero(nx));
            reachable_upper=reachable_lower;
            stage_errors.resize(N+1);
            stage_geometry.resize(N+1);
            for(auto& samples_at_stage:stage_geometry) samples_at_stage.reserve(2*S);
            if(feedback.qp_parallel_rows) stage_visits=std::make_unique<std::atomic<unsigned char>[]>(N+1);
            A = Eigen::MatrixXd::Identity(nx, nx);
            B = Eigen::MatrixXd::Zero(nx, n);
            const double decay = std::exp(-T / tau), one = -std::expm1(-T / tau);
            const double m1 = T - tau * one, m2 = T * T / 2 - tau * T + tau * tau * one;
            const double m3 = T * T * T / 6 - tau * T * T / 2 + tau * tau * T - tau * tau * tau * one;
            for (int j = 0; j < n; ++j)
            {
                A(j, n + j) = 1;
                A(j, 2 * n + j) = .5;
                A(n + j, 2 * n + j) = 1;
                A(3 * n + j, j) = one;
                A(3 * n + j, n + j) = m1 / T;
                A(3 * n + j, 2 * n + j) = m2 / (T * T);
                A(3 * n + j, 3 * n + j) = decay;
                B(j, j) = T * T * T * limits.jerk_max[j] / 6;
                B(n + j, j) = T * T * T * limits.jerk_max[j] / 2;
                B(2 * n + j, j) = T * T * T * limits.jerk_max[j];
                B(3 * n + j, j) = m3 * limits.jerk_max[j];
            }
            native_scale = Eigen::VectorXd::Ones(nx);
            if (config.hpipm_state_scaling)
                for (int j = 0; j < n; ++j)
                {
                    native_scale[j] = native_scale[3 * n + j] = .1;
                    native_scale[n + j] = std::max(1e-6, limits.velocity_max[j] * T);
                    native_scale[2 * n + j] = std::max(1e-6, limits.acceleration_max[j] * T * T);
                    if (feedback.qp_velocity_coordinates)
                        native_scale[3 * n + j] = native_scale[n + j];
                }
            native_A = A;
            native_B = B;
            if (feedback.qp_velocity_coordinates)
                for (int j = 0; j < n; ++j)
                {
                    // y = [dq,T*dv,T^2*da,T*(dq-dz)/tau]. This invertible
                    // shear avoids subtracting nearly equal position states
                    // in the native actual-velocity rows and cost.
                    native_A.row(3 * n + j).setZero();
                    native_A(3 * n + j, n + j) = one;
                    native_A(3 * n + j, 2 * n + j) = m1 / T;
                    native_A(3 * n + j, 3 * n + j) = decay;
                    native_B(3 * n + j, j) = T * m2 * limits.jerk_max[j];
                }
            for (int r = 0; r < nx; ++r)
            {
                native_B.row(r) /= native_scale[r];
                for (int c = 0; c < nx; ++c) native_A(r, c) *= native_scale[c] / native_scale[r];
            }
            idx_x.resize(nx);
            idx_u.resize(n);
            std::iota(idx_x.begin(), idx_x.end(), 0);
            std::iota(idx_u.begin(), idx_u.end(), 0);
            input_lo = Eigen::VectorXd::Constant(n, -1);
            input_hi = Eigen::VectorXd::Ones(n);
            native_zero = Eigen::VectorXd::Zero(nx);
            native_row_counts.resize(N+1,-1);
            if(feedback.qp_joint_row_repair)
            {
                auto& w=joint_repair;
                w.inputs=w.base=Eigen::MatrixXd::Zero(N,n);
                w.states.assign(N+1,Eigen::VectorXd::Zero(nx));
                w.values=Eigen::VectorXd::Zero(ng); w.adjoint=Eigen::VectorXd::Zero(nx);
                for(auto& g:w.gradients) g=Eigen::MatrixXd::Zero(N,n);
                for(auto& d:w.directions) d=Eigen::MatrixXd::Zero(N,n);
            }
            for (int k = 0; k <= N; ++k)
            {
                // Only the first segment uses the denser execution grid.
                // Terminal state rows have no future geometry samples.
                const int stage_samples=k==0 ? S : samples;
                const int capacity=n+(k<N ? 2*stage_samples*rows : 0);
                d_ocp_qp_dim_set_nx(k, k ? nx : 0, &dim);
                d_ocp_qp_dim_set_nu(k, k < N ? n : 0, &dim);
                d_ocp_qp_dim_set_nbx(k, k ? nx : 0, &dim);
                d_ocp_qp_dim_set_nbu(k, k < N ? n : 0, &dim);
                d_ocp_qp_dim_set_ng(k, capacity, &dim);
                auto& s = stages[k];
                int sx = k ? nx : 0, su = k < N ? n : 0;
                s.Q = Eigen::MatrixXd::Zero(sx, sx);
                s.R = Eigen::MatrixXd::Zero(su, su);
                // These Hessians depend only on this immutable solver's
                // configuration/model. References and free responses change
                // the linear terms, which are rebuilt on every root solve.
                for (int j = 0; j < n; ++j)
                {
                    if (k)
                    {
                        const double wp = config.weight_tracking;
                        const double wv = config.weight_track_velocity*T*T;
                        const double wa = config.weight_track_acceleration/(T*T);
                        const double gain = 2*wv/(tau*tau);
                        s.Q(3*n+j,3*n+j) += 2*wp;
                        s.Q(j,j) += gain;
                        s.Q(3*n+j,3*n+j) += gain;
                        s.Q(j,3*n+j) -= gain;
                        s.Q(3*n+j,j) -= gain;
                        s.Q(2*n+j,2*n+j) += 2*wa;
                    }
                    if (k < N)
                    {
                        const double w = std::max(1e-12,config.weight_track_jerk*std::pow(T,6));
                        s.R(j,j) = 2*w*limits.jerk_max[j]*limits.jerk_max[j];
                    }
                }
                s.C = Eigen::MatrixXd::Zero(capacity, sx);
                s.D = Eigen::MatrixXd::Zero(capacity, su);
                if (feedback.qp_factored_geometry)
                {
                    s.gradients.resize(capacity, n);
                    s.row_basis.resize(capacity, -1);
                    s.bases.reserve(2 * stage_samples);
                }
                s.q = Eigen::VectorXd::Zero(sx);
                s.r = Eigen::VectorXd::Zero(su);
                s.lo = Eigen::VectorXd::Constant(capacity, -1);
                s.hi = Eigen::VectorXd::Ones(capacity);
                s.xlo = Eigen::VectorXd::Zero(sx);
                s.xhi = s.xlo;
                s.native_Q = s.Q;
                if (feedback.qp_velocity_coordinates && k)
                    for (int j = 0; j < n; ++j)
                    {
                        const int z = 3*n+j;
                        s.native_Q.col(j) += s.native_Q.col(z);
                        s.native_Q.col(z) *= -tau/T;
                        s.native_Q.row(j) += s.native_Q.row(z);
                        s.native_Q.row(z) *= -tau/T;
                    }
                if (k)
                    for (int r = 0; r < nx; ++r)
                        for (int c = 0; c < nx; ++c)
                            s.native_Q(r,c) = s.native_Q(r,c)*native_scale[r]*native_scale[c];
                s.native_q = s.q;
                s.native_xlo = s.xlo;
                s.native_xhi = s.xhi;
                s.packed_C.resize(capacity * sx);
                s.packed_D.resize(capacity * su);
                s.packed_lo.resize(capacity);
                s.packed_hi.resize(capacity);
                s.selected.reserve(capacity);
                s.eligible.reserve(capacity);
                s.initial_rows.resize(capacity);
                s.retained.resize(capacity);
                s.keys.resize(capacity);
                s.lower_mask.resize(capacity, 1);
                s.upper_mask.resize(capacity, 1);
                s.packed_lower_mask.resize(capacity);
                s.packed_upper_mask.resize(capacity);
            }
            if (feedback.qp_lqr_seed || feedback.qp_riccati_metric)
            {
                lqr_curvature.resize(n);
                for (int j = 0; j < n; ++j)
                {
                    const int index[4]{j, n+j, 2*n+j, 3*n+j};
                    Eigen::Matrix4d a;
                    Eigen::Vector4d b;
                    for (int r=0; r<4; ++r)
                    {
                        b[r]=B(index[r],j);
                        for (int c=0; c<4; ++c) a(r,c)=A(index[r],index[c]);
                    }
                    lqr_curvature[j].initialize(N,a,b,[&](int k) -> Eigen::Matrix4d
                    {
                        Eigen::Matrix4d q=Eigen::Matrix4d::Zero();
                        if(k) for(int r=0;r<4;++r) for(int c=0;c<4;++c)
                            q(r,c)=stages[k].Q(index[r],index[c]);
                        return q;
                    },[&](int k){return stages[k].R(j,j);});
                }
            }
            if (feedback.qp_reuse_rows)
            {
                previous_rows.reserve((N + 1) * ng);
                current_rows.reserve((N + 1) * ng);
            }
            qp_mem.resize(d_ocp_qp_memsize(&dim));
            d_ocp_qp_create(&dim, &qp, qp_mem.data());
            sol_mem.resize(d_ocp_qp_sol_memsize(&dim));
            d_ocp_qp_sol_create(&dim, &solution, sol_mem.data());
            arg_mem.resize(d_ocp_qp_ipm_arg_memsize(&dim));
            d_ocp_qp_ipm_arg_create(&dim, &arg, arg_mem.data());
            d_ocp_qp_ipm_arg_set_default(config.hpipm_speed_mode ? SPEED : BALANCE, &arg);
            int ric = 0, warm = 0, iterations = feedback.maximum_qp_iterations, split = 1;
            double tol = 1e-8, stat = 1e-7, mu = config.hpipm_mu0 > 0 ? config.hpipm_mu0 : .1;
            stat *= std::min(1.0, native_scale.minCoeff());
            double primal_tol = tol / std::max(1.0, native_scale.maxCoeff());
            if (feedback.qp_velocity_coordinates)
            {
                double inverse_transpose_norm = 1, residual_gain = 1;
                for (int j = 0; j < n; ++j)
                {
                    inverse_transpose_norm = std::max({inverse_transpose_norm,
                        1 / native_scale[j] + T / (tau * native_scale[3 * n + j]),
                        1 / native_scale[n + j], 1 / native_scale[2 * n + j]});
                    residual_gain = std::max({residual_gain, native_scale[j] + tau / T * native_scale[3 * n + j],
                        native_scale[n + j], native_scale[2 * n + j], native_scale[3 * n + j] / T});
                }
                stat = 1e-7 / inverse_transpose_norm;
                primal_tol = tol / residual_gain;
            }
            d_ocp_qp_ipm_arg_set_ric_alg(&ric, &arg);
            d_ocp_qp_ipm_arg_set_warm_start(&warm, &arg);
            d_ocp_qp_ipm_arg_set_iter_max(&iterations, &arg);
            d_ocp_qp_ipm_arg_set_split_step(&split, &arg);
            d_ocp_qp_ipm_arg_set_mu0(&mu, &arg);
#ifdef MICROI_MPC_HPIPM_HAS_HOT_START
            if(feedback.qp_slack_initialization >= 0 && feedback.qp_slack_initialization < 3)
                d_ocp_qp_ipm_arg_set_t0_init(&feedback.qp_slack_initialization,&arg);
#endif
            d_ocp_qp_ipm_arg_set_tol_stat(&stat, &arg);
            d_ocp_qp_ipm_arg_set_tol_eq(&primal_tol, &arg);
            d_ocp_qp_ipm_arg_set_tol_ineq(&primal_tol, &arg);
            d_ocp_qp_ipm_arg_set_tol_comp(&tol, &arg);
            ws_mem.resize(d_ocp_qp_ipm_ws_memsize(&dim, &arg));
            d_ocp_qp_ipm_ws_create(&dim, &arg, &workspace, ws_mem.data());
            condensed_N = feedback.qp_condensed_horizon > 0 ? feedback.qp_condensed_horizon : N;
            if (condensed_N < N)
            {
                condensed_dim_mem.resize(d_ocp_qp_dim_memsize(condensed_N));
                d_ocp_qp_dim_create(condensed_N, &condensed_dim, condensed_dim_mem.data());
                blocks.resize(condensed_N + 1);
                d_part_cond_qp_compute_block_size(N, condensed_N, blocks.data());
                cond_arg_mem.resize(d_part_cond_qp_arg_memsize(condensed_N));
                d_part_cond_qp_arg_create(condensed_N, &cond_arg, cond_arg_mem.data());
                d_part_cond_qp_arg_set_default(&cond_arg);
                d_part_cond_qp_arg_set_ric_alg(0, &cond_arg);
                d_part_cond_qp_arg_set_comp_prim_sol(1, &cond_arg);
                d_part_cond_qp_arg_set_comp_dual_sol_eq(0, &cond_arg);
                d_part_cond_qp_arg_set_comp_dual_sol_ineq(0, &cond_arg);
                if (!createCondensed(true)) throw std::runtime_error("feedback maximum condensed allocation failed");
            }
        }
    };
    FeedbackMpcSolver::FeedbackMpcSolver(MpcConfig c, robot_model::JointLimit l, estimation::ServoFeedbackConfig f,
                                         int s, int r)
        : impl_(std::make_unique<Impl>(c, l, std::move(f), s, r))
    {
    }
    FeedbackMpcSolver::~FeedbackMpcSolver() = default;
    FeedbackQpDiagnostics FeedbackMpcSolver::diagnostics() const noexcept { return impl_->diagnostics; }
    void FeedbackMpcSolver::setStageExecutor(FeedbackStageExecutor executor)
    { impl_->stage_executor=std::move(executor); }

    FeedbackTrajectory FeedbackMpcSolver::rollout(const estimation::CommandState& initial,
                                                  const estimation::ServoPredictionState& state,
                                                  const std::vector<JointPosition>& jerks) const
    {
        auto& p = *impl_;
        FeedbackTrajectory out;
        out.command.predicted_knots.reserve(p.N);
        out.command.predicted_velocities.reserve(p.N);
        out.command.predicted_accelerations.reserve(p.N);
        out.command.predicted_jerks.reserve(p.N);
        out.internal_position.reserve(p.N);
        auto c = initial;
        auto z = state.internal_position;
        for (int k = 0; k < p.N; ++k)
        {
            const auto jerk = k < int(jerks.size()) ? jerks[k] : JointPosition{};
            for (int j = 0; j < p.n; ++j)
                z[j] = estimation::servoCubic(z[j], c.q[j], c.v[j], c.a[j], jerk[j], p.T, p.tau);
            c = estimation::commandAt({0, p.T, c.q, c.v, c.a, jerk}, p.T);
            out.command.predicted_knots.push_back(c.q);
            out.command.predicted_velocities.push_back(c.v);
            out.command.predicted_accelerations.push_back(c.a);
            out.command.predicted_jerks.push_back(jerk);
            out.internal_position.push_back(z);
        }
        out.command.next_command = out.command.predicted_knots.front();
        out.command.next_jerk = out.command.predicted_jerks.front();
        out.command.dof = p.n;
        return out;
    }

    double FeedbackMpcSolver::objective(const FeedbackTrajectory& plan, const estimation::ServoPredictionState& state,
                                        const reference::ReferenceBuffer& reference, std::size_t start) const
    {
        auto& p = *impl_;
        double value = 0;
        for (int k = 0; k < p.N; ++k)
        {
            reference::NominalState r{};
            reference.getState(start + k, r);
            for (int j = 0; j < p.n; ++j)
            {
                double ep = plan.internal_position[k][j] - r.position[j];
                double ev = (plan.command.predicted_knots[k][j] - plan.internal_position[k][j]) / p.tau - r.velocity[j];
                double ea = plan.command.predicted_accelerations[k][j] - r.acceleration[j];
                double ej = plan.command.predicted_jerks[k][j] - r.jerk[j];
                // Both actual reference and actual prediction include the same
                // frozen output bias; the compensated MIR goal carries feedback.
                value += p.config.weight_tracking * ep * ep + p.config.weight_track_velocity * p.T * p.T * ev * ev +
                         p.config.weight_track_acceleration * p.T * p.T * ea * ea +
                         std::max(1e-12, p.config.weight_track_jerk * std::pow(p.T, 6)) * ej * ej;
            }
        }
        (void)state;
        return value;
    }

    Result<FeedbackTrajectory> FeedbackMpcSolver::solve(const estimation::CommandState& initial,
                                                        const estimation::ServoPredictionState& state,
                                                        const reference::ReferenceBuffer& reference, std::size_t start,
                                                        const FeedbackTrajectory& anchor,
                                                        const std::vector<FeedbackGeometrySample>& geometry,
                                                        double trust)
    {
        auto& p = *impl_;
        using Out = Result<FeedbackTrajectory>;
        auto begin = std::chrono::steady_clock::now();
        auto phase_cpu_begin = ThreadWork::read();
        ++p.diagnostics.calls;
        if(p.feedback.qp_parallel_rows && !p.stage_executor)
            return Out::failure(ErrorCode::kInvalidArgument,"parallel feedback rows require an attached synchronous stage executor");
        if (p.refinement_depth == 0)
        {
            // Share one configured budget across every native row view of
            // this frozen problem, including constraint-generation retries.
            p.checkpoint_repair_remaining = std::clamp(p.config.hpipm_primal_polish_iterations,0,32);
            p.joint_repair_stop="not used";
            p.joint_repair_planes=0;
            p.force_full_rows = false;
            p.refinement_seed = nullptr;
            p.feasible_seed.reset();
            for (auto& stage : p.stages) std::fill(stage.retained.begin(), stage.retained.end(), 0);
            if (p.feedback.qp_reuse_rows)
            {
                p.previous_rows.swap(p.current_rows);
                p.current_rows.clear();
                if (!p.row_epoch_valid && state.valid && std::isfinite(state.tail_time_s))
                { p.row_epoch = state.tail_time_s; p.row_epoch_valid = true; }
            }
        }
        if (p.refinement_depth == 0) p.assembled_ready = false;
        if (!state.valid || trust <= 0)
            return Out::failure(ErrorCode::kInvalidArgument, "invalid feedback prediction snapshot");
        if (anchor.command.predicted_jerks.size() != std::size_t(p.N) ||
            anchor.command.predicted_knots.size() != std::size_t(p.N) ||
            anchor.command.predicted_velocities.size() != std::size_t(p.N) ||
            anchor.command.predicted_accelerations.size() != std::size_t(p.N) ||
            anchor.internal_position.size() != std::size_t(p.N))
            return Out::failure(ErrorCode::kInvalidArgument, "incomplete feedback anchor trajectory");
        for (int j = 0; j < p.n; ++j)
            if (!std::isfinite(initial.q[j]) || !std::isfinite(initial.v[j]) || !std::isfinite(initial.a[j]) ||
                !std::isfinite(state.internal_position[j]) || !std::isfinite(state.bias[j]))
                return Out::failure(ErrorCode::kInvalidArgument, "nonfinite feedback QP initial state");
        if (p.refinement_depth == 0)
        {
            const auto free = rollout(initial, state, {});
            for (int k = 0; k <= p.N; ++k)
                for (int j = 0; j < p.n; ++j)
                {
                    auto& x = p.free_states[k];
                    x[j] = k ? free.command.predicted_knots[k - 1][j] : initial.q[j];
                    x[p.n + j] = p.T * (k ? free.command.predicted_velocities[k - 1][j] : initial.v[j]);
                    x[2 * p.n + j] = p.T * p.T * (k ? free.command.predicted_accelerations[k - 1][j] : initial.a[j]);
                    x[3 * p.n + j] = k ? free.internal_position[k - 1][j] : state.internal_position[j];
                }
        }
        const auto freeState = [&](int k) -> const Eigen::VectorXd& { return p.free_states[k]; };
        int installed = 0;
        if (p.refinement_depth > 0)
        {
            for (const auto& stage : p.stages) installed += stage.used;
            installed -= p.N * p.n;
        }
        if (p.refinement_depth == 0)
        {
            for(auto& points:p.stage_geometry) points.clear();
            for(const auto& sample:geometry)
            {
                if(sample.stage<0 || sample.stage>=p.N || sample.offset_s<=0 || sample.offset_s>p.T+1e-12)
                    return Out::failure(ErrorCode::kInvalidArgument,"invalid feedback geometry sample");
                p.stage_geometry[sample.stage].push_back(&sample);
            }
            const auto assembled=p.runStages([&](int k) -> Result<void>
            {

                auto& s = p.stages[k];
                s.geometry_rows=0;s.build_hint_matches=0;
                if (p.feedback.qp_factored_geometry)
                {
                    s.C.topRows(p.n).setZero();
                    s.D.topRows(p.n).setZero();
                    s.bases.clear();
                    std::fill(s.row_basis.begin(), s.row_basis.end(), -1);
                }
                else { s.C.setZero(); s.D.setZero(); }
                s.q.setZero();
                s.r.setZero();
                s.lo.setConstant(-1);
                s.hi.setOnes();
                s.used = 0;
                std::fill(s.keys.begin(), s.keys.end(), 0);
                const auto& x = freeState(k);
                if (k)
                {
                    reference::NominalState ref{};
                    if (!reference.getState(start + k - 1, ref))
                        return Result<void>::failure(ErrorCode::kInvalidArgument, "feedback MPC needs timed MIR states");
                    for (int j = 0; j < p.n; ++j)
                    {
                        double wp = p.config.weight_tracking, wv = p.config.weight_track_velocity * p.T * p.T;
                        double wa = p.config.weight_track_acceleration / (p.T * p.T);
                        s.q[3 * p.n + j] += 2 * wp * (x[3 * p.n + j] - ref.position[j]);
                        double ev = (x[j] - x[3 * p.n + j]) / p.tau - ref.velocity[j];
                        s.q[j] += 2 * wv * ev / p.tau;
                        s.q[3 * p.n + j] -= 2 * wv * ev / p.tau;
                        s.q[2 * p.n + j] += 2 * wa * (x[2 * p.n + j] - p.T * p.T * ref.acceleration[j]);
                        double qmargin = p.limits.acceleration_max[j] * p.T * p.T / 8;
                        double vmax = p.limits.velocity_max[j] - p.limits.jerk_max[j] * p.T * p.T / 8;
                        if (vmax <= 0) vmax = p.limits.velocity_max[j];
                        double amax = p.limits.acceleration_max[j] - 1e-7 * p.limits.jerk_max[j] * p.T;
                        double aq = anchor.command.predicted_knots[k - 1][j], az = anchor.internal_position[k - 1][j];
                        s.xlo[j] = std::max(p.limits.position_min[j] + qmargin, aq - trust) - x[j];
                        s.xhi[j] = std::min(p.limits.position_max[j] - qmargin, aq + trust) - x[j];
                        s.xlo[p.n + j] = -vmax * p.T - x[p.n + j];
                        s.xhi[p.n + j] = vmax * p.T - x[p.n + j];
                        s.xlo[2 * p.n + j] = -amax * p.T * p.T - x[2 * p.n + j];
                        s.xhi[2 * p.n + j] = amax * p.T * p.T - x[2 * p.n + j];
                        s.xlo[3 * p.n + j] =
                            std::max(p.limits.position_min[j] - state.bias[j] + p.feedback.position_uncertainty_rad,
                                     az - trust) -
                            x[3 * p.n + j];
                        s.xhi[3 * p.n + j] =
                            std::min(p.limits.position_max[j] - state.bias[j] - p.feedback.position_uncertainty_rad,
                                     az + trust) -
                            x[3 * p.n + j];
                        int row = s.used++;
                        s.C(row, j) = 1 / p.tau;
                        s.C(row, 3 * p.n + j) = -1 / p.tau;
                        double vfree = (x[j] - x[3 * p.n + j]) / p.tau;
                        s.lo[row] = -p.limits.velocity_max[j] - vfree;
                        s.hi[row] = p.limits.velocity_max[j] - vfree;
                    }
                    if ((s.xlo.array() > s.xhi.array()).any())
                        return Result<void>::failure(ErrorCode::kInfeasible, "feedback trust or physical boxes infeasible");
                }
                if (k < p.N)
                    for (int j = 0; j < p.n; ++j)
                    {
                        reference::NominalState ref{};
                        reference.getState(start + k, ref);
                        double w = std::max(1e-12, p.config.weight_track_jerk * std::pow(p.T, 6));
                        s.r[j] = -2 * w * p.limits.jerk_max[j] * ref.jerk[j];
                    }
            
                for(const auto* point:p.stage_geometry[k])
                {
                    const auto& sample=*point;

                const int k = sample.stage;
                const double t = sample.offset_s;
                if (k < 0 || k >= p.N || t <= 0 || t > p.T + 1e-12)
                    return Result<void>::failure(ErrorCode::kInvalidArgument, "invalid feedback geometry sample");
                auto& s = p.stages[k];
                const auto& x = freeState(k);
                const double decay = std::exp(-t / p.tau), one = -std::expm1(-t / p.tau);
                const double m1 = t - p.tau * one, m2 = t * t / 2 - p.tau * t + p.tau * p.tau * one;
                const double m3 = t * t * t / 6 - p.tau * t * t / 2 + p.tau * p.tau * t - p.tau * p.tau * p.tau * one;
                const double cq = sample.actual ? one : 1, cv = sample.actual ? m1 / p.T : t / p.T;
                const double ca = sample.actual ? m2 / (p.T * p.T) : t * t / (2 * p.T * p.T);
                const double cz = sample.actual ? decay : 0, cu = sample.actual ? m3 : t * t * t / 6;
                JointPosition free_offset{}, input_effect{};
                for (int j = 0; j < p.n; ++j)
                {
                    free_offset[j] = cq * x[j] + cv * x[p.n + j] + ca * x[2 * p.n + j] + cz * x[3 * p.n + j] +
                        (sample.actual ? state.bias[j] : 0) - sample.geometry.anchor[j];
                    input_effect[j] = cu * p.limits.jerk_max[j];
                }
                if (p.feedback.qp_factored_geometry)
                {
                    Impl::Stage::PoseBasis basis;
                    basis.state = {cq, cv, ca, cz};
                    basis.input = cu;
                    basis.first = s.used;
                    s.bases.push_back(basis);
                }
                for (const auto& contact : sample.geometry.rows)
                {
                    if (!contact.active) continue;
                    if (s.used >= s.lo.size()) return Result<void>::failure(ErrorCode::kInfeasible, "feedback hard-row capacity exceeded");
                    int r = s.used++;
                    if (p.feedback.qp_factored_geometry)
                    {
                        s.row_basis[r] = int(s.bases.size()) - 1;
                        ++s.bases.back().count;
                    }
                if (p.feedback.qp_reuse_rows)
                {
                    const long double ticks = ((static_cast<long double>(state.tail_time_s) - p.row_epoch) +
                        sample.stage * p.T + sample.offset_s) * 1e9L;
                    if (std::isfinite(ticks) && std::abs(ticks) < 9e18L)
                    {
                        std::uint64_t key = 1469598103934665603ULL;
                        for (unsigned char c : contact.pair_key) { key ^= c; key *= 1099511628211ULL; }
                        key ^= static_cast<std::uint64_t>(std::llround(ticks)); key *= 1099511628211ULL;
                        key ^= unsigned(sample.actual) + 2 * unsigned(contact.is_self_collision);
                        s.keys[r] = key ? key : 1;
                        if (p.previous_rows.count(s.keys[r]))
                        {
                            s.retained[r] = 1;
                            
                            ++s.build_hint_matches;
                        }
                    }
                }
                    double off = 0;
                    for (int j = 0; j < p.n; ++j)
                    {
                        if (p.feedback.qp_factored_geometry) s.gradients(r, j) = contact.grad[j];
                        else if (k)
                        {
                            s.C(r, j) = contact.grad[j] * cq;
                            s.C(r, p.n + j) = contact.grad[j] * cv;
                            s.C(r, 2 * p.n + j) = contact.grad[j] * ca;
                            s.C(r, 3 * p.n + j) = contact.grad[j] * cz;
                        }
                        if (!p.feedback.qp_factored_geometry) s.D(r, j) = contact.grad[j] * input_effect[j];
                        off += contact.grad[j] * free_offset[j];
                    }
                    s.lo[r] = -contact.h - off + p.config.hpipm_geometry_backoff_m +
                              (k>0 ? p.feedback.qp_tail_clearance_guard_m : 0) +
                              (sample.actual ? p.feedback.geometry_margin_m : 0);
                    s.hi[r] = 1e6;
                    ++s.geometry_rows;
                }
            
                }
                return Result<void>::success();
            });
            if(!assembled) return Out::failure(assembled.code,assembled.message);
            for(const auto& stage:p.stages)
            {
                installed+=stage.geometry_rows;
                p.diagnostics.row_hint_matches+=stage.build_hint_matches;
                if(p.feedback.qp_reuse_rows)for(int r=0;r<stage.used;++r)
                    if(stage.retained[r] && stage.keys[r]) p.current_rows.insert(stage.keys[r]);
            }

            p.assembled_initial = initial;
            p.assembled_internal = state.internal_position;
            p.assembled_bias = state.bias;
            p.assembled_version = state.version;
            p.assembled_ready = true;
            if (p.feedback.qp_primal_check_after && p.config.hpipm_primal_polish_iterations > 0) p.prepareMetric();
        }
        // The unconstrained cost/dynamics separate by joint. Four-state
        // Riccati recursions supply a fresh primal seed, not a cached model.
        const auto phase_cpu_0=ThreadWork::read();
        recordThreadWork(phase_cpu_begin,phase_cpu_0,p.diagnostics.assembly_phase_cpu_ms[0],
                         p.diagnostics.assembly_phase_voluntary_switches[0],
                         p.diagnostics.assembly_phase_involuntary_switches[0],p.diagnostics.cpu_counter_failures);
        phase_cpu_begin=phase_cpu_0;
        const auto rows_end = std::chrono::steady_clock::now();
        p.diagnostics.assembly_rows_ms += 1000 * std::chrono::duration<double>(rows_end - begin).count();
        auto primal_seed = p.refinement_seed ? *p.refinement_seed : anchor;
        bool seed_clipped = false;
        bool lqr_available = false;
        if (p.feedback.qp_lqr_seed && p.refinement_depth == 0)
        {
            std::vector<JointPosition> hint(p.N);
            bool finite = true;
            for (int j=0; j<p.n && finite; ++j)
            {
                const int index[4]{j,p.n+j,2*p.n+j,3*p.n+j};
                finite=p.lqr_curvature[j].solve([&](int k) -> Eigen::Vector4d
                {
                    Eigen::Vector4d linear=Eigen::Vector4d::Zero();
                    if(k) for(int r=0;r<4;++r) linear[r]=p.stages[k].q[index[r]];
                    return linear;
                },[&](int k){return p.stages[k].r[j];},
                  [&](int k,double u){hint[k][j]=u*p.limits.jerk_max[j];},seed_clipped);
            }
            if (finite)
            {
                primal_seed = rollout(initial, state, hint);
                lqr_available = true;
            }
        }
        const double seed_cost = objective(anchor, state, reference, start);
        // Tracking cost alone cannot rank feasibility restoration against an
        // anchor that violates this frozen QP. A feasible proposal must still
        // pass the runtime's original nonlinear merit and complete geometry.
        const bool restoring_anchor = p.feedback.qp_feasibility_proposals && !p.scanRollout(anchor);
        std::optional<double> restoration_cost_limit;
        const auto descent = [&](const FeedbackTrajectory& result)
        {
            if (restoring_anchor && !restoration_cost_limit) return true;
            const double limit = restoring_anchor ? *restoration_cost_limit : seed_cost;
            // A repaired incumbent is feasible to the original row scan's
            // numerical tolerance. Avoid asking a finite IPM iterate to beat
            // that approximate boundary to exact objective arithmetic.
            const double tolerance = restoring_anchor ? 1e-8 : 1e-12;
            return objective(result, state, reference, start) <=
                limit + tolerance * std::max(1.0, std::abs(limit));
        };
        const bool primal_feasible = lqr_available && p.scanRollout(primal_seed);
        if (p.refinement_depth == 0 && p.feedback.qp_seed_repair_budget > 0 && !primal_feasible && !p.scanRollout(anchor))
        {
            // A shifted horizon can append an infeasible terminal segment.
            // Repair only the jerk sequence of this frozen original problem;
            // this seed never bypasses the subsequent QP or geometry checks.
            const auto began = std::chrono::steady_clock::now();
            auto repaired = anchor.command.predicted_jerks;
            int remaining = p.feedback.qp_seed_repair_budget;
            p.repair(repaired, remaining);
            p.diagnostics.seed_repair_projections += p.feedback.qp_seed_repair_budget - remaining;
            auto trial = rollout(initial, state, repaired);
            if (p.scanRollout(trial))
            {
                p.feasible_seed = std::move(trial);
                ++p.diagnostics.seed_repair_successes;
            }
            p.diagnostics.seed_repair_ms += 1000 * std::chrono::duration<double>(std::chrono::steady_clock::now() - began).count();
        }
        if (restoring_anchor && p.feedback.merit_tail_clearance_reserve && p.feasible_seed)
        {
            // An infeasible anchor cannot supply a feasible objective bound,
            // but its repaired full-row feasible seed can. Keep refining the
            // identical QP when an early feasible iterate is worse than this
            // already available incumbent; do not send it to repeated outer
            // geometry/merit rejection. Outer physical checks still decide.
            restoration_cost_limit = objective(*p.feasible_seed, state, reference, start);
            if (!std::isfinite(*restoration_cost_limit))
                return Out::failure(ErrorCode::kSolverFailed, "nonfinite feedback restoration incumbent cost");
        }
        const auto phase_cpu_1=ThreadWork::read();
        recordThreadWork(phase_cpu_begin,phase_cpu_1,p.diagnostics.assembly_phase_cpu_ms[1],
                         p.diagnostics.assembly_phase_voluntary_switches[1],
                         p.diagnostics.assembly_phase_involuntary_switches[1],p.diagnostics.cpu_counter_failures);
        phase_cpu_begin=phase_cpu_1;
        const auto seed_end = std::chrono::steady_clock::now();
        p.diagnostics.assembly_seed_ms += 1000 * std::chrono::duration<double>(seed_end - rows_end).count();
        if (primal_feasible && descent(primal_seed))
        {
            if(restoring_anchor) ++p.diagnostics.infeasible_anchor_proposals;
            ++p.diagnostics.lqr_accepts;
            for (const auto& stage : p.stages) p.diagnostics.original_rows += stage.used;
            auto& out = primal_seed.command;
            out.objective_value = objective(primal_seed, state, reference, start);
            out.active_cbf_rows = installed;
            out.solver_status = seed_clipped ? 1 : 0;
            out.solver_success = true;
            out.solver_converged = !seed_clipped;
            out.solve_time_ms = 1000 * std::chrono::duration<double>(std::chrono::steady_clock::now() - begin).count();
            p.diagnostics.assembly_ms += out.solve_time_ms;
            // A clipped seed is a feasible proposal, never an optimality certificate.
            return Out::success(std::move(primal_seed));
        }
        // Outward engineering allowance around dynamics-reachable intervals.
        // Keep all original rows for the independent post-solve full scan.
        if(p.refinement_depth==0)
        {
            p.reachable_lower[0].setZero();p.reachable_upper[0].setZero();
            for(int k=1;k<=p.N;++k)
            {
                auto& lo=p.reachable_lower[k];auto& hi=p.reachable_upper[k];
                lo=p.A*p.reachable_lower[k-1]-p.B.cwiseAbs().rowwise().sum();
                hi=p.A*p.reachable_upper[k-1]+p.B.cwiseAbs().rowwise().sum();
                lo=lo.cwiseMax(p.stages[k].xlo);hi=hi.cwiseMin(p.stages[k].xhi);
            }
        }
        const auto prepare_stage=[&](int k) -> Result<void>
        {
            auto& s = p.stages[k];
            s.row_masked_sides=0;
            const auto& reachable_lo=p.reachable_lower[k];
            const auto& reachable_hi=p.reachable_upper[k];
            s.selected.clear();
            if (p.refinement_depth > 0)
            {
                // This recursion only changes the native row view. The root
                // already classified every row of the frozen affine problem.
                for (const int r : s.eligible)
                    if (p.force_full_rows || s.retained[r] || s.initial_rows[r]) s.selected.push_back(r);
            }
            else
            {
                s.eligible.clear();
                std::fill(s.initial_rows.begin(), s.initial_rows.end(), 0);
                Eigen::VectorXd anchor_delta = Eigen::VectorXd::Zero(p.nx), anchor_input = Eigen::VectorXd::Zero(p.n);
                const auto& f = freeState(k);
                for (int j = 0; j < p.n; ++j)
                {
                    if (k < p.N) anchor_input[j] = anchor.command.predicted_jerks[k][j] / p.limits.jerk_max[j];
                    if (k)
                    {
                        anchor_delta[j] = anchor.command.predicted_knots[k - 1][j] - f[j];
                        anchor_delta[p.n + j] = p.T * anchor.command.predicted_velocities[k - 1][j] - f[p.n + j];
                        anchor_delta[2 * p.n + j] = p.T * p.T * anchor.command.predicted_accelerations[k - 1][j] - f[2 * p.n + j];
                        anchor_delta[3 * p.n + j] = anchor.internal_position[k - 1][j] - f[3 * p.n + j];
                    }
                }
                Eigen::VectorXd anchor_values = Eigen::VectorXd::Zero(s.used);
                p.rowValues(k, anchor_delta, anchor_input, anchor_values);
                if (p.feedback.qp_factored_geometry)
                    for (auto& b : s.bases)
                        for (int j = 0; j < p.n; ++j)
                        {
                            double lo = 0, hi = 0;
                            if (k)
                                for (int block = 0; block < 4; ++block)
                                {
                                    const double gain = b.state[block];
                                    const int column = block * p.n + j;
                                    lo += gain * (gain >= 0 ? reachable_lo[column] : reachable_hi[column]);
                                    hi += gain * (gain >= 0 ? reachable_hi[column] : reachable_lo[column]);
                                }
                            if (k < p.N)
                            {
                                const double radius = std::abs(b.input * p.limits.jerk_max[j]);
                                lo -= radius; hi += radius;
                            }
                            b.lower[j] = lo; b.upper[j] = hi;
                        }
                for (int r = 0; r < s.used; ++r)
                {
                    double lo = 0, hi = 0;
                    if (p.feedback.qp_factored_geometry && s.row_basis[r] >= 0)
                    {
                        const auto& b = s.bases[s.row_basis[r]];
                        for (int j = 0; j < p.n; ++j)
                        {
                            const double g = s.gradients(r, j);
                            lo += g * (g >= 0 ? b.lower[j] : b.upper[j]);
                            hi += g * (g >= 0 ? b.upper[j] : b.lower[j]);
                        }
                    }
                    else
                    {
                        if (k)
                            for (int j = 0; j < p.nx; ++j)
                            {
                                double v = s.C(r, j);
                                lo += v * (v >= 0 ? reachable_lo[j] : reachable_hi[j]);
                                hi += v * (v >= 0 ? reachable_hi[j] : reachable_lo[j]);
                            }
                        if (k < p.N)
                            for (int j = 0; j < p.n; ++j)
                            {
                                lo -= std::abs(s.D(r, j));
                                hi += std::abs(s.D(r, j));
                            }
                    }
                    const double margin = 1e-9 * (1 + std::abs(lo) + std::abs(hi));
                    // These are outward dynamics/box reachability intervals.
                    // An empty row cannot be repaired by more IPM iterations
                    // on this frozen affine problem. Keep the existing full
                    // scan allowance in addition to the rounding margin.
                    if(hi+margin+1e-7<s.lo[r] || lo-margin-1e-7>s.hi[r])
                    {
                        std::ostringstream reason;
                        reason<<"feedback affine dynamics-reachable row infeasible stage="<<k<<" row="<<r
                              <<" gap="<<std::max(s.lo[r]-hi,lo-s.hi[r]);
                        return Result<void>::failure(ErrorCode::kInfeasible,reason.str());
                    }
                    s.lower_mask[r] = p.feedback.qp_mask_redundant_sides && lo - margin >= s.lo[r] ? 0 : 1;
                    s.upper_mask[r] = p.feedback.qp_mask_redundant_sides && hi + margin <= s.hi[r] ? 0 : 1;
                    const bool exchanged_box = p.feedback.qp_velocity_coordinates && k && r < p.n;
                    if (exchanged_box || lo - margin < s.lo[r] || hi + margin > s.hi[r])
                    {
                        s.eligible.push_back(r);
                        const double slack = std::min(anchor_values[r] - s.lo[r], s.hi[r] - anchor_values[r]);
                        if (!p.config.hpipm_constraint_generation || p.force_full_rows || s.retained[r] ||
                            (k && r < p.n) || slack <= p.config.hpipm_constraint_margin_m)
                        {
                            s.selected.push_back(r);
                            s.initial_rows[r] = 1;
                        }
                    }
                }
                const bool quadratic_hint = p.config.hpipm_lqr_row_hint && lqr_available;
                if (p.config.hpipm_constraint_generation && (p.config.hpipm_reference_row_hint || quadratic_hint))
                {
                    // A reference state need not satisfy dynamics: it only adds
                    // original rows to the initial native view. Full scans decide
                    // whether the resulting proposal satisfies the hard problem.
                    Eigen::VectorXd hint = Eigen::VectorXd::Zero(p.nx), input = Eigen::VectorXd::Zero(p.n);
                    reference::NominalState ref{};
                    if (p.config.hpipm_reference_row_hint && k && reference.getState(start + k - 1, ref))
                        for (int j = 0; j < p.n; ++j)
                        {
                            hint[j] = ref.position[j] + p.tau * ref.velocity[j] - f[j];
                            hint[p.n + j] = p.T * ref.velocity[j] - f[p.n + j];
                            hint[2 * p.n + j] = p.T * p.T * ref.acceleration[j] - f[2 * p.n + j];
                            hint[3 * p.n + j] = ref.position[j] - f[3 * p.n + j];
                        }
                    if (k) hint = hint.cwiseMax(s.xlo).cwiseMin(s.xhi);
                    if (p.config.hpipm_reference_row_hint && k < p.N && reference.getState(start + k, ref))
                        for (int j = 0; j < p.n; ++j)
                            input[j] = std::clamp(ref.jerk[j] / p.limits.jerk_max[j], -1.0, 1.0);
                    // Bound the hint overhead and row growth independently of the
                    // original sample count. Existing anchor-selected rows stay.
                    std::array<std::pair<double, int>, 8> top{};
                    for (auto& entry : top) entry = {0, -1};
                    Eigen::VectorXd values(s.used);
                    p.rowValues(k, hint, input, values);
                    Eigen::VectorXd quadratic_values(s.used);
                    if (quadratic_hint)
                    {
                        hint.setZero(); input.setZero();
                        for (int j = 0; j < p.n; ++j)
                        {
                            if (k)
                            {
                                hint[j] = primal_seed.command.predicted_knots[k - 1][j] - f[j];
                                hint[p.n + j] = p.T * primal_seed.command.predicted_velocities[k - 1][j] - f[p.n + j];
                                hint[2 * p.n + j] = p.T * p.T * primal_seed.command.predicted_accelerations[k - 1][j] - f[2 * p.n + j];
                                hint[3 * p.n + j] = primal_seed.internal_position[k - 1][j] - f[3 * p.n + j];
                            }
                            if (k < p.N) input[j] = primal_seed.command.predicted_jerks[k][j] / p.limits.jerk_max[j];
                        }
                        if (k) hint = hint.cwiseMax(s.xlo).cwiseMin(s.xhi);
                        p.rowValues(k, hint, input, quadratic_values);
                    }
                    for (const int r : s.eligible)
                    {
                        if (s.initial_rows[r] || (k && r < p.n)) continue;
                        const double value = values[r];
                        double violation = p.config.hpipm_reference_row_hint ? std::max(s.lo[r] - value, value - s.hi[r]) : 0;
                        if (quadratic_hint) violation = std::max({violation, s.lo[r] - quadratic_values[r], quadratic_values[r] - s.hi[r]});
                        for (int i = 0; i < int(top.size()); ++i)
                            if (violation > top[i].first)
                            {
                                for (int j = int(top.size()) - 1; j > i; --j) top[j] = top[j - 1];
                                top[i] = {violation, r};
                                break;
                            }
                    }
                    for (const auto& entry : top)
                        if (entry.second >= 0)
                        {
                            s.selected.push_back(entry.second);
                            s.initial_rows[entry.second] = 1;
                        }
                    std::sort(s.selected.begin(), s.selected.end());
                }
            }
            const int count = s.selected.size();
            for (int r = 0; r < count; ++r)
            {
                const int original = s.selected[r];
                const double scale = k && original < p.n ? 1 : p.feedback.qp_geometry_row_scale;
                const bool exchanged_box = p.feedback.qp_velocity_coordinates && k && original < p.n;
                s.packed_lo[r] = exchanged_box ? s.xlo[3 * p.n + original] : s.lo[original] * scale;
                s.packed_hi[r] = exchanged_box ? s.xhi[3 * p.n + original] : s.hi[original] * scale;
                s.packed_lower_mask[r] = exchanged_box ? 1 : s.lower_mask[original];
                s.packed_upper_mask[r] = exchanged_box ? 1 : s.upper_mask[original];
                s.row_masked_sides += (s.packed_lower_mask[r] == 0) + (s.packed_upper_mask[r] == 0);
            }
            for(int r=0;r<count;++r)
            {
                const int original=s.selected[r];
                const double scale=k && original<p.n ? 1 : p.feedback.qp_geometry_row_scale;
                if(p.feedback.qp_factored_geometry && !p.feedback.qp_velocity_coordinates && s.row_basis[original]>=0)
                {
                    const auto& basis=s.bases[s.row_basis[original]];
                    detail::packFeedbackPoseRow(p.n,count,r,s.gradients.row(original).data(),
                        basis.state,basis.input,p.native_scale.data(),p.limits.jerk_max.data(),scale,
                        k ? s.packed_C.data() : nullptr,k<p.N ? s.packed_D.data() : nullptr);
                    continue;
                }
                if(k) for(int j=0;j<p.nx;++j)
                {
                    double coefficient=p.stateCoefficient(k,original,j);
                    if(p.feedback.qp_velocity_coordinates)
                    {
                        if(original<p.n)
                            coefficient=j==original ? 1 : j==3*p.n+original ? -p.tau/p.T : 0;
                        else if(j<p.n) coefficient+=p.stateCoefficient(k,original,3*p.n+j);
                        else if(j>=3*p.n) coefficient*= -p.tau/p.T;
                    }
                    s.packed_C[j*count+r]=coefficient*p.native_scale[j]*scale;
                }
                if(k<p.N) for(int j=0;j<p.n;++j)
                    s.packed_D[j*count+r]=p.inputCoefficient(k,original,j)*scale;
            }
            return Result<void>::success();
        };
        const auto selected=p.runStages(prepare_stage);
        if(!selected) return Out::failure(selected.code,selected.message);
        // Native HPIPM dimensions and views remain caller-only operations.
        for(int k=0;k<=p.N;++k)
        {
            d_ocp_qp_dim_set_ng(k,int(p.stages[k].selected.size()),&p.dim);
            p.diagnostics.masked_sides+=p.stages[k].row_masked_sides;
        }
        const auto phase_cpu_2=ThreadWork::read();
        recordThreadWork(phase_cpu_begin,phase_cpu_2,p.diagnostics.assembly_phase_cpu_ms[2],
                         p.diagnostics.assembly_phase_voluntary_switches[2],
                         p.diagnostics.assembly_phase_involuntary_switches[2],p.diagnostics.cpu_counter_failures);
        phase_cpu_begin=phase_cpu_2;
        const auto selection_end = std::chrono::steady_clock::now();
        p.diagnostics.assembly_selection_ms += 1000 * std::chrono::duration<double>(selection_end - seed_end).count();
        const auto native_cpu_begin = ThreadWork::read();
        if (d_ocp_qp_memsize(&p.dim) > p.qp_mem.size() || d_ocp_qp_sol_memsize(&p.dim) > p.sol_mem.size() ||
            d_ocp_qp_ipm_ws_memsize(&p.dim, &p.arg) > p.ws_mem.size())
            return Out::failure(ErrorCode::kModelError, "augmented QP preallocation exceeded");
        bool same_shape = true;
        for (int k = 0; k <= p.N; ++k)
            same_shape &= p.native_row_counts[k] == p.dim.ng[k];
        if (!same_shape)
        {
            // create() initializes all data (including zero S blocks, unit
            // masks and soft-index defaults). A second set_all_zero() would
            // repeat that work. No soft rows or equality-index rows are used.
            d_ocp_qp_create(&p.dim, &p.qp, p.qp_mem.data());
            d_ocp_qp_sol_create(&p.dim, &p.solution, p.sol_mem.data());
            d_ocp_qp_ipm_ws_create(&p.dim, &p.arg, &p.workspace, p.ws_mem.data());
            for (int k = 0; k <= p.N; ++k) p.native_row_counts[k] = p.dim.ng[k];
            ++p.diagnostics.native_view_creates;
        }
        else ++p.diagnostics.native_view_reuses;
        for (int k = 0; k <= p.N; ++k)
        {
            auto& s = p.stages[k];
            if (k)
            {
                if (p.refinement_depth == 0)
                {
                    s.native_q = s.q;
                    if (p.feedback.qp_velocity_coordinates)
                        for (int j = 0; j < p.n; ++j)
                        {
                            const int z = 3 * p.n + j;
                            s.native_q[j] += s.q[z];
                            s.native_q[z] *= -p.tau / p.T;
                        }
                    s.native_q.array() *= p.native_scale.array();
                    s.native_xlo = s.xlo.cwiseQuotient(p.native_scale);
                    s.native_xhi = s.xhi.cwiseQuotient(p.native_scale);
                    if (p.feedback.qp_velocity_coordinates)
                        for (int j = 0; j < p.n; ++j)
                        {
                            // Swap representations, not constraints: the
                            // actual-velocity affine row becomes a state box,
                            // and the original internal-position box becomes
                            // the mandatory affine row packed above.
                            s.native_xlo[3 * p.n + j] = p.T * s.lo[j] / p.native_scale[3 * p.n + j];
                            s.native_xhi[3 * p.n + j] = p.T * s.hi[j] / p.native_scale[3 * p.n + j];
                        }
                }
                d_ocp_qp_set_Q(k, s.native_Q.data(), &p.qp);
                d_ocp_qp_set_q(k, s.native_q.data(), &p.qp);
                d_ocp_qp_set_idxbx(k, p.idx_x.data(), &p.qp);
                d_ocp_qp_set_lbx(k, s.native_xlo.data(), &p.qp);
                d_ocp_qp_set_ubx(k, s.native_xhi.data(), &p.qp);
                if (!s.selected.empty()) d_ocp_qp_set_C(k, s.packed_C.data(), &p.qp);
            }
            if (k < p.N)
            {
                if (k) d_ocp_qp_set_A(k, p.native_A.data(), &p.qp);
                d_ocp_qp_set_B(k, p.native_B.data(), &p.qp);
                d_ocp_qp_set_b(k, p.native_zero.data(), &p.qp);
                d_ocp_qp_set_R(k, s.R.data(), &p.qp);
                d_ocp_qp_set_r(k, s.r.data(), &p.qp);
                d_ocp_qp_set_idxbu(k, p.idx_u.data(), &p.qp);
                d_ocp_qp_set_lbu(k, p.input_lo.data(), &p.qp);
                d_ocp_qp_set_ubu(k, p.input_hi.data(), &p.qp);
                if (!s.selected.empty()) d_ocp_qp_set_D(k, s.packed_D.data(), &p.qp);
            }
            if (!s.selected.empty())
            {
                d_ocp_qp_set_lg(k, s.packed_lo.data(), &p.qp);
                d_ocp_qp_set_ug(k, s.packed_hi.data(), &p.qp);
                d_ocp_qp_set_lg_mask(k, s.packed_lower_mask.data(), &p.qp);
                d_ocp_qp_set_ug_mask(k, s.packed_upper_mask.data(), &p.qp);
            }
        }
        if (p.condensed_N < p.N)
        {
            const auto began = std::chrono::steady_clock::now();
            if (!p.createCondensed(false)) return Out::failure(ErrorCode::kModelError, "feedback condensed preallocation exceeded");
            d_part_cond_qp_cond(&p.qp, &p.condensed_qp, &p.cond_arg, &p.cond_workspace);
            p.diagnostics.condensing_ms += 1000 * std::chrono::duration<double>(std::chrono::steady_clock::now() - began).count();
        }
        recordThreadWork(native_cpu_begin,ThreadWork::read(),p.diagnostics.assembly_native_cpu_ms,
                         p.diagnostics.native_voluntary_switches,p.diagnostics.native_involuntary_switches,
                         p.diagnostics.cpu_counter_failures);
        auto ipm_begin = std::chrono::steady_clock::now();
        p.diagnostics.assembly_native_ms += 1000 * std::chrono::duration<double>(ipm_begin - selection_end).count();
        p.diagnostics.assembly_ms += 1000 * std::chrono::duration<double>(ipm_begin - begin).count();
        for (const auto& stage : p.stages)
        {
            p.diagnostics.original_rows += stage.used;
            p.diagnostics.selected_rows += stage.selected.size();
        }
        const bool reduced = std::any_of(p.stages.begin(), p.stages.end(), [](const auto& s)
                                        { return s.selected.size() < s.eligible.size(); });
        const auto retainViolated = [&](const FeedbackTrajectory& plan)
        {
            bool found = false;
            for (int k = 0; k <= p.N; ++k)
            {
                auto& s = p.stages[k];
                const auto& f = freeState(k);
                Eigen::VectorXd delta = Eigen::VectorXd::Zero(p.nx), input = Eigen::VectorXd::Zero(p.n);
                for (int j = 0; j < p.n; ++j)
                {
                    if (k < p.N) input[j] = plan.command.predicted_jerks[k][j] / p.limits.jerk_max[j];
                    if (k)
                    {
                        delta[j] = plan.command.predicted_knots[k - 1][j] - f[j];
                        delta[p.n + j] = p.T * plan.command.predicted_velocities[k - 1][j] - f[p.n + j];
                        delta[2 * p.n + j] = p.T * p.T * plan.command.predicted_accelerations[k - 1][j] - f[2 * p.n + j];
                        delta[3 * p.n + j] = plan.internal_position[k - 1][j] - f[3 * p.n + j];
                    }
                }
                Eigen::VectorXd values = Eigen::VectorXd::Zero(s.used);
                p.rowValues(k, delta, input, values);
                for (int row : s.eligible)
                    if (!std::binary_search(s.selected.begin(), s.selected.end(), row) &&
                        (values[row] < s.lo[row] - 1e-7 || values[row] > s.hi[row] + 1e-7))
                    {
                        s.retained[row] = 1; found = true;
                        if (p.feedback.qp_reuse_rows && s.keys[row]) p.current_rows.insert(s.keys[row]);
                    }
            }
            return found;
        };
        const auto retry = [&](bool add_violations, const FeedbackTrajectory* seed = nullptr) -> Out
        {
            const bool previous_full = p.force_full_rows;
            if (add_violations && p.refinement_depth < p.config.hpipm_constraint_max_refinements)
                ++p.diagnostics.constraint_refinements;
            else
            {
                p.force_full_rows = true;
                ++p.diagnostics.full_fallbacks;
            }
            ++p.refinement_depth;
            const auto* previous_seed = p.refinement_seed;
            p.refinement_seed = seed;
            struct RestoreDepth
            {
                Impl& p;
                bool full;
                const FeedbackTrajectory* seed;
                ~RestoreDepth() { --p.refinement_depth; p.force_full_rows = full; p.refinement_seed = seed; }
            } restore{p, previous_full, previous_seed};
            return solve(initial, state, reference, start, anchor, geometry, trust);
        };
        int status = 0, iters = 0;
        double eq = 0, ineq = 0, stat = 0;
        auto* active_qp = p.condensed_N < p.N ? &p.condensed_qp : &p.qp;
        auto* active_solution = p.condensed_N < p.N ? &p.condensed_solution : &p.solution;
        auto* active_workspace = p.condensed_N < p.N ? &p.condensed_workspace : &p.workspace;
        const auto decorate = [&](FeedbackTrajectory& result, int native_status)
        {
            result.command.objective_value = objective(result, state, reference, start);
            result.command.active_cbf_rows = installed;
            result.command.solver_status = native_status;
            result.command.solver_success = true;
            result.command.solver_converged = native_status == 0;
            result.command.solver_primal_residual = std::max(eq, ineq);
            result.command.solver_iterations = iters;
            result.command.solve_time_ms =
                1000 * std::chrono::duration<double>(std::chrono::steady_clock::now() - begin).count();
        };
        if (p.feedback.qp_warm_start)
        {
            if (!primal_feasible && (!p.refinement_seed || p.feasible_seed))
                primal_seed = p.feasible_seed ? *p.feasible_seed : anchor;
            for (int k = 0; k < p.N; ++k)
            {
                Eigen::VectorXd u(p.n), x(p.nx);
                const auto& f = freeState(k + 1);
                for (int j = 0; j < p.n; ++j)
                {
                    u[j] = primal_seed.command.predicted_jerks[k][j] / p.limits.jerk_max[j];
                    x[j] = primal_seed.command.predicted_knots[k][j] - f[j];
                    x[p.n + j] = p.T * primal_seed.command.predicted_velocities[k][j] - f[p.n + j];
                    x[2 * p.n + j] = p.T * p.T * primal_seed.command.predicted_accelerations[k][j] - f[2 * p.n + j];
                    x[3 * p.n + j] = primal_seed.internal_position[k][j] - f[3 * p.n + j];
                }
                d_ocp_qp_sol_set_u(k, u.data(), &p.solution);
                if (p.feedback.qp_velocity_coordinates)
                    for (int j = 0; j < p.n; ++j) x[3 * p.n + j] = p.T / p.tau * (x[j] - x[3 * p.n + j]);
                x.array() /= p.native_scale.array();
                d_ocp_qp_sol_set_x(k + 1, x.data(), &p.solution);
            }
        }
        if (p.condensed_N < p.N && p.feedback.qp_warm_start) p.condenseGuess();
        const auto run = [&](int count, int warm)
        {
            d_ocp_qp_ipm_arg_set_iter_max(&count, &p.arg);
            d_ocp_qp_ipm_arg_set_warm_start(&warm, &p.arg);
            const auto started = std::chrono::steady_clock::now();
            const auto cpu_begin = ThreadWork::read();
            d_ocp_qp_ipm_solve(active_qp, active_solution, &p.arg, active_workspace);
            recordThreadWork(cpu_begin,ThreadWork::read(),p.diagnostics.ipm_cpu_ms,
                             p.diagnostics.ipm_voluntary_switches,p.diagnostics.ipm_involuntary_switches,
                             p.diagnostics.cpu_counter_failures);
            p.diagnostics.ipm_ms += 1000 * std::chrono::duration<double>(std::chrono::steady_clock::now() - started).count();
            ++p.diagnostics.ipm_calls;
            int used = 0;
            d_ocp_qp_ipm_get_status(active_workspace, &status);
            d_ocp_qp_ipm_get_iter(active_workspace, &used);
            iters += used;
            p.diagnostics.iterations += used;
            d_ocp_qp_ipm_get_max_res_eq(active_workspace, &eq);
            d_ocp_qp_ipm_get_max_res_ineq(active_workspace, &ineq);
            d_ocp_qp_ipm_get_max_res_stat(active_workspace, &stat);
            if (p.condensed_N < p.N)
            {
                const auto began = std::chrono::steady_clock::now();
                d_part_cond_qp_expand_sol(&p.qp, &p.condensed_solution, &p.solution, &p.cond_arg, &p.cond_workspace);
                p.diagnostics.expansion_ms += 1000 * std::chrono::duration<double>(std::chrono::steady_clock::now() - began).count();
            }
        };
        int& repair_remaining = p.checkpoint_repair_remaining;
        std::optional<FeedbackTrajectory> checkpoint_candidate;
        const auto extract = [&]() -> Out
        {
            struct CheckTiming
            {
                std::chrono::steady_clock::time_point begin = std::chrono::steady_clock::now();
                double& total;
                ~CheckTiming() { total += 1000 * std::chrono::duration<double>(std::chrono::steady_clock::now() - begin).count(); }
            } timing{std::chrono::steady_clock::now(), p.diagnostics.checkpoint_ms};
            std::vector<JointPosition> jerk(p.N);
            Eigen::VectorXd u(p.n);
            for (int k = 0; k < p.N; ++k)
            {
                d_ocp_qp_sol_get_u(k, &p.solution, u.data());
                for (int j = 0; j < p.n; ++j)
                {
                    if (!std::isfinite(u[j]))
                        return Out::failure(ErrorCode::kLimitViolation, "invalid feedback checkpoint jerk");
                    jerk[k][j] = std::clamp(u[j], -1.0, 1.0) * p.limits.jerk_max[j];
                }
            }
            auto result = rollout(initial, state, jerk);
            if (reduced) checkpoint_candidate = result;
            auto checked = p.scanRollout(result);
            if (!checked)
            {
                // Repair small finite-iterate state-box defects by choosing
                // each jerk inside the exact next-stage affine interval.
                // This is only a proposal: every collision row and analytic
                // physical extremum is checked again after the rollout.
                auto repaired = jerk;
                Eigen::VectorXd delta = Eigen::VectorXd::Zero(p.nx);
                bool possible = true;
                for (int k = 0; k < p.N && possible; ++k)
                {
                    const auto& next = p.stages[k + 1];
                    const Eigen::VectorXd base = p.A * delta;
                    Eigen::VectorXd input(p.n);
                    for (int j = 0; j < p.n; ++j)
                    {
                        double lo = -1, hi = 1;
                        const auto intersect = [&](double value, double gain, double lower, double upper)
                        {
                            if (gain > 0)
                            {
                                lo = std::max(lo, (lower - value) / gain);
                                hi = std::min(hi, (upper - value) / gain);
                            }
                            else if (gain < 0)
                            {
                                lo = std::max(lo, (upper - value) / gain);
                                hi = std::min(hi, (lower - value) / gain);
                            }
                            else if (value < lower || value > upper) possible = false;
                        };
                        for (int derivative = 0; derivative < 4; ++derivative)
                        {
                            const int row = derivative * p.n + j;
                            intersect(base[row], p.B(row, j), next.xlo[row], next.xhi[row]);
                        }
                        // The first n rows are the modeled actual velocities.
                        double value = 0, gain = 0;
                        for (int derivative = 0; derivative < 4; ++derivative)
                        {
                            const int column = derivative * p.n + j;
                            value += next.C(j, column) * base[column];
                            gain += next.C(j, column) * p.B(column, j);
                        }
                        intersect(value, gain, next.lo[j], next.hi[j]);
                        if (!possible || !std::isfinite(lo) || !std::isfinite(hi) || lo > hi)
                        { possible = false; break; }
                        input[j] = std::clamp(repaired[k][j] / p.limits.jerk_max[j], lo, hi);
                        repaired[k][j] = input[j] * p.limits.jerk_max[j];
                    }
                    if (possible) delta = (base + p.B * input).eval();
                }
                if (possible)
                {
                    auto trial = rollout(initial, state, repaired);
                    auto physical = p.scanRollout(trial);
                    if (physical && descent(trial))
                    {
                        jerk = std::move(repaired);
                        result = std::move(trial);
                        checked = physical;
                    }
                }
            }
            const auto anchor_checked = !checked ? validateProposal(initial, state, anchor) : Result<void>::success();
            if (!checked && anchor_checked)
            {
                // Restrict a finite checkpoint direction to the full affine
                // feasible set. The seed and candidate use the same frozen
                // initial state, so every state and row is affine in this step.
                double step = 1;
                const auto restrict = [&](double seed, double proposal, double lo, double hi)
                {
                    if (proposal < lo && proposal < seed) step = std::min(step, (seed - lo) / (seed - proposal));
                    if (proposal > hi && proposal > seed) step = std::min(step, (hi - seed) / (proposal - seed));
                };
                const auto canonical = [&](const FeedbackTrajectory& plan, int k)
                {
                    Eigen::VectorXd x = Eigen::VectorXd::Zero(p.nx);
                    if (k)
                    {
                        const auto& f = freeState(k);
                        for (int j = 0; j < p.n; ++j)
                        {
                            x[j] = plan.command.predicted_knots[k - 1][j] - f[j];
                            x[p.n + j] = p.T * plan.command.predicted_velocities[k - 1][j] - f[p.n + j];
                            x[2 * p.n + j] = p.T * p.T * plan.command.predicted_accelerations[k - 1][j] - f[2 * p.n + j];
                            x[3 * p.n + j] = plan.internal_position[k - 1][j] - f[3 * p.n + j];
                        }
                    }
                    return x;
                };
                for (int k = 0; k <= p.N; ++k)
                {
                    const auto& s = p.stages[k];
                    const auto a = canonical(anchor, k), b = canonical(result, k);
                    if (k)
                        for (int j = 0; j < p.nx; ++j) restrict(a[j], b[j], s.xlo[j], s.xhi[j]);
                    Eigen::VectorXd ra = Eigen::VectorXd::Zero(s.used), rb = ra;
                    Eigen::VectorXd ua = Eigen::VectorXd::Zero(p.n), ub = ua;
                    if (k < p.N)
                    {
                        for (int j = 0; j < p.n; ++j)
                        {
                            ua[j] = anchor.command.predicted_jerks[k][j] / p.limits.jerk_max[j];
                            ub[j] = jerk[k][j] / p.limits.jerk_max[j];
                        }
                    }
                    p.rowValues(k, a, ua, ra);
                    p.rowValues(k, b, ub, rb);
                    for (int r = 0; r < s.used; ++r) restrict(ra[r], rb[r], s.lo[r], s.hi[r]);
                }
                if (std::isfinite(step) && step > 1e-8 && step < 1)
                {
                    step *= .99;
                    for (int k = 0; k < p.N; ++k)
                        for (int j = 0; j < p.n; ++j)
                            jerk[k][j] = anchor.command.predicted_jerks[k][j] +
                                         step * (jerk[k][j] - anchor.command.predicted_jerks[k][j]);
                    result = rollout(initial, state, jerk);
                    checked = p.scanRollout(result);
                }
            }
            double box_fraction = 0;
            if (!checked && repair_remaining > 0)
                for (int k = 1; k <= p.N; ++k)
                {
                    const auto& f = freeState(k);
                    const auto& s = p.stages[k];
                    for (int j = 0; j < p.n; ++j)
                    {
                        const double x[4]{result.command.predicted_knots[k - 1][j] - f[j],
                            p.T * result.command.predicted_velocities[k - 1][j] - f[p.n + j],
                            p.T * p.T * result.command.predicted_accelerations[k - 1][j] - f[2 * p.n + j],
                            result.internal_position[k - 1][j] - f[3 * p.n + j]};
                        for (int derivative = 0; derivative < 4; ++derivative)
                        {
                            const int axis = derivative * p.n + j;
                            box_fraction = std::max(box_fraction, std::max(s.xlo[axis] - x[derivative],
                                x[derivative] - s.xhi[axis]) / std::max(1e-12, s.xhi[axis] - s.xlo[axis]));
                        }
                    }
                }
            // Large defects are cheaper to address with a few more IPM
            // iterations; reserve the bounded projections for small defects.
            if (!checked && repair_remaining > 0 && box_fraction <= .001)
            {
                auto repaired = jerk;
                const auto repair_begin = std::chrono::steady_clock::now();
                int available = std::min(p.feedback.qp_joint_row_repair ? 16 : 8, repair_remaining);
                const int before = available;
                p.repair(repaired, available);
                const int used = before - available;
                repair_remaining -= used;
                p.diagnostics.repair_projections += used;
                p.diagnostics.repair_ms += 1000 * std::chrono::duration<double>(std::chrono::steady_clock::now() - repair_begin).count();
                auto trial = rollout(initial, state, repaired);
                auto found = p.scanRollout(trial);
                if (found && descent(trial))
                {
                    result = std::move(trial);
                    checked = found;
                }
            }
            if (!checked) return Out::failure(checked.code, checked.message + "; anchor=" +
                (anchor_checked ? std::string("feasible") : anchor_checked.message)+
                (p.feedback.qp_joint_row_repair ? "; joint_repair="+std::string(p.joint_repair_stop)+
                    " planes="+std::to_string(p.joint_repair_planes) : std::string()));
            if (!descent(result)) return Out::failure(ErrorCode::kSolverFailed, "feedback checkpoint lacks descent");
            decorate(result, status);
            return Out::success(std::move(result));
        };
        const int checkpoint = p.feedback.qp_primal_check_after;
        int first_warm=p.feedback.qp_warm_start ? 1 : 0;
#ifdef MICROI_MPC_HPIPM_HAS_HOT_START
        double original_lam_min=p.arg.lam0_min, original_t_min=p.arg.t0_min;
        if(p.feedback.qp_slack_initialization==3)
        {
            const auto initialized=std::chrono::steady_clock::now();
            const auto cpu=ThreadWork::read();
            // Recompute all current native inequalities, including a freshly
            // condensed view. No identity-mismatched dual is carried over.
            constexpr double interior_floor=1e-8;
            bool seed_feasible=true;
            for(int k=0;k<=active_qp->dim->N;++k)
            {
                const int nu=active_qp->dim->nu[k], nx=active_qp->dim->nx[k];
                const int nb=active_qp->dim->nb[k], ng=active_qp->dim->ng[k];
                if(active_qp->dim->ns[k]) return Out::failure(ErrorCode::kInvalidArgument,"fresh feedback interior requires a hard QP");
                auto& sol=*active_solution;
                if(ng) blasfeo_dgemv_t(nu+nx,ng,1.,&active_qp->DCt[k],0,0,&sol.ux[k],0,
                                      0.,&sol.t[k],nb,&sol.t[k],nb);
                const auto side=[&](int index,double distance)
                {
                    if(active_qp->d_mask[k].pa[index]==0)
                    {sol.t[k].pa[index]=1; sol.lam[k].pa[index]=0; return true;}
                    if(!std::isfinite(distance)) return false;
                    if(distance < -interior_floor) seed_feasible=false;
                    const double t=std::max(interior_floor,distance);
                    const double lambda=p.arg.mu0/std::max(1.,t);
                    if(!std::isfinite(lambda) || lambda<=0) return false;
                    sol.t[k].pa[index]=t; sol.lam[k].pa[index]=lambda;
                    return true;
                };
                for(int r=0;r<nb;++r)
                {
                    const double value=sol.ux[k].pa[active_qp->idxb[k][r]];
                    const int upper=nb+ng+r;
                    if(!side(r,value-active_qp->d[k].pa[r]) ||
                       !side(upper,-value-active_qp->d[k].pa[upper]))
                        return Out::failure(ErrorCode::kSolverFailed,"invalid fresh feedback bound interior");
                }
                for(int r=0;r<ng;++r)
                {
                    const int lower=nb+r, upper=2*nb+ng+r;
                    const double value=sol.t[k].pa[lower];
                    if(!side(lower,value-active_qp->d[k].pa[lower]) ||
                       !side(upper,-value-active_qp->d[k].pa[upper]))
                        return Out::failure(ErrorCode::kSolverFailed,"invalid fresh feedback affine interior");
                }
                if(k<active_qp->dim->N)
                    std::fill_n(sol.pi[k].pa,active_qp->dim->nx[k+1],0.);
            }
            if(seed_feasible)
            {
                ++p.diagnostics.fresh_interior_starts;
                first_warm=3;
                double zero=0;
                d_ocp_qp_ipm_arg_set_lam0_min(&zero,&p.arg);
                d_ocp_qp_ipm_arg_set_t0_min(&zero,&p.arg);
            }
            else ++p.diagnostics.fresh_interior_fallbacks;
            const double elapsed=1000*std::chrono::duration<double>(std::chrono::steady_clock::now()-initialized).count();
            p.diagnostics.assembly_ms+=elapsed;
            p.diagnostics.assembly_native_ms+=elapsed;
            recordThreadWork(cpu,ThreadWork::read(),p.diagnostics.assembly_native_cpu_ms,
                p.diagnostics.native_voluntary_switches,p.diagnostics.native_involuntary_switches,p.diagnostics.cpu_counter_failures);
        }
#endif
        run(checkpoint > 0 ? checkpoint : p.feedback.maximum_qp_iterations, first_warm);
#ifdef MICROI_MPC_HPIPM_HAS_HOT_START
        d_ocp_qp_ipm_arg_set_lam0_min(&original_lam_min,&p.arg);
        d_ocp_qp_ipm_arg_set_t0_min(&original_t_min,&p.arg);
#endif
        while (checkpoint > 0 && status == 1 && std::isfinite(eq + ineq + stat))
        {
            ++p.diagnostics.primal_checks;
            auto proposed = extract();
            if (proposed)
            {
                if(restoring_anchor) ++p.diagnostics.infeasible_anchor_proposals;
                ++p.diagnostics.primal_early_stops;
                return proposed;
            }
            p.diagnostics.last_checkpoint_rejection = proposed.message;
            if (reduced && checkpoint_candidate && retainViolated(*checkpoint_candidate)) return retry(true, &*checkpoint_candidate);
            if (iters >= p.feedback.maximum_qp_iterations) break;
            // Continue the identical QP with its strictly positive interior;
            // no contact identity or dimensions change between these calls.
#ifdef MICROI_MPC_HPIPM_HAS_HOT_START
            for (int k = 0; k <= active_qp->dim->N; ++k)
                for (int j = 0; j < 2 * (active_qp->dim->nb[k] + active_qp->dim->ng[k] + active_qp->dim->ns[k]); ++j)
                {
                    if (active_qp->d_mask[k].pa[j] == 0) continue;
                    if (!std::isfinite(active_solution->lam[k].pa[j]) || !std::isfinite(active_solution->t[k].pa[j]) ||
                        active_solution->lam[k].pa[j] <= 0 || active_solution->t[k].pa[j] <= 0)
                        return Out::failure(ErrorCode::kSolverFailed, "invalid feedback continuation interior");
                }
            double lam_min = p.arg.lam0_min, t_min = p.arg.t0_min, zero = 0;
            d_ocp_qp_ipm_arg_set_lam0_min(&zero, &p.arg);
            d_ocp_qp_ipm_arg_set_t0_min(&zero, &p.arg);
            ++p.diagnostics.continuations;
            const int previous_iterations = iters;
            run(std::min(checkpoint, p.feedback.maximum_qp_iterations - iters), 3);
            d_ocp_qp_ipm_arg_set_lam0_min(&lam_min, &p.arg);
            d_ocp_qp_ipm_arg_set_t0_min(&t_min, &p.arg);
            if (iters <= previous_iterations && status == 1)
                return Out::failure(ErrorCode::kSolverFailed, "feedback continuation made no iteration progress");
#else
            return Out::failure(ErrorCode::kInvalidArgument, "feedback continuation requires modern HPIPM");
#endif
        }
        if (status != 0 && status != 1)
        {
            if (reduced) return retry(false);
            std::ostringstream reason;
            reason << "augmented HPIPM status=" << status << " eq=" << eq << " ineq=" << ineq << " stat=" << stat;
            return Out::failure(ErrorCode::kSolverFailed, reason.str());
        }
        std::vector<JointPosition> jerks(p.N);
        Eigen::VectorXd u(p.n);
        for (int k = 0; k < p.N; ++k)
        {
            d_ocp_qp_sol_get_u(k, &p.solution, u.data());
            for (int j = 0; j < p.n; ++j)
            {
                if (!std::isfinite(u[j]) || std::abs(u[j]) > 1 + 1e-7)
                {
                    if (reduced) return retry(false);
                    return Out::failure(ErrorCode::kLimitViolation, "invalid feedback jerk");
                }
                jerks[k][j] = std::clamp(u[j], -1.0, 1.0) * p.limits.jerk_max[j];
            }
        }
        auto result = rollout(initial, state, jerks);
        auto checked = p.scanRollout(result);
        if (!checked)
        {
            if (reduced) return retry(retainViolated(result), &result);
            return Out::failure(checked.code, checked.message);
        }
        result.command.objective_value = objective(result, state, reference, start);
        result.command.active_cbf_rows = installed;
        // An iteration cap is a proposal, not an infeasibility certificate.
        result.command.solver_status = status;
        result.command.solver_success = true;
        result.command.solver_converged = status == 0;
        result.command.solver_primal_residual = std::max(eq, ineq);
        result.command.solver_iterations = iters;
        result.command.solve_time_ms =
            1000 * std::chrono::duration<double>(std::chrono::steady_clock::now() - begin).count();
        return Out::success(std::move(result));
    }

    Result<void> FeedbackMpcSolver::validateProposal(const estimation::CommandState& initial,
                                                     const estimation::ServoPredictionState& state,
                                                     const FeedbackTrajectory& result) const
    {
        auto& p = *impl_;
        using Out = Result<void>;
        if (!p.assembled_ready || initial.q != p.assembled_initial.q || initial.v != p.assembled_initial.v ||
            initial.a != p.assembled_initial.a || state.internal_position != p.assembled_internal ||
            state.bias != p.assembled_bias || state.version != p.assembled_version ||
            result.command.predicted_jerks.size() != std::size_t(p.N) ||
            result.command.predicted_knots.size() != std::size_t(p.N) ||
            result.internal_position.size() != std::size_t(p.N) ||
            result.command.predicted_velocities.size() != std::size_t(p.N) ||
            result.command.predicted_accelerations.size() != std::size_t(p.N))
            return Out::failure(ErrorCode::kInvalidArgument, "proposal does not match assembled feedback QP");
        const auto exact = rollout(initial, state, result.command.predicted_jerks);
        for (int k = 0; k < p.N; ++k)
            if (jointMaxAbsDiff(result.command.predicted_knots[k], exact.command.predicted_knots[k]) > 1e-10 ||
                jointMaxAbsDiff(result.command.predicted_velocities[k], exact.command.predicted_velocities[k]) > 1e-10 ||
                jointMaxAbsDiff(result.command.predicted_accelerations[k], exact.command.predicted_accelerations[k]) > 1e-10 ||
                jointMaxAbsDiff(result.internal_position[k], exact.internal_position[k]) > 1e-10)
                return Out::failure(ErrorCode::kInvalidArgument, "proposal is not its analytic feedback rollout");
        return p.scanRollout(result);
    }
}  // namespace microi_mpc::mpc

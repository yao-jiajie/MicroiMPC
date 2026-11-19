#include "microi_mpc/runtime/microi_mpc_runtime.h"
#include "microi_mpc/safety/analytic_limits.h"
#include "feedback_seed.h"
#include <cmath>
#include <sstream>
#include <map>
#include <array>
#include <cstring>
#include <limits>

namespace microi_mpc
{
    Result<void> MicroiMPC::setFeedbackStageExecutor(mpc::FeedbackStageExecutor executor)
    {
        if(!feedback_mpc_ || pending_step_)
            return Result<void>::failure(ErrorCode::kInvalidArgument,"feedback executor needs configured closed loop without a pending step");
        feedback_mpc_->setStageExecutor(std::move(executor));
        return Result<void>::success();
    }
    Result<void> MicroiMPC::setServoPrediction(const estimation::ServoPredictionState& state)
    {
        if (config_.feedback.mode == estimation::FeedbackControlMode::kDisabled || !state.valid || state.version == 0 ||
            !std::isfinite(state.age_s) || state.age_s < 0 || state.age_s > config_.feedback.maximum_age_s ||
            !std::isfinite(state.measurement_time_s) || !std::isfinite(state.tail_time_s) ||
            state.tail_time_s < state.measurement_time_s || state.tail_time_s - state.measurement_time_s > .5 ||
            state.fixed_prefix.empty() || state.fixed_prefix.size() > 502 ||
            state.fixed_prefix_velocity.size() != state.fixed_prefix.size())
            return Result<void>::failure(ErrorCode::kSessionNotReady, "invalid servo prediction snapshot");
        for (std::size_t j = 0; j < model_.jointLimit().dof; ++j)
            if (!std::isfinite(state.internal_position[j]) || !std::isfinite(state.bias[j]) ||
                !std::isfinite(state.velocity[j]) || !std::isfinite(state.position[j]) ||
                std::abs(state.bias[j]) > config_.feedback.maximum_bias_rad ||
                std::abs(state.position[j] - state.internal_position[j] - state.bias[j]) > 1e-9)
                return Result<void>::failure(ErrorCode::kInvalidArgument, "nonfinite or inconsistent servo prediction");
        if (servo_prediction_.valid && state.version < servo_prediction_.version)
            return Result<void>::failure(ErrorCode::kInvalidArgument, "stale servo prediction version");
        servo_prediction_ = state;
        pending_step_ = false;
        return Result<void>::success();
    }

    Result<mpc::MpcOutput> MicroiMPC::computeFeedbackPredictionGeometry(std::size_t reference_index,
                                                                        std::chrono::steady_clock::time_point begin,
                                                                        double wall_budget)
    {
        using Out = Result<mpc::MpcOutput>;
        const auto& f = config_.feedback;
        const auto& options = config_.cbf.prediction;
        if (!feedback_mpc_ || !servo_prediction_.valid || !query_ || !query_->initialized())
            return Out::failure(ErrorCode::kSessionNotReady,
                                "closed-loop requires a valid frozen servo prediction and scene");
        if (query_->hasExternalMotion())
            return Out::failure(ErrorCode::kInvalidArgument, "feedback prediction requires static scene");
        double budget = options.wall_budget_s;
        if (wall_budget > 0) budget = budget > 0 ? std::min(budget, wall_budget) : wall_budget;
        auto expired = [&] {
            return budget > 0 &&
                   std::chrono::duration<double>(std::chrono::steady_clock::now() - begin).count() >= budget;
        };
        const estimation::CommandState initial{estimator_.commandPosition(), estimator_.commandVelocity(),
                                               estimator_.commandAcceleration()};
        if (jointMaxAbsDiff(model_.commandToModel(initial.q), initial.q) > 1e-10)
            return Out::failure(ErrorCode::kInvalidArgument,
                                "feedback prediction requires identity command coordinates");
        for (std::size_t j = 0; j < model_.jointLimit().dof; ++j)
        {
            auto probe = initial.q;
            probe[j] += 1;
            if (jointMaxAbsDiff(model_.commandToModel(probe), probe) > 1e-10)
                return Out::failure(ErrorCode::kInvalidArgument,
                                    "feedback prediction requires an identity joint mapping");
        }
        struct Restore
        {
            collision::CollisionQuery& query;
            JointPosition q;
            ~Restore() { static_cast<void>(query.setJointPosition(q)); }
        } restore{*query_, initial.q};
        const auto revision = query_->geometryRevision();
        int queries = 0;
        struct QueryTrace
        {
            int iteration=-1,trial=-1,stage=-1;
            bool rows=false,actual=false;
            double offset=0,h=INFINITY,merit_h=INFINITY,before=NAN,after=NAN;
            std::array<char,32> row_key{};
        };
        std::array<QueryTrace,24> query_trace{};
        std::size_t trace_count=0;
        int active_iteration=-1,active_trial=-1;
        int affine_trial_rejections=0;
        std::string last_affine_rejection;
        double trace_before=NAN;
        const auto deadlineMessage=[&](const char* reason)
        {
            // Format only on rejection; normal cycles retain a bounded stack trace.
            std::ostringstream message;message.precision(10);
            message<<reason<<" iteration="<<active_iteration<<" trial="<<active_trial
                   <<" affine_trial_rejections="<<affine_trial_rejections
                   <<" last_affine_rejection="<<last_affine_rejection<<" qtrace=[";
            for(std::size_t i=trace_count>query_trace.size() ? trace_count-query_trace.size() : 0;i<trace_count;++i)
            {
                const auto& item=query_trace[i%query_trace.size()];
                message<<"{i="<<item.iteration<<",t="<<item.trial<<",rows="<<item.rows<<",h="<<item.h<<",merit_h="<<item.merit_h
                       <<",k="<<item.stage<<",dt="<<item.offset<<",actual="<<item.actual
                       <<",before="<<item.before<<",after="<<item.after<<",row_min_key="<<item.row_key.data()<<"}";
            }
            message<<']';return message.str();
        };
        double merit_geometry_h=INFINITY;
        auto queryBatch = [&](std::vector<mpc::FeedbackGeometrySample>& samples, bool rows) -> Result<double>
        {
            if (expired()) return Result<double>::failure(ErrorCode::kSolverFailed, deadlineMessage("feedback geometry deadline before query"));
            std::vector<collision::PredictionGeometryRequest> requests;
            requests.reserve(samples.size());
            std::vector<std::size_t> representative, request_index;
            representative.reserve(samples.size());
            request_index.reserve(samples.size());
            // Share only exactly equal configurations and clearance schedules
            // within this batch. No cross-pose approximation or stale witness.
            std::map<std::array<double, constants::kMaxAxes + 1>, std::size_t> unique;
            JointPosition deviation{};
            deviation.fill(options.trust_region_rad);
            for (auto& sample : samples)
            {
                double time = sample.stage * config_.mpc.dt + sample.offset_s;
                double full = config_.cbf.prediction.environment_clearance_full_steps * config_.mpc.dt;
                double reduction =
                    time <= full
                        ? 0
                        : options.environment_clearance_reduction_m *
                              std::clamp((time - full) / (config_.mpc.horizon * config_.mpc.dt - full), 0.0, 1.0);
                std::array<double, constants::kMaxAxes + 1> key{};
                for (std::size_t j = 0; j < model_.jointLimit().dof; ++j)
                {
                    key[j] = sample.geometry.anchor[j];
                    if (!std::isfinite(key[j]))
                        return Result<double>::failure(ErrorCode::kModelError, "nonfinite feedback query pose");
                }
                key[constants::kMaxAxes] = reduction;
                const auto found = f.deduplicate_geometry ? unique.find(key) : unique.end();
                if (found != unique.end()) request_index.push_back(found->second);
                else
                {
                    const auto index = requests.size();
                    if (f.deduplicate_geometry) unique.emplace(key, index);
                    request_index.push_back(index);
                    representative.push_back(&sample - samples.data());
                    requests.push_back(
                        {sample.geometry.anchor, deviation, &sample.geometry.rows, !rows, nullptr, reduction});
                }
            }
            double minimum = INFINITY;
            double reserve_minimum = INFINITY;
            std::size_t worst=0;
            const auto reduceMinimum=[&](double h,std::size_t index)
            {
                if(h<minimum){minimum=h;worst=index;}
                const double reserve = f.merit_tail_clearance_reserve && samples[index].stage>0 ?
                    f.qp_tail_clearance_guard_m : 0;
                reserve_minimum=std::min(reserve_minimum,h-reserve);
            };
            if (prediction_geometry_provider_)
            {
                auto result = prediction_geometry_provider_->queryBatch(*query_, requests);
                if (!result) return Result<double>::failure(result.code, result.message);
                if (result.value.size() != requests.size())
                    return Result<double>::failure(ErrorCode::kModelError, "incomplete feedback geometry batch");
                for (std::size_t i = 0; i < samples.size(); ++i)
                {
                    double h = result.value[request_index[i]];
                    if (!std::isfinite(h) && h != INFINITY)
                        return Result<double>::failure(ErrorCode::kModelError, "nonfinite feedback geometry");
                    reduceMinimum(h - (samples[i].actual ? f.geometry_margin_m : 0) -
                        (samples[i].offset_s>0 ? config_.mpc.hpipm_geometry_backoff_m : 0),i);
                }
            }
            if (!prediction_geometry_provider_ ||
                prediction_geometry_validation_ == collision::PredictionGeometryValidation::kOriginal)
            {
                std::vector<double> original_minima(requests.size(), INFINITY);
                for (std::size_t i = 0; i < samples.size(); ++i)
                {
                    const auto index = request_index[i];
                    if (representative[index] != i) continue;
                    std::vector<cbf::CbfRow> original;
                    auto found = query_->queryCbfRows(samples[i].geometry.anchor, original, false);
                    if (!found || query_->coverageTruncated())
                        return Result<double>::failure(ErrorCode::kModelError, "incomplete original feedback geometry");
                    if (!prediction_geometry_provider_)
                    {
                        samples[i].geometry.rows = original;
                        for (auto& row : samples[i].geometry.rows)
                            if (!row.is_self_collision) row.h += requests[index].environment_clearance_reduction_m;
                    }
                    for (const auto& row : original)
                        original_minima[index] = std::min(
                            original_minima[index], row.h +
                                         (row.is_self_collision ? 0 : requests[index].environment_clearance_reduction_m));
                }
                for (std::size_t i = 0; i < samples.size(); ++i)
                    reduceMinimum(original_minima[request_index[i]] -
                                                    (samples[i].actual ? f.geometry_margin_m : 0) -
                        (samples[i].offset_s>0 ? config_.mpc.hpipm_geometry_backoff_m : 0),i);
            }
            for (std::size_t i = 0; i < samples.size(); ++i)
                if (representative[request_index[i]] != i)
                    samples[i].geometry.rows = samples[representative[request_index[i]]].geometry.rows;
            queries += samples.size();
            for (const auto& sample : samples)
                for (const auto& row : sample.geometry.rows)
                {
                    if (!std::isfinite(row.h) || row.external_h_dot_m_s != 0)
                        return Result<double>::failure(ErrorCode::kModelError, "invalid static feedback geometry row");
                    if (rows)
                        for (std::size_t j = 0; j < model_.jointLimit().dof; ++j)
                            if (!std::isfinite(row.grad[j]))
                                return Result<double>::failure(ErrorCode::kModelError,
                                                               "nonfinite feedback distance gradient");
                }
            if (query_->geometryRevision() != revision)
                return Result<double>::failure(ErrorCode::kModelError, "feedback scene changed during solve");
            auto& trace=query_trace[trace_count++%query_trace.size()];trace={};
            trace.iteration=active_iteration;trace.trial=active_trial;trace.rows=rows;
            trace.h=minimum;trace.merit_h=reserve_minimum;trace.before=trace_before;
            if(!samples.empty())
            {
                const auto& sample=samples[worst];
                trace.stage=sample.stage;trace.offset=sample.offset_s;trace.actual=sample.actual;
                const auto& contacts=sample.geometry.rows;
                if(!contacts.empty())
                {
                    const auto row=std::min_element(contacts.begin(),contacts.end(),
                        [](const auto& a,const auto& b){return a.h<b.h;});
                    std::strncpy(trace.row_key.data(),row->pair_key.c_str(),trace.row_key.size()-1);
                }
            }
            if (expired()) return Result<double>::failure(ErrorCode::kSolverFailed, deadlineMessage("feedback geometry deadline after query"));
            merit_geometry_h=reserve_minimum;
            return Result<double>::success(minimum);
        };
        // The already queued prefix cannot be changed by this optimization.
        std::vector<mpc::FeedbackGeometrySample> local_prefix, local_samples, local_trial_samples, local_best_samples;
        auto& prefix = f.reuse_geometry_storage ? feedback_prefix_samples_ : local_prefix;
        auto& samples = f.reuse_geometry_storage ? feedback_geometry_samples_ : local_samples;
        auto& trial_samples = f.reuse_geometry_storage ? feedback_trial_samples_ : local_trial_samples;
        auto& best_samples = f.reuse_geometry_storage ? feedback_best_samples_ : local_best_samples;
        prefix.resize(servo_prediction_.fixed_prefix.size()+1);
        for (std::size_t i = 0; i < servo_prediction_.fixed_prefix.size(); ++i)
        {
            const auto& q = servo_prediction_.fixed_prefix[i];
            const auto& v = servo_prediction_.fixed_prefix_velocity[i];
            for (std::size_t j = 0; j < model_.jointLimit().dof; ++j)
                if (!std::isfinite(q[j]) || !std::isfinite(v[j]) || q[j] < model_.jointLimit().position_min[j] ||
                    q[j] > model_.jointLimit().position_max[j] ||
                    std::abs(v[j]) > model_.jointLimit().velocity_max[j] + 1e-7)
                    return Out::failure(ErrorCode::kLimitViolation,
                                        "immutable feedback prefix violates modeled physical limits");
            prefix[i].stage = 0;
            prefix[i].offset_s = 0;
            prefix[i].actual = true;
            prefix[i].geometry.anchor = q;
            prefix[i].geometry.rows.clear();
        }
        prefix.back().stage = 0;
        prefix.back().offset_s = 0;
        prefix.back().actual = false;
        prefix.back().geometry.anchor = initial.q;
        prefix.back().geometry.rows.clear();
        auto prefix_h = queryBatch(prefix, false);
        if (!prefix_h) return Out::failure(prefix_h.code, prefix_h.message);
        if (prefix_h.value < -options.tolerance_m)
        {
            std::ostringstream message;
            message.precision(14);
            message << "immutable feedback prefix violates hard clearance: h=" << prefix_h.value
                    << " tolerance=" << options.tolerance_m << " samples=" << prefix.size();
            return Out::failure(ErrorCode::kInfeasible, message.str());
        }

        std::vector<JointPosition> seed(config_.mpc.horizon);
        bool extended_tail = false;
        bool shifted_seed = false;
        if (feedback_plan_ && command_sequence_ >= feedback_plan_sequence_ &&
            command_sequence_ - feedback_plan_sequence_ <= 1)
        {
            // Warmup and repeated prepares do not advance the command clock.
            // Shift only after the accepted first cubic has been committed.
            const int offset = int(command_sequence_ - feedback_plan_sequence_);
            shifted_seed = offset == 1;
            for (int k = 0; k < config_.mpc.horizon - offset; ++k)
                seed[k] = feedback_plan_->command.predicted_jerks[k + offset];
            if (offset && f.extend_terminal_jerk)
            {
                seed.back() = feedback_plan_->command.predicted_jerks.back();
                extended_tail = true;
            }
        }
        auto anchor = feedback_mpc_->rollout(initial, servo_prediction_, seed);
        if (f.refresh_stationary_seed && shifted_seed && has_goal_ &&
            jointMaxAbsValue(initial.v) < .01 && jointMaxAbsValue(initial.a) < .02 &&
            jointMaxAbsDiff(servo_prediction_.position,goal_) > .01)
        {
            // A stationary command can carry a moving, unexecuted warm tail
            // indefinitely. Refresh only the optimizer's jerk guess. This is
            // not a command hold/reset, a new reference or a brake policy.
            std::fill(seed.begin(),seed.end(),JointPosition{});
            anchor = feedback_mpc_->rollout(initial,servo_prediction_,seed);
            extended_tail = false;
            ++feedback_seed_refreshes_;
        }
        if (extended_tail)
        {
            const auto& command = anchor.command;
            const auto before = config_.mpc.horizon == 1 ? initial : estimation::CommandState{
                command.predicted_knots[config_.mpc.horizon-2],
                command.predicted_velocities[config_.mpc.horizon-2],
                command.predicted_accelerations[config_.mpc.horizon-2]};
            const auto bounded = detail::boundedTerminalJerkSeed(before,seed.back(),model_.jointLimit(),config_.mpc.dt);
            if (bounded && jointMaxAbsDiff(*bounded,seed.back()) > 0)
            {
                seed.back() = *bounded;
                anchor = feedback_mpc_->rollout(initial,servo_prediction_,seed);
            }
        }
        auto samplesOf = [&](const mpc::FeedbackTrajectory& plan,
                             bool check_physical, std::vector<mpc::FeedbackGeometrySample>& destination) -> Result<void>
        {
            const int first_samples=std::max(options.segment_samples,f.execution_segment_samples);
            destination.resize(2 * ((config_.mpc.horizon-1) * options.segment_samples+first_samples));
            std::size_t sample_index = 0;
            auto c = initial;
            auto z = servo_prediction_.internal_position;
            for (int k = 0; k < config_.mpc.horizon; ++k)
            {
                auto jerk = plan.command.predicted_jerks[k];
                const int segment_samples=k==0 ? first_samples : options.segment_samples;
                for (int m = 1; m <= segment_samples; ++m)
                {
                    double t = config_.mpc.dt * m / segment_samples;
                    auto command = estimation::commandAt({0, config_.mpc.dt, c.q, c.v, c.a, jerk}, t);
                    JointPosition actual{};
                    for (std::size_t j = 0; j < model_.jointLimit().dof; ++j)
                    {
                        double internal =
                            estimation::servoCubic(z[j], c.q[j], c.v[j], c.a[j], jerk[j], t, f.time_constant_s);
                        actual[j] = internal + servo_prediction_.bias[j];
                        if (!std::isfinite(actual[j]))
                            return Result<void>::failure(ErrorCode::kModelError, "nonfinite servo rollout");
                        const double velocity = (command.q[j] - internal) / f.time_constant_s;
                        if (check_physical &&
                            (actual[j] < model_.jointLimit().position_min[j] + f.position_uncertainty_rad - 1e-7 ||
                             actual[j] > model_.jointLimit().position_max[j] - f.position_uncertainty_rad + 1e-7 ||
                             std::abs(velocity) > model_.jointLimit().velocity_max[j] + 1e-7))
                            return Result<void>::failure(
                                ErrorCode::kLimitViolation, "sampled actual model limits violated");
                    }
                    for (int role = 0; role < 2; ++role)
                    {
                        auto& sample = destination[sample_index++];
                        sample.stage = k;
                        sample.offset_s = t;
                        sample.actual = role != 0;
                        sample.geometry.anchor = role ? actual : command.q;
                        // Retain allocation only. Rows are rebuilt at this pose,
                        // including destinations omitted by batch deduplication.
                        sample.geometry.rows.clear();
                    }
                }
                c = {plan.command.predicted_knots[k], plan.command.predicted_velocities[k],
                     plan.command.predicted_accelerations[k]};
                z = plan.internal_position[k];
            }
            return Result<void>::success();
        };
        auto sampled = samplesOf(anchor, false, samples);
        if (!sampled) return Out::failure(sampled.code, sampled.message);
        auto initial_h = queryBatch(samples, true);
        if (!initial_h) return Out::failure(initial_h.code, initial_h.message);
        // A feasible numerically zero sum-of-squares objective supplies its
        // own lower-bound certificate. This also avoids responding to IPM
        // centering noise while a calibrated servo is holding a rest target.
        bool inset_feasible = true;
        auto checked_command = initial;
        for (int k = 0; k < config_.mpc.horizon; ++k)
        {
            if (!safety::checkCubicSegment(model_.jointLimit(), checked_command.q, checked_command.v, checked_command.a,
                                           anchor.command.predicted_jerks[k], config_.mpc.dt)
                     .valid)
                inset_feasible = false;
            checked_command = {anchor.command.predicted_knots[k], anchor.command.predicted_velocities[k],
                               anchor.command.predicted_accelerations[k]};
            for (std::size_t j = 0; j < model_.jointLimit().dof; ++j)
            {
                const auto& l = model_.jointLimit();
                const double T = config_.mpc.dt;
                double vmax = l.velocity_max[j] - l.jerk_max[j] * T * T / 8;
                if (vmax <= 0) vmax = l.velocity_max[j];
                if (checked_command.q[j] < l.position_min[j] + l.acceleration_max[j] * T * T / 8 ||
                    checked_command.q[j] > l.position_max[j] - l.acceleration_max[j] * T * T / 8 ||
                    std::abs(checked_command.v[j]) > vmax ||
                    std::abs(checked_command.a[j]) > l.acceleration_max[j] - 1e-7 * l.jerk_max[j] * T)
                    inset_feasible = false;
            }
        }
        const double seed_objective = feedback_mpc_->objective(anchor, servo_prediction_, reference_, reference_index);
        if (inset_feasible && initial_h.value >= 0 && seed_objective <= 1e-22)
        {
            auto checked_actual = samplesOf(anchor, true, trial_samples);
            if (checked_actual)
            {
                auto& out = anchor.command;
                out.solver_success = out.solver_converged = true;
                out.solver_status = 0;
                out.objective_value = seed_objective;
                out.reused_feasible_seed = true;
                out.geometry_queries = queries;
                out.min_geometry_h = out.min_predicted_h = initial_h.value;
                min_barrier_h_ = std::min(prefix_h.value, initial_h.value);
                opposing_rows_ = false;
                if (expired())
                    return Out::failure(ErrorCode::kSolverFailed, "feedback deadline after zero-cost seed check");
                feedback_plan_ = anchor;
                feedback_plan_sequence_ = command_sequence_;
                return Out::success(std::move(out));
            }
        }
        double trust = options.trust_region_rad;
        auto merit = [&](const mpc::FeedbackTrajectory& plan, double h)
        {
            double box = 0;
            auto c = initial;
            for (int k = 0; k < config_.mpc.horizon; ++k)
            {
                auto checked = safety::checkCubicSegment(model_.jointLimit(), c.q, c.v, c.a,
                                                         plan.command.predicted_jerks[k], config_.mpc.dt);
                if (!checked.valid) box = std::max({box, checked.lower - checked.value, checked.value - checked.upper});
                c = {plan.command.predicted_knots[k], plan.command.predicted_velocities[k],
                     plan.command.predicted_accelerations[k]};
                for (std::size_t j = 0; j < model_.jointLimit().dof; ++j)
                {
                    double q = plan.internal_position[k][j] + servo_prediction_.bias[j];
                    double v = (c.q[j] - plan.internal_position[k][j]) / f.time_constant_s;
                    box = std::max({box, model_.jointLimit().position_min[j] + f.position_uncertainty_rad - q,
                                    q - model_.jointLimit().position_max[j] + f.position_uncertainty_rad,
                                    std::abs(v) - model_.jointLimit().velocity_max[j]});
                }
            }
            return feedback_mpc_->objective(plan, servo_prediction_, reference_, reference_index) +
                   1e5 * (std::max(0.0, -h) + box);
        };
        const auto reserveMerit = [&](double physical_merit, double physical_h)
        {
            if (!f.merit_tail_clearance_reserve) return physical_merit;
            // Only the geometry penalty differs; reuse the objective and
            // complete box evaluation instead of evaluating them twice.
            return physical_merit + 1e5 * (std::max(0.0, -merit_geometry_h) - std::max(0.0, -physical_h));
        };
        double before = merit(anchor, initial_h.value);
        double reserve_before = reserveMerit(before, initial_h.value);
        bool anchor_clear = initial_h.value >= -options.tolerance_m;
        bool anchor_reserve_deficit = merit_geometry_h < 0;
        double last_before = before, last_after = before, last_h = initial_h.value;
        int backtracks = 0;
        for (int iteration = 0; iteration < options.max_iterations; ++iteration)
        {
            active_iteration=iteration;active_trial=-1;trace_before=before;
            if (expired()) return Out::failure(ErrorCode::kSolverFailed, deadlineMessage("feedback deadline before QP"));
            auto candidate = feedback_mpc_->solve(initial, servo_prediction_, reference_, reference_index, anchor,
                                                  samples, trust);
            if (!candidate) return Out::failure(candidate.code, candidate.message);
            if (!candidate.value.command.solver_converged && !options.accept_primal_feasible_qp)
                return Out::failure(ErrorCode::kSolverFailed,
                                    "feedback iteration limit requires explicit primal-feasible acceptance");
            std::optional<mpc::FeedbackTrajectory> best;
            int best_trial=-1;
            double best_merit = before, best_reserve_merit = reserve_before, best_h = initial_h.value;
            double best_reserve_h = INFINITY, failed_step = 0;
            for (int k = 0; k < config_.mpc.horizon; ++k)
                failed_step = std::max(
                    {failed_step,
                     jointMaxAbsDiff(candidate.value.command.predicted_knots[k], anchor.command.predicted_knots[k]),
                     jointMaxAbsDiff(candidate.value.internal_position[k], anchor.internal_position[k])});
            for (int trial_index = 0; trial_index <= options.backtracking_steps; ++trial_index)
            {
                active_trial=trial_index;
                const double step = std::ldexp(1.0, -trial_index);
                auto trial = candidate.value;
                if (trial_index)
                {
                    ++backtracks;
                    auto jerk = anchor.command.predicted_jerks;
                    for (int k = 0; k < config_.mpc.horizon; ++k)
                        for (std::size_t j = 0; j < model_.jointLimit().dof; ++j)
                            jerk[k][j] += step * (candidate.value.command.predicted_jerks[k][j] - jerk[k][j]);
                    trial = feedback_mpc_->rollout(initial, servo_prediction_, jerk);
                    auto valid_trial=feedback_mpc_->validateProposal(initial, servo_prediction_, trial);
                    if (!valid_trial)
                    {
                        ++affine_trial_rejections;
                        last_affine_rejection=std::move(valid_trial.message);
                        continue;
                    }
                    trial.command.solver_success = true;
                    trial.command.solver_converged = false;
                    trial.command.solver_status = candidate.value.command.solver_status;
                    trial.command.solver_iterations = candidate.value.command.solver_iterations;
                    trial.command.solve_time_ms = candidate.value.command.solve_time_ms;
                    trial.command.active_cbf_rows = candidate.value.command.active_cbf_rows;
                }
                auto next = samplesOf(trial, true, trial_samples);
                if (!next) return Out::failure(next.code, next.message);
                auto h = queryBatch(trial_samples, f.candidate_geometry_rows);
                if (!h) return Out::failure(h.code, h.message);
                double after = merit(trial, h.value);
                const double reserve_after = reserveMerit(after, h.value);
                if(trace_count) query_trace[(trace_count-1)%query_trace.size()].after=after;
                last_before = before;
                last_after = after;
                last_h = h.value;
                const bool original_merit = after <= before + 1e-10 * std::max(1.0, std::abs(before));
                // Preserve the ordinary physical merit and internal-anchor
                // ranking. Only a physically clear anchor missing the QP's
                // algorithmic tail reserve may use the augmented comparison.
                const bool reserve_restoration = f.merit_tail_clearance_reserve && anchor_clear &&
                    anchor_reserve_deficit && reserve_after <= reserve_before +
                        1e-10 * std::max(1.0, std::abs(reserve_before));
                if (h.value >= -options.tolerance_m && (original_merit || reserve_restoration))
                {
                    auto& out = trial.command;
                    out.geometry_iterations = iteration + 1;
                    out.geometry_queries = queries;
                    out.geometry_backtracks = backtracks;
                    out.geometry_step_length = step;
                    out.min_geometry_h = out.min_predicted_h = h.value;
                    out.geometry_converged = trial_index == 0;
                    out.objective_value =
                        feedback_mpc_->objective(trial, servo_prediction_, reference_, reference_index);
                    min_barrier_h_ = std::min(prefix_h.value, h.value);
                    opposing_rows_ = false;
                    if (expired())
                        return Out::failure(ErrorCode::kSolverFailed, "feedback deadline after candidate acceptance");
                    feedback_plan_ = trial;
                    feedback_plan_sequence_ = command_sequence_;
                    return Out::success(std::move(out));
                }
                if (after < best_merit)
                {
                    best_merit = after;
                    best_reserve_merit = reserve_after;
                    best_h = h.value;
                    best_reserve_h = merit_geometry_h;
                    best_trial=trial_index;
                    best = std::move(trial);
                    if(f.candidate_geometry_rows) best_samples.swap(trial_samples);
                    // Use the same merit decrease to advance the internal
                    // SCP iterate. A new QP must use fresh rows and its final
                    // candidate must pass every original acceptance gate.
                    if(f.relinearize_first_improvement && iteration+1<options.max_iterations &&
                       h.value < -options.tolerance_m) break;
                }
            }
            if (best)
            {
                if(f.candidate_geometry_rows)
                {
                    // These full rows were computed at exactly the selected
                    // candidate and checked for finite gradients/revision.
                    // Later backtracking trials used a different buffer.
                    anchor = std::move(*best);
                    samples.swap(best_samples);
                    before = best_merit;
                    reserve_before = best_reserve_merit;
                    anchor_clear = best_h >= -options.tolerance_m;
                    anchor_reserve_deficit = best_reserve_h < 0;
                    continue;
                }
                // Minimum-only validation has no usable gradients. Refresh
                // every row at this candidate before another QP uses it.
                // Recreate the selected trial's poses in the alternate buffer;
                // unsuccessful later trials may have overwritten its contents.
                auto next = samplesOf(*best, true, trial_samples);
                if (!next) return Out::failure(next.code, next.message);
                active_trial=best_trial;
                auto fresh = queryBatch(trial_samples, true);
                if (!fresh) return Out::failure(fresh.code, fresh.message);
                anchor = std::move(*best);
                samples.swap(trial_samples);
                before = merit(anchor, fresh.value);
                reserve_before = reserveMerit(before, fresh.value);
                anchor_clear = fresh.value >= -options.tolerance_m;
                anchor_reserve_deficit = merit_geometry_h < 0;
                if(trace_count) query_trace[(trace_count-1)%query_trace.size()].after=before;
            }
            else
                trust = std::max(1e-6, std::min(trust * .5, failed_step * .5));
        }
        std::ostringstream reason;
        reason.precision(14);
        reason << "feedback candidate rejected: before=" << last_before << " after=" << last_after << " h=" << last_h;
        return Out::failure(ErrorCode::kSolverFailed, reason.str());
    }
}  // namespace microi_mpc

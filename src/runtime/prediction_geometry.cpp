#include "nonlinear_restoration.h"
#include <chrono>
#include <cmath>
#include <optional>
#include <map>
#include <sstream>

#include "microi_mpc/runtime/microi_mpc_runtime.h"

namespace microi_mpc
{
    Result<mpc::MpcOutput> MicroiMPC::computePredictionGeometry(size_t reference_index,
                                                                std::chrono::steady_clock::time_point cycle_begin,
                                                                double cabinet_budget_s)
    {
        using Out = Result<mpc::MpcOutput>;
        const auto& options = config_.cbf.prediction;
        double budget = options.wall_budget_s;
        if (cabinet_budget_s > 0) budget = budget > 0 ? std::min(budget, cabinet_budget_s) : cabinet_budget_s;
        const auto elapsed = [&]()
        { return std::chrono::duration<double>(std::chrono::steady_clock::now() - cycle_begin).count(); };
        const auto expired = [&]() { return budget > 0 && elapsed() >= budget; };
        if (expired())
            return Out::failure(ErrorCode::kSolverFailed, "prediction budget expired during reference generation");
        if (query_ == nullptr || !query_->initialized())
            return Out::failure(ErrorCode::kSessionNotReady, "prediction geometry requires loadScene()");
        if (query_->hasExternalMotion())
            return Out::failure(ErrorCode::kInvalidArgument,
                                "prediction geometry currently supports static scene snapshots; external motion "
                                "requires future-pose prediction");
        const auto cycle_geometry_revision = query_->geometryRevision();
        const bool verify_original = prediction_geometry_provider_ &&
            prediction_geometry_validation_ == collision::PredictionGeometryValidation::kOriginal;
        const auto q0 = estimator_.commandPosition(), v0 = estimator_.commandVelocity(),
                   a0 = estimator_.commandAcceleration();
        const auto model_q0 = model_.commandToModel(q0);
        if (jointMaxAbsDiff(model_q0, q0) > 1e-10)
            return Out::failure(ErrorCode::kInvalidArgument,
                                "prediction geometry requires identity command/model coordinates");
        for (size_t j = 0; j < model_.jointLimit().dof; ++j)
        {
            auto probe = q0;
            probe[j] += 1;
            if (jointMaxAbsDiff(model_.commandToModel(probe), probe) > 1e-10)
                return Out::failure(ErrorCode::kInvalidArgument,
                                    "prediction geometry requires identity command/model coordinates");
        }
        struct RestorePose
        {
            collision::CollisionQuery* query;
            JointPosition pose;
            ~RestorePose() { static_cast<void>(query->setJointPosition(pose)); }
        } restore{query_.get(), model_q0};

        using FullStamp = collision::CollisionQuery::FullGeometryStamp;
        int queries = 0, cached_original_checks = 0;
        const auto queryAt = [&](const JointPosition& q, std::vector<cbf::CbfRow>& rows,
                                 const JointPosition& maximum_deviation, bool original,
                                 FullStamp* stamp_out = nullptr, bool clearance_only = false,
                                 const std::vector<std::string>* required = nullptr,
                                 double clearance_reduction = 0.0) -> Result<double>
        {
            if (stamp_out) stamp_out->valid = false;
            if (expired()) return Result<double>::failure(ErrorCode::kSolverFailed, "prediction geometry deadline");
            if (jointMaxAbsDiff(model_.commandToModel(q), q) > 1e-10)
                return Result<double>::failure(ErrorCode::kInvalidArgument,
                                               "nonidentity predicted command/model coordinates");
            double provider_minimum = std::numeric_limits<double>::infinity();
            const auto sequence_before = query_->fullGeometryStamp().sequence;
            Result<int> found;
            if (prediction_geometry_provider_ && !original)
            {
                auto supplied = prediction_geometry_provider_->queryWithClearance(
                    *query_, {q, maximum_deviation, &rows, clearance_only, required, clearance_reduction});
                if (!supplied) return supplied;
                if (std::isnan(supplied.value) || supplied.value == -std::numeric_limits<double>::infinity())
                    return Result<double>::failure(ErrorCode::kModelError, "invalid provider clearance lower bound");
                provider_minimum = supplied.value;
                found = Result<int>::success(static_cast<int>(rows.size()));
            }
            else
                found = query_->queryCbfRows(q, rows, false);
            ++queries;
            if (query_->geometryRevision() != cycle_geometry_revision)
                return Result<double>::failure(ErrorCode::kModelError, "scene snapshot changed during prediction");
            if (!found) return Result<double>::failure(found.code, found.message);
            if (expired()) return Result<double>::failure(ErrorCode::kSolverFailed, "prediction geometry deadline");
            if (query_->coverageTruncated())
                return Result<double>::failure(
                    ErrorCode::kModelError,
                    "prediction contact coverage truncated; increase collision row/group capacities");
            if (required && !clearance_only)
                for (const auto& key : *required)
                    if (std::none_of(rows.begin(),rows.end(),[&](const auto& row){return row.pair_key==key;}))
                        return Result<double>::failure(ErrorCode::kModelError,"provider omitted required working-set row: "+key);
            // Original rows use the constant configured air gap. Provider rows
            // already incorporate the request's sample-specific threshold.
            if (original || !prediction_geometry_provider_)
                for (auto& row : rows)
                    if (!row.is_self_collision) row.h += clearance_reduction;
            double minimum = provider_minimum;
            for (const auto& row : rows)
            {
                if (!std::isfinite(row.h))
                    return Result<double>::failure(ErrorCode::kModelError, "nonfinite predicted clearance");
                if (row.external_h_dot_m_s != 0)
                    return Result<double>::failure(ErrorCode::kModelError, "prediction geometry requires static rows");
                minimum = std::min(minimum, row.h);
                if (!row.active && row.h < -options.tolerance_m)
                    return Result<double>::failure(
                        ErrorCode::kInfeasible, "violated prediction contact has no usable gradient: " + row.pair_key);
                for (size_t j = 0; j < model_.jointLimit().dof; ++j)
                    if (!std::isfinite(row.grad[j]))
                        return Result<double>::failure(ErrorCode::kModelError, "nonfinite predicted gradient");
            }
            const auto& stamp = query_->fullGeometryStamp();
            if (stamp_out && clearance_reduction == 0 && stamp.sequence > sequence_before && stamp.valid && stamp.complete && stamp.finite &&
                stamp.revision == query_->geometryRevision() && stamp.pose == q)
                *stamp_out = stamp;
            return Result<double>::success(minimum);
        };
        std::vector<cbf::CbfRow> original_initial_rows;
        FullStamp original_initial_stamp;
        double original_initial_clearance = std::numeric_limits<double>::infinity();
        if (verify_original)
        {
            auto checked = queryAt(q0, original_initial_rows, {}, true, &original_initial_stamp);
            if (!checked) return Out::failure(checked.code, checked.message);
            original_initial_clearance = checked.value;
            if (checked.value < -options.tolerance_m)
                return Out::failure(ErrorCode::kInfeasible, "initial command violates original hard geometry");
        }
        auto initial_clearance = queryAt(q0, cbf_rows_, {}, false);
        if (!initial_clearance) return Out::failure(initial_clearance.code, initial_clearance.message);
        min_barrier_h_ = initial_clearance.value;
        opposing_rows_ = cbf::hasOpposingActiveRows(cbf_rows_);
        if (initial_clearance.value < -options.tolerance_m)
            return Out::failure(ErrorCode::kInfeasible, "initial command violates hard geometric clearance");
        auto initial = mpc_->initialPrediction(estimator_, reference_, reference_index);
        if (!initial) return initial;
        const int N = config_.mpc.horizon;
        std::vector<std::vector<std::string>> working_set(prediction_anchors_.size());
        int working_set_updates = 0, restorations = 0;
        struct SampleValues
        {
            std::vector<double> minimum;
            std::vector<JointPosition> radius;
        } initial_values;
        const auto evaluate = [&](const mpc::MpcOutput& plan, std::vector<mpc::GeometryKnot>& geometry, bool original,
                                  bool save_stamps = false, bool clearance_only = false,
                                  SampleValues* values = nullptr, int unchanged_prefix = 0) -> Result<double>
        {
            if (values)
            {
                values->minimum.resize(geometry.size());
                values->radius.resize(geometry.size());
            }
            const bool batched = !original && prediction_geometry_provider_ &&
                                 prediction_geometry_provider_->usesBatchQueries();
            std::vector<collision::PredictionGeometryRequest> requests;
            std::map<std::pair<JointPosition, double>, size_t> unique;
            constexpr auto cached_source = std::numeric_limits<size_t>::max();
            std::vector<size_t> sources(geometry.size(), cached_source);
            double minimum = std::numeric_limits<double>::infinity();
            double previous_minimum = minimum;
            JointPosition previous_radius{};
            double previous_reduction = 0;
            for (size_t k = 0; k < geometry.size(); ++k)
            {
                if (save_stamps) prediction_original_candidate_[k].valid = false;
                auto& knot = geometry[k];
                if (k < static_cast<size_t>(N))
                    knot.anchor = plan.predicted_knots[k];
                else
                {
                    const auto segment = (k - N) / (options.segment_samples - 1);
                    const double tau = config_.control_period * ((k - N) % (options.segment_samples - 1) + 1) /
                                       options.segment_samples;
                    const auto& q = segment == 0 ? q0 : plan.predicted_knots[segment - 1];
                    const auto& v = segment == 0 ? v0 : plan.predicted_velocities[segment - 1];
                    const auto& a = segment == 0 ? a0 : plan.predicted_accelerations[segment - 1];
                    knot.anchor = q;
                    for (size_t j = 0; j < model_.jointLimit().dof; ++j)
                        knot.anchor[j] +=
                            v[j] * tau + a[j] * tau * tau / 2 + plan.predicted_jerks[segment][j] * tau * tau * tau / 6;
                }
                const double sample_time = k < static_cast<size_t>(N)
                    ? (k + 1) * config_.control_period
                    : config_.control_period * ((k - N) / (options.segment_samples - 1) +
                        static_cast<double>((k - N) % (options.segment_samples - 1) + 1) / options.segment_samples);
                const double clearance_reduction =
                    options.environmentClearanceReductionAt(sample_time, config_.control_period, N);
                const double preceding_reduction = previous_reduction;
                previous_reduction = clearance_reduction;
                // Stamps contain a mixed environment/self minimum at the full
                // air gap and cannot validate a differently scheduled sample.
                if (original && verify_original && clearance_reduction == 0)
                {
                    const auto& verified = prediction_original_accepted_[k];
                    if (verified.valid && verified.complete && verified.finite && verified.pose == knot.anchor &&
                        verified.revision == query_->geometryRevision())
                    {
                        if (verified.inactive_minimum_h < -options.tolerance_m)
                            return Result<double>::failure(ErrorCode::kInfeasible,
                                                           "cached original contact has no usable gradient");
                        previous_minimum = verified.minimum_h;
                        previous_radius = {};
                        minimum = std::min(minimum, verified.minimum_h);
                        if (values) { values->minimum[k] = verified.minimum_h; values->radius[k] = {}; }
                        knot.rows.clear();
                        ++cached_original_checks;
                        continue;
                    }
                }
                JointPosition radius{};
                if (prediction_geometry_provider_ && !original && !clearance_only)
                    for (size_t j = 0; j < model_.jointLimit().dof; ++j)
                    {
                        radius[j] = options.feasibility_recovery || options.seed_tail_steps > 0
                            ? std::max(options.restoration_trust_region_rad, options.trust_region_rad)
                            : options.trust_region_rad;
                        if (k >= static_cast<size_t>(N))
                        {
                            const auto segment = (k - N) / (options.segment_samples - 1);
                            const double tau = config_.control_period * ((k - N) % (options.segment_samples - 1) + 1) /
                                               options.segment_samples;
                            const auto& limits = model_.jointLimit();
                            const double jerk_radius = limits.jerk_max[j] * tau * tau * tau / 6;
                            if (segment == 0)
                                radius[j] = std::abs(q0[j] + v0[j] * tau + a0[j] * tau * tau / 2 - knot.anchor[j]) +
                                            jerk_radius;
                            else
                                radius[j] += std::abs(plan.predicted_knots[segment - 1][j] - knot.anchor[j]) +
                                             limits.velocity_max[j] * tau + limits.acceleration_max[j] * tau * tau / 2 +
                                             jerk_radius;
                        }
                        radius[j] += 1e-9;
                    }
                if (values) values->radius[k] = radius;
                const size_t segment = k < static_cast<size_t>(N) ? k :
                    (k-N)/(options.segment_samples-1);
                bool same_box = unchanged_prefix > 0 && segment < static_cast<size_t>(unchanged_prefix) &&
                    !original && !clearance_only && !save_stamps && working_set[k].empty() &&
                    initial_values.minimum.size() == geometry.size() &&
                    knot.anchor == prediction_anchors_[k].anchor;
                for (size_t j = 0; same_box && j < model_.jointLimit().dof; ++j)
                    same_box &= radius[j] <= initial_values.radius[k][j];
                if (same_box)
                {
                    if (expired() || query_->geometryRevision() != cycle_geometry_revision)
                        return Result<double>::failure(ErrorCode::kSolverFailed, "prediction prefix cache invalidated");
                    knot.rows = prediction_anchors_[k].rows;
                    previous_minimum = initial_values.minimum[k];
                    previous_radius = radius;
                    minimum = std::min(minimum, previous_minimum);
                    if (values) values->minimum[k] = previous_minimum;
                    continue;
                }
                if (batched)
                {
                    for (size_t j = 0; j < model_.jointLimit().dof; ++j)
                        if (!std::isfinite(knot.anchor[j]) || !std::isfinite(radius[j]))
                            return Result<double>::failure(ErrorCode::kModelError, "nonfinite batch anchor/radius");
                    if (jointMaxAbsDiff(model_.commandToModel(knot.anchor), knot.anchor) > 1e-10)
                        return Result<double>::failure(ErrorCode::kInvalidArgument,
                                                       "nonidentity predicted command/model coordinates");
                    const auto* required = !original && !clearance_only ? &working_set[k] : nullptr;
                    if (required && !required->empty())
                    {
                        sources[k] = requests.size();
                        requests.push_back({knot.anchor, radius, &knot.rows, false, required, clearance_reduction});
                        continue;
                    }
                    const auto inserted = unique.emplace(std::make_pair(knot.anchor, clearance_reduction), requests.size());
                    sources[k] = inserted.first->second;
                    if (inserted.second)
                    {
                        if (clearance_only) knot.rows.clear();
                        requests.push_back({knot.anchor, radius, &knot.rows, clearance_only, required, clearance_reduction});
                    }
                    else
                        for (size_t j = 0; j < model_.jointLimit().dof; ++j)
                            requests[sources[k]].maximum_deviation[j] =
                                std::max(requests[sources[k]].maximum_deviation[j], radius[j]);
                    continue;
                }
                // Filtered rows can only be reused for the same pose when
                // their previously covered position box contains the new one.
                bool contained = true;
                for (size_t j = 0; j < model_.jointLimit().dof; ++j) contained &= radius[j] <= previous_radius[j];
                if (clearance_reduction == 0 && working_set[k].empty() && knot.anchor == q0 && (!prediction_geometry_provider_ ||
                                          (original && original_initial_stamp.revision == query_->geometryRevision())))
                {
                    knot.rows = original && prediction_geometry_provider_ ? original_initial_rows : cbf_rows_;
                    previous_minimum = original && prediction_geometry_provider_ ? original_initial_clearance
                                                                                 : initial_clearance.value;
                    previous_radius = radius;
                    minimum = std::min(minimum, previous_minimum);
                    if (values) values->minimum[k] = previous_minimum;
                    continue;
                }
                if (k > 0 && clearance_reduction == preceding_reduction && working_set[k].empty() && working_set[k-1].empty() && knot.anchor == geometry[k - 1].anchor &&
                    (!prediction_geometry_provider_ || original || contained))
                {
                    knot.rows = geometry[k - 1].rows;
                    if (save_stamps) prediction_original_candidate_[k] = prediction_original_candidate_[k - 1];
                    minimum = std::min(minimum, previous_minimum);
                    if (values) values->minimum[k] = previous_minimum;
                    continue;
                }
                auto value = queryAt(knot.anchor, knot.rows, radius, original,
                                     save_stamps ? &prediction_original_candidate_[k] : nullptr, clearance_only,
                                     original || clearance_only ? nullptr : &working_set[k], clearance_reduction);
                if (!value) return value;
                if (save_stamps && clearance_reduction == 0 && knot.anchor == q0 && original_initial_stamp.valid &&
                    original_initial_stamp.revision == query_->geometryRevision())
                    prediction_original_candidate_[k] = original_initial_stamp;
                previous_minimum = value.value;
                previous_radius = radius;
                minimum = std::min(minimum, value.value);
                if (values) values->minimum[k] = value.value;
            }
            if (batched)
            {
                if (expired()) return Result<double>::failure(ErrorCode::kSolverFailed, "prediction batch deadline");
                auto result = prediction_geometry_provider_->queryBatch(*query_, requests);
                queries += static_cast<int>(requests.size());
                if (query_->geometryRevision() != cycle_geometry_revision)
                    return Result<double>::failure(ErrorCode::kModelError, "scene snapshot changed during batch");
                if (expired()) return Result<double>::failure(ErrorCode::kSolverFailed, "prediction batch deadline");
                if (!result) return Result<double>::failure(result.code, result.message);
                if (result.value.size() != requests.size())
                    return Result<double>::failure(ErrorCode::kModelError, "invalid geometry batch result count");
                for (size_t i = 0; i < requests.size(); ++i)
                {
                    const double h = result.value[i];
                    if (std::isnan(h) || h == -std::numeric_limits<double>::infinity())
                        return Result<double>::failure(ErrorCode::kModelError, "invalid batch clearance");
                    minimum = std::min(minimum, h);
                    if (requests[i].required_pairs && !requests[i].clearance_only)
                        for (const auto& key : *requests[i].required_pairs)
                            if (std::none_of(requests[i].rows->begin(),requests[i].rows->end(),
                                [&](const auto& row){return row.pair_key==key;}))
                                return Result<double>::failure(ErrorCode::kModelError,"batch provider omitted required row: "+key);
                    for (const auto& row : *requests[i].rows)
                    {
                        if (!std::isfinite(row.h))
                            return Result<double>::failure(ErrorCode::kModelError, "nonfinite batch clearance row");
                        if (row.external_h_dot_m_s != 0)
                            return Result<double>::failure(ErrorCode::kModelError, "prediction batch requires static rows");
                        if (!row.active && row.h < -options.tolerance_m)
                            return Result<double>::failure(ErrorCode::kInfeasible,
                                                           "violated batch contact has no usable gradient");
                        for (size_t j = 0; j < model_.jointLimit().dof; ++j)
                            if (!std::isfinite(row.grad[j]))
                                return Result<double>::failure(ErrorCode::kModelError, "nonfinite batch gradient");
                        minimum = std::min(minimum, row.h);
                        result.value[i] = std::min(result.value[i], row.h);
                    }
                }
                for (size_t k = 0; k < geometry.size(); ++k)
                {
                    if (sources[k] == cached_source) continue;
                    if (&geometry[k].rows != requests[sources[k]].rows)
                        geometry[k].rows = *requests[sources[k]].rows;
                    if (values) values->minimum[k] = result.value[sources[k]];
                }
            }
            return Result<double>::success(minimum);
        };
        auto anchored = evaluate(initial.value, prediction_anchors_, false, false, false,
                                 options.seed_tail_steps > 0 ? &initial_values : nullptr);
        if (!anchored) return Out::failure(anchored.code, anchored.message);
        int tail_restorations = 0;
        std::string tail_error;
        double tail_trust = options.restoration_trust_region_rad;
        for (int repair = 0; options.seed_tail_steps > 0 && repair < 2 &&
             (anchored.value < -options.tolerance_m || initial.value.max_box_violation > 1e-12); ++repair)
        {
            if (expired()) return Out::failure(ErrorCode::kSolverFailed, "prediction deadline before tail repair");
            ++tail_restorations;
            auto repaired = mpc_->restorePredictionTail(estimator_, initial.value, reference_, reference_index,
                                                       prediction_anchors_, tail_trust);
            if (expired()) return Out::failure(ErrorCode::kSolverFailed, "prediction deadline after tail repair");
            if (repaired)
            {
                SampleValues checked_values;
                auto checked = evaluate(repaired.value, prediction_candidate_, false, false, false,
                                        &checked_values, N-options.seed_tail_steps);
                if (!checked) return Out::failure(checked.code, checked.message);
                const double previous_violation = std::max(0.0, -anchored.value-options.tolerance_m) +
                                                  initial.value.max_box_violation;
                const double next_violation = std::max(0.0, -checked.value-options.tolerance_m) +
                                              repaired.value.max_box_violation;
                if (next_violation <= 1e-12 || next_violation + 1e-12 < previous_violation)
                {
                    auto retained = mpc_->retainPrediction(repaired.value);
                    if (!retained) return Out::failure(retained.code, retained.message);
                    // An improved but still geometrically infeasible proposal
                    // is only a linearization seed. The existing feasibility
                    // tests continue to forbid its use as an accepted plan.
                    initial = std::move(repaired);
                    anchored = checked;
                    prediction_anchors_.swap(prediction_candidate_);
                    initial_values = std::move(checked_values);
                }
                else
                {
                    tail_error = "tail proposal failed complete nonlinear geometry";
                    tail_trust = std::max(options.minimum_trust_region_rad, tail_trust*.5);
                }
            }
            else { tail_error = repaired.message; break; }
        }
        double trust = options.trust_region_rad;
        // Feasibility and merit use the same geometric numerical tolerance.
        // Otherwise accepted micron-scale residuals can dominate the objective.
        const auto geometryViolation = [&](double h) { return std::max(0.0, -h - options.tolerance_m); };
        double anchor_violation = geometryViolation(anchored.value);
        double anchor_cost = initial.value.objective_value;
        double anchor_box_violation = initial.value.max_box_violation;
        constexpr double merit_penalty = 1e6;  // accepts iterates; never relaxes the executable hard rows
        std::optional<mpc::MpcOutput> accepted;
        std::string last_error = "no geometry-validated candidate";
        struct RestorationCandidate { mpc::MpcOutput plan; double before, model, h; };
        std::optional<RestorationCandidate> restoration_candidate;
        bool recovery_active = prediction_nonlinear_recovery_;
        int nonlinear_restorations = 0;
        int iterations = 0, backtracks = 0;
        bool correction_pending = false;
        std::optional<mpc::MpcOutput> correction_seed;
        bool feasibility_only = false;
        double rejected_step = 0;
        for (int iteration = 0; iteration < options.max_iterations; ++iteration)
        {
            if (expired()) return Out::failure(ErrorCode::kSolverFailed, "prediction deadline before QP");
            // The explicit feasible-seed policy may reserve the remaining
            // budget for validation/return instead of starting optimization.
            // This is an admission rule, not a bound on OS or QP execution.
            if (options.reuse_feasible_seed && budget > 0 && elapsed() >= .25*budget &&
                anchor_violation == 0 && initial.value.max_box_violation <= 1e-12)
            {
                last_error = "QP admission reserved remaining budget for a validated seed";
                break;
            }
            ++iterations;
            Out candidate;
            bool require_qp = true;
            if (options.nonlinear_restoration_steps == 0 && correction_pending && correction_seed && !feasibility_only &&
                options.correction_projection_iterations > 0)
            {
                candidate = mpc_->projectPrediction(estimator_, *correction_seed, reference_, reference_index,
                                                     prediction_anchors_, trust);
                require_qp = !candidate &&
                    (candidate.value.prediction_failure == mpc::PredictionQpFailure::kIterationLimit ||
                     candidate.value.prediction_failure == mpc::PredictionQpFailure::kOutputValidation);
            }
            if (require_qp)
                candidate = mpc_->computePrediction(estimator_, reference_, reference_index, prediction_anchors_, trust, feasibility_only);
            if (expired()) return Out::failure(ErrorCode::kSolverFailed, "prediction deadline after QP");
            if (!candidate)
            {
                std::ostringstream reason;
                reason.precision(12);
                reason << candidate.message << " anchor_geometry_violation=" << anchor_violation
                       << " anchor_box_violation=" << anchor_box_violation << " trust=" << trust
                       << " initial_h=" << initial_clearance.value;
                last_error = reason.str();
                const auto failure = candidate.value.prediction_failure;
                const bool recoverable = failure == mpc::PredictionQpFailure::kTrustBounds ||
                    failure == mpc::PredictionQpFailure::kAffineInfeasible ||
                    failure == mpc::PredictionQpFailure::kIterationLimit ||
                    failure == mpc::PredictionQpFailure::kMinimumStep;
                if (options.reuse_feasible_seed &&
                    (recoverable || failure == mpc::PredictionQpFailure::kNumerical))
                    break;
                if (!recoverable) return Out::failure(candidate.code, last_error);
                if (!options.feasibility_recovery || restorations != 0 || iteration+1>=options.max_iterations)
                    break;
                // A smaller box cannot restore a fixed infeasible affine model.
                // Numerical/capped solves get one cold projection at the same
                // radius; proven box conflicts may use the declared larger box.
                if (correction_pending)
                {
                    prediction_anchors_.swap(prediction_correction_base_);
                    correction_pending = false;
                }
                if (failure == mpc::PredictionQpFailure::kTrustBounds ||
                    failure == mpc::PredictionQpFailure::kAffineInfeasible)
                    trust = options.restoration_trust_region_rad;
                feasibility_only = true;
                ++restorations;
                continue;
            }
            if (options.reuse_feasible_seed && budget > 0 && elapsed() >= .5*budget &&
                anchor_violation == 0 && initial.value.max_box_violation <= 1e-12)
            {
                last_error = "candidate validation admission reserved budget for a validated seed";
                break;
            }
            double step = 0;
            const auto& base = correction_pending ? prediction_correction_base_ : prediction_anchors_;
            for (int k = 0; k < N; ++k)
                step = std::max(step, jointMaxAbsDiff(candidate.value.predicted_knots[k], base[k].anchor));
            const bool clearance_only = prediction_geometry_provider_ && !verify_original &&
                prediction_geometry_provider_->supportsClearanceQueries() &&
                (options.early_accept || step <= options.step_tolerance_rad || iteration + 1 == options.max_iterations);
            auto actual = evaluate(candidate.value, prediction_candidate_, false, verify_original, clearance_only);
            if (!actual) return Out::failure(actual.code, actual.message);
            // Once nonlinear restoration has been needed for this target,
            // correct a rejected proposal around its own geometry before
            // another full tracking QP. Each projection retains all hard rows.
            // The original Hessian defines the projection metric. Only a
            // fully rechecked candidate can be prepared or committed.
            if (options.nonlinear_restoration_steps > 0 && recovery_active && !feasibility_only && !options.reuse_feasible_seed &&
                options.correction_projection_iterations > 0 && actual.value < -options.tolerance_m)
            {
                for (int correction = 0; correction < options.nonlinear_restoration_steps; ++correction)
                {
                    if (expired()) return Out::failure(ErrorCode::kSolverFailed, "nonlinear correction deadline");
                    auto linearized = evaluate(candidate.value, prediction_candidate_, false);
                    if (!linearized) return Out::failure(linearized.code, linearized.message);
                    ++nonlinear_restorations;
                    auto corrected = mpc_->projectPrediction(estimator_, candidate.value, reference_, reference_index,
                                                              prediction_candidate_, trust);
                    if (!corrected) break;
                    auto checked = evaluate(corrected.value, prediction_candidate_, false, verify_original, true);
                    if (!checked) return Out::failure(checked.code, checked.message);
                    if (checked.value <= actual.value + 1e-10)
                    {
                        auto restored = evaluate(candidate.value, prediction_candidate_, false);
                        if (!restored) return Out::failure(restored.code, restored.message);
                        break;
                    }
                    candidate = std::move(corrected);
                    actual = checked;
                    step = 0;
                    for (int k = 0; k < N; ++k)
                        step = std::max(step, jointMaxAbsDiff(candidate.value.predicted_knots[k], base[k].anchor));
                    if (actual.value >= -options.tolerance_m) break;
                }
            }
            // Try a bounded line search before another QP. The original first
            // iterate has already been queried in full. Each shortened jerk
            // direction is repropagated and checked against every affine row,
            // analytic segment bound, and the complete nonlinear geometry.
            // Trials use the otherwise idle correction buffer so rejected
            // witnesses of the undamped proposal remain available for SCP.
            if (iteration == 0 && !feasibility_only && !correction_pending &&
                options.backtracking_steps > 0 && anchor_violation == 0 &&
                initial.value.max_box_violation <= 1e-12 && actual.value < -options.tolerance_m)
            {
                const double baseline = anchor_cost + merit_penalty * (anchor_violation + anchor_box_violation);
                for (int trial_index = 1; trial_index <= options.backtracking_steps; ++trial_index)
                {
                    if (expired()) return Out::failure(ErrorCode::kSolverFailed, "prediction backtracking deadline");
                    if (options.reuse_feasible_seed && budget > 0 && elapsed() >= .75*budget) break;
                    ++backtracks;
                    auto trial = mpc_->dampPrediction(initial.value, candidate.value, reference_, reference_index,
                        prediction_anchors_, trust, std::ldexp(1.0, -trial_index));
                    if (!trial) continue;
                    auto clearance = evaluate(trial.value, prediction_correction_base_, false, false, clearance_only);
                    if (!clearance) return Out::failure(clearance.code, clearance.message);
                    if (clearance.value < -options.tolerance_m) continue;
                    const double model_gain = baseline - trial.value.objective_value - merit_penalty *
                        (geometryViolation(trial.value.min_predicted_h) + trial.value.max_box_violation);
                    const double actual_gain = baseline - trial.value.objective_value - merit_penalty *
                        (geometryViolation(clearance.value) + trial.value.max_box_violation);
                    if (model_gain > 1e-10 ? actual_gain < .1 * model_gain : actual_gain < -1e-8) continue;
                    candidate = std::move(trial);
                    actual = clearance;
                    prediction_candidate_.swap(prediction_correction_base_);
                    step = 0;
                    for (int k = 0; k < N; ++k)
                        step = std::max(step, jointMaxAbsDiff(candidate.value.predicted_knots[k], prediction_anchors_[k].anchor));
                    break;
                }
            }
            const double violation = std::max(0.0, -actual.value);
            const double predicted_violation = geometryViolation(candidate.value.min_predicted_h);
            const double before = anchor_cost + merit_penalty * (anchor_violation + anchor_box_violation);
            const double model = candidate.value.objective_value +
                                 merit_penalty * (predicted_violation + candidate.value.max_box_violation);
            const double after = candidate.value.objective_value +
                                 merit_penalty * (geometryViolation(actual.value) + candidate.value.max_box_violation);
            const double predicted_gain = before - model, actual_gain = before - after;
            if (iteration+1 == options.max_iterations && !feasibility_only &&
                !options.reuse_feasible_seed && actual.value < -options.tolerance_m &&
                options.nonlinear_restoration_steps > 0)
                restoration_candidate = RestorationCandidate{candidate.value,before,model,actual.value};

            const bool near_stationary_feasible = options.near_stationary_cost_tolerance > 0 &&
                step <= options.step_tolerance_rad && violation <= options.tolerance_m &&
                candidate.value.max_box_violation <= 1e-12 &&
                after <= before + options.near_stationary_cost_tolerance;
            const bool bounded_restoration = options.nonlinear_restoration_steps > 0 &&
                candidate.value.projected_geometry_correction &&
                runtime_detail::restorationMeritAcceptable(before, after, anchored.value, actual.value,
                    candidate.value.max_box_violation, options.tolerance_m, options.restoration_cost_increase_fraction);
            const bool improved = feasibility_only ? violation <= options.tolerance_m :
                (near_stationary_feasible || bounded_restoration ||
                 (predicted_gain > 1e-10 ? actual_gain >= 0.1 * predicted_gain : after <= before + 1e-8));
            // The one-QP policy must retain the initial geometric anchors for
            // its independently checked seed; rejected proposal rows are never
            // substituted for that certificate.
            if (options.reuse_feasible_seed && (!improved || violation > options.tolerance_m))
            {
                last_error = "one-QP proposal failed geometry or merit acceptance";
                break;
            }
            if (prediction_geometry_provider_ && !verify_original && violation > options.tolerance_m)
            {
                bool added = false;
                for (size_t k=0; k<prediction_candidate_.size(); ++k)
                    for (const auto& row : prediction_candidate_[k].rows)
                    {
                        if (row.is_self_collision || row.h >= -options.tolerance_m || row.pair_key.empty()) continue;
                        auto& required = working_set[k];
                        if (std::find(required.begin(), required.end(), row.pair_key) == required.end())
                        { required.push_back(row.pair_key); added=true; }
                    }
                if (added)
                {
                    ++working_set_updates;
                    // A full query has already evaluated these exact anchors
                    // and their covered boxes. Adding identities does not
                    // change their geometry. Reuse only if every retained
                    // identity is represented; value-only witnesses still
                    // need a fresh full query before another QP.
                    bool complete_rows = !clearance_only;
                    for (size_t k=0; complete_rows && k<working_set.size(); ++k)
                        for (const auto& key : working_set[k])
                            if (std::none_of(prediction_candidate_[k].rows.begin(),
                                             prediction_candidate_[k].rows.end(),
                                             [&](const auto& row){return row.pair_key==key;}))
                            { complete_rows=false; break; }
                    if (!complete_rows)
                    {
                        auto refreshed = evaluate(candidate.value, prediction_candidate_, false);
                        if (!refreshed) return Out::failure(refreshed.code, refreshed.message);
                    }
                    if (!correction_pending) prediction_correction_base_ = prediction_anchors_;
                    prediction_anchors_.swap(prediction_candidate_);
                    correction_pending = true;
                    correction_seed = std::move(candidate.value);
                    rejected_step = step;
                    continue;
                }
            }
            if (!improved)
            {
                std::ostringstream reason;
                reason.precision(12);
                reason << "prediction merit check rejected step: before=" << before << " model=" << model
                       << " actual=" << after << " h=" << actual.value << " model_h=" << candidate.value.min_predicted_h
                       << " box=" << candidate.value.max_box_violation << " step=" << step << " trust=" << trust;
                last_error = reason.str();
                if (!correction_pending && predicted_gain > 1e-10 && violation > options.tolerance_m)
                {
                    // Try one nonlinear geometry correction before contracting.
                    // Keep the accepted-iterate merit baseline unchanged; this
                    // trial cannot execute until the same acceptance checks pass.
                    if (clearance_only)
                    {
                        auto linearized = evaluate(candidate.value, prediction_candidate_, false);
                        if (!linearized) return Out::failure(linearized.code, linearized.message);
                    }
                    prediction_correction_base_ = prediction_anchors_;
                    prediction_anchors_.swap(prediction_candidate_);
                    correction_pending = true;
                    correction_seed = std::move(candidate.value);
                    rejected_step = step;
                    continue;
                }
                if (correction_pending)
                {
                    prediction_anchors_.swap(prediction_correction_base_);
                    correction_pending = false;
                    step = rejected_step;
                }
                // An inactive trust bound must become smaller than the rejected
                // step; halving a large radius would repeat the same QP.
                trust = std::min(trust * 0.5, step * 0.5);
                if (trust < options.minimum_trust_region_rad) break;
                continue;
            }
            candidate.value.min_geometry_h = actual.value;
            candidate.value.geometry_converged = step <= options.step_tolerance_rad && violation <= options.tolerance_m;
            if (violation <= options.tolerance_m)
            {
                candidate.value.recovery_accepted_without_descent = bounded_restoration &&
                    !(predicted_gain > 1e-10 ? actual_gain >= .1 * predicted_gain : after <= before + 1e-8);
                accepted = candidate.value;
                if (candidate.value.geometry_step_length < 1 || candidate.value.projected_geometry_correction)
                {
                    auto retained = mpc_->retainPrediction(candidate.value);
                    if (!retained) return Out::failure(retained.code, retained.message);
                }
                if (verify_original) prediction_original_accepted_ = prediction_original_candidate_;
                if (options.early_accept) break;
            }
            if (clearance_only && !candidate.value.geometry_converged && iteration + 1 < options.max_iterations)
            {
                auto linearized = evaluate(candidate.value, prediction_candidate_, false);
                if (!linearized) return Out::failure(linearized.code, linearized.message);
            }
            correction_pending = false;
            prediction_anchors_.swap(prediction_candidate_);
            anchor_cost = candidate.value.objective_value;
            anchor_violation = geometryViolation(actual.value);
            anchor_box_violation = candidate.value.max_box_violation;
            if (candidate.value.geometry_converged) break;
            trust = std::min(options.trust_region_rad, trust * 1.5);
        }
        if (!accepted && restoration_candidate)
        {
            auto plan = std::move(restoration_candidate->plan);
            double current_h = restoration_candidate->h;
            for (int repair = 0; repair < options.nonlinear_restoration_steps; ++repair)
            {
                if (expired()) return Out::failure(ErrorCode::kSolverFailed,"nonlinear restoration deadline");
                auto linearized = evaluate(plan, prediction_candidate_, false);
                if (!linearized) return Out::failure(linearized.code, linearized.message);
                ++nonlinear_restorations;
                auto projected = mpc_->projectPrediction(estimator_,plan,reference_,reference_index,prediction_candidate_,options.trust_region_rad);
                if (!projected) break;
                auto checked = evaluate(projected.value,prediction_candidate_,false,verify_original,true);
                if (!checked) return Out::failure(checked.code,checked.message);
                if (checked.value <= current_h+1e-10) break;
                plan = std::move(projected.value);current_h=checked.value;
                if (current_h < -options.tolerance_m) continue;
                const double after = plan.objective_value + merit_penalty *
                    (geometryViolation(current_h)+plan.max_box_violation);
                const double gain = restoration_candidate->before-after;
                const double model_gain = restoration_candidate->before-restoration_candidate->model;
                const bool descent = model_gain>1e-10 ? gain>=.1*model_gain : gain>=-1e-8;
                const bool restoration = runtime_detail::restorationMeritAcceptable(
                    restoration_candidate->before, after, anchored.value, current_h,
                    plan.max_box_violation, options.tolerance_m, options.restoration_cost_increase_fraction);
                if (!descent && !restoration) break;
                auto retained = mpc_->retainPrediction(plan);
                if (!retained) return Out::failure(retained.code,retained.message);
                plan.recovery_accepted_without_descent = !descent && restoration;
                plan.min_geometry_h=current_h;
                plan.geometry_converged=false;
                recovery_active = true;
                accepted=std::move(plan);
                break;
            }
        }
        if (expired()) return Out::failure(ErrorCode::kSolverFailed, "prediction deadline before acceptance");
        const auto retryOriginal = [&]() -> Out
        {
            auto provider = prediction_geometry_provider_;
            provider->originalGeometryFallback();
            prediction_geometry_provider_.reset();
            struct RestoreProvider
            {
                std::shared_ptr<collision::PredictionGeometryProvider>& slot;
                std::shared_ptr<collision::PredictionGeometryProvider> provider;
                ~RestoreProvider() { slot = std::move(provider); }
            } restore_provider{prediction_geometry_provider_, std::move(provider)};
            auto fallback = computePredictionGeometry(reference_index, cycle_begin, cabinet_budget_s);
            if (fallback)
            {
                fallback.value.geometry_queries += queries;
                fallback.value.geometry_iterations += iterations;
                fallback.value.seed_tail_restorations += tail_restorations;
            }
            return fallback;
        };
        if (!accepted && options.reuse_feasible_seed && anchor_violation == 0 &&
            initial.value.max_box_violation <= 1e-12)
        {
            // Repropagate the unchanged jerk sequence and check every analytic
            // segment, inset state/input bound, trust box and full affine row.
            // The complete nonlinear initial geometry was queried this cycle.
            auto seed = mpc_->dampPrediction(initial.value, initial.value, reference_, reference_index,
                                             prediction_anchors_, options.trust_region_rad, .5);
            if (seed)
            {
                seed.value.geometry_step_length = 1;
                seed.value.reused_feasible_seed = true;
                seed.value.solver_success = true;
                seed.value.solver_converged = false;
                seed.value.solver_status = -1;  // no accepted QP optimum
                seed.value.geometry_converged = false;
                seed.value.min_geometry_h = anchored.value;
                seed.value.active_cbf_rows = 0;
                for (const auto& knot : prediction_anchors_)
                    for (const auto& row : knot.rows)
                        seed.value.active_cbf_rows += row.active ? 1 : 0;
                auto retained = mpc_->retainPrediction(seed.value);
                if (!retained) return Out::failure(retained.code, retained.message);
                accepted = std::move(seed.value);
                if (verify_original) prediction_original_accepted_.assign(prediction_original_accepted_.size(), FullStamp{});
            }
            else
                last_error += "; seed validation: " + seed.message;
        }
        if (!accepted)
        {
            // Switching approximate and original rows can prevent a local
            // iterate from passing even when the original problem is feasible.
            // One original-only attempt keeps the same hard acceptance gates.
            if (verify_original) return retryOriginal();
            if (options.reuse_feasible_seed)
            {
                std::ostringstream reason;
                reason.precision(12);
                reason << last_error << " seed_h=" << anchored.value
                       << " seed_box_violation=" << initial.value.max_box_violation;
                last_error = reason.str();
            }
            if (!tail_error.empty()) last_error += " tail_repair=" + tail_error;
            return Out::failure(ErrorCode::kSolverFailed, "prediction geometry rejected: " + last_error);
        }
        if (verify_original)
        {
            // A surrogate is a proposal mechanism. Verify every accepted knot
            // and interior sample against original MORA before prepare/commit.
            auto original = evaluate(*accepted, prediction_candidate_, true);
            if (!original) return Out::failure(original.code, original.message);
            prediction_geometry_provider_->originalGeometryCacheHits(cached_original_checks);
            if (original.value < -options.tolerance_m)
            {
                // Numerical witness choices or surrogate conservatism may
                // disagree with the original query. Retry once through the
                // unchanged MORA solver; never accept the rejected proposal.
                return retryOriginal();
            }
            accepted->min_geometry_h = std::min(accepted->min_geometry_h, original.value);
            if (expired())
                return Out::failure(ErrorCode::kSolverFailed,
                                    "prediction deadline during original geometry validation");
        }
        if (expired())
            return Out::failure(ErrorCode::kSolverFailed, "prediction deadline during final acceptance");
        accepted->feasibility_restorations = restorations;
        accepted->seed_tail_restorations = tail_restorations;
        accepted->working_set_updates = working_set_updates;
        if (accepted->geometry_step_length < 1 || accepted->projected_geometry_correction)
        {
            auto retained = mpc_->retainPrediction(*accepted);
            if (!retained) return Out::failure(retained.code, retained.message);
        }
        prediction_nonlinear_recovery_ = recovery_active;
        accepted->nonlinear_restorations = nonlinear_restorations;
        accepted->nonlinear_recovery_active = recovery_active;
        accepted->geometry_backtracks = backtracks;
        accepted->geometry_iterations = iterations;
        accepted->geometry_queries = queries;
        accepted->solve_time_ms = elapsed() * 1000;
        return Out::success(std::move(*accepted));
    }
}  // namespace microi_mpc

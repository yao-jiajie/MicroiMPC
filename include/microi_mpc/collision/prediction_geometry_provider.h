#pragma once

#include "microi_mpc/collision/collision_query.h"

namespace microi_mpc::collision
{
    /// Which geometric model validates an experimental prediction. Original
    /// remains the default; Provider explicitly accepts the provider's model.
    enum class PredictionGeometryValidation { kOriginal, kProvider };

    struct PredictionGeometryRequest
    {
        JointPosition anchor{}, maximum_deviation{};
        std::vector<cbf::CbfRow>* rows = nullptr;
        /// Full nonlinear minimum only; no linearization rows are required.
        /// A rejected candidate may return identity/h witnesses in rows. Their
        /// gradients are not usable: queryWorkingSet must linearize them afresh.
        bool clearance_only = false;
        /// Constraint identities reported by earlier rejected candidates at
        /// this logical sample. Linearization must retain them within capacity.
        const std::vector<std::string>* required_pairs = nullptr;
        /// Subtract this from the configured environment air gap, for this
        /// logical sample only. Returned rows AND the complete minimum must
        /// use that threshold; self-collision clearance must stay unchanged.
        double environment_clearance_reduction_m = 0.0;
    };

    /// Optional C++ experiment interface for HPIPM linearization geometry.
    /// The provider must retain self-collision rows, return a lower bound on
    /// every modeled clearance. Separate affine rows may be omitted only when
    /// redundant for |q-q_anchor| <= maximum_deviation. A grouped minimum may
    /// instead define a constraint, provided every group member participates
    /// in nonlinear candidate validation. Fail on unsupported snapshot/domain.
    /// With kOriginal, runtime acceptance also queries the original MORA
    /// geometry. With kProvider, this query defines the acceptance geometry;
    /// unsupported domains must fail, never silently return free space.
    class PredictionGeometryProvider
    {
       public:
        virtual ~PredictionGeometryProvider() = default;
        [[nodiscard]] virtual Result<double> query(CollisionQuery& original, const JointPosition& anchor,
                                                   const JointPosition& maximum_deviation,
                                                   std::vector<cbf::CbfRow>& rows) = 0;
        virtual Result<double> queryWorkingSet(CollisionQuery& original, const JointPosition& anchor,
                                               const JointPosition& maximum_deviation,
                                               const std::vector<std::string>& required,
                                               std::vector<cbf::CbfRow>& rows)
        {
            if (!required.empty())
                return Result<double>::failure(ErrorCode::kInvalidArgument, "provider cannot retain working-set identities");
            return query(original, anchor, maximum_deviation, rows);
        }
        /// Optional batch execution. Results retain request order; all workers
        /// must finish before returning, including on failure. Row destinations
        /// must be distinct and live until return; calls are not reentrant.
        /// Mutable scene objects and caches must not be shared between workers.
        virtual Result<std::vector<double>> queryBatch(CollisionQuery& original,
                                                       const std::vector<PredictionGeometryRequest>& requests)
        {
            std::vector<double> minima;
            minima.reserve(requests.size());
            for (const auto& request : requests)
            {
                if (!request.rows)
                    return Result<std::vector<double>>::failure(ErrorCode::kInvalidArgument, "null geometry rows");
                auto result = queryWithClearance(original, request);
                if (!result) return Result<std::vector<double>>::failure(result.code, result.message);
                minima.push_back(result.value);
            }
            return Result<std::vector<double>>::success(std::move(minima));
        }
        virtual bool usesBatchQueries() const noexcept { return false; }
        virtual bool supportsScheduledClearance() const noexcept { return false; }
        virtual Result<double> queryWithClearance(CollisionQuery& original, const PredictionGeometryRequest& request)
        {
            if (!request.rows || !std::isfinite(request.environment_clearance_reduction_m) ||
                request.environment_clearance_reduction_m != 0)
                return Result<double>::failure(ErrorCode::kInvalidArgument,
                                               "provider does not support scheduled environment clearance");
            return request.clearance_only ? queryClearance(original, request.anchor, *request.rows)
                : queryWorkingSet(original, request.anchor, request.maximum_deviation,
                                  request.required_pairs ? *request.required_pairs : std::vector<std::string>{},
                                  *request.rows);
        }
        /// One bounded retry with original geometry, within the same deadline.
        virtual void originalGeometryFallback() noexcept {}
        virtual void originalGeometryCacheHits(int) noexcept {}
        /// Explicit opt-in: covers every modeled member, with the same domain,
        /// completeness and numerical rules as query(). Used only for candidate
        /// validation; a subsequent QP still requires freshly linearized rows.
        virtual bool supportsClearanceQueries() const noexcept { return false; }
        virtual Result<double> queryClearance(CollisionQuery& original, const JointPosition& anchor,
                                               std::vector<cbf::CbfRow>& rows)
        {
            return query(original, anchor, {}, rows);
        }
    };
}  // namespace microi_mpc::collision

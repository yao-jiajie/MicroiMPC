#pragma once
#include <functional>

#include <microi_mpc/collision/prediction_geometry_provider.h>

#include <memory>
#include <nlohmann/json.hpp>

#include "bspline.h"

namespace microi_mpc::experiment
{
    /// Offline comparison implementation, built only by this standalone project.
    class BsplineProvider final : public collision::PredictionGeometryProvider
    {
       public:
        explicit BsplineProvider(const nlohmann::json& request, bool filter = true);
        ~BsplineProvider();
        Result<double> query(collision::CollisionQuery&, const JointPosition&, const JointPosition&,
                             std::vector<cbf::CbfRow>&) override;
        Result<double> queryWorkingSet(collision::CollisionQuery&, const JointPosition&, const JointPosition&,
                                       const std::vector<std::string>&, std::vector<cbf::CbfRow>&) override;
        bool usesBatchQueries() const noexcept override;
        bool supportsScheduledClearance() const noexcept override { return true; }
        Result<double> queryWithClearance(collision::CollisionQuery&,
                                         const collision::PredictionGeometryRequest&) override;
        bool supportsClearanceQueries() const noexcept override;
        /// Independent experiment only: retain fresh candidate Jacobian rows
        /// when another SCP linearization is likely to need them.
        void setCandidateLinearization(bool enabled) noexcept;
        Result<double> queryClearance(collision::CollisionQuery&, const JointPosition&,
                                       std::vector<cbf::CbfRow>&) override;
        Result<std::vector<double>> queryBatch(collision::CollisionQuery&,
            const std::vector<collision::PredictionGeometryRequest>&) override;
        collision::CollisionQuery::QueryCounts workerQueryCounts() const;
        // Per-cycle snapshots contain only published counters. Owned-query
        // mode drains remaining duplicate callbacks before detailed JSON or
        // cache traversal, outside the cycle measurement.
        struct Timing
        {
            double batch_wall = 0, finish_spread = 0;
            double critical_fk = 0, critical_environment = 0, critical_self = 0;
            double critical_cpu = 0, critical_work = 0, critical_wake = 0;
            double caller_work = 0, caller_cpu = 0;
            std::uint64_t caller_jobs = 0;
            std::uint64_t skipped_workers = 0, idle_barrier_batches = 0;
            std::uint64_t minor_faults = 0, major_faults = 0, voluntary_switches = 0, involuntary_switches = 0;
        };
        Timing timing() const noexcept;
        // Reuse this pool only between completed geometry batches. Every
        // stage callback is joined before return, including on failure.
        void runStageTasks(std::size_t,const std::function<void(std::size_t)>&);
        nlohmann::json statistics() const;
        void resetStatistics();
        const std::vector<Eigen::Vector3d>& centers() const;
        void originalGeometryFallback() noexcept override;
        void originalGeometryCacheHits(int count) noexcept override;

       private:
        struct Impl;
        std::unique_ptr<Impl> impl_;
        struct Pool;
        std::unique_ptr<Pool> pool_;
    };
}  // namespace microi_mpc::experiment

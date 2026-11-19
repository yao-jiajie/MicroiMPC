#pragma once
#include "microi_mpc/estimation/servo_feedback.h"
#include "microi_mpc/mpc/mpc_solver.h"
#include <functional>

namespace microi_mpc::mpc
{
    using FeedbackStageTask = std::function<void(std::size_t)>;
    // Must finish every callback before returning, including on exceptions.
    using FeedbackStageExecutor = std::function<void(std::size_t,const FeedbackStageTask&)>;
    struct FeedbackQpDiagnostics
    {
        std::uint64_t calls = 0, iterations = 0, original_rows = 0, selected_rows = 0;
        std::uint64_t ipm_calls = 0, primal_checks = 0, primal_early_stops = 0, continuations = 0, lqr_accepts = 0;
        std::uint64_t constraint_refinements = 0, full_fallbacks = 0, repair_projections = 0;
        std::uint64_t row_hint_matches = 0, masked_sides = 0;
        std::uint64_t seed_repair_projections = 0, seed_repair_successes = 0;
        std::uint64_t native_view_creates = 0, native_view_reuses = 0;
        std::uint64_t stationary_seed_refreshes = 0;
        std::uint64_t infeasible_anchor_proposals = 0;
        std::uint64_t fresh_interior_starts = 0, fresh_interior_fallbacks = 0;
        std::uint64_t metric_riccati_directions = 0, metric_dense_directions = 0;
        std::uint64_t parallel_row_batches = 0;
        double parallel_row_worker_cpu_ms = 0;
        std::uint64_t native_voluntary_switches = 0, native_involuntary_switches = 0;
        std::uint64_t ipm_voluntary_switches = 0, ipm_involuntary_switches = 0, cpu_counter_failures = 0;
        double assembly_ms = 0, ipm_ms = 0;
        // Non-overlapping components within assembly_ms, not extra work time.
        double assembly_rows_ms = 0, assembly_seed_ms = 0, assembly_selection_ms = 0, assembly_native_ms = 0;
        // CPU time is a subset/alternative view of the wall phases, not extra work.
        double assembly_native_cpu_ms = 0, ipm_cpu_ms = 0;
        // Ordered as rows, seed, selection; alternative views of wall phases.
        std::array<double,3> assembly_phase_cpu_ms{};
        std::array<std::uint64_t,3> assembly_phase_voluntary_switches{}, assembly_phase_involuntary_switches{};
        double repair_ms = 0, checkpoint_ms = 0;
        double seed_repair_ms = 0;  // Subset of assembly_seed_ms.
        double condensing_ms = 0, expansion_ms = 0;
        std::string last_checkpoint_rejection;
    };
    struct FeedbackTrajectory
    {
        MpcOutput command;
        std::vector<JointPosition> internal_position;
    };
    struct FeedbackGeometrySample
    {
        int stage = 0;
        double offset_s = 0;
        bool actual = false;
        GeometryKnot geometry;
    };
    /// Separate augmented OCP backend. The original HPIPM path is unchanged.
    class FeedbackMpcSolver
    {
       public:
        FeedbackMpcSolver(MpcConfig, robot_model::JointLimit, estimation::ServoFeedbackConfig, int samples_per_segment,
                          int maximum_rows);
        ~FeedbackMpcSolver();
        FeedbackMpcSolver(const FeedbackMpcSolver&) = delete;
        FeedbackMpcSolver& operator=(const FeedbackMpcSolver&) = delete;
        FeedbackTrajectory rollout(const estimation::CommandState&, const estimation::ServoPredictionState&,
                                   const std::vector<JointPosition>& jerks) const;
        Result<FeedbackTrajectory> solve(const estimation::CommandState&, const estimation::ServoPredictionState&,
                                         const reference::ReferenceBuffer&, std::size_t reference_start,
                                         const FeedbackTrajectory& anchor, const std::vector<FeedbackGeometrySample>&,
                                         double trust);
        double objective(const FeedbackTrajectory&, const estimation::ServoPredictionState&,
                         const reference::ReferenceBuffer&, std::size_t reference_start) const;
        FeedbackQpDiagnostics diagnostics() const noexcept;
        /// Configure outside a running solve. Empty restores serial execution.
        void setStageExecutor(FeedbackStageExecutor);
        /// Check an exact jerk rollout against every row/box of the last QP.
        /// Used by bounded line search with the same frozen initial state.
        Result<void> validateProposal(const estimation::CommandState&, const estimation::ServoPredictionState&,
                                      const FeedbackTrajectory&) const;

       private:
        struct Impl;
        std::unique_ptr<Impl> impl_;
    };
}  // namespace microi_mpc::mpc

#pragma once
#include "microi_mpc/mpc/mpc_solver.h"

namespace microi_mpc::mpc
{
    /// Cumulative diagnostics for the calling thread, including failed QPs.
    /// Used by offline profiling; no logging or geometry audit is included.
    struct HpipmDiagnostics
    {
        std::uint64_t calls = 0, dimension_updates = 0;
        double assembly_ms = 0, ipm_ms = 0;
        double condensing_ms = 0, expansion_ms = 0;
        std::uint64_t dual_matches = 0;
        std::uint64_t reachable_rows_removed = 0;
        std::uint64_t ipm_calls = 0, constraint_refinements = 0, constraint_full_fallbacks = 0;
        std::uint64_t optimality_rows_removed = 0, optimality_feasible_seeds = 0;
        double constraint_selection_ms = 0, constraint_scan_ms = 0, optimality_ms = 0;
        int row_slots = 0;
        int riccati_algorithm = 0, condensed_horizon = 0, warm_start_level = 0;
    };
    [[nodiscard]] HpipmDiagnostics hpipmDiagnostics() noexcept;
    [[nodiscard]] bool hpipmSupportsHotStart() noexcept;

    /// Offline-only, bounded capture of the physical QP inputs and its exact
    /// normalized primal seed. Disabled by default; no file IO in the solver.
    struct HpipmReplayProblem
    {
        MpcConfig config;
        robot_model::JointLimit limits;
        cbf::CbfConfig cbf;
        JointPosition position{}, velocity{}, acceleration{};
        std::vector<reference::NominalState> reference;
        bool timed_reference = false, feasibility_only = false;
        std::vector<GeometryKnot> geometry;
        std::vector<JointPosition> normalized_seed;
        double trust_region_rad = 0;
    };
    void captureHpipmReplay(std::size_t maximum_problems);
    [[nodiscard]] std::vector<HpipmReplayProblem> takeHpipmReplay();

    /// Native state/input chain, without physical relaxation variables.
    /// Numerical workspace and contact slots are allocated at construction.
    class HpipmSolver
    {
       public:
        HpipmSolver(MpcConfig config, robot_model::JointLimit limits, cbf::CbfConfig cbf);
        ~HpipmSolver();
        HpipmSolver(const HpipmSolver&) = delete;
        HpipmSolver& operator=(const HpipmSolver&) = delete;
        [[nodiscard]] static Result<void> validate(const MpcConfig&, const cbf::CbfConfig&,
                                                   const NullspaceCostConfig& = {});
        [[nodiscard]] Result<MpcOutput> initialPrediction(const estimation::StateEstimator&,
                                                          const reference::ReferenceBuffer&, size_t start);
        [[nodiscard]] Result<MpcOutput> solve(const estimation::StateEstimator&, const reference::ReferenceBuffer&,
                                              size_t start, const std::vector<GeometryKnot>&, double trust_region_rad,
                                              bool feasibility_only = false);
        /// Replay only: replace the primal seed without changing saved duals.
        [[nodiscard]] Result<void> setReplaySeed(const std::vector<JointPosition>& normalized_jerks);
        /// Offline replay with the recorded state directly, avoiding an extra
        /// StateEstimator history reconstruction and its floating-point roundoff.
        [[nodiscard]] Result<MpcOutput> replay(const HpipmReplayProblem&);

       private:
        struct Impl;
        std::unique_ptr<Impl> impl_;
    };
}  // namespace microi_mpc::mpc

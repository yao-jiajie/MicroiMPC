/*
 * microi_mpc - Nominal source (0.3.0 Track)
 *
 * Track separates three responsibilities: the source proposes a moving
 * reference, the mailbox carries it, and the fast layer filters it. A
 * NominalSource runs on the caller's slow thread and must always plan from
 * the last command state the fast layer actually sent -- never from its own
 * previous nominal, which can diverge from the filtered command state
 * (docs/roadmap.md §9).
 *
 * MirNominalSource is the in-tree implementation. It wraps
 * reference::mirPlanStates so every synthesized motion keeps the project
 * rule that curves are not hand-rolled.
 */

#pragma once

#include <cstdint>

#include "microi_mpc/constants.h"
#include "microi_mpc/error.h"
#include "microi_mpc/reference/mir_p2p.h"
#include "microi_mpc/reference/nominal_reference.h"
#include "microi_mpc/robot_model/joint_limit.h"
#include "microi_mpc/types.h"

namespace microi_mpc::reference
{

    /// Producer of moving reference windows (0.3.0 Track).
    class NominalSource
    {
       public:
        virtual ~NominalSource() = default;

        /// Plan one window from the command state `(position, velocity,
        /// acceleration)` to `goal`, coming to rest there. The returned window
        /// is long enough to walk the whole motion plus a dwell, so the fast
        /// layer does not need a new submission every window. `sequence` is
        /// carried through for the mailbox version checks.
        [[nodiscard]] virtual Result<NominalWindow> planToGoal(const JointPosition& position,
                                                               const JointPosition& velocity,
                                                               const JointPosition& acceleration,
                                                               const JointPosition& goal, std::uint64_t sequence) = 0;
    };

    /// MIR-backed nominal source. Pure time parameterization: the waypoints
    /// and the boundary states are kept exact, and the result is sampled on
    /// the control dt grid with MIR's own q / v / a / j.
    class MirNominalSource : public NominalSource
    {
       public:
        struct Config
        {
            /// Sampling period [s]; normally the control period.
            double dt = constants::kAgilebotSegmentPeriodSeconds;
            /// Uniform time dilation in (0, 1]; see MirPlanOptions.
            double speed_scale = constants::kDefaultReferenceSpeedScale;
            /// Dwell on the goal [s] so the window carries a rest tail.
            double hold_seconds = 0.5;
        };

        explicit MirNominalSource(robot_model::JointLimit limit);
        MirNominalSource(robot_model::JointLimit limit, Config config);

        [[nodiscard]] Result<NominalWindow> planToGoal(const JointPosition& position, const JointPosition& velocity,
                                                       const JointPosition& acceleration, const JointPosition& goal,
                                                       std::uint64_t sequence) override;

        [[nodiscard]] const Config& config() const noexcept { return config_; }
        void setLimit(const robot_model::JointLimit& limit) noexcept { limit_ = limit; }

       private:
        robot_model::JointLimit limit_;
        Config config_;
    };

}  // namespace microi_mpc::reference

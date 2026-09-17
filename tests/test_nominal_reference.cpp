#include <gtest/gtest.h>

#include <cmath>
#include <cstdint>
#include <vector>

#include "microi_mpc/constants.h"
#include "microi_mpc/reference/mir_p2p.h"
#include "microi_mpc/reference/nominal_reference.h"
#include "microi_mpc/reference/nominal_source.h"
#include "microi_mpc/robot_model/jbt_c12a_limits.h"

using microi_mpc::JointPosition;
using microi_mpc::reference::MirFrame;
using microi_mpc::reference::MirPlanOptions;
using microi_mpc::reference::mirPlanStates;
using microi_mpc::reference::NominalReferenceMailbox;
using microi_mpc::reference::NominalState;
using microi_mpc::reference::NominalWindow;
using microi_mpc::reference::ReferenceRejectReason;
using microi_mpc::reference::ReferenceValidator;
using microi_mpc::reference::ReferenceValidatorState;
using microi_mpc::robot_model::getJbtC12aDefaultLimits;

namespace
{

    constexpr double kDt = 0.016;

    NominalWindow windowFromFrames(const std::vector<MirFrame>& frames, std::uint64_t sequence)
    {
        NominalWindow window;
        window.dt = kDt;
        window.sequence = sequence;
        window.source_time_s = 100.0 + static_cast<double>(sequence);
        window.samples.reserve(frames.size());
        for (const auto& frame : frames)
        {
            NominalState state;
            state.position = frame.position;
            state.velocity = frame.velocity;
            state.acceleration = frame.acceleration;
            state.jerk = frame.jerk;
            state.time_s = frame.time_s;
            window.samples.push_back(state);
        }
        return window;
    }

    NominalWindow mirWindow(std::uint64_t sequence)
    {
        const auto limit = getJbtC12aDefaultLimits();
        MirPlanOptions options;
        options.dt = kDt;
        options.hold_seconds = 0.0;
        JointPosition goal{};
        goal[0] = 0.3;
        const auto frames = mirPlanStates({JointPosition{}, goal}, limit, options);
        EXPECT_TRUE(frames.ok()) << frames.message;
        return windowFromFrames(frames.value, sequence);
    }

}  // namespace

TEST(NominalReference, MirPlanPassesValidation)
{
    const auto limit = getJbtC12aDefaultLimits();
    const ReferenceValidator validator;
    const auto window = mirWindow(1u);
    ASSERT_GT(window.size(), 2u);
    const auto result = validator.validateWindow(window, limit);
    EXPECT_TRUE(result.ok()) << result.message << " (" << static_cast<int>(result.reason) << ")";
}

TEST(NominalReference, ValidatorRejectsOutOfBoxState)
{
    const auto limit = getJbtC12aDefaultLimits();
    const ReferenceValidator validator;
    auto window = mirWindow(1u);
    ASSERT_FALSE(window.empty());
    window.samples[0].position[0] = limit.position_max[0] + 0.1;
    const auto result = validator.validateWindow(window, limit);
    EXPECT_EQ(result.reason, ReferenceRejectReason::PositionOutsideBox);
}

TEST(NominalReference, ValidatorRejectsDecorativeDerivatives)
{
    const auto limit = getJbtC12aDefaultLimits();
    const ReferenceValidator validator;
    auto window = mirWindow(1u);
    ASSERT_GT(window.size(), 2u);
    // Shift one position without touching the derivative columns: the window
    // is no longer a state sequence, and the QP must not be aimed with it.
    window.samples[1].position[0] += 0.01;
    const auto result = validator.validateWindow(window, limit);
    EXPECT_EQ(result.reason, ReferenceRejectReason::DerivativeInconsistent);
}

TEST(NominalReference, ValidatorTracksSequenceAndSourceTime)
{
    const auto limit = getJbtC12aDefaultLimits();
    const ReferenceValidator validator;
    ReferenceValidatorState state;

    auto first = mirWindow(1u);
    ASSERT_TRUE(validator.validate(first, limit, state).ok());

    // Same sequence again: regression.
    auto second = mirWindow(1u);
    EXPECT_EQ(validator.validate(second, limit, state).reason, ReferenceRejectReason::SequenceRegression);

    // Newer sequence but an older source time: regression.
    auto third = mirWindow(2u);
    third.source_time_s = first.source_time_s - 1.0;
    EXPECT_EQ(validator.validate(third, limit, state).reason, ReferenceRejectReason::SourceTimeRegression);

    // A valid successor advances the state.
    auto fourth = mirWindow(3u);
    EXPECT_TRUE(validator.validate(fourth, limit, state).ok());
    EXPECT_EQ(state.last_sequence, 3u);
}

TEST(NominalReference, ValidatorRejectsEmptyAndBadDt)
{
    const auto limit = getJbtC12aDefaultLimits();
    const ReferenceValidator validator;

    NominalWindow empty;
    EXPECT_EQ(validator.validateWindow(empty, limit).reason, ReferenceRejectReason::Empty);

    auto window = mirWindow(1u);
    window.dt = 0.0;
    EXPECT_EQ(validator.validateWindow(window, limit).reason, ReferenceRejectReason::NonPositiveDt);
}

TEST(NominalReference, MailboxIsLatestOnlyAndCountsDrops)
{
    const auto limit = getJbtC12aDefaultLimits();
    NominalReferenceMailbox mailbox(limit);

    EXPECT_EQ(mailbox.submit(mirWindow(1u)), ReferenceRejectReason::None);
    EXPECT_EQ(mailbox.submit(mirWindow(2u)), ReferenceRejectReason::None);

    std::shared_ptr<const NominalWindow> drained;
    ASSERT_TRUE(mailbox.drain(&drained));
    ASSERT_NE(drained, nullptr);
    EXPECT_EQ(drained->sequence, 2u);
    EXPECT_FALSE(mailbox.drain(&drained));

    const auto diag = mailbox.diagnostics();
    EXPECT_EQ(diag.submitted, 2u);
    EXPECT_EQ(diag.accepted, 2u);
    EXPECT_EQ(diag.dropped, 1u);
    EXPECT_EQ(diag.applied, 1u);
}

TEST(NominalReference, MailboxRejectsBadWindowAndKeepsLast)
{
    const auto limit = getJbtC12aDefaultLimits();
    NominalReferenceMailbox mailbox(limit);

    ASSERT_EQ(mailbox.submit(mirWindow(1u)), ReferenceRejectReason::None);

    auto bad = mirWindow(2u);
    bad.samples[0].position[0] = limit.position_max[0] + 1.0;
    EXPECT_EQ(mailbox.submit(std::move(bad)), ReferenceRejectReason::PositionOutsideBox);

    auto good = mirWindow(2u);
    EXPECT_EQ(mailbox.submit(std::move(good)), ReferenceRejectReason::None);

    const auto diag = mailbox.diagnostics();
    EXPECT_EQ(diag.rejected(), 1u);
    EXPECT_EQ(diag.rejected_by_reason[static_cast<size_t>(ReferenceRejectReason::PositionOutsideBox)], 1u);
}

TEST(NominalReference, MirSourcePlansAValidWindowFromTheCommandState)
{
    using microi_mpc::reference::MirNominalSource;

    const auto limit = getJbtC12aDefaultLimits();
    MirNominalSource source(limit);
    JointPosition goal{};
    goal[0] = 0.3;
    JointPosition velocity{};
    velocity[0] = 0.2;
    JointPosition acceleration{};
    acceleration[0] = 0.5;

    auto planned = source.planToGoal(JointPosition{}, velocity, acceleration, goal, 7u);
    ASSERT_TRUE(planned.ok()) << planned.message;
    EXPECT_EQ(planned.value.sequence, 7u);
    EXPECT_GT(planned.value.size(), 2u);
    // The window starts where the caller said it starts, with MIR's own state.
    EXPECT_NEAR(planned.value.samples.front().position[0], 0.0, 1e-12);
    EXPECT_NEAR(planned.value.samples.front().velocity[0], 0.2, 1e-12);
    EXPECT_NEAR(planned.value.samples.back().position[0], goal[0], 1e-6);
    EXPECT_NEAR(planned.value.samples.back().velocity[0], 0.0, 1e-9);

    const ReferenceValidator validator;
    EXPECT_TRUE(validator.validateWindow(planned.value, limit).ok());
    NominalReferenceMailbox mailbox(limit);
    EXPECT_EQ(mailbox.submit(std::move(planned.value)), ReferenceRejectReason::None);
}

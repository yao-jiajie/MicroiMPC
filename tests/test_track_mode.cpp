#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <vector>

#include "microi_mpc/constants.h"
#include "microi_mpc/estimation/state_estimator.h"
#include "microi_mpc/mpc/position_mpc.h"
#include "microi_mpc/reference/mir_p2p.h"
#include "microi_mpc/reference/nominal_reference.h"
#include "microi_mpc/reference/reference_buffer.h"
#include "microi_mpc/robot_model/jbt_c12a_limits.h"

using microi_mpc::JointPosition;
using microi_mpc::estimation::StateEstimator;
using microi_mpc::mpc::MpcConfig;
using microi_mpc::mpc::PositionMpc;
using microi_mpc::mpc::ReferenceMode;
using microi_mpc::reference::MirPlanOptions;
using microi_mpc::reference::mirPlanStates;
using microi_mpc::reference::NominalState;
using microi_mpc::reference::ReferenceBuffer;
using microi_mpc::robot_model::getJbtC12aDefaultLimits;

namespace
{

    constexpr double kDt = 0.016;
    constexpr size_t kAxes = microi_mpc::constants::kNumArmAxes;

    MpcConfig trackConfig()
    {
        MpcConfig config;
        config.horizon = 16;
        config.dt = kDt;
        config.weight_tracking = 100.0;
        config.reference_mode = ReferenceMode::kTrack;
        config.weight_track_velocity = 1.0;
        config.weight_track_acceleration = 0.0;
        config.weight_track_jerk = 1.0;
        config.max_solver_iterations = 4000;
        config.solver_eps_abs = 1e-8;
        config.solver_eps_rel = 1e-8;
        return config;
    }

    std::vector<NominalState> mirStates(const JointPosition& start, const JointPosition& goal, double speed_scale)
    {
        const auto limit = getJbtC12aDefaultLimits();
        MirPlanOptions options;
        options.dt = kDt;
        options.speed_scale = speed_scale;
        options.hold_seconds = 0.5;
        const auto frames = mirPlanStates({start, goal}, limit, options);
        EXPECT_TRUE(frames.ok()) << frames.message;
        std::vector<NominalState> states;
        states.reserve(frames.value.size());
        for (const auto& frame : frames.value)
        {
            NominalState state;
            state.position = frame.position;
            state.velocity = frame.velocity;
            state.acceleration = frame.acceleration;
            state.jerk = frame.jerk;
            state.time_s = frame.time_s;
            states.push_back(state);
        }
        return states;
    }

    /// Walk a state reference the way the runtime does: one QP window per
    /// commit, state written back from the constant-jerk cubic.
    struct WalkResult
    {
        JointPosition final_position{};
        JointPosition final_velocity{};
        double peak_velocity = 0.0;
        double max_tracking_error = 0.0;
        size_t steps = 0;
    };

    WalkResult walk(PositionMpc& mpc, ReferenceBuffer& ref, const JointPosition& start, size_t window_count)
    {
        constexpr int horizon = 16;  // trackConfig()
        StateEstimator est(kDt);
        est.reset(start);
        WalkResult out;
        size_t index = 0;
        for (size_t step = 0; step < window_count; ++step)
        {
            if (index + static_cast<size_t>(horizon) > ref.size())
            {
                break;
            }
            auto result = mpc.compute(est, ref, index);
            EXPECT_TRUE(result.ok()) << result.message;
            if (!result.ok())
            {
                break;
            }
            NominalState reference_state{};
            if (ref.getState(index, reference_state))
            {
                out.max_tracking_error =
                    std::max(out.max_tracking_error,
                             microi_mpc::jointMaxAbsDiff(result.value.next_command, reference_state.position));
            }
            JointPosition v_end{};
            JointPosition a_end{};
            for (size_t j = 0; j < kAxes; ++j)
            {
                const double w = result.value.next_jerk[j];
                v_end[j] = est.commandVelocity()[j] + est.commandAcceleration()[j] * kDt + 0.5 * w * kDt * kDt;
                a_end[j] = est.commandAcceleration()[j] + w * kDt;
            }
            est.setCommandState(result.value.next_command, v_end, a_end);
            out.peak_velocity = std::max(out.peak_velocity, std::abs(est.commandVelocity()[0]));
            // One committed window advances nominal time by one sample period.
            index += 1;
            ++out.steps;
        }
        out.final_position = est.commandPosition();
        out.final_velocity = est.commandVelocity();
        return out;
    }

}  // namespace

TEST(TrackMode, FollowsMovingReferenceWithoutBrakingEveryWindow)
{
    const auto limit = getJbtC12aDefaultLimits();
    JointPosition start{};
    JointPosition goal{};
    goal[0] = 0.3;
    const auto states = mirStates(start, goal, 1.0);
    ASSERT_GT(states.size(), 30u);

    ReferenceBuffer ref;
    ref.setStateReference(states);
    ASSERT_TRUE(ref.hasStateReference());

    PositionMpc mpc(trackConfig(), limit);
    const auto result = walk(mpc, ref, start, 64);

    // The window must actually carry motion: the whole point of Track is that
    // it does not sit on a rest setpoint every cycle.
    EXPECT_GT(result.peak_velocity, 0.1);
    // And it must land on the nominal goal within the project settle band.
    EXPECT_NEAR(result.final_position[0], goal[0], 0.01);
    EXPECT_LT(std::abs(result.final_velocity[0]), 0.02);
}

TEST(TrackMode, SlowerReferenceTracksWithinBudget)
{
    const auto limit = getJbtC12aDefaultLimits();
    JointPosition start{};
    JointPosition goal{};
    goal[0] = 0.3;
    const auto states = mirStates(start, goal, 0.5);
    ASSERT_GT(states.size(), 30u);

    ReferenceBuffer ref;
    ref.setStateReference(states);

    PositionMpc mpc(trackConfig(), limit);
    const auto result = walk(mpc, ref, start, 200);
    EXPECT_LT(result.max_tracking_error, 0.05);
    EXPECT_NEAR(result.final_position[0], goal[0], 0.01);
}

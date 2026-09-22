#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <vector>

#include "microi_mpc/reference/mir_p2p.h"
#include "microi_mpc/reference/trajectory_csv.h"
#include "microi_mpc/robot_model/jbt_c12a_limits.h"

using microi_mpc::ErrorCode;
using microi_mpc::JointPosition;
using microi_mpc::reference::mirPlan;
using microi_mpc::reference::MirPlanOptions;
using microi_mpc::reference::mirPlanStates;
using microi_mpc::robot_model::getJbtC12aDefaultLimits;

namespace
{

    constexpr size_t kAxes = microi_mpc::robot_model::kC12aAxes;
    constexpr double kDt = microi_mpc::constants::kDefaultControlPeriodSeconds;

    struct Realized
    {
        double velocity = 0.0;
        double acceleration = 0.0;
        double jerk = 0.0;
    };

    /// Worst finite-difference derivative over a sampled reference, per axis
    /// ratio against the box. This is what the tracking layer actually sees:
    /// the QP and the limiter both work on differences of the samples, so a
    /// curve that is smooth in closed form can still be infeasible here.
    Realized worstRatio(const std::vector<JointPosition>& traj, double dt,
                        const microi_mpc::robot_model::JointLimit& limit)
    {
        Realized worst;
        for (size_t j = 0; j < kAxes; ++j)
        {
            for (size_t i = 0; i + 1 < traj.size(); ++i)
            {
                const double v = std::abs(traj[i + 1][j] - traj[i][j]) / dt;
                worst.velocity = std::max(worst.velocity, v / limit.velocity_max[j]);
            }
            for (size_t i = 0; i + 2 < traj.size(); ++i)
            {
                const double a = std::abs(traj[i + 2][j] - 2.0 * traj[i + 1][j] + traj[i][j]) / (dt * dt);
                worst.acceleration = std::max(worst.acceleration, a / limit.acceleration_max[j]);
            }
            for (size_t i = 0; i + 3 < traj.size(); ++i)
            {
                const double jk = std::abs(traj[i + 3][j] - 3.0 * traj[i + 2][j] + 3.0 * traj[i + 1][j] - traj[i][j]) /
                                  (dt * dt * dt);
                worst.jerk = std::max(worst.jerk, jk / limit.jerk_max[j]);
            }
        }
        return worst;
    }

    JointPosition joint0(double value)
    {
        JointPosition q{};
        q[0] = value;
        return q;
    }

    /// A hand-rolled cosine: smooth in closed form, but with an
    /// acceleration step at both ends. Kept here only as the counter-example
    /// that the jerk test below is able to tell apart.
    std::vector<JointPosition> cosineApproach(double target, double duration_s, double dt, int extra_frames)
    {
        const int frames = static_cast<int>(std::lround(duration_s / dt)) + extra_frames;
        std::vector<JointPosition> traj;
        traj.reserve(static_cast<size_t>(frames));
        for (int i = 0; i < frames; ++i)
        {
            const double t = static_cast<double>(i) * dt;
            const double s = (t >= duration_s) ? 1.0 : 0.5 * (1.0 - std::cos(M_PI * t / duration_s));
            traj.push_back(joint0(target * s));
        }
        return traj;
    }

}  // namespace

TEST(MirP2p, EndpointsMatchTheWaypoints)
{
    const auto limit = getJbtC12aDefaultLimits();
    const JointPosition start = joint0(0.1);
    const JointPosition goal = joint0(0.9);

    MirPlanOptions options;
    options.dt = kDt;
    const auto planned = mirPlan({start, goal}, limit, options);
    ASSERT_TRUE(planned.ok()) << planned.message;
    ASSERT_GT(planned.value.size(), 2u);

    EXPECT_NEAR(planned.value.front()[0], start[0], 1e-9);
    EXPECT_NEAR(planned.value.back()[0], goal[0], 1e-9);
}

// The reason synthesized references go through MIR. A cosine's discrete jerk
// scales as 1/dt, so the same approach that looks fine at 8 ms is far outside
// the box at 1 ms; MIR plans against the jerk limit and stays inside at every
// period.
TEST(MirP2p, SampledDerivativesStayInsideTheBoxAtEveryControlPeriod)
{
    const auto limit = getJbtC12aDefaultLimits();
    for (const double dt : {0.001, 0.004, 0.008})
    {
        MirPlanOptions options;
        options.dt = dt;
        options.hold_seconds = 0.1;
        const auto planned = mirPlan({joint0(0.0), joint0(1.2)}, limit, options);
        ASSERT_TRUE(planned.ok()) << planned.message << " at dt=" << dt;

        const auto worst = worstRatio(planned.value, dt, limit);
        EXPECT_LE(worst.velocity, 1.0) << "velocity out of box at dt=" << dt;
        EXPECT_LE(worst.acceleration, 1.05) << "acceleration out of box at dt=" << dt;
        EXPECT_LE(worst.jerk, 1.05) << "jerk out of box at dt=" << dt;
    }
}

TEST(MirP2p, CosineApproachIsTheInfeasibleCaseThisReplaces)
{
    const auto limit = getJbtC12aDefaultLimits();
    // Same move and a duration in the ballpark of a dilated MIR approach.
    const auto cosine = cosineApproach(1.2, 0.94, kDt, 16);
    const auto worst = worstRatio(cosine, kDt, limit);
    EXPECT_GT(worst.jerk, 5.0) << "the old curve should be well outside the jerk box";
}

TEST(MirP2p, SlowerSpeedScaleTakesLonger)
{
    const auto limit = getJbtC12aDefaultLimits();
    MirPlanOptions fast;
    fast.dt = kDt;
    fast.speed_scale = 1.0;
    fast.hold_seconds = 0.0;
    MirPlanOptions slow = fast;
    slow.speed_scale = 0.5;

    const auto quick = mirPlan({joint0(0.0), joint0(0.6)}, limit, fast);
    const auto lazy = mirPlan({joint0(0.0), joint0(0.6)}, limit, slow);
    ASSERT_TRUE(quick.ok()) << quick.message;
    ASSERT_TRUE(lazy.ok()) << lazy.message;
    EXPECT_GT(lazy.value.size(), quick.value.size());
}

TEST(MirP2p, HoldDwellsOnTheLastWaypoint)
{
    const auto limit = getJbtC12aDefaultLimits();
    MirPlanOptions options;
    options.dt = kDt;
    options.hold_seconds = 0.0;
    const auto bare = mirPlan({joint0(0.0), joint0(0.5)}, limit, options);
    ASSERT_TRUE(bare.ok()) << bare.message;
    // The dwell frames are the exact goal, so the sampling must already land on
    // it: any gap here would be a step at the splice, and a step of d shows up
    // as d/dt^3 of jerk.
    EXPECT_NEAR(bare.value.back()[0], 0.5, 1e-9);

    options.hold_seconds = 0.4;
    const auto held = mirPlan({joint0(0.0), joint0(0.5)}, limit, options);
    ASSERT_TRUE(held.ok()) << held.message;

    const size_t hold_frames = static_cast<size_t>(std::lround(0.4 / kDt));
    ASSERT_GT(held.value.size(), bare.value.size());
    ASSERT_GE(held.value.size(), hold_frames);
    EXPECT_NEAR(held.value.back()[0], 0.5, 1e-9);
    for (size_t i = held.value.size() - hold_frames; i < held.value.size(); ++i)
    {
        EXPECT_NEAR(held.value[i][0], 0.5, 1e-9) << "hold frame " << i;
    }
}

TEST(MirP2p, IntermediateWaypointComesToRest)
{
    const auto limit = getJbtC12aDefaultLimits();
    const std::vector<JointPosition> waypoints = {joint0(0.0), joint0(0.4), joint0(0.8)};
    MirPlanOptions options;
    options.dt = kDt;
    options.hold_seconds = 0.0;
    const auto planned = mirPlan(waypoints, limit, options);
    ASSERT_TRUE(planned.ok()) << planned.message;

    // Continuous sampling may miss the exact via if its time is off the
    // global dt grid. The plan itself is still rest-to-rest, so some
    // interior sample must be on the via with (numerically) no velocity.
    bool rested = false;
    for (size_t i = 1; i + 1 < planned.value.size(); ++i)
    {
        const double v = std::abs(planned.value[i + 1][0] - planned.value[i][0]) / options.dt;
        if (std::abs(planned.value[i][0] - 0.4) < 1e-3 && v < 1e-3)
        {
            rested = true;
            break;
        }
    }
    EXPECT_TRUE(rested) << "expected a rest near the intermediate waypoint";
}

TEST(MirP2p, OptimizedIntermediateWaypointPassesThroughWithoutStopping)
{
    const auto limit = getJbtC12aDefaultLimits();
    const std::vector<JointPosition> waypoints = {joint0(0.0), joint0(0.4), joint0(0.8)};

    MirPlanOptions stopped;
    stopped.dt = kDt;
    stopped.hold_seconds = 0.0;
    const auto stopped_frames = mirPlanStates(waypoints, limit, stopped);
    ASSERT_TRUE(stopped_frames.ok()) << stopped_frames.message;

    MirPlanOptions continuous = stopped;
    continuous.optimize_intermediate_states = true;
    const auto continuous_frames = mirPlanStates(waypoints, limit, continuous);
    ASSERT_TRUE(continuous_frames.ok()) << continuous_frames.message;

    const auto closest = std::min_element(continuous_frames.value.begin(), continuous_frames.value.end(),
                                          [](const auto& lhs, const auto& rhs) {
                                              return std::abs(lhs.position[0] - 0.4) < std::abs(rhs.position[0] - 0.4);
                                          });
    ASSERT_NE(closest, continuous_frames.value.end());
    EXPECT_GT(std::abs(closest->velocity[0]), 0.1);
    EXPECT_LT(continuous_frames.value.back().time_s, stopped_frames.value.back().time_s);
}

TEST(MirP2p, SamePositionWithStartVelocityBrakesTowardRest)
{
    const auto limit = getJbtC12aDefaultLimits();
    MirPlanOptions options;
    options.dt = kDt;
    options.hold_seconds = 0.05;
    options.start_velocity[0] = 0.8;
    options.speed_scale = 1.0;

    const auto planned = mirPlan({joint0(0.0), joint0(0.0)}, limit, options);
    ASSERT_TRUE(planned.ok()) << planned.message;
    ASSERT_GE(planned.value.size(), 3u);
    EXPECT_NEAR(planned.value.front()[0], 0.0, 1e-6);
    EXPECT_NEAR(planned.value.back()[0], 0.0, 1e-3);

    // A stop from +v must not keep accelerating away from the hold pose.
    const double first = (planned.value[1][0] - planned.value[0][0]) / kDt;
    EXPECT_GT(first, 0.0);
    EXPECT_LT(first, 0.8 + 1e-6);
    double farthest = 0.0;
    for (const auto& q : planned.value)
    {
        farthest = std::max(farthest, std::abs(q[0]));
    }
    EXPECT_LT(farthest, 0.15) << "a brake to the current pose should not travel far";
}

TEST(MirP2p, ZeroDisplacementStillYieldsAReference)
{
    const auto limit = getJbtC12aDefaultLimits();
    MirPlanOptions options;
    options.dt = kDt;
    options.hold_seconds = 0.0;
    const auto planned = mirPlan({joint0(0.25), joint0(0.25)}, limit, options);
    ASSERT_TRUE(planned.ok()) << planned.message;
    ASSERT_FALSE(planned.value.empty());
    EXPECT_NEAR(planned.value.back()[0], 0.25, 1e-9);
}

TEST(MirP2p, NonzeroStartVelocityContinuesInThatDirection)
{
    const auto limit = getJbtC12aDefaultLimits();
    MirPlanOptions options;
    options.dt = kDt;
    options.hold_seconds = 0.0;
    options.start_velocity[0] = 0.4;
    options.max_frames = 8;

    const auto planned = mirPlan({joint0(0.0), joint0(1.0)}, limit, options);
    ASSERT_TRUE(planned.ok()) << planned.message;
    ASSERT_GE(planned.value.size(), 3u);
    EXPECT_NEAR(planned.value.front()[0], 0.0, 1e-9);
    // The first step must keep the sign of the start velocity. A rest-start
    // plan from the same pose would open much slower and could even reverse
    // for a tick while the profile builds acceleration.
    const double first_step = (planned.value[1][0] - planned.value[0][0]) / kDt;
    EXPECT_GT(first_step, 0.2);
}

TEST(MirP2p, MaxFramesTruncatesWithoutAppendingTheGoal)
{
    const auto limit = getJbtC12aDefaultLimits();
    MirPlanOptions options;
    options.dt = kDt;
    options.hold_seconds = 1.0;
    options.max_frames = 6;

    const auto planned = mirPlan({joint0(0.0), joint0(1.5)}, limit, options);
    ASSERT_TRUE(planned.ok()) << planned.message;
    EXPECT_EQ(planned.value.size(), 6u);
    EXPECT_LT(planned.value.back()[0], 1.5 - 1e-6);
}

TEST(MirP2p, StatesCarryMirsOwnDerivativesNotPositionDifferences)
{
    const auto limit = getJbtC12aDefaultLimits();
    MirPlanOptions options;
    options.dt = kDt;
    options.hold_seconds = 0.0;

    const auto frames = mirPlanStates({joint0(0.0), joint0(0.6)}, limit, options);
    ASSERT_TRUE(frames.ok()) << frames.message;
    ASSERT_GT(frames.value.size(), 8u);

    // Frame 0 is the start state the caller already has.
    EXPECT_NEAR(frames.value.front().time_s, 0.0, 1e-12);
    EXPECT_NEAR(frames.value.front().position[0], 0.0, 1e-12);
    EXPECT_NEAR(frames.value.front().velocity[0], 0.0, 1e-12);
    EXPECT_NEAR(frames.value.back().position[0], 0.6, 1e-6);
    EXPECT_NEAR(frames.value.back().velocity[0], 0.0, 1e-6);
    EXPECT_NEAR(frames.value.back().acceleration[0], 0.0, 1e-6);

    // Backward differencing lags the true derivative by roughly half a
    // sample, which is exactly the state a splice would lose.
    bool differs = false;
    for (size_t i = 1; i < frames.value.size(); ++i)
    {
        // MIR samples on the dt grid but clamps the very last frame to the
        // profile duration, so only the interior is on-grid.
        if (i + 1 < frames.value.size())
        {
            EXPECT_NEAR(frames.value[i].time_s, static_cast<double>(i) * kDt, 1e-9);
        }
        const double fd = (frames.value[i].position[0] - frames.value[i - 1].position[0]) / kDt;
        if (std::abs(frames.value[i].velocity[0] - fd) > 1e-6)
        {
            differs = true;
        }
        EXPECT_LE(std::abs(frames.value[i].velocity[0]), limit.velocity_max[0] * 1.001);
        EXPECT_LE(std::abs(frames.value[i].acceleration[0]), limit.acceleration_max[0] * 1.001);
    }
    EXPECT_TRUE(differs);

    // The position path is the same one mirPlan() returns.
    const auto positions = mirPlan({joint0(0.0), joint0(0.6)}, limit, options);
    ASSERT_TRUE(positions.ok()) << positions.message;
    ASSERT_EQ(positions.value.size(), frames.value.size());
    for (size_t i = 0; i < positions.value.size(); ++i)
    {
        EXPECT_NEAR(positions.value[i][0], frames.value[i].position[0], 1e-12) << "frame " << i;
    }
}

TEST(MirP2p, MinimumDurationStretchesAShortHopToFillTheWindow)
{
    const auto limit = getJbtC12aDefaultLimits();
    const double window = 0.064;
    const double hop_rad = 0.0001;
    const std::vector<JointPosition> hop = {joint0(0.0), joint0(hop_rad)};

    MirPlanOptions natural;
    natural.dt = 0.004;
    natural.hold_seconds = 0.0;
    const auto quick = mirPlanStates(hop, limit, natural);
    ASSERT_TRUE(quick.ok()) << quick.message;
    ASSERT_LT(quick.value.back().time_s, window) << "pick a hop MIR finishes inside one window";

    MirPlanOptions stretched = natural;
    stretched.minimum_duration_s = window;
    const auto filled = mirPlanStates(hop, limit, stretched);
    ASSERT_TRUE(filled.ok()) << filled.message;
    EXPECT_GE(filled.value.back().time_s, window - 1e-9);
    EXPECT_NEAR(filled.value.back().position[0], hop_rad, 1e-9);
    EXPECT_NEAR(filled.value.back().velocity[0], 0.0, 1e-6);

    // Stretching must not widen the boxes: the whole point is that a hop
    // spread over the window is slower, not that it is allowed more.
    for (const auto& frame : filled.value)
    {
        EXPECT_LE(std::abs(frame.velocity[0]), limit.velocity_max[0]);
        EXPECT_LE(std::abs(frame.acceleration[0]), limit.acceleration_max[0]);
    }

    // The samples inside the window keep moving instead of arriving early
    // and repeating the goal.
    const size_t knots = static_cast<size_t>(std::lround(window / natural.dt));
    ASSERT_GT(filled.value.size(), knots - 1);
    EXPECT_GT(std::abs(filled.value[knots].position[0] - filled.value[knots - 1].position[0]), 0.0);
}

TEST(MirP2p, MinimumDurationOnlyAppliesToTwoWaypoints)
{
    const auto limit = getJbtC12aDefaultLimits();
    MirPlanOptions options;
    options.minimum_duration_s = 0.064;
    EXPECT_EQ(mirPlanStates({joint0(0.0), joint0(0.1), joint0(0.2)}, limit, options).code, ErrorCode::kInvalidArgument);

    MirPlanOptions nan_duration;
    nan_duration.minimum_duration_s = std::nan("");
    EXPECT_EQ(mirPlanStates({joint0(0.0), joint0(0.1)}, limit, nan_duration).code, ErrorCode::kInvalidArgument);
}

TEST(MirP2p, RejectsArgumentsItCannotPlanFrom)
{
    const auto limit = getJbtC12aDefaultLimits();
    const std::vector<JointPosition> pair = {joint0(0.0), joint0(0.2)};

    EXPECT_EQ(mirPlan({joint0(0.0)}, limit, {}).code, ErrorCode::kInvalidArgument);

    MirPlanOptions bad_dt;
    bad_dt.dt = 0.0;
    EXPECT_EQ(mirPlan(pair, limit, bad_dt).code, ErrorCode::kInvalidArgument);

    MirPlanOptions fast;
    fast.speed_scale = 1.5;
    EXPECT_EQ(mirPlan(pair, limit, fast).code, ErrorCode::kInvalidArgument);

    MirPlanOptions stopped;
    stopped.speed_scale = 0.0;
    EXPECT_EQ(mirPlan(pair, limit, stopped).code, ErrorCode::kInvalidArgument);

    MirPlanOptions negative_hold;
    negative_hold.hold_seconds = -0.1;
    EXPECT_EQ(mirPlan(pair, limit, negative_hold).code, ErrorCode::kInvalidArgument);

    auto no_jerk = limit;
    no_jerk.jerk_max[2] = 0.0;
    EXPECT_EQ(mirPlan(pair, no_jerk, {}).code, ErrorCode::kInvalidArgument);

    auto empty_box = limit;
    empty_box.position_max[1] = empty_box.position_min[1];
    EXPECT_EQ(mirPlan(pair, empty_box, {}).code, ErrorCode::kInvalidArgument);
}

TEST(MirP2p, WritesUsaL5LayoutCsv)
{
    using microi_mpc::reference::kTrajectoryCsvHeader;
    using microi_mpc::reference::mirPlanCsv;
    using microi_mpc::reference::writeTrajectoryCsv;

    EXPECT_EQ(writeTrajectoryCsv("", {}, 6).code, ErrorCode::kInvalidArgument);

    const auto limit = getJbtC12aDefaultLimits();
    JointPosition start{};
    JointPosition goal{};
    goal[0] = 0.2;
    MirPlanOptions options;
    options.dt = microi_mpc::constants::kAgilebotSamplePeriodSeconds;
    options.speed_scale = 0.8;
    options.hold_seconds = 0.0;

    const auto path = (std::filesystem::temp_directory_path() / "microi_mpc_usa_l5.csv").string();
    const auto written = mirPlanCsv(path, {start, goal}, limit, options);
    ASSERT_TRUE(written) << written.message;

    std::ifstream in(path);
    ASSERT_TRUE(in);
    std::string header;
    ASSERT_TRUE(static_cast<bool>(std::getline(in, header)));
    EXPECT_EQ(header, kTrajectoryCsvHeader);

    std::string first;
    ASSERT_TRUE(static_cast<bool>(std::getline(in, first)));
    EXPECT_EQ(first.substr(0, 2), "0,");

    std::string last;
    std::string line;
    while (std::getline(in, line))
    {
        if (!line.empty())
        {
            last = line;
        }
    }
    EXPECT_FALSE(last.empty());
    EXPECT_NE(last.find(",0.2,"), std::string::npos);
}

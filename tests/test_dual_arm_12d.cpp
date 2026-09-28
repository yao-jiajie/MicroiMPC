#include <gtest/gtest.h>

#include <filesystem>
#include <iostream>
#include <limits>
#include <memory>
#include <string>
#include <vector>

#include "dual_arm_helpers.h"
#include "microi_mpc/collision/collision_query.h"
#include "microi_mpc/collision/scene_loader.h"
#include "microi_mpc/constants.h"
#include "microi_mpc/microi_mpc.h"
#include "microi_mpc/robot_model/jbt_c12a_limits.h"

using microi_mpc::JointPosition;
using microi_mpc::MicroiMPC;
using microi_mpc::MicroiMPCConfig;
using microi_mpc::cbf::CbfRow;
using microi_mpc::collision::CollisionQuery;
using microi_mpc::collision::SceneLoader;
using microi_mpc::collision::SceneLoaderOptions;

namespace
{

    using microi_mpc::test::cfgDualArm;
    using microi_mpc::test::concat;
    using microi_mpc::test::dualSceneDir;
    using microi_mpc::test::kDt;
    using microi_mpc::test::kHome;
    using microi_mpc::test::lerp;
    using microi_mpc::test::pose6;

    // Crossing P2P: both targets are collision-free and each is reachable with
    // the partner home, but the synchronized motion collides mid-path. This is
    // the case the 12-D CBF must resolve by yielding.
    const JointPosition kLeftGoal = pose6({1.0, 0.6, -2.0, 0.0, 0.5, 0.0});
    const JointPosition kRightGoal = pose6({-0.8, 0.3, -1.6, 0.0, 0.5, 0.0});

    std::unique_ptr<MicroiMPC> makeUnified(const std::string &dual_dir, const std::string &urdf, bool cbf)
    {
        auto mpc = std::make_unique<MicroiMPC>();
        EXPECT_TRUE(mpc->loadDualArmModel(urdf, urdf).ok());
        EXPECT_TRUE(mpc->configure(cfgDualArm(cbf)).ok());
        SceneLoaderOptions options;
        options.drive_all_arms = true;
        EXPECT_TRUE(mpc->loadScene(dual_dir, options).ok());
        mpc->reset(concat(kHome, kHome));
        return mpc;
    }

}  // namespace

// The unified scene must place both arms exactly where the per-instance scene
// does, or the 12-D CBF would be planning against different geometry.
TEST(DualArm12D, UnifiedSceneMatchesThePerInstanceGeometry)
{
    const std::string dual_dir = dualSceneDir();
    if (dual_dir.empty())
    {
        GTEST_SKIP();
    }
    const std::string urdf = dual_dir + "/device_dual_c12a_left/robot_link.urdf";

    auto unified = makeUnified(dual_dir, urdf, true);
    auto unified_clear = unified->barrierClearanceAt(concat(kLeftGoal, kRightGoal));
    ASSERT_TRUE(unified_clear.ok()) << unified_clear.message;

    auto per_instance = std::make_unique<MicroiMPC>();
    ASSERT_TRUE(per_instance->loadRobotModel(urdf).ok());
    ASSERT_TRUE(per_instance->configure(cfgDualArm(true)).ok());
    {
        SceneLoaderOptions options;
        options.controlled_arm_index = 0;
        ASSERT_TRUE(per_instance->loadScene(dual_dir, options).ok());
    }
    per_instance->reset(kHome);
    ASSERT_TRUE(per_instance->setExternalRobotJoints(1u, kRightGoal, JointPosition{}).ok());
    auto per_clear = per_instance->barrierClearanceAt(kLeftGoal);
    ASSERT_TRUE(per_clear.ok()) << per_clear.message;

    EXPECT_NEAR(unified_clear.value.signed_distance_m, per_clear.value.signed_distance_m, 1e-9);
    // The targets themselves are clear: the conflict is in the motion between
    // them, not at the endpoints.
    EXPECT_GT(unified_clear.value.signed_distance_m, 0.05);
}

// One CBF row for an arm-arm contact must carry both arms' Jacobians: the QP
// trades left-arm and right-arm motion inside the same constraint.
TEST(DualArm12D, ArmArmBarrierRowCarriesBothJacobianBlocks)
{
    const std::string dual_dir = dualSceneDir();
    if (dual_dir.empty())
    {
        GTEST_SKIP();
    }
    const std::string urdf = dual_dir + "/device_dual_c12a_left/robot_link.urdf";

    SceneLoaderOptions options;
    options.drive_all_arms = true;
    auto loaded = SceneLoader::load(dual_dir, 0u, options);
    ASSERT_TRUE(loaded.ok()) << loaded.message;
    CollisionQuery query;
    auto initialized = query.initialize(std::move(loaded.value), CollisionQuery::Config{});
    ASSERT_TRUE(initialized.ok()) << initialized.message;

    // The mid-point of the crossing P2P: the two arms are in contact here, so
    // the arm-arm rows exist and must couple both 6-axis blocks.
    const JointPosition q12 = concat(lerp(kHome, kLeftGoal, 0.5), lerp(kHome, kRightGoal, 0.5));
    std::vector<CbfRow> rows;
    ASSERT_TRUE(query.queryCbfRows(q12, rows).ok());
    ASSERT_FALSE(rows.empty());
    // Both robots are already controlled decision blocks. No second external
    // velocity may be installed, and geometry rows have no external drift.
    JointPosition other_velocity{};
    other_velocity[0] = 0.2;
    EXPECT_FALSE(query.setExternalRobotJoints(1u, kHome, other_velocity).ok());
    for (const auto& row : rows) EXPECT_DOUBLE_EQ(row.external_h_dot_m_s, 0.0);

    bool both_blocks = false;
    for (const auto &row : rows)
    {
        double left_sq = 0.0;
        double right_sq = 0.0;
        for (size_t j = 0; j < microi_mpc::robot_model::kC12aAxes; ++j)
        {
            left_sq += row.grad[j] * row.grad[j];
            right_sq +=
                row.grad[microi_mpc::robot_model::kC12aAxes + j] * row.grad[microi_mpc::robot_model::kC12aAxes + j];
        }
        if (left_sq > 1e-8 && right_sq > 1e-8)
        {
            both_blocks = true;
        }
    }
    EXPECT_TRUE(both_blocks) << "an arm-arm row must couple both 6-axis blocks";
}

// The crossing P2P: without the barrier the synchronized motion drives the arms
// through each other; with the 12-D CBF the QP yields one arm and both still
// reach their targets without contact.
TEST(DualArm12D, UnifiedSgrCrossingReachesWithoutContact)
{
    const std::string dual_dir = dualSceneDir();
    if (dual_dir.empty())
    {
        GTEST_SKIP();
    }
    const std::string urdf = dual_dir + "/device_dual_c12a_left/robot_link.urdf";

    const JointPosition goal12 = concat(kLeftGoal, kRightGoal);

    // Baseline: no barrier, same goal. The arms reach it, but the synchronized
    // motion drives them through each other mid-path. Clearance is measured
    // through a CBF-enabled instance because barrierClearanceAt() is only live
    // when the query is.
    {
        auto bare = makeUnified(dual_dir, urdf, false);
        auto measurer = makeUnified(dual_dir, urdf, true);
        ASSERT_TRUE(bare->setGoal(goal12).ok());
        double bare_min = std::numeric_limits<double>::infinity();
        for (int i = 0; i < 320; ++i)
        {
            auto step = bare->computeStep();
            ASSERT_TRUE(step.ok()) << step.message;
            bare_min = std::min(
                bare_min, measurer->barrierClearanceAt(bare->estimator().commandPosition()).value.signed_distance_m);
        }
        std::cout << "no-CBF min arm-arm clearance=" << bare_min << " m\n";
        EXPECT_LT(bare_min, 0.0) << "without the barrier the crossing must collide mid-path";
    }

    auto mpc = makeUnified(dual_dir, urdf, true);
    ASSERT_TRUE(mpc->setGoal(goal12).ok());

    double min_clearance = std::numeric_limits<double>::infinity();
    for (int i = 0; i < 420; ++i)
    {
        auto step = mpc->computeStep();
        ASSERT_TRUE(step.ok()) << step.message;
        const JointPosition command = mpc->estimator().commandPosition();
        min_clearance = std::min(min_clearance, mpc->barrierClearanceAt(command).value.signed_distance_m);
    }
    const double goal_error = microi_mpc::jointMaxAbsDiff(mpc->estimator().commandPosition(), goal12);
    std::cout << "12-D SGR min arm-arm clearance=" << min_clearance << " m, |q-goal|=" << goal_error << "\n";
    EXPECT_GE(min_clearance, 0.0) << "the 12-D barrier must not let the arms penetrate";
    EXPECT_LT(goal_error, 0.02) << "the 12-D QP must resolve the crossing and reach both targets";
}

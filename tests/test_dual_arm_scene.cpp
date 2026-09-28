#include <gtest/gtest.h>

#include <cmath>
#include <filesystem>
#include <functional>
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

using microi_mpc::JointPosition;
using microi_mpc::collision::CollisionQuery;
using microi_mpc::collision::Scene;
using microi_mpc::collision::SceneLoader;
using microi_mpc::collision::SceneLoaderOptions;

namespace
{

    using microi_mpc::test::concat;
    using microi_mpc::test::dualSceneDir;
    using microi_mpc::test::kDt;
    using microi_mpc::test::kHome;
    using microi_mpc::test::pose6;

    // Shared-zone poses used by the runtime test: each arm reaches its zone
    // with the partner home (5.9 cm / 12.4 cm clear), but the zone poses
    // overlap (-11.8 cm), so only one arm may be in the zone at a time.
    const JointPosition kLeftZone = pose6({0.8, 0.6, -1.2, 0.0, 0.6, 0.0});
    const JointPosition kRightZone = pose6({-0.769, 1.43, -2.191, 1.688, -0.41, 1.399});

    std::unique_ptr<microi_mpc::MicroiMPC> makeDualArm(const std::string &dual_dir, const std::string &arm_urdf,
                                                       std::size_t controlled_arm_index)
    {
        auto config = microi_mpc::test::cfgDualArm(true);
        config.cbf.max_rows = 16;
        config.collision.include_self_collision = true;
        config.collision.self_activation_distance_m = 0.01;

        auto mpc = std::make_unique<microi_mpc::MicroiMPC>();
        EXPECT_TRUE(mpc->loadRobotModel(arm_urdf).ok());
        EXPECT_TRUE(mpc->configure(config).ok());
        microi_mpc::collision::SceneLoaderOptions options;
        options.controlled_arm_index = controlled_arm_index;
        EXPECT_TRUE(mpc->loadScene(dual_dir, options).ok());
        mpc->reset(kHome);
        return mpc;
    }

    bool settled(microi_mpc::MicroiMPC &mpc, const JointPosition &goal)
    {
        return microi_mpc::jointMaxAbsDiff(mpc.estimator().commandPosition(), goal) < 0.02 &&
               microi_mpc::jointMaxAbsValue(mpc.estimator().commandVelocity()) < 0.05;
    }

}  // namespace

TEST(DualArmScene, ExternalVelocityMatchesClearanceDerivative)
{
    const auto dir = dualSceneDir();
    if (dir.empty()) GTEST_SKIP();
    auto loaded = SceneLoader::load(dir, 0u, SceneLoaderOptions{});
    ASSERT_TRUE(loaded.ok());
    CollisionQuery query;
    ASSERT_TRUE(query.initialize(std::move(loaded.value)).ok());
    JointPosition velocity{};
    velocity[0] = 0.1;
    ASSERT_TRUE(query.setExternalRobotJoints(1, kRightZone, velocity).ok());
    std::vector<microi_mpc::collision::ContactRow> base, moved;
    ASSERT_TRUE(query.query(kLeftZone, base).ok());
    auto next = kRightZone;
    constexpr double epsilon = 1e-5;
    next[0] += epsilon * velocity[0];
    ASSERT_TRUE(query.setExternalRobotJoints(1, next, velocity).ok());
    ASSERT_TRUE(query.query(kLeftZone, moved).ok());
    size_t checked = 0;
    for (const auto& a : base)
    {
        if (std::abs(a.external_h_dot_m_s) < 1e-6) continue;
        for (const auto& b : moved)
            if (a.pair_key == b.pair_key)
            {
                EXPECT_NEAR((b.h - a.h) / epsilon, a.external_h_dot_m_s, 2e-3);
                ++checked;
                break;
            }
    }
    EXPECT_GT(checked, 0u);
}

TEST(DualArmScene, LoadsBothRobotsAndPlacesTheSecondBaseFromConfig)
{
    const std::string dual_dir = dualSceneDir();
    if (dual_dir.empty())
    {
        GTEST_SKIP() << "edit config/scene.local.json";
    }

    auto loaded = SceneLoader::load(dual_dir, 0u, SceneLoaderOptions{});
    ASSERT_TRUE(loaded.ok()) << loaded.message;
    Scene &scene = loaded.value;
    ASSERT_EQ(scene.robots.size(), 2u);
    ASSERT_EQ(scene.arm_device_ids.size(), 2u);
    EXPECT_EQ(scene.controlled_arm_index, 0u);
    EXPECT_EQ(scene.arm_device_id, scene.arm_device_ids[0]);
    EXPECT_EQ(scene.robots[0], scene.robot) << "robots[controlled] must be the active robot";

    const mora::SE3 left_base = scene.robots[0]->GetBaseTransform();
    const mora::SE3 right_base = scene.robots[1]->GetBaseTransform();
    std::cout << "left base: " << left_base.translation().transpose() << "\n";
    std::cout << "right base: " << right_base.translation().transpose() << "\n";
    EXPECT_TRUE(left_base.isApprox(mora::SE3::Identity(), 1e-9));
    EXPECT_NEAR(right_base.translation().y(), 0.80, 1e-9);
}

TEST(DualArmScene, ExternalRobotJointsDriveArmArmClearance)
{
    const std::string dual_dir = dualSceneDir();
    if (dual_dir.empty())
    {
        GTEST_SKIP() << "edit config/scene.local.json";
    }

    auto loaded = SceneLoader::load(dual_dir, 0u, SceneLoaderOptions{});
    ASSERT_TRUE(loaded.ok()) << loaded.message;
    CollisionQuery query;
    CollisionQuery::Config config;
    config.activation_distance_m = 0.30;
    config.include_self_collision = false;  // arm-arm + table only
    ASSERT_TRUE(query.initialize(std::move(loaded.value), config).ok());

    const auto min_h = [&](const JointPosition &controlled, const JointPosition &external) -> double
    {
        EXPECT_TRUE(query.setExternalRobotJoints(1u, external, JointPosition{}).ok());
        std::vector<microi_mpc::collision::ContactRow> rows;
        auto queried = query.query(controlled, rows);
        EXPECT_TRUE(queried.ok()) << queried.message;
        double h = std::numeric_limits<double>::infinity();
        for (const auto &row : rows)
        {
            h = std::min(h, row.h);
        }
        return h;
    };

    // Folded home poses are clear; a zone pose is reachable while the partner
    // is home, but the two zone poses overlap: one zone, one arm.
    EXPECT_GT(min_h(kHome, kHome), 0.10);
    EXPECT_GT(min_h(kLeftZone, kHome), 0.0);
    EXPECT_GT(min_h(kHome, kRightZone), 0.0);
    EXPECT_LT(min_h(kLeftZone, kRightZone), 0.0);

    // Guard rails: the controlled arm cannot be driven through the external
    // setter, and an out-of-range index is refused.
        EXPECT_FALSE(query.setExternalRobotJoints(0u, kHome, JointPosition{}).ok());
        EXPECT_FALSE(query.setExternalRobotJoints(2u, kHome, JointPosition{}).ok());
}

// End-to-end dual-arm safety: both instances command their arm into the shared
// zone, the barrier keeps the real MORA geometry apart, and the caller-side
// token admits one arm at a time. This is the C++ counterpart of
// example/python/dual_arm_avoidance.py.
TEST(DualArmScene, RuntimeBarrierBlocksTheSharedZoneAndTheTokenAdmitsOneArm)
{
    const std::string dual_dir = dualSceneDir();
    if (dual_dir.empty())
    {
        GTEST_SKIP() << "edit config/scene.local.json";
    }
    const std::string arm_urdf = dual_dir + "/device_dual_c12a_left/robot_link.urdf";

    auto left = makeDualArm(dual_dir, arm_urdf, 0u);
    auto right = makeDualArm(dual_dir, arm_urdf, 1u);
    ASSERT_TRUE(left && right);

    const auto sync_and_step = [&]()
    {
        EXPECT_TRUE(left->setExternalRobotJoints(1u, right->estimator().commandPosition(), right->estimator().commandVelocity()).ok());
        EXPECT_TRUE(right->setExternalRobotJoints(0u, left->estimator().commandPosition(), left->estimator().commandVelocity()).ok());
        auto l = left->computeStep();
        auto r = right->computeStep();
        EXPECT_TRUE(l.ok()) << l.message;
        EXPECT_TRUE(r.ok()) << r.message;
    };
    const auto clearance = [&]()
    {
        EXPECT_TRUE(left->setExternalRobotJoints(1u, right->estimator().commandPosition(), right->estimator().commandVelocity()).ok());
        auto c = left->barrierClearanceAt(left->estimator().commandPosition());
        EXPECT_TRUE(c.ok()) << c.message;
        return c.value.signed_distance_m;
    };

    // Phase 1: both arms are sent to the overlapping zone poses at once.
    ASSERT_TRUE(left->setGoal(kLeftZone).ok());
    ASSERT_TRUE(right->setGoal(kRightZone).ok());
    double min_clearance = std::numeric_limits<double>::infinity();
    for (int i = 0; i < 100; ++i)
    {
        sync_and_step();
        min_clearance = std::min(min_clearance, clearance());
    }
    std::cout << "simultaneous zone race: min arm-arm clearance=" << min_clearance << " m\n";
    EXPECT_GE(min_clearance, 0.0) << "the barrier must not let the arms penetrate";
    EXPECT_FALSE(settled(*left, kLeftZone) && settled(*right, kRightZone))
        << "both zone poses overlap; both cannot be reached at once";

    // Phase 2: caller-side token. Recover home, admit left, retreat it, admit
    // right, retreat it. Each admission happens with the partner home.
    const auto run_until = [&](int max_steps, const std::function<bool()> &done)
    {
        for (int i = 0; i < max_steps; ++i)
        {
            sync_and_step();
            if (done())
            {
                return true;
            }
        }
        return false;
    };

    ASSERT_TRUE(left->setGoal(kHome).ok());
    ASSERT_TRUE(right->setGoal(kHome).ok());
    EXPECT_TRUE(run_until(400, [&]() { return settled(*left, kHome) && settled(*right, kHome); }))
        << "the arms must be able to recover home after the deadlock";

    ASSERT_TRUE(right->setGoal(kHome).ok());
    ASSERT_TRUE(left->setGoal(kLeftZone).ok());
    EXPECT_TRUE(run_until(400, [&]() { return settled(*left, kLeftZone) && settled(*right, kHome); }))
        << "the left arm must reach its zone while the right stays home";

    ASSERT_TRUE(left->setGoal(kHome).ok());
    EXPECT_TRUE(run_until(400, [&]() { return settled(*left, kHome) && settled(*right, kHome); }))
        << "the left arm must retreat home";

    ASSERT_TRUE(right->setGoal(kRightZone).ok());
    EXPECT_TRUE(run_until(400, [&]() { return settled(*right, kRightZone) && settled(*left, kHome); }))
        << "the right arm must reach its zone while the left stays home";
}

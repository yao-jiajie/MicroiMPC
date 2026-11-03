#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <string>
#include <vector>

#include "microi_mpc/collision/collision_query.h"
#include "microi_mpc/collision/dynamic_obstacles.h"
#include "microi_mpc/collision/scene_loader.h"
#include "microi_mpc/constants.h"
#include "microi_mpc/robot_model/jbt_c12a_limits.h"
#include "scene_dir.h"

using microi_mpc::JointPosition;
using microi_mpc::cbf::CbfRow;
using microi_mpc::collision::CollisionQuery;
using microi_mpc::collision::ContactRow;
using microi_mpc::collision::DynamicObstacleFrame;
using microi_mpc::collision::kFlangeToolGroupBase;
using microi_mpc::collision::Scene;
using microi_mpc::collision::SceneLoader;
using microi_mpc::collision::SceneLoaderOptions;

namespace
{

    JointPosition midRangePose() { return JointPosition{0.0, -0.4, 0.8, 0.0, 0.6, 0.0, 0, 0, 0}; }

    mora::JointArray toMora(const JointPosition &q, size_t dof)
    {
        mora::JointArray jq(static_cast<Eigen::Index>(dof));
        for (size_t i = 0; i < dof; ++i)
        {
            jq[static_cast<Eigen::Index>(i)] = q[i];
        }
        return jq;
    }

}  // namespace

class CollisionSceneTest : public ::testing::Test
{
   protected:
    void SetUp() override
    {
        scene_dir_ = testSceneDir();
        if (scene_dir_.empty())
        {
            GTEST_SKIP() << "edit config/scene.local.json";
        }
    }

    Scene loadScene(unsigned instance = 0u)
    {
        auto loaded = SceneLoader::load(scene_dir_, instance);
        EXPECT_TRUE(loaded.ok()) << loaded.message;
        return std::move(loaded.value);
    }

    std::string scene_dir_;
};

TEST_F(CollisionSceneTest, InspectReadsIdsWithoutMeshes)
{
    const auto manifest = SceneLoader::inspect(scene_dir_);
    ASSERT_TRUE(manifest) << manifest.message;
    EXPECT_EQ(manifest.value.cell_id, "machine_2042522135246671872");
    EXPECT_FALSE(manifest.value.arm_device_id.empty());
    EXPECT_FALSE(manifest.value.config_path.empty());
    bool saw_arm = false;
    bool saw_static = false;
    for (const auto &dev : manifest.value.devices)
    {
        saw_arm = saw_arm || dev.role == "arm";
        saw_static = saw_static || dev.role == "static";
    }
    EXPECT_TRUE(saw_arm);
    EXPECT_TRUE(saw_static);
}

TEST_F(CollisionSceneTest, SceneLoaderClassifiesDevices)
{
    const Scene scene = loadScene();
    EXPECT_EQ(scene.cell_id, "machine_2042522135246671872");
    EXPECT_FALSE(scene.arm_device_id.empty());
    EXPECT_FALSE(scene.static_device_ids.empty());
    EXPECT_EQ(scene.flange_tool_ids.size(), scene.flange_tools.size());
    // 4 obstacles + the unmounted light. Cameras are is_enabled==1 (skipped);
    // piece counts follow each device URDF's <convex> declarations: load table
    // 9, unload table 7, 机台 2 (the directory ships 32, planning loads the
    // declared 2), machine tool 32, light 6.
    EXPECT_EQ(scene.num_static_pieces, 56);
    EXPECT_EQ(scene.num_static_devices, 5);
    EXPECT_EQ(scene.flange_tools.size(), 4u);
    ASSERT_NE(scene.robot, nullptr);
    EXPECT_EQ(scene.robot->GetDOF(), 6u);
}

TEST_F(CollisionSceneTest, SelfOnlyMatchesFullQuerySelfPairsForBareArm)
{
    CollisionQuery query;
    CollisionQuery::Config config;
    config.max_rows = config.max_rows_per_group = 4096;
    config.self_activation_distance_m = .5;
    SceneLoaderOptions options;options.load_flange_tools=false;
    auto loaded=SceneLoader::load(scene_dir_,0,options);
    ASSERT_TRUE(loaded);
    ASSERT_TRUE(query.initialize(std::move(loaded.value), config));
    for (auto q : {midRangePose(), JointPosition{}, JointPosition{.3,.7,-1.2,.6,-.3,1}})
    {
        std::vector<CbfRow> full, self;
        ASSERT_TRUE(query.queryCbfRows(q, full, false));
        ASSERT_TRUE(query.queryCbfRows(q, self, false, microi_mpc::collision::QueryScope::kSelfOnly));
        full.erase(std::remove_if(full.begin(), full.end(), [](const auto& r){return !r.is_self_collision;}),full.end());
        ASSERT_FALSE(full.empty());
        EXPECT_EQ(full.size(), self.size());
        for (const auto& row : full)
        {
            auto found = std::find_if(self.begin(), self.end(), [&](const auto& r){return r.pair_key==row.pair_key;});
            ASSERT_NE(found, self.end()) << row.pair_key;
            // GJK witnesses depend on query order. Compare within the hard
            // prediction path's 10 um physical acceptance allowance.
            EXPECT_NEAR(found->h, row.h, 1e-5);
            EXPECT_TRUE(found->is_self_collision);
            for (int j=0;j<6;++j) EXPECT_TRUE(std::isfinite(found->grad[j]));
        }
    }
}

TEST_F(CollisionSceneTest, FullGeometryStampRejectsHysteresisAndTracksKnownSceneChanges)
{
    SceneLoaderOptions options;options.load_flange_tools=false;
    auto loaded=SceneLoader::load(scene_dir_,0,options);ASSERT_TRUE(loaded);
    CollisionQuery query;CollisionQuery::Config config;
    config.max_rows=config.max_rows_per_group=4096;
    ASSERT_TRUE(query.initialize(std::move(loaded.value),config));query.enableFullGeometryStamps(true);
    std::vector<CbfRow> rows;const auto q=midRangePose();
    ASSERT_TRUE(query.queryCbfRows(q,rows,false));
    const auto stamp=query.fullGeometryStamp();
    ASSERT_TRUE(stamp.valid);ASSERT_TRUE(stamp.complete);ASSERT_TRUE(stamp.finite);
    EXPECT_EQ(stamp.pose,q);
    ASSERT_FALSE(rows.empty());rows[0].h=-1e6; // caller edits cannot alter the owned summary
    EXPECT_EQ(query.fullGeometryStamp().minimum_h,stamp.minimum_h);
    ASSERT_TRUE(query.queryCbfRows(q,rows,true));EXPECT_FALSE(query.fullGeometryStamp().valid);
    ASSERT_TRUE(query.queryCbfRows(q,rows,false));
    auto transform=mora::SE3::Identity();transform.translation()=Eigen::Vector3d(10,10,10);
    ASSERT_TRUE(query.addDynamicSphere("stamp_test",.01,transform));
    EXPECT_GT(query.geometryRevision(),stamp.revision);
    EXPECT_FALSE(query.fullGeometryStamp().valid);
}

TEST_F(CollisionSceneTest, SelfOnlyFirstPreservesFullQueryAtUnchangedPose)
{
    SceneLoaderOptions options; options.load_flange_tools=false;
    CollisionQuery query, independent;
    CollisionQuery::Config config;
    config.safe_distance_m=.042;config.activation_distance_m=.060;config.self_activation_distance_m=.020;
    config.max_rows=config.max_rows_per_group=4096;
    for(auto* target:{&query,&independent})
    {
        auto loaded=SceneLoader::load(scene_dir_,0,options);ASSERT_TRUE(loaded);
        ASSERT_TRUE(target->initialize(std::move(loaded.value),config));
    }
    const JointPosition q{2.0808525,1.16793025,-1.07503,1.19156275,-.480825,-.8251625};
    std::vector<CbfRow> expected, actual, self;
    ASSERT_TRUE(independent.queryCbfRows(q,expected,false));ASSERT_FALSE(expected.empty());
    ASSERT_TRUE(query.queryCbfRows(q,self,false,microi_mpc::collision::QueryScope::kSelfOnly));
    ASSERT_TRUE(query.queryCbfRows(q,actual,false));
    EXPECT_EQ(actual.size(),expected.size());
    for(const auto& row:expected)
    {
        auto found=std::find_if(actual.begin(),actual.end(),[&](const auto& r){return r.pair_key==row.pair_key;});
        ASSERT_NE(found,actual.end())<<row.pair_key;
        EXPECT_NEAR(found->h,row.h,1e-5);
    }
}

TEST_F(CollisionSceneTest, SharedKinematicsMatchesSdkAndInvalidatesAtNewPoseOrFrame)
{
    SceneLoaderOptions options; options.load_flange_tools = false;
    auto loaded = SceneLoader::load(scene_dir_, 0, options); ASSERT_TRUE(loaded);
    CollisionQuery query;
    ASSERT_TRUE(query.initialize(std::move(loaded.value)));
    ASSERT_TRUE(query.enableKinematicsReuse(true));
    auto& robot = *query.scene().robot;
    std::vector<CbfRow> rows;
    for (int pass = 0; pass < 4; ++pass)
    {
        auto q = midRangePose(); q[1] += .13 * (pass % 2);
        if (pass == 2)
        {
            auto base = mora::SE3::Identity();
            base.translation() = Eigen::Vector3d(.1, -.2, .3);
            robot.SetBaseTransform(base);
        }
        ASSERT_TRUE(query.setJointPosition(q));
        ASSERT_TRUE(query.queryCbfRows(q, rows, false, microi_mpc::collision::QueryScope::kSelfOnly));
        const mora::Vector3 zero = mora::Vector3::Zero();
        for (int link = 0; link <= 6; ++link)
        {
            auto pose = query.linkPose(q, link); ASSERT_TRUE(pose);
            EXPECT_LT((pose.value.matrix() - robot.ComputeFK(toMora(q, 6), link).matrix()).cwiseAbs().maxCoeff(), 1e-12);
            auto jacobian = query.worldOriginJacobian(q, link); ASSERT_TRUE(jacobian);
            EXPECT_LT((*jacobian.value - robot.ComputeJacobian(toMora(q, 6), link, &zero)).cwiseAbs().maxCoeff(), 1e-12);
        }
        auto external = toMora(q, 6); external[0] += .2;
        robot.SetJointPosition(external);
        ASSERT_TRUE(query.setJointPosition(q));
        EXPECT_LT((robot.GetCurrentJointPosition() - toMora(q, 6)).cwiseAbs().maxCoeff(), 1e-15);
    }
    ASSERT_TRUE(query.enableKinematicsReuse(false));
    EXPECT_FALSE(query.linkPose(midRangePose(), 7));
}

TEST_F(CollisionSceneTest, SharedKinematicsPreservesMovingSelfDistancesAndIndependentFrames)
{
    SceneLoaderOptions options; options.load_flange_tools = false;
    auto loaded = SceneLoader::load(scene_dir_, 0, options); ASSERT_TRUE(loaded);
    CollisionQuery query; CollisionQuery::Config config;
    config.max_rows = config.max_rows_per_group = 4096;
    config.self_activation_distance_m = .02;
    ASSERT_TRUE(query.initialize(std::move(loaded.value), config));
    const JointPosition start{2.23518, 1.361, -.94365, .693947, -1.15733, -.56964};
    const JointPosition goal{1.61787, .588721, -1.46917, 2.68441, 1.54869, -1.59173};
    std::vector<CbfRow> before, after;
    for (int k = 0; k < 65; ++k)
    {
        JointPosition pose{};
        for (int j = 0; j < 6; ++j) pose[j] = start[j] + (goal[j] - start[j]) * k / 64.;
        ASSERT_TRUE(query.enableKinematicsReuse(false));
        ASSERT_TRUE(query.queryCbfRows(pose, before, false, microi_mpc::collision::QueryScope::kSelfOnly));
        std::vector<mora::SE3> expected;
        for (int link = 0; link <= 6; ++link)
            expected.push_back(query.scene().robot->ComputeFK(toMora(pose, 6), link));
        ASSERT_TRUE(query.enableKinematicsReuse(true));
        ASSERT_TRUE(query.setJointPosition(pose));
        ASSERT_TRUE(query.queryCbfRows(pose, after, false, microi_mpc::collision::QueryScope::kSelfOnly));
        ASSERT_EQ(before.size(), after.size());
        for (const auto& row : before)
        {
            const auto found = std::find_if(after.begin(), after.end(), [&](const auto& x) { return x.pair_key == row.pair_key; });
            ASSERT_NE(found, after.end());
            EXPECT_NEAR(row.h, found->h, 5e-5) << k << " " << row.pair_key;
        }
        for (int link = 0; link <= 6; ++link)
        {
            const auto actual = query.linkPose(pose, link); ASSERT_TRUE(actual);
            EXPECT_LT((actual.value.matrix() - expected[link].matrix()).cwiseAbs().maxCoeff(), 1e-12) << k << " " << link;
        }
    }
}

// Exclusions exist because a cell can ship collision geometry that sits inside
// a link at every reachable pose (see the C12A machine base). Both granularities
// have to work, and a typo must not silently keep the obstacle.
TEST_F(CollisionSceneTest, ExclusionsDropPiecesAndWholeDevices)
{
    const Scene baseline = loadScene();

    std::string device;
    int pieces_of_device = 0;
    std::string one_piece;
    for (const auto &obj : baseline.env->GetAllObjects())
    {
        const std::string name = obj->GetName();
        if (name.rfind("obs/", 0) != 0)
        {
            continue;
        }
        const auto second = name.find('/', 4);
        ASSERT_NE(second, std::string::npos) << name;
        const std::string dev = name.substr(0, second);
        if (device.empty())
        {
            device = dev;
            one_piece = name;
        }
        if (dev == device)
        {
            ++pieces_of_device;
        }
    }
    ASSERT_FALSE(device.empty());
    ASSERT_GT(pieces_of_device, 1);

    SceneLoader::Options by_piece;
    by_piece.excluded_static_pieces = {one_piece};
    auto piece_load = SceneLoader::load(scene_dir_, 0u, by_piece);
    ASSERT_TRUE(piece_load.ok()) << piece_load.message;
    EXPECT_EQ(piece_load.value.num_static_pieces, baseline.num_static_pieces - 1);
    EXPECT_EQ(piece_load.value.num_static_devices, baseline.num_static_devices);
    EXPECT_EQ(piece_load.value.excluded_pieces, std::vector<std::string>{one_piece});

    // A bare device id stands for all of its pieces, so the device disappears.
    SceneLoader::Options by_device;
    by_device.excluded_static_pieces = {device.substr(4)};
    auto device_load = SceneLoader::load(scene_dir_, 0u, by_device);
    ASSERT_TRUE(device_load.ok()) << device_load.message;
    EXPECT_EQ(device_load.value.num_static_pieces, baseline.num_static_pieces - pieces_of_device);
    EXPECT_EQ(device_load.value.num_static_devices, baseline.num_static_devices - 1);
    EXPECT_EQ(device_load.value.excluded_pieces.size(), static_cast<size_t>(pieces_of_device));
    for (const auto &obj : device_load.value.env->GetAllObjects())
    {
        EXPECT_NE(obj->GetName().rfind(device + "/", 0), 0u) << obj->GetName();
    }

    SceneLoader::Options typo;
    typo.excluded_static_pieces = {device.substr(4) + "/no_such_piece"};
    EXPECT_FALSE(SceneLoader::load(scene_dir_, 0u, typo).ok());
}

// Regression guard: three of the four flange tools carry a non-zero
// tool2flange. Mounting them at the flange origin silently displaced the
// grippers by 62.5 mm and 90 degrees.
TEST_F(CollisionSceneTest, SceneLoaderReadsToolMountOffsets)
{
    const Scene scene = loadScene();
    ASSERT_EQ(scene.flange_tools.size(), 4u);

    int offset_tools = 0;
    int rotated_tools = 0;
    for (const auto &tool : scene.flange_tools)
    {
        EXPECT_EQ(tool.mount_link_index, static_cast<int>(scene.robot->GetDOF()))
            << "tool " << tool.device_id << " should ride link6";
        if (tool.tf_mount_tool.translation().norm() > 1e-6)
        {
            ++offset_tools;
        }
        if (!tool.tf_mount_tool.linear().isApprox(mora::Matrix3::Identity(), 1e-6))
        {
            ++rotated_tools;
        }
    }
    EXPECT_EQ(offset_tools, 3);
    EXPECT_EQ(rotated_tools, 3);
}

TEST_F(CollisionSceneTest, FlangeToolsRideMountLinkWithOffset)
{
    CollisionQuery query;
    ASSERT_TRUE(query.initialize(loadScene()).ok());

    const JointPosition q = midRangePose();
    ASSERT_TRUE(query.setJointPosition(q).ok());

    const auto &scene = query.scene();
    const mora::JointArray jq = toMora(q, scene.robot->GetDOF());

    double max_offset_from_flange = 0.0;
    for (const auto &tool : scene.flange_tools)
    {
        const mora::SE3 mount = scene.robot->ComputeFK(jq, tool.mount_link_index);
        const mora::SE3 expected = mount * tool.tf_mount_tool;
        EXPECT_TRUE(tool.object->GetTransform().isApprox(expected, 1e-9))
            << "tool " << tool.device_id << " not placed at FK(mount) * tool2flange";
        max_offset_from_flange =
            std::max(max_offset_from_flange, (tool.object->GetTransform().translation() - mount.translation()).norm());
    }
    // The two grippers sit +-62.5 mm off the flange axis, so at least one tool
    // must be measurably away from the flange origin.
    EXPECT_GT(max_offset_from_flange, 0.05);
}

TEST_F(CollisionSceneTest, WitnessPointsLieOnTheReportedMovingBody)
{
    CollisionQuery::Config cfg;
    cfg.activation_distance_m = 0.50;
    cfg.include_self_collision = false;
    cfg.witness_hysteresis_m = 0.0;

    CollisionQuery query;
    ASSERT_TRUE(query.initialize(loadScene(), cfg).ok());

    std::vector<ContactRow> contacts;
    ASSERT_TRUE(query.query(midRangePose(), contacts).ok());
    ASSERT_FALSE(contacts.empty());

    // Robot link hulls live on the Robot, environment and tool hulls on the env.
    std::vector<mora::ObjectsBaseSharedPtr> bodies = query.scene().env->GetAllObjects();
    const auto &link_objects = query.scene().robot->GetAllColObjectsSharedPtr();
    bodies.insert(bodies.end(), link_objects.begin(), link_objects.end());
    // In kMixGroup mode, each link is an ObjectGroup whose children are the per-convex-piece objects.
    // Unroll their children so names like /robot0/link2/child_0 match.
    for (const auto &link_obj : link_objects)
    {
        if (auto group = std::dynamic_pointer_cast<mora::ObjectGroup>(link_obj))
        {
            const auto &children = group->GetAllObjects();
            bodies.insert(bodies.end(), children.begin(), children.end());
        }
    }
    // Flange tools are mountable groups; a contact may name the group or one
    // of its per-piece children, so both must be in the lookup list.
    for (const auto &tool : query.scene().flange_tools)
    {
        bodies.push_back(tool.object);
        const auto &children = tool.object->GetAllObjects();
        bodies.insert(bodies.end(), children.begin(), children.end());
    }

    // A witness on a mis-transformed body would fall outside that body's world
    // AABB, which is the failure mode a wrong mount offset produces.
    for (const auto &row : contacts)
    {
        const auto slash = row.pair_key.find('|');
        ASSERT_NE(slash, std::string::npos);
        const std::string left = row.pair_key.substr(0, slash);
        const std::string right = row.pair_key.substr(slash + 1);

        bool inside_some_body = false;
        for (const auto &object : bodies)
        {
            const std::string name = object->GetName();
            if (name != left && name != right)
            {
                continue;
            }
            for (auto *col : object->GetCollisionObjects())
            {
                auto aabb = col->getAABB();
                aabb.expand(mora::Vector3::Constant(1e-4));
                if (aabb.contain(row.point_world))
                {
                    inside_some_body = true;
                }
            }
        }
        EXPECT_TRUE(inside_some_body) << "witness outside both bodies of " << row.pair_key;
    }
}

TEST_F(CollisionSceneTest, SharedLinkJacobianMatchesDirectWitnessJacobians)
{
    auto scene = loadScene();
    const auto robot = scene.robot;
    mora::SE3 base = mora::SE3::Identity();
    base.linear() = Eigen::AngleAxisd(.6, Eigen::Vector3d::UnitZ()).toRotationMatrix();
    base.translation() = mora::Vector3(3, -2, .7);
    robot->SetBaseTransform(base);
    CollisionQuery query;
    ASSERT_TRUE(query.initialize(std::move(scene)));
    std::vector<ContactRow> contacts(40);
    for (size_t r = 0; r < contacts.size(); ++r)
    {
        auto& row = contacts[r];
        row.side[0].robot = 0;
        row.side[0].link = r % 2 ? 3 : 6;
        row.point_world = mora::Vector3(.1 * r, -.2, .3);
        row.normal_world = mora::Vector3(1, 2, 3).normalized();
        if (r % 3 == 0)
        {
            row.side[1].robot = 0;
            row.side[1].link = 2;
            row.point_world_other = mora::Vector3(-.1, .02 * r, .7);
        }
    }
    for (int pass = 0; pass < 2; ++pass)
    {
        auto q = midRangePose();
        q[1] += .2 * pass;
        std::vector<CbfRow> rows;
        ASSERT_TRUE(query.toJointGradients(q, contacts, rows));
        ASSERT_EQ(rows.size(), contacts.size());
        const auto joints = toMora(q, 6);
        for (size_t r = 0; r < contacts.size(); ++r)
        {
            JointPosition expected{};
            for (int s = 0; s < 2; ++s)
            {
                if (!contacts[r].side[s].isRobot()) continue;
                const auto point = s == 0 ? contacts[r].point_world : contacts[r].point_world_other;
                const auto direct = robot->ComputeJacobian(joints, contacts[r].side[s].link, &point);
                const auto normal = base.linear().transpose() * contacts[r].normal_world;
                for (int j = 0; j < 6; ++j)
                    expected[j] += (s == 0 ? 1 : -1) * normal.dot(direct.block<3, 1>(3, j));
            }
            EXPECT_LT(microi_mpc::jointMaxAbsDiff(rows[r].grad, expected), 1e-12);
        }
    }
}

TEST_F(CollisionSceneTest, GradientMatchesFiniteDifferenceOfWitnessProjection)
{
    CollisionQuery::Config cfg;
    cfg.activation_distance_m = 0.50;
    cfg.include_self_collision = false;
    cfg.witness_hysteresis_m = 0.0;

    CollisionQuery query;
    ASSERT_TRUE(query.initialize(loadScene(), cfg).ok());

    const JointPosition q0 = midRangePose();
    std::vector<ContactRow> contacts;
    ASSERT_TRUE(query.query(q0, contacts).ok());
    ASSERT_FALSE(contacts.empty());

    std::vector<CbfRow> rows;
    ASSERT_TRUE(query.toJointGradients(q0, contacts, rows).ok());
    ASSERT_EQ(rows.size(), contacts.size());

    // GJK distance is nonsmooth under feature switches, so differencing raw h(q)
    // is unreliable here. Freeze the witness in its body frame and difference
    // n^T x(q), which is exactly what n^T J_v should predict.
    auto &robot = *query.scene().robot;
    const size_t dof = robot.GetDOF();
    constexpr double kEps = 1e-6;

    for (size_t r = 0; r < contacts.size(); ++r)
    {
        const auto &contact = contacts[r];
        const mora::SE3 T0 = robot.ComputeFK(toMora(q0, dof), contact.jacobian_link);
        const Eigen::Vector3d p_local = T0.inverse() * contact.point_world;

        auto projected = [&](const JointPosition &q)
        {
            const mora::SE3 T = robot.ComputeFK(toMora(q, dof), contact.jacobian_link);
            return contact.normal_world.dot(T * p_local);
        };

        for (size_t j = 0; j < dof; ++j)
        {
            JointPosition qp = q0;
            JointPosition qm = q0;
            qp[j] += kEps;
            qm[j] -= kEps;
            EXPECT_NEAR(rows[r].grad[j], (projected(qp) - projected(qm)) / (2.0 * kEps), 1e-4)
                << "pair=" << contact.pair_key << " joint=" << j;
        }
    }
}

// End-to-end check that h and grad h describe the same function: stepping along
// the gradient by a predicted 3 mm must actually open the same pair by roughly
// that much. This catches sign errors that the frozen-witness test cannot.
TEST_F(CollisionSceneTest, SteppingAlongGradientOpensTheSamePair)
{
    CollisionQuery::Config cfg;
    cfg.activation_distance_m = 0.50;
    cfg.include_self_collision = false;
    cfg.witness_hysteresis_m = 0.0;
    cfg.max_rows = 24;

    CollisionQuery query;
    ASSERT_TRUE(query.initialize(loadScene(), cfg).ok());

    const JointPosition q0 = midRangePose();
    std::vector<ContactRow> contacts0;
    ASSERT_TRUE(query.query(q0, contacts0).ok());
    ASSERT_FALSE(contacts0.empty());
    std::vector<CbfRow> rows0;
    ASSERT_TRUE(query.toJointGradients(q0, contacts0, rows0).ok());

    constexpr double kTargetDelta = 3e-3;
    int checked = 0;
    for (size_t r = 0; r < contacts0.size() && checked < 4; ++r)
    {
        if (!rows0[r].active)
        {
            continue;  // gradient too weak to steer; nothing to verify
        }
        Eigen::Matrix<double, microi_mpc::robot_model::kC12aAxes, 1> g;
        for (size_t j = 0; j < microi_mpc::robot_model::kC12aAxes; ++j)
        {
            g[static_cast<Eigen::Index>(j)] = rows0[r].grad[j];
        }

        // Newton step that makes the linear model predict exactly kTargetDelta.
        JointPosition q1 = q0;
        for (size_t j = 0; j < microi_mpc::robot_model::kC12aAxes; ++j)
        {
            q1[j] += kTargetDelta * g[static_cast<Eigen::Index>(j)] / g.squaredNorm();
        }

        query.resetHysteresis();
        std::vector<ContactRow> contacts1;
        ASSERT_TRUE(query.query(q1, contacts1).ok());
        const auto same = std::find_if(contacts1.begin(), contacts1.end(),
                                       [&](const ContactRow &c) { return c.pair_key == contacts0[r].pair_key; });
        if (same == contacts1.end())
        {
            continue;  // pair left the active set; nothing to compare
        }

        const double actual = same->h - contacts0[r].h;
        EXPECT_GT(actual, 0.0) << "pair=" << contacts0[r].pair_key << " moved the wrong way";
        EXPECT_NEAR(actual, kTargetDelta, 0.5 * kTargetDelta) << "pair=" << contacts0[r].pair_key;
        ++checked;
    }
    EXPECT_GT(checked, 0) << "no pair stayed active across the gradient step";
}

TEST_F(CollisionSceneTest, PenetratingPoseYieldsNegativeHAndRecoveringGradient)
{
    CollisionQuery::Config cfg;
    cfg.activation_distance_m = 0.20;
    cfg.include_self_collision = false;
    cfg.witness_hysteresis_m = 0.0;
    cfg.safe_distance_m = 0.0;

    CollisionQuery query;
    ASSERT_TRUE(query.initialize(loadScene(), cfg).ok());

    // Fold the arm down into the machine bed; scan shoulder pitch for a pose
    // that actually penetrates so the sign convention is exercised.
    JointPosition q_hit{};
    bool found = false;
    for (double j2 = -1.6; j2 <= 1.6 && !found; j2 += 0.1)
    {
        JointPosition q{0.0, j2, 0.0, 0.0, 0.0, 0.0, 0, 0, 0};
        std::vector<ContactRow> rows;
        query.resetHysteresis();
        ASSERT_TRUE(query.query(q, rows).ok());
        if (!rows.empty() && rows.front().h < -1e-4)
        {
            q_hit = q;
            found = true;
        }
    }
    ASSERT_TRUE(found) << "no penetrating pose found while sweeping joint 2";

    query.resetHysteresis();
    std::vector<ContactRow> contacts;
    ASSERT_TRUE(query.query(q_hit, contacts).ok());
    ASSERT_FALSE(contacts.empty());
    ASSERT_LT(contacts.front().h, 0.0);

    std::vector<CbfRow> rows;
    ASSERT_TRUE(query.toJointGradients(q_hit, contacts, rows).ok());

    // At this pose the deepest contact is a link buried in a wall it cannot
    // rotate out of, so its gradient is near zero and is reported inactive.
    // Verify the sign on the deepest contact that is actually steerable.
    size_t pick = rows.size();
    for (size_t r = 0; r < rows.size(); ++r)
    {
        if (rows[r].active && contacts[r].h < 0.0)
        {
            pick = r;
            break;
        }
    }
    ASSERT_LT(pick, rows.size()) << "no steerable penetrating contact to verify";

    Eigen::Matrix<double, microi_mpc::robot_model::kC12aAxes, 1> g;
    for (size_t j = 0; j < microi_mpc::robot_model::kC12aAxes; ++j)
    {
        g[static_cast<Eigen::Index>(j)] = rows[pick].grad[j];
    }

    // Ascending the gradient must reduce penetration, otherwise the CBF would
    // drive the arm deeper into the obstacle.
    constexpr double kTargetDelta = 2e-3;
    JointPosition q_out = q_hit;
    for (size_t j = 0; j < microi_mpc::robot_model::kC12aAxes; ++j)
    {
        q_out[j] += kTargetDelta * g[static_cast<Eigen::Index>(j)] / g.squaredNorm();
    }

    query.resetHysteresis();
    std::vector<ContactRow> after;
    ASSERT_TRUE(query.query(q_out, after).ok());
    const auto same = std::find_if(after.begin(), after.end(),
                                   [&](const ContactRow &c) { return c.pair_key == contacts[pick].pair_key; });
    ASSERT_NE(same, after.end());
    EXPECT_GT(same->h, contacts[pick].h) << "gradient pushes deeper into penetration";
}

// Dynamic obstacles: a device designated dynamic loads as one
// ObjectGroup; a frame places the whole device at the arm base (which must
// collide) and moving it far away clears the pairs again.
TEST_F(CollisionSceneTest, DynamicDeviceMovesAsOneGroup)
{
    const auto manifest = SceneLoader::inspect(scene_dir_);
    ASSERT_TRUE(manifest.ok());
    std::string candidate;
    for (const auto &d : manifest.value.devices)
    {
        if (d.role == "static" && d.id != microi_mpc::constants::kC12aMachineTableDeviceId)
        {
            candidate = d.id;
            break;
        }
    }
    if (candidate.empty())
    {
        GTEST_SKIP() << "no movable static device in this cell";
    }

    SceneLoaderOptions opt;
    opt.dynamic_device_ids = {candidate};
    auto loaded = SceneLoader::load(scene_dir_, 0u, opt);
    ASSERT_TRUE(loaded.ok());
    auto scene = std::move(loaded.value);
    ASSERT_TRUE(scene.dynamic_devices.count(candidate) == 1);

    CollisionQuery query;
    ASSERT_TRUE(query.initialize(std::move(scene)).ok());
    ASSERT_TRUE(query.setJointPosition(midRangePose()).ok());

    const auto pairPrefix = "obs/" + candidate + "/";
    const auto countPairs = [&]()
    {
        std::vector<ContactRow> rows;
        if (!query.query(midRangePose(), rows).ok())
        {
            return -1;
        }
        int n = 0;
        for (const auto &r : rows)
        {
            if (r.pair_key.find(pairPrefix) != std::string::npos)
            {
                ++n;
            }
        }
        return n;
    };

    // At its loaded pose the device does not touch the arm at mid pose.
    EXPECT_EQ(countPairs(), 0);

    // Park the whole device on the arm's wrist: every piece moves with the
    // group, so some pair must appear. The wrist world pose is FK of the
    // last link at the mid pose.
    DynamicObstacleFrame frame;
    frame.sequence = 1;
    frame.size = 1;
    frame.poses[0].device_id = candidate;
    const auto &loaded_scene = query.scene();
    const mora::JointArray jq_mid = toMora(midRangePose(), loaded_scene.robot->GetDOF());
    const mora::SE3 wrist = loaded_scene.robot->ComputeFK(jq_mid, loaded_scene.robot->GetDOF());
    auto onto_wrist = mora::SE3::Identity();
    onto_wrist(0, 3) = wrist(0, 3);
    onto_wrist(1, 3) = wrist(1, 3);
    onto_wrist(2, 3) = wrist(2, 3);
    frame.poses[0].tf_world_obstacle = onto_wrist;
    frame.poses[0].has_twist = true;
    auto applied = query.applyDynamicFrame(frame);
    ASSERT_TRUE(applied.ok());
    EXPECT_EQ(applied.value, 1);
    query.resetHysteresis();
    EXPECT_GT(countPairs(), 0);

    frame.poses[0].linear_velocity_world = mora::Vector3(0.2, -0.1, 0.3);
    frame.poses[0].angular_velocity_world = mora::Vector3(0.0, 0.4, 0.0);
    ASSERT_TRUE(query.applyDynamicFrame(frame).ok());
    std::vector<ContactRow> moving_rows;
    ASSERT_TRUE(query.query(midRangePose(), moving_rows).ok());
    size_t checked = 0;
    for (const auto &row : moving_rows)
    {
        if (row.pair_key.find(pairPrefix) == std::string::npos) continue;
        const mora::Vector3 v =
            frame.poses[0].linear_velocity_world +
            frame.poses[0].angular_velocity_world.cross(row.point_world_other - onto_wrist.translation());
        EXPECT_NEAR(row.external_h_dot_m_s, -row.normal_world.dot(v), 1e-10);
        ++checked;
    }
    EXPECT_GT(checked, 0u);

    // Far away: the pairs disappear again.
    auto far = mora::SE3::Identity();
    far(0, 3) = 10.0;
    frame.sequence = 2;
    frame.poses[0].tf_world_obstacle = far;
    ASSERT_TRUE(query.applyDynamicFrame(frame).ok());
    query.resetHysteresis();
    EXPECT_EQ(countPairs(), 0);
}

TEST(CollisionQueryConfig, SelfCollisionAlwaysDeductsOneMillimetre)
{
    CollisionQuery::Config cfg;
    cfg.safe_distance_m = 0.020;
    EXPECT_NEAR(cfg.deductedSafeDistanceM(false), 0.020, 1e-15);
    EXPECT_NEAR(cfg.deductedSafeDistanceM(true), microi_mpc::constants::kSelfCollisionSafeDistanceM, 1e-15);
    EXPECT_NEAR(microi_mpc::constants::kSelfCollisionSafeDistanceM, 0.001, 1e-15);
}

TEST_F(CollisionSceneTest, ChangingEnvSafeLeavesSelfCollisionHUnchanged)
{
    CollisionQuery::Config fat;
    fat.activation_distance_m = 0.50;
    fat.self_activation_distance_m = 0.50;
    fat.safe_distance_m = 0.020;
    fat.witness_hysteresis_m = 0.0;
    fat.max_rows = 256;
    fat.max_rows_per_group = 16;

    CollisionQuery::Config thin = fat;
    thin.safe_distance_m = 0.0;

    microi_mpc::collision::SceneLoaderOptions options;
    options.excluded_static_pieces = {microi_mpc::constants::kC12aMachineTableDeviceId};
    auto fat_scene = SceneLoader::load(scene_dir_, 0u, options);
    auto thin_scene = SceneLoader::load(scene_dir_, 1u, options);
    ASSERT_TRUE(fat_scene.ok()) << fat_scene.message;
    ASSERT_TRUE(thin_scene.ok()) << thin_scene.message;

    CollisionQuery fat_query;
    CollisionQuery thin_query;
    ASSERT_TRUE(fat_query.initialize(std::move(fat_scene.value), fat).ok());
    ASSERT_TRUE(thin_query.initialize(std::move(thin_scene.value), thin).ok());

    const JointPosition poses[] = {
        midRangePose(),
        JointPosition{2.28517646, 1.42961299, -2.49365042, 1.09394666, -0.15733236, -1.56964306},
        JointPosition{},
    };

    bool saw_env = false;
    for (const auto &q : poses)
    {
        fat_query.resetHysteresis();
        thin_query.resetHysteresis();
        std::vector<ContactRow> fat_rows;
        std::vector<ContactRow> thin_rows;
        ASSERT_TRUE(fat_query.query(q, fat_rows).ok());
        ASSERT_TRUE(thin_query.query(q, thin_rows).ok());
        for (const auto &fr : fat_rows)
        {
            const auto it = std::find_if(thin_rows.begin(), thin_rows.end(),
                                         [&](const ContactRow &t) { return t.pair_key == fr.pair_key; });
            if (it == thin_rows.end())
            {
                continue;
            }
            if (fr.is_self_collision)
            {
                EXPECT_NEAR(fr.h, it->h, 1e-9) << fr.pair_key;
            }
            else
            {
                EXPECT_NEAR(fr.h, it->h - 0.020, 1e-9) << fr.pair_key;
                saw_env = true;
            }
        }
    }
    EXPECT_TRUE(saw_env);
}

TEST_F(CollisionSceneTest, CloneProducesIndependentScene)
{
    auto a = SceneLoader::load(scene_dir_, 1u);
    auto b = SceneLoader::clone(scene_dir_, 2u);
    ASSERT_TRUE(a.ok()) << a.message;
    ASSERT_TRUE(b.ok()) << b.message;
    EXPECT_NE(a.value.robot.get(), b.value.robot.get());
    EXPECT_EQ(a.value.num_static_pieces, b.value.num_static_pieces);
    EXPECT_EQ(a.value.flange_tools.size(), b.value.flange_tools.size());
}

TEST(SceneLoaderResolve, ExplicitPathAndJoin)
{
    const auto explicit_dir = SceneLoader::resolveSceneDir("/tmp/cell");
    EXPECT_NE(explicit_dir.find("cell"), std::string::npos);
    const auto joined = SceneLoader::sceneDirForCell("/tmp/assets", "machine_x");
    EXPECT_NE(joined.find("machine_x"), std::string::npos);
    EXPECT_EQ(SceneLoader::resolveSceneDir("", "/tmp/assets", "machine_x"), joined);
}

TEST(SceneLoaderResolve, SiteConfigJsonInWorkingTree)
{
    // The site file is found by walking up from the working directory, so a
    // temporary tree with its own config/scene.json must be picked up.
    namespace fs = std::filesystem;
    const fs::path tmp = fs::temp_directory_path() / "microi_mpc_site_walk";
    fs::remove_all(tmp);
    fs::create_directories(tmp / "config");
    {
        std::ofstream out(tmp / "config" / "scene.json");
        ASSERT_TRUE(out) << tmp;
        out << R"({"assets_root":"/tmp/mim_assets","cell_id":"machine_site_test"})";
    }

    const fs::path old = fs::current_path();
    fs::current_path(tmp);
    const auto cfg = SceneLoader::loadSiteConfig();
    const std::string resolved = SceneLoader::resolveSceneDir();
    fs::current_path(old);
    fs::remove_all(tmp);

    EXPECT_EQ(cfg.cell_id, "machine_site_test");
    EXPECT_NE(cfg.assets_root.find("mim_assets"), std::string::npos);
    EXPECT_NE(resolved.find("machine_site_test"), std::string::npos);
}

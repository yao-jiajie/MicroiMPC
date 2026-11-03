#include "microi_mpc/collision/collision_query.h"

#include <mora/collision/collision_checker.h>
#include <mora/collision/collision_types.h>
#include <mora/env_objects/object_group.h>

#include <algorithm>
#include <cmath>
#include <iterator>
#include <functional>
#include <optional>

#include "microi_mpc/constants.h"

namespace microi_mpc::collision
{
    namespace
    {

        mora::JointArray toJointArray(const JointPosition &q_rad, size_t dof)
        {
            mora::JointArray q(static_cast<Eigen::Index>(dof));
            for (size_t i = 0; i < dof; ++i)
            {
                q[static_cast<Eigen::Index>(i)] = q_rad[i];
            }
            return q;
        }

        mora::JointArray toJointArrayBlock(const JointPosition &q_rad, size_t offset, size_t dof)
        {
            mora::JointArray q(static_cast<Eigen::Index>(dof));
            for (size_t i = 0; i < dof; ++i)
            {
                q[static_cast<Eigen::Index>(i)] = q_rad[offset + i];
            }
            return q;
        }

        std::string makePairKey(const std::string &a, const std::string &b)
        {
            return a <= b ? a + "|" + b : b + "|" + a;
        }

    }  // namespace

    Result<void> CollisionQuery::initialize(Scene scene) { return initialize(std::move(scene), Config{}); }

    Result<void> CollisionQuery::initialize(Scene scene, const Config &config)
    {
        if (!scene.robot || !scene.env)
        {
            return Result<void>::failure(ErrorCode::kInvalidArgument, "Scene missing robot or env");
        }
        if (config.activation_distance_m <= 0.0 || config.safe_distance_m < 0.0)
        {
            return Result<void>::failure(
                ErrorCode::kInvalidArgument,
                "invalid CollisionQuery::Config distances: need activation_distance_m > 0 (got " +
                    std::to_string(config.activation_distance_m) + ") and safe_distance_m >= 0 (got " +
                    std::to_string(config.safe_distance_m) + ")");
        }
        if (config.max_rows <= 0 || config.max_rows_per_group <= 0)
        {
            return Result<void>::failure(ErrorCode::kInvalidArgument,
                                         "invalid CollisionQuery::Config row limits: need max_rows > 0 (got " +
                                             std::to_string(config.max_rows) + ") and max_rows_per_group > 0 (got " +
                                             std::to_string(config.max_rows_per_group) + ")");
        }
        const bool drives_all_arms = scene.drives_all_arms && scene.robots.size() > 1u;
        std::vector<size_t> robot_offsets;
        size_t total_dof = 0;
        for (const auto &arm : scene.robots)
        {
            robot_offsets.push_back(total_dof);
            const size_t arm_dof = arm ? arm->GetDOF() : 0;
            if (arm_dof == 0 || arm_dof > constants::kMaxAxes)
            {
                return Result<void>::failure(ErrorCode::kModelError, "unsupported arm DOF: " + std::to_string(arm_dof) +
                                                                         " (supported 1.." +
                                                                         std::to_string(constants::kMaxAxes) + ")");
            }
            total_dof += arm_dof;
        }
        robot_offsets.push_back(total_dof);
        const size_t dof = drives_all_arms ? total_dof : scene.robot->GetDOF();
        if (dof == 0 || dof > constants::kMaxAxes)
        {
            return Result<void>::failure(ErrorCode::kModelError, "unsupported robot DOF: " + std::to_string(dof) +
                                                                     " (supported 1.." +
                                                                     std::to_string(constants::kMaxAxes) + ")");
        }

        tool_slot_by_name_.clear();
        for (size_t i = 0; i < scene.flange_tools.size(); ++i)
        {
            // Tools are robot mountables now: contacts can carry the group
            // name or one of its child pieces, so register both.
            tool_slot_by_name_[scene.flange_tools[i].object->GetName()] = static_cast<int>(i);
            for (const auto &child : scene.flange_tools[i].object->GetAllObjects())
            {
                tool_slot_by_name_[child->GetName()] = static_cast<int>(i);
            }
        }

        scene_ = std::move(scene);
        reuse_kinematics_ = prepared_pose_valid_ = jacobian_pose_valid_ = prepared_for_query_ = false;
        prepared_link_poses_.clear();
        prepared_external_poses_.clear();
        object_sides_.clear();
        const size_t mapped_robots = drives_all_arms ? scene_.robots.size() : 1u;
        for (size_t r = 0; r < mapped_robots; ++r)
        {
            const auto& robot = drives_all_arms ? scene_.robots[r] : scene_.robot;
            for (const auto& object : robot->GetAllColObjectsSharedPtr())
                if (const auto link = robot->GetLinkIndexFromObject(object.get()))
                {
                    ContactSide side;
                    side.robot = static_cast<int>(r);
                    side.link = static_cast<int>(*link);
                    const std::function<void(const mora::ObjectsBaseSharedPtr&)> remember =
                        [&](const mora::ObjectsBaseSharedPtr& item) {
                            object_sides_.emplace(item.get(), side);
                            if (const auto group = std::dynamic_pointer_cast<mora::ObjectGroup>(item))
                                for (const auto& child : group->GetAllObjects()) remember(child);
                        };
                    remember(object);
                }
        }
        ++geometry_revision_;
        full_geometry_stamp_.valid=false;
        self_query_.reset();
        query_counts_ = {};
        motion_frame_ = {};
        external_q_.clear();
        external_v_.clear();
        config_ = config;
        dof_ = dof;
        drives_all_arms_ = drives_all_arms;
        robot_offsets_ = std::move(robot_offsets);
        const size_t group_slots = dof + 1 + scene_.flange_tools.size();
        by_group_.assign(group_slots, {});
        sticky_by_group_.assign(group_slots, std::string{});
        jacobian_cache_.clear();
        jacobian_cache_.resize(scene_.robots.size());
        for (size_t r = 0; r < scene_.robots.size(); ++r)
            jacobian_cache_[r].resize(scene_.robots[r]->GetDOF() + 1);
        initialized_ = true;
        return Result<void>::success();
    }

    Result<void> CollisionQuery::ensureInitialized() const
    {
        if (!initialized_)
        {
            return Result<void>::failure(ErrorCode::kSessionNotReady,
                                         "CollisionQuery not initialized: call initialize() first");
        }
        return Result<void>::success();
    }

    Result<int> CollisionQuery::applyDynamicFrame(const DynamicObstacleFrame &frame) noexcept
    {
        if (auto ok = ensureInitialized(); !ok)
        {
            return Result<int>::failure(ok.code, ok.message);
        }
        int applied = 0;
        if (frame.size > kMaxDynamicObstacles)
            return Result<int>::failure(ErrorCode::kInvalidArgument, "dynamic frame too large");
        for (size_t i = 0; i < frame.size; ++i)
            if (!frame.poses[i].linear_velocity_world.allFinite() ||
                !frame.poses[i].angular_velocity_world.allFinite())
                return Result<int>::failure(ErrorCode::kInvalidArgument, "nonfinite obstacle twist");
        motion_frame_ = frame;
        for (std::size_t i = 0; i < frame.size; ++i)
        {
            const auto it = scene_.dynamic_devices.find(frame.poses[i].device_id);
            if (it == scene_.dynamic_devices.end())
            {
                continue;  // mailbox validation already rejects unknown ids
            }
            it->second->SetTransform(frame.poses[i].tf_world_obstacle);
            ++applied;
        }
        if(applied>0){++geometry_revision_;full_geometry_stamp_.valid=false;}
        return Result<int>::success(applied);
    }

    Result<void> CollisionQuery::addDynamicObject(const std::string &id,
                                                  const std::shared_ptr<mora::ObjectsBase> &object, const mora::SE3 &tf)
    {
        if (scene_.dynamic_devices.count(id) != 0)
        {
            return Result<void>::failure(ErrorCode::kInvalidArgument, "dynamic obstacle id already registered: " + id);
        }
        object->SetName(id);
        object->SetCollisionObjectType(mora::CollisionObjectType::kEnv);
        auto group = std::make_shared<mora::ObjectGroup>();
        group->SetName("dyn/" + id);
        if (!group->AddObject(object, mora::SE3::Identity(), /*rename=*/false))
        {
            return Result<void>::failure(ErrorCode::kModelError, "ObjectGroup rejected dynamic object " + id);
        }
        group->SetTransform(tf);
        if (!scene_.env->AddObject(group))
        {
            return Result<void>::failure(ErrorCode::kModelError, "PlanEnvironment rejected dynamic object " + id);
        }
        scene_.dynamic_devices[id] = group;
        scene_.dynamic_device_ids.push_back(id);
        ++geometry_revision_;
        full_geometry_stamp_.valid=false;
        return Result<void>::success();
    }

    Result<void> CollisionQuery::addDynamicBox(const std::string &id, const Eigen::Vector3d &side, const mora::SE3 &tf)
    {
        if (auto ok = ensureInitialized(); !ok)
        {
            return ok;
        }
        if (id.empty())
        {
            return Result<void>::failure(ErrorCode::kInvalidArgument, "dynamic obstacle id must not be empty");
        }
        if (!(side.minCoeff() > 0.0) || !side.allFinite())
        {
            return Result<void>::failure(ErrorCode::kInvalidArgument, "box side must be finite and positive");
        }
        auto obj = std::make_shared<mora::BoxObject>(mora::Vector3(side.x(), side.y(), side.z()), tf);
        return addDynamicObject(id, obj, tf);
    }

    Result<void> CollisionQuery::addDynamicSphere(const std::string &id, double radius, const mora::SE3 &tf)
    {
        if (auto ok = ensureInitialized(); !ok)
        {
            return ok;
        }
        if (id.empty())
        {
            return Result<void>::failure(ErrorCode::kInvalidArgument, "dynamic obstacle id must not be empty");
        }
        if (!(radius > 0.0) || !std::isfinite(radius))
        {
            return Result<void>::failure(ErrorCode::kInvalidArgument, "sphere radius must be finite and positive");
        }
        auto obj = std::make_shared<mora::SphereObject>(radius, tf);
        return addDynamicObject(id, obj, tf);
    }

    Result<void> CollisionQuery::setJointPosition(const JointPosition &q_model_rad)
    {
        if (auto ok = ensureInitialized(); !ok)
        {
            return ok;
        }
        if (drives_all_arms_)
        {
            size_t offset = 0;
            for (const auto &arm : scene_.robots)
            {
                auto &robot = *arm;
                const size_t arm_dof = robot.GetDOF();
                robot.SetJointPosition(toJointArrayBlock(q_model_rad, offset, arm_dof));
                offset += arm_dof;
            }
            return Result<void>::success();
        }
        auto &robot = *scene_.robot;
        const size_t dof = robot.GetDOF();
        const mora::JointArray q = toJointArray(q_model_rad, dof);
        if (reuse_kinematics_)
        {
            for (size_t j = 0; j < dof; ++j)
                if (!std::isfinite(q_model_rad[j]))
                    return Result<void>::failure(ErrorCode::kInvalidArgument, "nonfinite kinematics pose");
            prepared_pose_valid_ = false;
            // MORA accepts populated pose vectors as precomputed transforms.
            // Retain their allocation, but never submit a previous pose's frames.
            prepared_link_poses_.clear();
            prepared_external_poses_.clear();
            robot.SetJointPosition(q, prepared_link_poses_, prepared_external_poses_);
            prepared_pose_ = q_model_rad;
            prepared_base_ = robot.GetBaseTransform();
            prepared_user_ = robot.GetUserFrame();
            prepared_pose_valid_ = prepared_link_poses_.size() == dof + 1;
            prepared_for_query_ = true;
            prepareJacobianCache(q_model_rad);
            return Result<void>::success();
        }
        // Flange tools are mora::Mountable objects on the robot, so moving the
        // robot also moves them; no manual tool transform update here.
        robot.SetJointPosition(q);
        return Result<void>::success();
    }

    Result<void> CollisionQuery::enableKinematicsReuse(bool enabled)
    {
        if (auto ok = ensureInitialized(); !ok) return ok;
        if (enabled && (scene_.robots.size() != 1 || !scene_.flange_tools.empty() || drives_all_arms_))
            return Result<void>::failure(ErrorCode::kInvalidArgument, "kinematics reuse requires a bare single arm");
        if (enabled != reuse_kinematics_)
        {
            prepared_pose_valid_ = jacobian_pose_valid_ = prepared_for_query_ = false;
            for (auto& cache : jacobian_cache_) for (auto& item : cache) item.valid = false;
        }
        reuse_kinematics_ = enabled;
        return Result<void>::success();
    }

    bool CollisionQuery::preparedPoseMatches(const JointPosition& q) const
    {
        if (!reuse_kinematics_ || !prepared_pose_valid_) return false;
        for (size_t j = 0; j < dof_; ++j) if (q[j] != prepared_pose_[j]) return false;
        return prepared_base_.matrix().isApprox(scene_.robot->GetBaseTransform().matrix(), 0) &&
               prepared_user_.matrix().isApprox(scene_.robot->GetUserFrame().matrix(), 0);
    }

    void CollisionQuery::prepareJacobianCache(const JointPosition& q) const
    {
        bool matches = reuse_kinematics_ && jacobian_pose_valid_;
        for (size_t j = 0; j < dof_ && matches; ++j) matches = q[j] == jacobian_pose_[j];
        matches = matches && jacobian_base_.matrix().isApprox(scene_.robot->GetBaseTransform().matrix(), 0) &&
                  jacobian_user_.matrix().isApprox(scene_.robot->GetUserFrame().matrix(), 0);
        if (!matches)
        {
            for (auto& cache : jacobian_cache_) for (auto& item : cache) item.valid = false;
            jacobian_pose_ = q;
            jacobian_base_ = scene_.robot->GetBaseTransform();
            jacobian_user_ = scene_.robot->GetUserFrame();
            jacobian_pose_valid_ = reuse_kinematics_;
        }
    }

    Result<mora::SE3> CollisionQuery::linkPose(const JointPosition& q, int link) const
    {
        if (auto ok = ensureInitialized(); !ok) return Result<mora::SE3>::failure(ok.code, ok.message);
        if (scene_.robots.size() != 1 || link < 0 || static_cast<size_t>(link) > dof_)
            return Result<mora::SE3>::failure(ErrorCode::kInvalidArgument, "invalid single-arm link pose request");
        for (size_t j = 0; j < dof_; ++j)
            if (!std::isfinite(q[j])) return Result<mora::SE3>::failure(ErrorCode::kInvalidArgument, "nonfinite link pose");
        // The experiment uses identity frames. Retain SDK FK semantics for
        // other frames rather than assuming the pose-output frame convention.
        if (preparedPoseMatches(q) && prepared_base_.matrix().isApprox(mora::SE3::Identity().matrix(), 0) &&
            prepared_user_.matrix().isApprox(mora::SE3::Identity().matrix(), 0))
            return Result<mora::SE3>::success(prepared_link_poses_[link]);
        return Result<mora::SE3>::success(scene_.robot->ComputeFK(toJointArray(q, dof_), link));
    }

    Result<const mora::Jacobian*> CollisionQuery::worldOriginJacobian(const JointPosition& q, int link) const
    {
        if (auto ok = ensureInitialized(); !ok) return Result<const mora::Jacobian*>::failure(ok.code, ok.message);
        if (scene_.robots.size() != 1 || link < 0 || static_cast<size_t>(link) > dof_)
            return Result<const mora::Jacobian*>::failure(ErrorCode::kInvalidArgument, "invalid single-arm Jacobian request");
        for (size_t j = 0; j < dof_; ++j)
            if (!std::isfinite(q[j])) return Result<const mora::Jacobian*>::failure(ErrorCode::kInvalidArgument, "nonfinite Jacobian pose");
        prepareJacobianCache(q);
        auto& entry = jacobian_cache_[0][link];
        if (!entry.valid)
        {
            const mora::Vector3 zero = mora::Vector3::Zero();
            entry.at_world_origin = scene_.robot->ComputeJacobian(toJointArray(q, dof_), link, &zero);
            entry.valid = true;
        }
        return Result<const mora::Jacobian*>::success(&entry.at_world_origin);
    }

    Result<void> CollisionQuery::setExternalRobotJoints(std::size_t arm_index, const JointPosition &q_model_rad,
                                                      const JointPosition &velocity_model)
    {
        if (auto ok = ensureInitialized(); !ok)
        {
            return ok;
        }
        if (arm_index >= scene_.robots.size())
        {
            return Result<void>::failure(ErrorCode::kInvalidArgument,
                                         "external arm index " + std::to_string(arm_index) + " out of range for " +
                                             std::to_string(scene_.robots.size()) + " robots");
        }
        if (drives_all_arms_ || arm_index == scene_.controlled_arm_index)
        {
            return Result<void>::failure(
                ErrorCode::kInvalidArgument,
                "arm index " + std::to_string(arm_index) + " is the controlled arm; use setJointPosition()");
        }
        auto &robot = *scene_.robots[arm_index];
        for (size_t j = 0; j < robot.GetDOF(); ++j)
            if (!std::isfinite(q_model_rad[j]) || !std::isfinite(velocity_model[j]))
                return Result<void>::failure(ErrorCode::kInvalidArgument, "nonfinite external robot state");
        external_q_[arm_index] = q_model_rad;
        external_v_[arm_index] = velocity_model;
        robot.SetJointPosition(toJointArray(q_model_rad, robot.GetDOF()));
        ++geometry_revision_;
        full_geometry_stamp_.valid=false;
        return Result<void>::success();
    }

    int CollisionQuery::sideRank(const ContactSide &side) const noexcept
    {
        if (side.tool >= 0)
        {
            return kFlangeToolGroupBase + side.tool;
        }
        if (side.robot < 0 || side.link < 0 || static_cast<size_t>(side.robot) >= robot_offsets_.size() - 1)
        {
            return -1;
        }
        return static_cast<int>(robot_offsets_[static_cast<size_t>(side.robot)] + static_cast<size_t>(side.link));
    }

    size_t CollisionQuery::groupSlot(int group_id) const noexcept
    {
        if (group_id >= kFlangeToolGroupBase)
        {
            return dof_ + 1 + static_cast<size_t>(group_id - kFlangeToolGroupBase);
        }
        return static_cast<size_t>(group_id);
    }

    Result<int> CollisionQuery::query(const JointPosition &q_model_rad, std::vector<ContactRow> &out,
                                      bool update_hysteresis, QueryScope scope)
    {
        out.clear();
        coverage_truncated_ = false;
        if (scope == QueryScope::kSelfOnly && (scene_.robots.size()!=1 || !scene_.flange_tools.empty()))
            return Result<int>::failure(ErrorCode::kInvalidArgument,"self-only query index currently requires a bare single arm");

        const bool already_placed = prepared_for_query_ && preparedPoseMatches(q_model_rad) &&
            scene_.robot->GetCurrentJointPosition().isApprox(toJointArray(q_model_rad, dof_), 0);
        prepared_for_query_ = false;
        if (!already_placed)
            if (auto placed = setJointPosition(q_model_rad); !placed.ok())
                return Result<int>::failure(placed.code, placed.message);
        // A prepared pose is consumed by one query. A subsequent query still
        // refreshes MORA's collision-update flags even at the same joints.
        prepared_for_query_ = false;
        mora::CollisionConfig cfg;
        cfg.calculate_collision = true;
        cfg.calculate_self_collision = config_.include_self_collision;
        cfg.calculate_distance = true;
        cfg.calculate_contacts = true;
        cfg.compute_distance_early_exit = false;  // must be false for CBF
        cfg.distance_threshold = config_.activation_distance_m;
        cfg.self_distance_threshold = config_.self_activation_distance_m;

        if (scope == QueryScope::kSelfOnly)
        {
            ++query_counts_.self_only;
            if (!self_query_)
            {
                self_query_ = std::make_unique<mora::CollisionChecker>();
                for (const auto& robot : scene_.robots)
                    self_query_->RegisterObjects(robot->GetAllColObjectsSharedPtr());
            }
            self_query_->Update();
            self_query_->DetectCollision(cfg);
        }
        else
        {
            if (self_query_)
            {
                // MORA consumes object update flags in each checker. A
                // preceding self-only query can leave the environment index
                // stale even at an unchanged pose. Re-register the robot
                // objects before returning to the original index.
                self_query_.reset();
                auto checker = scene_.env->GetCollisionChecker();
                for (const auto& robot : scene_.robots)
                {
                    const auto objects = robot->GetAllColObjectsSharedPtr();
                    checker->UnregisterObjects(objects);
                    checker->RegisterObjects(objects);
                }
            }
            ++query_counts_.full_scene;
            scene_.env->DetectCollision(cfg);
        }
        const auto &result = scope == QueryScope::kSelfOnly ? self_query_->GetDetailResult()
                                                           : scene_.env->GetCollisionChecker()->GetDetailResult();

        candidates_.clear();
        for (const auto &contact : result.contacts)
        {
            if (contact.obj_0 == nullptr || contact.obj_1 == nullptr)
            {
                continue;
            }
            const std::string name[2] = {
                contact.object_name_0.empty() ? contact.obj_0->GetName() : contact.object_name_0,
                contact.object_name_1.empty() ? contact.obj_1->GetName() : contact.object_name_1};

            // Side classification: a side is "moving" if it belongs to a robot
            // (link or flange tool). In drive-all mode every arm is a moving
            // block of the one system; otherwise only the controlled arm is,
            // and the others are environment geometry.
            ContactSide sides[2];
            for (int s = 0; s < 2; ++s)
            {
                const auto *obj = (s == 0) ? contact.obj_0 : contact.obj_1;
                if (reuse_kinematics_)
                    if (const auto cached = object_sides_.find(obj); cached != object_sides_.end())
                    {
                        sides[s] = cached->second;
                        continue;
                    }
                const size_t robot_count = drives_all_arms_ ? scene_.robots.size() : 1u;
                for (size_t r = 0; r < robot_count; ++r)
                {
                    const auto &candidate_robot = drives_all_arms_ ? scene_.robots[r] : scene_.robot;
                    if (auto index = candidate_robot->GetLinkIndexFromObject(const_cast<mora::ObjectsBase *>(obj)))
                    {
                        sides[s].robot = static_cast<int>(r);
                        sides[s].link = static_cast<int>(*index);
                        break;
                    }
                }
                if (sides[s].robot < 0)
                {
                    if (const auto it = tool_slot_by_name_.find(name[s]); it != tool_slot_by_name_.end())
                    {
                        sides[s].tool = it->second;
                        sides[s].robot =
                            static_cast<int>(scene_.flange_tools[static_cast<size_t>(it->second)].arm_index);
                    }
                }
            }
            if (!sides[0].isRobot() && !sides[1].isRobot())
            {
                continue;  // environment<->environment
            }

            // Tools are rigidly bolted to their flange: same-arm tool<->link and
            // tool<->tool distances do not change with q, so they are not
            // barriers. Cross-arm tool contacts are real.
            if (sides[0].robot == sides[1].robot && (sides[0].tool >= 0 || sides[1].tool >= 0))
            {
                continue;
            }
            const bool self_collision = sides[0].isRobot() && sides[1].isRobot() && sides[0].robot == sides[1].robot;
            if (scope == QueryScope::kSelfOnly && !self_collision) continue;
            if (self_collision && !config_.include_self_collision)
            {
                continue;
            }

            // Primary side: the distal link for same-arm self pairs (richer
            // Jacobian), otherwise the side with the larger axis rank (tools
            // rank by their own slot).
            int side = sides[0].isRobot() ? 0 : 1;
            if (sides[0].isRobot() && sides[1].isRobot())
            {
                side = (sideRank(sides[0]) >= sideRank(sides[1])) ? 0 : 1;
            }
            const int other = 1 - side;

            // mora::Contact::normal is (p0 - p1) / min_distance, which is the unit
            // separating direction for obj_0 in both regimes: dividing by a
            // negative min_distance flips the penetrating witness pair, whose
            // offset points the other way. Recomputing from the raw witness points
            // would invert the recovery direction whenever h < 0.
            mora::Vector3 normal = contact.normal;
            if (side == 1)
            {
                normal = -normal;
            }
            const double nrm = normal.norm();
            if (!std::isfinite(nrm) || nrm < 1e-9)
            {
                if (!update_hysteresis)
                    return Result<int>::failure(ErrorCode::kModelError, "unusable predicted contact normal");
                // Degenerate witness (coincident points); no usable gradient.
                continue;
            }

            ContactRow row;
            row.is_self_collision = self_collision;
            row.h = contact.min_distance - config_.deductedSafeDistanceM(self_collision);
            row.point_world = contact.nearest_point[static_cast<size_t>(side)];
            row.point_world_other = contact.nearest_point[static_cast<size_t>(other)];
            row.normal_world = normal / nrm;
            // Only non-controlled motion belongs in the explicit time derivative.
            for (int s = 0; s < 2; ++s)
            {
                if (sides[s].isRobot()) continue;
                const auto* obj = s == 0 ? contact.obj_0 : contact.obj_1;
                const auto& point = contact.nearest_point[static_cast<size_t>(s)];
                mora::Vector3 velocity = mora::Vector3::Zero();
                for (size_t m = 0; m < motion_frame_.size; ++m)
                {
                    const auto& motion = motion_frame_.poses[m];
                    const auto group = scene_.dynamic_devices.find(motion.device_id);
                    if (group == scene_.dynamic_devices.end()) continue;
                    bool matches = group->second.get() == obj;
                    for (const auto& child : group->second->GetAllObjects())
                        matches = matches || child.get() == obj;
                    if (matches)
                        velocity += motion.linear_velocity_world + motion.angular_velocity_world.cross(
                            point - motion.tf_world_obstacle.translation());
                }
                if (!drives_all_arms_)
                    for (const auto& state : external_q_)
                    {
                        auto& robot = *scene_.robots[state.first];
                        auto link = robot.GetLinkIndexFromObject(const_cast<mora::ObjectsBase*>(obj));
                        if (!link)
                            for (const auto& tool : scene_.external_flange_tools)
                            {
                                if (tool.arm_index != state.first || tool.mount_link_index < 0) continue;
                                bool matches = tool.object.get() == obj;
                                for (const auto& child : tool.object->GetAllObjects())
                                    matches = matches || child.get() == obj;
                                if (matches)
                                {
                                    link = static_cast<size_t>(tool.mount_link_index);
                                    break;
                                }
                            }
                        if (!link) continue;
                        const auto jac = robot.ComputeJacobian(toJointArray(state.second, robot.GetDOF()), *link, &point);
                        mora::Vector3 local = mora::Vector3::Zero();
                        for (size_t j = 0; j < robot.GetDOF(); ++j)
                            local += jac.block<3, 1>(3, j) * external_v_.at(state.first)[j];
                        velocity += robot.GetBaseTransform().linear() * local;
                    }
                row.external_h_dot_m_s += (s == side ? 1.0 : -1.0) * row.normal_world.dot(velocity);
            }
            row.side[0] = sides[side];
            row.side[1] = sides[other];
            row.jacobian_link = sides[side].tool >= 0
                                    ? scene_.flange_tools[static_cast<size_t>(sides[side].tool)].mount_link_index
                                    : sides[side].link;
            row.group_id = sideRank(sides[side]);
            if (row.jacobian_link < 0 || row.group_id < 0 ||
                static_cast<size_t>(row.group_id) >= static_cast<size_t>(dof_) + 1 + scene_.flange_tools.size())
            {
                continue;
            }

            Candidate candidate;
            candidate.row = std::move(row);
            candidate.distance = contact.min_distance;
            candidate.name_moving = name[side];
            candidate.name_other = name[other];
            candidates_.push_back(std::move(candidate));
        }

        std::sort(candidates_.begin(), candidates_.end(),
                  [](const Candidate &a, const Candidate &b) { return a.distance < b.distance; });

        // Per-group quota with witness hysteresis: the pair chosen last cycle keeps
        // the first slot unless a new pair beats it by witness_hysteresis_m. The
        // group identifies the moving side, so the other object's name is the
        // stable pair id within it.
        for (auto &group : by_group_)
        {
            group.clear();
        }
        for (auto &c : candidates_)
        {
            by_group_[groupSlot(c.row.group_id)].push_back(std::move(c));
        }

        selected_.clear();
        for (size_t slot = 0; slot < by_group_.size(); ++slot)
        {
            auto &list = by_group_[slot];
            if (list.empty())
            {
                continue;
            }
            if (update_hysteresis && !sticky_by_group_[slot].empty())
            {
                const std::string &sticky = sticky_by_group_[slot];
                const auto it =
                    std::find_if(list.begin(), list.end(), [&](const Candidate &c) { return c.name_other == sticky; });
                if (it != list.end() && it->distance <= list.front().distance + config_.witness_hysteresis_m)
                {
                    std::rotate(list.begin(), it, it + 1);
                }
            }

            const size_t take = std::min(static_cast<size_t>(config_.max_rows_per_group), list.size());
            coverage_truncated_ |= take < list.size();
            if (update_hysteresis) sticky_by_group_[slot] = list.front().name_other;
            selected_.insert(selected_.end(), std::make_move_iterator(list.begin()),
                             std::make_move_iterator(list.begin() + static_cast<long>(take)));
        }

        std::sort(selected_.begin(), selected_.end(),
                  [](const Candidate &a, const Candidate &b) { return a.distance < b.distance; });
        if (selected_.size() > static_cast<size_t>(config_.max_rows))
        {
            coverage_truncated_ = true;
            selected_.resize(static_cast<size_t>(config_.max_rows));
        }

        out.reserve(selected_.size());
        for (auto &c : selected_)
        {
            c.row.pair_key = makePairKey(c.name_moving, c.name_other);
            out.push_back(std::move(c.row));
        }
        return Result<int>::success(static_cast<int>(out.size()));
    }

    Result<int> CollisionQuery::toJointGradients(const JointPosition &q_model_rad, const std::vector<ContactRow> &rows,
                                                 std::vector<cbf::CbfRow> &out) const
    {
        if (auto ok = ensureInitialized(); !ok)
        {
            return Result<int>::failure(ok.code, ok.message);
        }

        out.clear();
        out.reserve(rows.size());
        prepareJacobianCache(q_model_rad);

        for (const auto &row : rows)
        {
            cbf::CbfRow cbf;
            cbf.h = row.h;
            cbf.external_h_dot_m_s = row.external_h_dot_m_s;
            cbf.pair_key = row.pair_key;
            cbf.link_index = row.group_id;
            cbf.is_self_collision = row.is_self_collision;
            cbf.linearization_step = 0;

            // grad_q h = +n^T J(side 0) - n^T J(side 1), with the normal
            // oriented for side 0 and each Jacobian taken at that side's
            // witness. Environment sides contribute nothing; in the
            // per-instance mode the non-controlled arm IS an environment side,
            // so its window-stale motion is intentionally not modelled.
            for (int s = 0; s < 2; ++s)
            {
                const ContactSide &contact_side = row.side[s];
                if (!contact_side.isRobot() || static_cast<size_t>(contact_side.robot) >= scene_.robots.size())
                {
                    continue;
                }
                auto &robot = *scene_.robots[static_cast<size_t>(contact_side.robot)];
                const size_t arm_dof = robot.GetDOF();
                const size_t block = robot_offsets_[static_cast<size_t>(contact_side.robot)];
                int link = contact_side.link;
                if (contact_side.tool >= 0)
                {
                    link = scene_.flange_tools[static_cast<size_t>(contact_side.tool)].mount_link_index;
                }
                if (link < 0 || static_cast<size_t>(link) > arm_dof)
                {
                    continue;
                }
                const mora::Vector3 ref = (s == 0) ? row.point_world : row.point_world_other;
                auto& cached = jacobian_cache_[static_cast<size_t>(contact_side.robot)][link];
                if (!cached.valid)
                {
                    const auto q = toJointArrayBlock(q_model_rad, block, arm_dof);
                    const mora::Vector3 world_origin = mora::Vector3::Zero();
                    cached.at_world_origin = robot.ComputeJacobian(q, link, &world_origin);
                    cached.valid = true;
                }
                // MORA returns the Jacobian in the robot base frame; the
                // normal is world-frame, so rotate it into that base.
                const auto rotation = robot.GetBaseTransform().linear().transpose().eval();
                const mora::Vector3 n_base = rotation * row.normal_world;
                const mora::Vector3 displacement = robot.GetBaseTransform().linear() * ref;
                const double sign = (s == 0) ? 1.0 : -1.0;
                for (size_t j = 0; j < arm_dof; ++j)
                {
                    // MORA rotates the supplied reference point by the base
                    // rotation in its affine point-shift convention. Compare
                    // against direct SDK calls for translated/rotated bases.
                    const auto& jac = cached.at_world_origin;
                    const mora::Vector3 linear = jac.block<3, 1>(3, j) + jac.block<3, 1>(0, j).cross(displacement);
                    cbf.grad[block + j] += sign * n_base.dot(linear);
                }
            }

            double grad_sq = 0.0;
            for (size_t j = 0; j < dof_; ++j)
            {
                grad_sq += cbf.grad[j] * cbf.grad[j];
            }
            cbf.active = std::sqrt(grad_sq) >= config_.min_gradient_norm;
            out.push_back(cbf);
        }

        return Result<int>::success(static_cast<int>(out.size()));
    }

    Result<int> CollisionQuery::queryCbfRows(const JointPosition &q_model_rad, std::vector<cbf::CbfRow> &out,
                                             bool update_hysteresis, QueryScope scope)
    {
        if(full_geometry_stamps_enabled_ && scope==QueryScope::kAll)
        {
            ++full_geometry_stamp_.sequence;
            full_geometry_stamp_.valid=false;
        }
        if (auto n = query(q_model_rad, contact_scratch_, update_hysteresis, scope); !n.ok())
        {
            return n;
        }
        auto converted=toJointGradients(q_model_rad, contact_scratch_, out);
        if(full_geometry_stamps_enabled_ && scope==QueryScope::kAll && converted)
        {
            auto& stamp=full_geometry_stamp_;
            stamp.pose=q_model_rad;stamp.revision=geometry_revision_;
            stamp.minimum_h=stamp.inactive_minimum_h=std::numeric_limits<double>::infinity();
            stamp.complete=!coverage_truncated_;stamp.finite=true;
            for(const auto& row:out)
            {
                stamp.minimum_h=std::min(stamp.minimum_h,row.h);
                if(!row.active)stamp.inactive_minimum_h=std::min(stamp.inactive_minimum_h,row.h);
                stamp.finite&=std::isfinite(row.h);
                for(std::size_t j=0;j<dof_;++j)stamp.finite&=std::isfinite(row.grad[j]);
            }
            stamp.valid=!update_hysteresis;
        }
        return converted;
    }

    bool CollisionQuery::hasExternalMotion() const noexcept
    {
        for (size_t i=0;i<motion_frame_.size;++i)
            if (motion_frame_.poses[i].linear_velocity_world.squaredNorm()>0 ||
                motion_frame_.poses[i].angular_velocity_world.squaredNorm()>0) return true;
        for (const auto& velocity:external_v_)
            if (jointMaxAbsValue(velocity.second)>0) return true;
        return false;
    }

}  // namespace microi_mpc::collision

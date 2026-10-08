#include "microi_mpc/collision/collision_query.h"

#include <mora/collision/collision_checker.h>
#include <mora/collision/collision_types.h>
#include <mora/env_objects/object_group.h>

#include <algorithm>
#include <cmath>
#include <iterator>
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
        // Flange tools are mora::Mountable objects on the robot, so moving the
        // robot also moves them; no manual tool transform update here.
        robot.SetJointPosition(q);
        return Result<void>::success();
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

    Result<int> CollisionQuery::query(const JointPosition &q_model_rad, std::vector<ContactRow> &out)
    {
        out.clear();

        if (auto placed = setJointPosition(q_model_rad); !placed.ok())
        {
            return Result<int>::failure(placed.code, placed.message);
        }
        mora::CollisionConfig cfg;
        cfg.calculate_collision = true;
        cfg.calculate_self_collision = config_.include_self_collision;
        cfg.calculate_distance = true;
        cfg.calculate_contacts = true;
        cfg.compute_distance_early_exit = false;  // must be false for CBF
        cfg.distance_threshold = config_.activation_distance_m;
        cfg.self_distance_threshold = config_.self_activation_distance_m;

        scene_.env->DetectCollision(cfg);
        const auto &result = scene_.env->GetCollisionChecker()->GetDetailResult();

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
            if (!sticky_by_group_[slot].empty())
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
            sticky_by_group_[slot] = list.front().name_other;
            selected_.insert(selected_.end(), std::make_move_iterator(list.begin()),
                             std::make_move_iterator(list.begin() + static_cast<long>(take)));
        }

        std::sort(selected_.begin(), selected_.end(),
                  [](const Candidate &a, const Candidate &b) { return a.distance < b.distance; });
        if (selected_.size() > static_cast<size_t>(config_.max_rows))
        {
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
                const mora::JointArray q = toJointArrayBlock(q_model_rad, block, arm_dof);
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
                const mora::Jacobian jac = robot.ComputeJacobian(q, link, &ref);
                // MORA returns the Jacobian in the robot base frame; the
                // normal is world-frame, so rotate it into that base.
                const mora::Vector3 n_base = robot.GetBaseTransform().linear().transpose() * row.normal_world;
                const double sign = (s == 0) ? 1.0 : -1.0;
                for (size_t j = 0; j < arm_dof; ++j)
                {
                    // Bottom three rows are the linear velocity Jacobian.
                    cbf.grad[block + j] += sign * n_base.dot(jac.block<3, 1>(3, static_cast<Eigen::Index>(j)));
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

    Result<int> CollisionQuery::queryCbfRows(const JointPosition &q_model_rad, std::vector<cbf::CbfRow> &out)
    {
        if (auto n = query(q_model_rad, contact_scratch_); !n.ok())
        {
            return n;
        }
        return toJointGradients(q_model_rad, contact_scratch_, out);
    }

}  // namespace microi_mpc::collision

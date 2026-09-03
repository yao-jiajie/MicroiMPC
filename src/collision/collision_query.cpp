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
        const size_t dof = scene.robot->GetDOF();
        if (dof == 0 || dof > constants::kNumArmAxes)
        {
            return Result<void>::failure(ErrorCode::kModelError, "unsupported robot DOF: " + std::to_string(dof) +
                                                                     " (supported 1.." +
                                                                     std::to_string(constants::kNumArmAxes) + ")");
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
        config_ = config;
        dof_ = dof;
        const size_t group_slots = dof + 1 + scene_.flange_tools.size();
        by_group_.assign(group_slots, {});
        sticky_by_group_.assign(group_slots, std::string{});
        initialized_ = true;
        return Result<void>::success();
    }

    Result<int> CollisionQuery::applyDynamicFrame(const DynamicObstacleFrame &frame) noexcept
    {
        if (!initialized_)
        {
            return Result<int>::failure(ErrorCode::kSessionNotReady,
                                        "CollisionQuery not initialized: call initialize() first");
        }
        int applied = 0;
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

    Result<void> CollisionQuery::addDynamicObject(const std::string& id,
                                                 const std::shared_ptr<mora::ObjectsBase>& object,
                                                 const mora::SE3& tf)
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

    Result<void> CollisionQuery::addDynamicBox(const std::string& id, const Eigen::Vector3d& side, const mora::SE3& tf)
    {
        if (!initialized_)
        {
            return Result<void>::failure(ErrorCode::kSessionNotReady,
                                         "CollisionQuery not initialized: call initialize() first");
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

    Result<void> CollisionQuery::addDynamicSphere(const std::string& id, double radius, const mora::SE3& tf)
    {
        if (!initialized_)
        {
            return Result<void>::failure(ErrorCode::kSessionNotReady,
                                         "CollisionQuery not initialized: call initialize() first");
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
        if (!initialized_)
        {
            return Result<void>::failure(ErrorCode::kSessionNotReady,
                                         "CollisionQuery not initialized: call initialize() first");
        }
        auto &robot = *scene_.robot;
        const size_t dof = robot.GetDOF();
        const mora::JointArray q = toJointArray(q_model_rad, dof);
        // Flange tools are mora::Mountable objects on the robot, so moving the
        // robot also moves them; no manual tool transform update here.
        robot.SetJointPosition(q);
        return Result<void>::success();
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
        auto &robot = *scene_.robot;
        const int dof = static_cast<int>(robot.GetDOF());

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

            // Side classification: a side is "moving" if it is a robot link or a
            // flange tool. Everything else is static world geometry.
            std::optional<unsigned> link[2] = {robot.GetLinkIndexFromObject(contact.obj_0),
                                               robot.GetLinkIndexFromObject(contact.obj_1)};
            int tool_slot[2] = {-1, -1};
            for (int s = 0; s < 2; ++s)
            {
                if (const auto it = tool_slot_by_name_.find(name[s]); it != tool_slot_by_name_.end())
                {
                    tool_slot[s] = it->second;
                }
            }
            const bool moving[2] = {link[0].has_value() || tool_slot[0] >= 0, link[1].has_value() || tool_slot[1] >= 0};

            // Tools are rigidly bolted to the flange: tool<->link and tool<->tool
            // distances do not change with q, so they are not barriers.
            if ((tool_slot[0] >= 0 && moving[1]) || (tool_slot[1] >= 0 && moving[0]))
            {
                continue;
            }
            if (moving[0] && moving[1] && !config_.include_self_collision)
            {
                continue;
            }
            if (!moving[0] && !moving[1])
            {
                continue;
            }

            // Pick the side whose motion the CBF row will constrain. For link<->link
            // self collision that is the distal link, which has the richer Jacobian.
            int side = moving[0] ? 0 : 1;
            if (moving[0] && moving[1])
            {
                if (!link[0].has_value() || !link[1].has_value())
                {
                    continue;
                }
                side = (*link[0] >= *link[1]) ? 0 : 1;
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
            row.is_self_collision = moving[other];
            row.h = contact.min_distance - config_.deductedSafeDistanceM(row.is_self_collision);
            row.point_world = contact.nearest_point[static_cast<size_t>(side)];
            row.normal_world = normal / nrm;
            row.jacobian_link = tool_slot[side] >= 0
                                    ? scene_.flange_tools[static_cast<size_t>(tool_slot[side])].mount_link_index
                                    : static_cast<int>(*link[side]);
            row.group_id = tool_slot[side] >= 0 ? kFlangeToolGroupBase + tool_slot[side] : row.jacobian_link;
            if (row.jacobian_link < 0 || row.jacobian_link > dof)
            {
                continue;
            }

            Candidate candidate;
            candidate.row = std::move(row);
            candidate.distance = contact.min_distance;
            candidate.name_moving = std::move(name[side]);
            candidate.name_other = std::move(name[other]);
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
        if (!initialized_)
        {
            return Result<int>::failure(ErrorCode::kSessionNotReady,
                                        "CollisionQuery not initialized: call initialize() first");
        }

        out.clear();
        out.reserve(rows.size());

        auto &robot = *scene_.robot;
        const size_t dof = robot.GetDOF();
        const mora::JointArray q = toJointArray(q_model_rad, dof);

        for (const auto &row : rows)
        {
            cbf::CbfRow cbf;
            cbf.h = row.h;
            cbf.link_index = row.group_id;
            cbf.is_self_collision = row.is_self_collision;
            cbf.linearization_step = 0;

            // Point Jacobian at the witness, then grad_q h = n^T J_v.
            const mora::Vector3 ref = row.point_world;
            const mora::Jacobian jac = robot.ComputeJacobian(q, row.jacobian_link, &ref);
            double grad_sq = 0.0;
            for (size_t j = 0; j < dof; ++j)
            {
                // Bottom three rows are the linear velocity Jacobian.
                cbf.grad[j] = row.normal_world.dot(jac.block<3, 1>(3, static_cast<Eigen::Index>(j)));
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

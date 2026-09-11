/*
 * microi_mpc - Configuration-space distance query for CBF rows
 *
 * Non-RT-safe: MORA DetectCollision allocates (a preallocated workspace is on
 * the MORA side, see docs/mora_todo.md). The query runs inside computeStep()
 * on the fast layer; keeping it there and cutting the allocations beats
 * forwarding (h, grad h) across a thread boundary (see docs/threads.md).
 *
 * Always uses compute_distance_early_exit = false so contacts are nearest pairs
 * within the activation distance, not an arbitrary first hit.
 *
 * Joint angles are MODEL space (URDF order, radians), not command space. When
 * the arm needs a command->model conversion, apply RobotModelAdapter first.
 */

#pragma once

#include <Eigen/Core>
#include <string>
#include <unordered_map>
#include <vector>

#include <mora/env_objects/box_object.h>
#include <mora/env_objects/sphere_object.h>

#include "microi_mpc/cbf/cbf_row.h"
#include "microi_mpc/collision/dynamic_obstacles.h"
#include "microi_mpc/collision/scene_loader.h"
#include "microi_mpc/constants.h"
#include "microi_mpc/error.h"
#include "microi_mpc/types.h"

namespace microi_mpc::collision
{

    /// Contacts are grouped per moving body before the top-k cut. Robot links use
    /// their link index; flange tools start above any possible link index so two
    /// tools on the same flange do not compete for one quota.
    constexpr int kFlangeToolGroupBase = 1000;

    /// One witness-based contact before projecting into joint space.
    struct ContactRow
    {
        /// MORA link index for ComputeJacobian (0 = base .. DOF = flange).
        int jacobian_link = -1;
        /// Bucketing key: link index, or kFlangeToolGroupBase + tool slot.
        int group_id = -1;
        double h = 0.0;  // signed_distance minus env or self air gap [m]
        /// Witness point on the moving body, world frame.
        Eigen::Vector3d point_world = Eigen::Vector3d::Zero();
        /// Unit direction that increases separation when the witness moves along
        /// it. Valid while penetrating too, where h < 0.
        Eigen::Vector3d normal_world = Eigen::Vector3d::Zero();
        /// Canonical "nameA|nameB" of the pair. Filled only for emitted rows
        /// (the query uses an interned per-group key while selecting).
        std::string pair_key;
        bool is_self_collision = false;
    };

    class CollisionQuery
    {
       public:
        struct Config
        {
            double activation_distance_m = 0.15;
            int max_rows = 12;
            /// Max kept contacts per group (after sorting by h ascending).
            int max_rows_per_group = 2;
            bool include_self_collision = true;
            double self_activation_distance_m = 0.05;
            /// Environment air gap [m]. Self-collision always uses
            /// constants::kSelfCollisionSafeDistanceM (1 mm).
            double safe_distance_m = 0.015;
            /// Air gap subtracted from signed distance when forming h.
            [[nodiscard]] double deductedSafeDistanceM(bool is_self_collision) const noexcept
            {
                return is_self_collision ? constants::kSelfCollisionSafeDistanceM : safe_distance_m;
            }
            /// New pair must be this much closer [m] before replacing a sticky pair.
            double witness_hysteresis_m = 0.0;
            /// Rows whose |grad h| falls below this [m/rad] are reported with
            /// active = false. Such a contact cannot be steered by the joints (the
            /// witness sits near a link's rotation axis), so enforcing it would
            /// only add a near-singular row to the QP.
            double min_gradient_norm = 1e-2;
        };

        CollisionQuery() = default;

        [[nodiscard]] bool initialized() const noexcept { return initialized_; }
        [[nodiscard]] const Config& config() const noexcept { return config_; }

        /// Take ownership of a Scene (robot + env + flange tools).
        [[nodiscard]] Result<void> initialize(Scene scene, const Config& config);
        /// Same with default Config.
        [[nodiscard]] Result<void> initialize(Scene scene);

        /// Move the robot and its flange tools to q without querying distances.
        /// Exposed so callers can inspect / visualize the same pose the query uses.
        [[nodiscard]] Result<void> setJointPosition(const JointPosition& q_model_rad);

        /// Exhaustive distance query at q (model-space radians).
        /// Returns number of ContactRows written to out (<= max_rows).
        [[nodiscard]] Result<int> query(const JointPosition& q_model_rad, std::vector<ContactRow>& out);

        /// Map ContactRows -> joint-space CBF rows via point Jacobians.
        [[nodiscard]] Result<int> toJointGradients(const JointPosition& q_model_rad,
                                                   const std::vector<ContactRow>& rows,
                                                   std::vector<cbf::CbfRow>& out) const;

        /// Convenience: query + toJointGradients.
        [[nodiscard]] Result<int> queryCbfRows(const JointPosition& q_model_rad, std::vector<cbf::CbfRow>& out);

        /// Drop witness hysteresis state (use when jumping to an unrelated pose).
        void resetHysteresis() noexcept
        {
            for (std::string& sticky : sticky_by_group_)
            {
                sticky.clear();
            }
        }

        [[nodiscard]] const Scene& scene() const noexcept { return scene_; }

        /// Apply one dynamic-obstacle frame: SetTransform on each registered
        /// device group. The next query sees the new poses. Unknown ids are
        /// skipped and counted; the hysteresis is left to the caller to reset
        /// (resetHysteresis), which the runtime does per applied frame.
        [[nodiscard]] Result<int> applyDynamicFrame(const DynamicObstacleFrame& frame) noexcept;

        /// Register a synthetic dynamic obstacle: a MORA box or sphere
        /// wrapped in its own ObjectGroup, so frames move it like any device.
        /// Must be called after initialize(); the id enters the frame registry
        /// and must appear in every subsequent frame exactly once.
        [[nodiscard]] Result<void> addDynamicBox(const std::string& id, const Eigen::Vector3d& side,
                                                 const mora::SE3& tf);
        [[nodiscard]] Result<void> addDynamicSphere(const std::string& id, double radius, const mora::SE3& tf);

       private:
        /// One place for the "call initialize() first" guard.
        [[nodiscard]] Result<void> ensureInitialized() const;

        Result<void> addDynamicObject(const std::string& id, const std::shared_ptr<mora::ObjectsBase>& object,
                                      const mora::SE3& tf);

        /// One sorted candidate contact plus the pair identity used for the
        /// per-group witness hysteresis. The two names are the raw object names
        /// of both sides; the moving side is fixed by the group, so the other
        /// side's name fully identifies the pair within it.
        struct Candidate
        {
            ContactRow row;
            double distance = 0.0;
            std::string name_moving;
            std::string name_other;
        };

        /// Scratch, sized at initialize() and reused every query so the fast
        /// layer does not allocate per window. group slots are link indices
        /// 0..dof plus kFlangeToolGroupBase + tool slot.
        std::vector<Candidate> candidates_;
        std::vector<Candidate> selected_;
        std::vector<std::vector<Candidate>> by_group_;
        std::vector<std::string> sticky_by_group_;
        std::vector<ContactRow> contact_scratch_;

        /// Index into the per-group arrays for a ContactRow::group_id.
        [[nodiscard]] size_t groupSlot(int group_id) const noexcept;

        Scene scene_{};
        /// Object name -> flange tool slot, built once at initialize().
        std::unordered_map<std::string, int> tool_slot_by_name_;
        Config config_{};
        size_t dof_ = 0;
        bool initialized_ = false;
    };

}  // namespace microi_mpc::collision

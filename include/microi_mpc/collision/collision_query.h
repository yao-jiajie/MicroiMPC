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

#include <mora/collision/collision_checker.h>
#include <mora/env_objects/box_object.h>
#include <mora/env_objects/sphere_object.h>

#include <Eigen/Core>
#include <limits>
#include <string>
#include <unordered_map>
#include <vector>

#include "microi_mpc/cbf/cbf_row.h"
#include "microi_mpc/collision/dynamic_obstacles.h"
#include "microi_mpc/collision/scene_loader.h"
#include "microi_mpc/constants.h"
#include "microi_mpc/error.h"
#include "microi_mpc/types.h"

namespace microi_mpc::collision
{
    enum class QueryScope { kAll, kSelfOnly };

    /// Contacts are grouped per moving body before the top-k cut. Robot links use
    /// their link index; flange tools start above any possible link index so two
    /// tools on the same flange do not compete for one quota.
    constexpr int kFlangeToolGroupBase = 1000;

    /// One side of a contact: which arm of the scene and which geometry on it.
    struct ContactSide
    {
        /// Index into Scene::robots; -1 = environment.
        int robot = -1;
        /// MORA link index inside that robot (0 = base .. DOF = flange).
        int link = -1;
        /// Flange-tool slot in Scene::flange_tools; -1 = none.
        int tool = -1;

        [[nodiscard]] bool isRobot() const noexcept { return robot >= 0; }
    };

    /// One witness-based contact before projecting into joint space.
    struct ContactRow
    {
        /// Primary (moving) side's link within its own robot, for diagnostics;
        /// -1 when the primary side is a tool with no resolved link.
        int jacobian_link = -1;
        /// Bucketing key: global link index (robot offset + link), or
        /// kFlangeToolGroupBase + tool slot for a tool-led pair.
        int group_id = -1;
        double h = 0.0;  // signed_distance minus env or self air gap [m]
        double external_h_dot_m_s = 0.0;
        /// Witness point on the primary side, world frame.
        Eigen::Vector3d point_world = Eigen::Vector3d::Zero();
        /// Witness point on the other side, world frame (multi-arm rows need
        /// both moment arms to build the 12-axis gradient).
        Eigen::Vector3d point_world_other = Eigen::Vector3d::Zero();
        /// Unit direction that increases separation when the primary witness
        /// moves along it. Valid while penetrating too, where h < 0.
        Eigen::Vector3d normal_world = Eigen::Vector3d::Zero();
        /// Canonical "nameA|nameB" of the pair. Filled only for emitted rows
        /// (the query uses an interned per-group key while selecting).
        std::string pair_key;
        bool is_self_collision = false;
        /// Both sides of the contact. Side 0 is the primary side;
        /// dh/dq = +n^T J(side 0) - n^T J(side 1).
        ContactSide side[2]{};
    };

    class CollisionQuery
    {
       public:
        struct Config
        {
            double activation_distance_m = 0.5;
            /// Global cap on emitted contacts (rows). Hard safety rows only
            /// exist for the contacts that survive this and the per-group cut,
            /// so size it for the coverage the caller needs.
            int max_rows = 12;
            /// Max kept contacts per group (after sorting by h ascending).
            int max_rows_per_group = 2;
            bool include_self_collision = true;
            double self_activation_distance_m = 0.25;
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

        /// Summary owned by the original query, independent of provider rows.
        /// Only strict, complete full-scene CBF queries can validate a horizon.
        struct FullGeometryStamp
        {
            JointPosition pose{};
            std::uint64_t sequence = 0, revision = 0;
            double minimum_h = std::numeric_limits<double>::infinity();
            double inactive_minimum_h = std::numeric_limits<double>::infinity();
            bool valid = false, complete = false, finite = false;
        };
        [[nodiscard]] const FullGeometryStamp& fullGeometryStamp() const noexcept { return full_geometry_stamp_; }
        [[nodiscard]] std::uint64_t geometryRevision() const noexcept { return geometry_revision_; }
        void enableFullGeometryStamps(bool enabled) noexcept
        { full_geometry_stamps_enabled_=enabled;full_geometry_stamp_.valid=false; }

        CollisionQuery() = default;

        [[nodiscard]] bool initialized() const noexcept { return initialized_; }
        [[nodiscard]] const Config& config() const noexcept { return config_; }
        struct QueryCounts
        {
            std::uint64_t full_scene = 0, self_only = 0;
        };
        [[nodiscard]] QueryCounts queryCounts() const noexcept { return query_counts_; }

        /// Take ownership of a Scene (robot + env + flange tools).
        [[nodiscard]] Result<void> initialize(Scene scene, const Config& config);
        /// Same with default Config.
        [[nodiscard]] Result<void> initialize(Scene scene);

        /// Move the robot and its flange tools to q without querying distances.
        /// Exposed so callers can inspect / visualize the same pose the query uses.
        [[nodiscard]] Result<void> setJointPosition(const JointPosition& q_model_rad);

        /// Optional single-arm workspace for callers sharing FK/Jacobians with
        /// collision queries. Geometry and collision-response rules are unchanged.
        [[nodiscard]] Result<void> enableKinematicsReuse(bool enabled);
        [[nodiscard]] Result<mora::SE3> linkPose(const JointPosition& q_model_rad, int link) const;
        /// Borrowed until the next pose or workspace update; reference point is
        /// the world origin, matching toJointGradients().
        [[nodiscard]] Result<const mora::Jacobian*> worldOriginJacobian(const JointPosition& q_model_rad, int link) const;

        /// Move a non-controlled arm of a multi-robot scene to q (model-space
        /// radians), so the next query sees arm-arm clearance against its real
        /// current pose instead of the pose it was loaded with. The controlled
        /// arm is moved through setJointPosition()/query(); `arm_index` is an
        /// index into Scene::robots. Callers refresh it once per control window
        /// (from the other MicroiMPC's command state) on the same thread that
        /// calls query()/queryCbfRows().
        [[nodiscard]] Result<void> setExternalRobotJoints(std::size_t arm_index, const JointPosition& q_model_rad,
                                                        const JointPosition& velocity_model);

        /// Exhaustive distance query at q (model-space radians).
        /// Returns number of ContactRows written to out (<= max_rows).
        [[nodiscard]] Result<int> query(const JointPosition& q_model_rad, std::vector<ContactRow>& out,
                                        bool update_hysteresis = true, QueryScope scope = QueryScope::kAll);

        /// Map ContactRows -> joint-space CBF rows via point Jacobians.
        [[nodiscard]] Result<int> toJointGradients(const JointPosition& q_model_rad,
                                                   const std::vector<ContactRow>& rows,
                                                   std::vector<cbf::CbfRow>& out) const;

        /// Convenience: query + toJointGradients.
        [[nodiscard]] Result<int> queryCbfRows(const JointPosition& q_model_rad, std::vector<cbf::CbfRow>& out,
                                               bool update_hysteresis = true, QueryScope scope = QueryScope::kAll);
        /// True if the preceding query dropped any candidates by capacity.
        [[nodiscard]] bool coverageTruncated() const noexcept { return coverage_truncated_; }
        [[nodiscard]] bool hasExternalMotion() const noexcept;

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
        struct LinkJacobianCache
        {
            mora::Jacobian at_world_origin;
            bool valid = false;
        };
        // Reset per gradient query by default; opt-in reuse also shares identical poses.
        mutable std::vector<std::vector<LinkJacobianCache>> jacobian_cache_;
        bool reuse_kinematics_ = false, prepared_pose_valid_ = false, prepared_for_query_ = false;
        JointPosition prepared_pose_{};
        mora::SE3 prepared_base_ = mora::SE3::Identity(), prepared_user_ = mora::SE3::Identity();
        mora::VectorOfSE3 prepared_link_poses_, prepared_external_poses_;
        mutable bool jacobian_pose_valid_ = false;
        mutable JointPosition jacobian_pose_{};
        mutable mora::SE3 jacobian_base_ = mora::SE3::Identity(), jacobian_user_ = mora::SE3::Identity();
        std::unordered_map<const mora::ObjectsBase*, ContactSide> object_sides_;
        [[nodiscard]] bool preparedPoseMatches(const JointPosition& q_model_rad) const;
        void prepareJacobianCache(const JointPosition& q_model_rad) const;

        /// Index into the per-group arrays for a ContactRow::group_id.
        [[nodiscard]] size_t groupSlot(int group_id) const noexcept;

        /// Global rank of a contact side: the axis index (robot block + link)
        /// for a link, or kFlangeToolGroupBase + slot for a tool. Primary-side
        /// selection and the hysteresis group id are the same value, so the
        /// implicit indexing lives here only.
        [[nodiscard]] int sideRank(const ContactSide& side) const noexcept;

        Scene scene_{};
        DynamicObstacleFrame motion_frame_{};
        std::unordered_map<size_t, JointPosition> external_q_, external_v_;
        /// Object name -> flange tool slot, built once at initialize().
        std::unordered_map<std::string, int> tool_slot_by_name_;
        Config config_{};
        /// Total command axes this query projects onto: the controlled arm's
        /// DOF in single-arm mode, the sum of every arm's DOF in unified mode.
        size_t dof_ = 0;
        /// True when the scene drives all arms as one system
        /// (Scene::drives_all_arms).
        bool drives_all_arms_ = false;
        /// dof block start of each Scene::robots entry (size robots+1).
        std::vector<size_t> robot_offsets_;
        bool initialized_ = false;
        bool coverage_truncated_ = false;
        /// MORA query index over the same robot objects, including passive
        /// bases. No copied geometry or alternative scene ownership.
        std::unique_ptr<mora::CollisionChecker> self_query_;
        QueryCounts query_counts_;
        FullGeometryStamp full_geometry_stamp_;
        std::uint64_t geometry_revision_ = 0;
        bool full_geometry_stamps_enabled_ = false;
    };

}  // namespace microi_mpc::collision

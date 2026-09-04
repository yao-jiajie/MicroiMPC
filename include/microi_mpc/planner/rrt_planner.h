/*
 * microi_mpc - Offline RRT planner over the MORA RRT-Connect solver
 *
 * The slow layer of the two-layer design (docs/threads.md): RRT-Connect runs
 * on a clone of the loaded cell and returns a joint-space waypoint chain. The
 * chain is the homotopy decision the window QP cannot make; each waypoint is
 * then handed to the fast layer one at a time (setGoal), so the arm walks
 * around an obstacle instead of stalling at the barrier in front of it.
 *
 * The RRT validator only blocks penetration (safe_distance_m, default 0):
 * shallow grazes are left to the tracking-layer CBF, which is deliberately
 * more conservative than the planner. A penetrating waypoint chain is a
 * failure, not an itinerary.
 *
 * Not RT-safe: scene load, env clone, RRT sampling and clearance checks all
 * allocate. Call off the control path, then walk the waypoints with Regulate.
 */

#pragma once

#include <cstddef>
#include <limits>
#include <string>
#include <vector>

#include "microi_mpc/collision/collision_query.h"
#include "microi_mpc/collision/scene_loader.h"
#include "microi_mpc/error.h"
#include "microi_mpc/robot_model/robot_model_adapter.h"
#include "microi_mpc/types.h"

namespace microi_mpc::planner
{

    /// How much the solver shortens the raw tree path.
    enum class RrtSimplifyLevel
    {
        kNone = 0,
        kNormal,
        kStrong,
        kSuper,
    };

    /// Random seed policy. kNew gives a fresh draw every plan() call;
    /// kFixed reproduces the same tree for the same seed.
    enum class RrtSeedMode
    {
        kNew = 0,
        kFixed,
    };

    /// Order in which the motion validator checks the discretized points of
    /// an edge. The *Asymptotic orders sample sparsely and densify, which
    /// finds the failure region of a long edge faster.
    enum class RrtCheckOrder
    {
        kHead = 0,
        kMiddle,
        kTail,
        kHeadAsymptotic,
        kTailAsymptotic,
    };

    /// Interpolation used between two validated states.
    enum class RrtMoveType
    {
        /// Straight joint-space line (default for RRT sampling).
        kLinearJoint = 0,
        /// Jerk-limited profile; time-discretized by discrete_check_time_s.
        kRuckigJoint,
        /// Straight Cartesian line (needs discrete_check_dist_m).
        kLinearCartesian,
    };

    /// Solver log verbosity.
    enum class RrtLoggerLevel
    {
        kBrief = 0,
        kVerbose,
    };

    struct RrtPlannerConfig
    {
        /// RRT tree growth per expansion [rad]. Bigger explores faster but
        /// skips narrow passages.
        double expand_step_size_rad = 0.4;
        /// A node this close to the goal [rad] counts as arrived.
        double goal_threshold_rad = 0.01;
        /// Probability in [0, 1] of sampling the opposite endpoint.
        double goal_bias = 0.0;
        /// Wall-clock budget for one solve [s].
        double max_time_s = 5.0;
        /// Sampled-state budget for one solve. The solver preallocates its
        /// node store to this size, so keep it modest and let max_time_s be
        /// the primary budget.
        size_t max_iteration = 100000;
        /// RRT validator margin [m]. 0 blocks penetration only; the CBF keeps
        /// the fine air gap on the fast layer. Must not exceed the fast
        /// layer's air gap when the plan is walked (roadmap §8.2).
        double safe_distance_m = 0.0;
        /// Start and goal must themselves be this far out [m]. 0 means
        /// non-penetrating.
        double pose_clearance_m = 0.0;
        /// Joint interpolation resolution of the motion validator [rad].
        double discrete_check_resolution_rad = 0.04;
        /// Cartesian interpolation resolution of the motion validator [m]
        /// (kLinearCartesian move type).
        double discrete_check_resolution_m = 0.01;
        /// Time resolution of the motion validator [s]. Used by kRuckigJoint
        /// and by the post-check trajectory, not by kLinearJoint.
        double discrete_check_time_s = 0.02;
        /// Max joint step of one interpolated move (kLinearCartesian: guards
        /// singularities) [rad].
        double joint_step_size_limit = 0.2;
        RrtCheckOrder check_order = RrtCheckOrder::kHeadAsymptotic;
        RrtMoveType move_type = RrtMoveType::kLinearJoint;
        /// Validate the trajectory the path is time-parameterized into after
        /// solving (slower, stricter).
        bool post_check_trajectory = false;
        /// Sample states per batch.
        size_t batch_size = 100;
        /// Per-joint sampling weight (length 0 = uniform, or one entry per
        /// axis). >1 biases expansion along that axis.
        std::vector<double> joint_weight;
        /// Validate tree vertices only during expansion, edges after connect
        /// (faster on easy cells, can waste time on long invalid edges).
        bool lazy_validation = false;
        /// Connect is attempted when the expansion direction stays within
        /// this angle [rad, 0..pi] of progress toward the opposite tree /
        /// goal. pi allows every direction (MORA default, proven on the
        /// C12A cell); the reference planner narrows to 2*pi/3 to focus the
        /// tree on narrow cells.
        double connect_progress_angle = 3.141592653589793;
        /// Probability in [0, 1] of local Gaussian sampling around a
        /// reward-scored node (narrow-passage helper). The reference planner
        /// uses 0.6; 0 (MORA default) keeps the tree unbiased, which walks
        /// cleaner on the C12A cell.
        double reward_local_sampling_probability = 0.0;
        /// Radius scale of the local Gaussian samples, times expand step.
        double gaussian_sampling_radius_rate = 3.0;
        /// Maximum node cost; nodes above it are pruned (default keeps all).
        double maximum_allowable_node_cost = std::numeric_limits<double>::infinity();
        /// 0 resolves to max(1, hardware_concurrency - 2) like the reference
        /// planner; set 1 for a deterministic single-thread solve.
        unsigned number_of_multithreading = 0;
        bool try_one_shot = true;
        bool sample_in_informed_set = true;
        RrtSimplifyLevel simplify_level = RrtSimplifyLevel::kStrong;
        RrtSeedMode seed_mode = RrtSeedMode::kNew;
        /// Used when seed_mode is kFixed. 0 is rejected there.
        size_t random_seed = 0;
        /// Pre-solve sanity checks (options / problem / start / goal).
        bool sanity_check_option = true;
        bool sanity_check_problem = true;
        bool sanity_check_start = true;
        bool sanity_check_goal = true;
        /// Populate RrtPlan::sampled_nodes with every tree state (costs
        /// memory; diagnostics only).
        bool dump_detail_info = false;
        /// Serialize problem / options / result JSON next to the MORA log.
        bool serialize_dump = false;
        /// Serialize only on failure (superseded by serialize_dump).
        bool serialization_on_failure = false;
        RrtLoggerLevel logger_level = RrtLoggerLevel::kBrief;
        /// CollisionQuery activation band [m]; clearance() reports this value
        /// when nothing is in contact range.
        double activation_distance_m = 0.30;
        int query_max_rows = 12;
        /// Check every Nth waypoint (plus endpoints) for the plan's reported
        /// min clearance.
        size_t sample_stride = 1;
    };

    struct RrtPlan
    {
        /// Simplified joint-space chain from start to goal [rad], start and
        /// goal included. Each interior waypoint is a rest point the fast
        /// layer is meant to reach before the next one is handed over.
        std::vector<JointPosition> waypoints_rad;
        /// Smallest clearance over the checked waypoints [m] (distance minus
        /// the query's deducted air gap).
        double min_clearance_m = -std::numeric_limits<double>::infinity();
        /// Cumulative joint-space length of the chain [rad].
        double path_length_rad = 0.0;
        /// Solver time [ms].
        double solve_time_ms = 0.0;
        /// True when start and goal connect on the first shot.
        bool direct_connect = false;
        /// Sampled states retained by the solver (diagnostics).
        size_t sampled_nodes = 0;
    };

    /// Offline RRT-Connect planner for the C12A cell.
    ///
    /// Goal defaults to the load pose. Start is supplied per plan() and must
    /// be collision-free. The solver runs on a clone of the loaded
    /// environment, so the planner's own collision query never shares mutable
    /// state with it. This is the offline precursor of the planning thread:
    /// same solver, same scene-clone contract, no mailbox yet.
    class RrtPlanner
    {
       public:
        RrtPlanner();

        [[nodiscard]] Result<void> configure(const RrtPlannerConfig& config);

        [[nodiscard]] Result<void> loadScene(const std::string& scene_dir,
                                             const collision::SceneLoaderOptions& options = {});

        [[nodiscard]] bool hasScene() const noexcept { return query_.initialized(); }

        /// Name the joint goal [rad]. Defaults to the C12A load pose.
        [[nodiscard]] Result<void> setGoal(const JointPosition& goal_rad);

        [[nodiscard]] bool hasGoal() const noexcept { return has_goal_; }
        [[nodiscard]] const JointPosition& goal() const noexcept { return goal_; }

        /// Plan a collision-free waypoint chain from a collision-free start
        /// [rad] to the named goal. Fails when RRT cannot connect the pair,
        /// or when a returned waypoint violates limits or penetrates.
        [[nodiscard]] Result<RrtPlan> plan(const JointPosition& start_rad);

        /// Signed clearance at q [m]. No contact inside the activation band
        /// reports the band itself (a lower bound).
        [[nodiscard]] Result<double> clearance(const JointPosition& q_rad);

        [[nodiscard]] robot_model::RobotModelAdapter& model() noexcept { return model_; }
        [[nodiscard]] collision::CollisionQuery& query() noexcept { return query_; }

       private:
        [[nodiscard]] std::string clearanceMessage(const char* what, double clearance_m) const;
        [[nodiscard]] Result<double> clearanceModel(const JointPosition& q_model);
        [[nodiscard]] Result<RrtPlan> solveRrt(const JointPosition& start_rad);

        RrtPlannerConfig config_{};
        robot_model::RobotModelAdapter model_;
        collision::CollisionQuery query_;
        JointPosition goal_{};
        bool has_goal_ = false;
    };

}  // namespace microi_mpc::planner

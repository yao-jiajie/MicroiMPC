#pragma once

#include <deque>
#include <Eigen/Core>
#include "microi_mpc/error.h"
#include "microi_mpc/transport/agilebot_codec.h"

namespace microi_mpc::estimation
{
    enum class FeedbackControlMode
    {
        kDisabled,
        kObserve,
        kClosedLoop
    };

    /// Experimental identified first-order closed servo plus output bias.
    /// This is a command-to-position model, not motor rigid-body dynamics.
    struct ServoFeedbackConfig
    {
        FeedbackControlMode mode = FeedbackControlMode::kDisabled;
        double time_constant_s = 0.008;
        double maximum_age_s = 0.050;
        double maximum_bias_rad = 0.025;
        double maximum_innovation_rad = 0.050;
        double position_noise_rad = 0.00005;
        double velocity_noise_rad_s = 0.02;
        double bias_walk_rad_sqrt_s = 0.0001;
        double position_uncertainty_rad = 0.0005;
        double geometry_margin_m = 0.0005;
        int maximum_qp_iterations = 40;
        // Independent feedback backend experiments; command MPC is unchanged.
        bool qp_warm_start = false;
        bool qp_lqr_seed = false;
        int qp_primal_check_after = 0;
        bool deduplicate_geometry = false;
        bool qp_reuse_rows = false;
        bool qp_mask_redundant_sides = false;
        bool qp_factored_geometry = false;
        // Native coordinates replace internal position with T * actual velocity.
        // Original internal-position boxes remain as explicit affine rows.
        bool qp_velocity_coordinates = false;
        int qp_seed_repair_budget = 0;  // At most eight projections before native initialization.
        int qp_condensed_horizon = 0;  // Zero keeps the original native horizon; physical samples are unchanged.
        bool extend_terminal_jerk = false;  // Bound appended jerk in the shifted seed; never a command or terminal constraint.
        bool refresh_stationary_seed = false;  // Initialization only; command/observation/reference states are preserved.
        bool reuse_geometry_storage = false;  // Retain row capacity; every pose, clearance and gradient remains fresh.
        bool qp_feasibility_proposals = false;  // Infeasible anchor: defer cost/violation tradeoff to the unchanged outer merit.
        bool candidate_geometry_rows = false;  // Compute full fresh candidate rows once, ready for another SCP iteration.
        // An improving but geometrically invalid trial may become the next
        // internal anchor immediately. It still cannot be committed.
        bool relinearize_first_improvement = false;
        bool qp_joint_row_repair = false;  // Bounded coupled H-metric projection; all original acceptance checks remain.
        // Compute H^-1 times a repair gradient with the immutable LQR
        // recursion, without input clipping. Dense factorization is retained.
        bool qp_riccati_metric = false;
        bool qp_parallel_rows = false;  // Optional synchronous per-stage executor; native HPIPM stays on the caller.
        // -1 keeps HPIPM default; 0/1/2 select t0_init. Mode 3 rebuilds
        // a positive interior from a feasible current warm primal; otherwise
        // it uses the backend's standard infeasible-start initialization.
        int qp_slack_initialization = -1;
        // Zero inherits the horizon grid. An explicit count covers the next
        // command segment at 1 ms, retaining every original horizon sample.
        int execution_segment_samples = 0;
        // Affine reserve for unexecuted tail stages only. Nonlinear acceptance
        // keeps the declared clearance; the first segment must use 1 ms checks.
        double qp_tail_clearance_guard_m = 0;
        // Include the same tail reserve in nonlinear merit violation, while
        // keeping physical clearance acceptance independent and unchanged.
        bool merit_tail_clearance_reserve = false;
        double qp_geometry_row_scale = 1.0;
        std::string model_id;
    };

    struct ServoPredictionState
    {
        JointPosition internal_position{}, bias{}, position{}, velocity{};
        double measurement_time_s = 0, tail_time_s = 0, age_s = 0;
        std::uint64_t version = 0;
        bool valid = false;
        /// Actual model prediction along the immutable confirmed prefix, at 1 ms.
        std::vector<JointPosition> fixed_prefix;
        std::vector<JointPosition> fixed_prefix_velocity;
    };

    struct AnalyticCommandSegment
    {
        double begin_s = 0, duration_s = 0;
        JointPosition q{}, v{}, a{}, jerk{};
    };

    struct CommandState
    {
        JointPosition q{}, v{}, a{};
    };
    CommandState commandAt(const AnalyticCommandSegment&, double relative_s);
    /// Exact first-order response to a constant-jerk cubic command.
    double servoCubic(double initial, double q, double v, double a, double jerk, double seconds,
                      double time_constant_s);

    class AnalyticCommandHistory
    {
       public:
        explicit AnalyticCommandHistory(std::size_t dof, double keep_seconds = 2.0);
        Result<void> append(const AnalyticCommandSegment&);
        Result<CommandState> at(double time_s) const;
        Result<JointPosition> predict(JointPosition internal, double begin_s, double end_s,
                                      double time_constant_s) const;
        double tailTime() const noexcept;

       private:
        std::size_t dof_;
        double keep_s_;
        std::deque<AnalyticCommandSegment> segments_;
    };

    /// Timestamped measurement updates; no command state is overwritten.
    class ServoFeedbackObserver
    {
       public:
        ServoFeedbackObserver(ServoFeedbackConfig, std::size_t dof, const JointPosition& initial);
        Result<void> update(const transport::JointFeedback&, const AnalyticCommandHistory&);
        Result<ServoPredictionState> atTail(const AnalyticCommandHistory&, double age_s) const;
        std::uint64_t updates() const noexcept { return updates_; }
        const JointPosition& bias() const noexcept { return bias_; }

       private:
        ServoFeedbackConfig config_;
        std::size_t dof_;
        JointPosition internal_{}, bias_{};
        std::array<Eigen::Matrix2d, constants::kMaxAxes> covariance_;
        double time_s_ = 0;
        std::uint64_t updates_ = 0;
    };
}  // namespace microi_mpc::estimation

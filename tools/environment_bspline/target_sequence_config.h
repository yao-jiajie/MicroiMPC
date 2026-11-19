#pragma once

#include "prediction_sampling.h"
#include <microi_mpc/runtime/microi_mpc_runtime.h>
#include <nlohmann/json.hpp>
#include <cmath>
#include <stdexcept>

namespace microi_mpc::experiment
{
    // Shared by offline validation and cabinet preparation. Query/profile
    // options remain explicit inputs; no product defaults are changed.
    inline MicroiMPCConfig targetSequenceConfig(const nlohmann::json& request)
    {
        constexpr double dt = .016;
        const int horizon = request.value("horizon", 32);
        MicroiMPCConfig config;
        config.control_period = config.mpc.dt = dt;
        config.reference_strategy = reference::ReferenceStrategy::kMir;
        if (request.contains("feedback_control"))
        {
            const auto& f = request.at("feedback_control");
            const auto mode = f.at("mode").get<std::string>();
            if (mode == "closed_loop")
                config.feedback.mode = estimation::FeedbackControlMode::kClosedLoop;
            else if (mode == "observe")
                config.feedback.mode = estimation::FeedbackControlMode::kObserve;
            else if (mode != "disabled")
                throw std::invalid_argument("unknown feedback mode");
            config.feedback.model_id = f.at("model_id");
            config.feedback.time_constant_s = f.at("time_constant_s");
            config.feedback.maximum_age_s = f.value("maximum_age_s", .050);
            config.feedback.maximum_bias_rad = f.value("maximum_bias_rad", .025);
            config.feedback.maximum_innovation_rad = f.value("maximum_innovation_rad", .050);
            config.feedback.position_noise_rad = f.value("position_noise_rad", .00005);
            config.feedback.velocity_noise_rad_s = f.value("velocity_noise_rad_s", .02);
            config.feedback.bias_walk_rad_sqrt_s = f.value("bias_walk_rad_sqrt_s", .0001);
            config.feedback.position_uncertainty_rad = f.value("position_uncertainty_rad", .0005);
            config.feedback.geometry_margin_m = f.value("geometry_margin_m", .0005);
            config.feedback.maximum_qp_iterations = f.value("maximum_qp_iterations", 40);
            config.feedback.qp_warm_start = f.value("qp_warm_start", false);
            config.feedback.qp_lqr_seed = f.value("qp_lqr_seed", false);
            config.feedback.qp_primal_check_after = f.value("qp_primal_check_after", 0);
            config.feedback.deduplicate_geometry = f.value("deduplicate_geometry", false);
            config.feedback.qp_reuse_rows = f.value("qp_reuse_rows", false);
            config.feedback.qp_mask_redundant_sides = f.value("qp_mask_redundant_sides", false);
            config.feedback.qp_factored_geometry = f.value("qp_factored_geometry", false);
            config.feedback.qp_velocity_coordinates = f.value("qp_velocity_coordinates", false);
            config.feedback.qp_seed_repair_budget = f.value("qp_seed_repair_budget", 0);
            config.feedback.qp_condensed_horizon = f.value("qp_condensed_horizon", 0);
            config.feedback.extend_terminal_jerk = f.value("extend_terminal_jerk", false);
            config.feedback.refresh_stationary_seed = f.value("refresh_stationary_seed", false);
            config.feedback.reuse_geometry_storage = f.value("reuse_geometry_storage", false);
            config.feedback.qp_feasibility_proposals = f.value("qp_feasibility_proposals", false);
            config.feedback.candidate_geometry_rows = f.value("candidate_geometry_rows", false);
            config.feedback.relinearize_first_improvement = f.value("relinearize_first_improvement", false);
            config.feedback.qp_joint_row_repair = f.value("qp_joint_row_repair", false);
            config.feedback.qp_riccati_metric = f.value("qp_riccati_metric", false);
            config.feedback.qp_parallel_rows = f.value("qp_parallel_rows", false);
            if(f.contains("qp_slack_initialization") && !f.at("qp_slack_initialization").is_number_integer())
                throw std::invalid_argument("feedback slack initialization must be an integer");
            config.feedback.qp_slack_initialization = f.value("qp_slack_initialization",-1);
            if(f.contains("execution_segment_samples") && !f.at("execution_segment_samples").is_number_integer())
                throw std::invalid_argument("feedback execution samples must be an integer");
            config.feedback.execution_segment_samples=f.value("execution_segment_samples",0);
            config.feedback.qp_tail_clearance_guard_m=f.value("qp_tail_clearance_guard_m",0.);
            config.feedback.merit_tail_clearance_reserve=f.value("merit_tail_clearance_reserve",false);
            config.feedback.qp_geometry_row_scale = f.value("qp_geometry_row_scale", 1.0);
            if (f.value("input_delay_s", 0.0) != 0)
                throw std::invalid_argument("first-order servo test model does not implement pure input delay states");
        }
        config.mir.mode = reference::MirTrackingMode::kDirect;
        config.mpc.qp_backend = mpc::QpBackend::kHpipm;
        config.mpc.horizon = horizon;
        config.mpc.weight_tracking = 20;
        config.mpc.weight_track_velocity = 2;
        config.mpc.weight_track_acceleration = .5;
        // An instantaneous MIR jerk at a switch is not the constant jerk of
        // the executed 16 ms cubic. State tracking remains active at rest.
        config.mpc.weight_track_jerk = request.value("weight_track_jerk", 0.0);
        config.mpc.solver_eps_abs = config.mpc.solver_eps_rel = 1e-6;
        config.mpc.max_solver_iterations = request.value("max_solver_iterations", 30);
        for(const char* key:{"hpipm_seed_repair_iterations","hpipm_primal_check_interval"})
            if(request.contains(key) && !request.at(key).is_number_integer())
                throw std::invalid_argument(std::string(key)+" must be an integer");
        config.mpc.hpipm_riccati_algorithm = -1;
        config.mpc.hpipm_acceleration_cost_shift = request.value("hpipm_acceleration_cost_shift", 0.0);
        config.mpc.hpipm_mu0 = request.value("hpipm_mu0", .1);
        config.mpc.hpipm_split_step = request.value("hpipm_split_step", 1);
        config.mpc.hpipm_primal_check_after = request.value("hpipm_primal_check_after", 0);
        config.mpc.hpipm_primal_check_interval = request.value("hpipm_primal_check_interval", 0);
        config.mpc.hpipm_speed_mode = request.value("hpipm_speed_mode", false);
        config.mpc.hpipm_scp_hot_start = request.value("hpipm_scp_hot_start", false);
        config.mpc.hpipm_scp_hot_start_max_violation = request.value("hpipm_scp_hot_start_max_violation", 1e-3);
        config.mpc.hpipm_primal_polish_iterations = request.value("hpipm_primal_polish_iterations", 0);
        config.mpc.hpipm_column_repair_scan = request.value("hpipm_column_repair_scan", false);
        config.mpc.hpipm_capped_hessian_repair = request.value("hpipm_capped_hessian_repair", false);
        config.mpc.hpipm_riccati_metric = request.value("hpipm_riccati_metric", false);
        config.mpc.hpipm_seed_repair_iterations = request.value("hpipm_seed_repair_iterations", 0);
        config.mpc.hpipm_geometry_backoff_m = request.value("hpipm_geometry_backoff_m", 0.0);
        config.mpc.hpipm_inset_tolerance_fraction = request.value("hpipm_inset_tolerance_fraction", 0.0);
        config.mpc.hpipm_condensed_horizon = request.value("hpipm_condensed_horizon", 0);
        config.mpc.hpipm_dual_warm_start = request.value("hpipm_dual_warm_start", false);
        config.mpc.hpipm_hot_start = request.value("hpipm_hot_start", false);
        config.mpc.hpipm_state_scaling = request.value("hpipm_state_scaling", false);
        config.mpc.hpipm_reachable_screening = true;
        config.mpc.hpipm_constraint_generation = request.value("hpipm_constraint_generation", true);
        config.mpc.hpipm_lqr_row_hint = request.value("hpipm_lqr_row_hint", config.mpc.hpipm_constraint_generation);
        config.mpc.hpipm_constraint_max_refinements = request.value("hpipm_constraint_max_refinements", 1);
        config.mpc.hpipm_reference_row_hint = request.value("hpipm_reference_row_hint", false);
        config.mpc.hpipm_constraint_margin_m = request.value("hpipm_constraint_margin_m", .005);
        config.cbf.enabled = config.cbf.prediction.enabled = true;
        config.cbf.max_rows = request.at("bspline_row_capacity");
        config.cbf.prediction.segment_samples = predictionSamplesPerSegment(request);
        config.cbf.prediction.early_accept = true;
        config.cbf.prediction.compact_qp = true;
        config.cbf.prediction.feasibility_recovery = true;
        config.cbf.prediction.backtracking_steps = request.value("backtracking_steps", 0);
        config.cbf.prediction.correction_projection_iterations = request.value("correction_projection_iterations", 0);
        config.cbf.prediction.nonlinear_restoration_steps = request.value("nonlinear_restoration_steps", 0);
        config.cbf.prediction.restoration_cost_increase_fraction = request.value("restoration_cost_increase_fraction", 0.0);
        config.cbf.prediction.near_stationary_cost_tolerance = request.value("near_stationary_cost_tolerance", 0.0);
        config.cbf.prediction.step_tolerance_rad =
            request.value("step_tolerance_rad", config.cbf.prediction.step_tolerance_rad);
        config.cbf.barrier_length_scale_m = request.value("barrier_length_scale_m", config.cbf.barrier_length_scale_m);
        config.cbf.prediction.trust_region_rad = request.value("trust_region_rad", .1);
        config.cbf.prediction.reuse_feasible_seed = request.value("reuse_feasible_seed", false);
        config.cbf.prediction.terminal_rest = request.value("terminal_rest", false);
        config.cbf.prediction.accept_primal_feasible_qp = request.value("accept_primal_feasible_qp", false);
        config.cbf.prediction.seed_tail_steps = request.value("seed_tail_steps", 0);
        config.cbf.prediction.max_iterations =
            request.value("prediction_max_iterations", config.cbf.prediction.reuse_feasible_seed ? 1 : 3);
        if (config.feedback.mode == estimation::FeedbackControlMode::kClosedLoop)
        {
            const auto& f = request.at("feedback_control");
            config.cbf.prediction.backtracking_steps =
                f.value("maximum_backtracking_steps", config.cbf.prediction.backtracking_steps);
            config.cbf.prediction.max_iterations =
                f.value("maximum_scp_iterations", config.cbf.prediction.max_iterations);
            if (config.cbf.prediction.backtracking_steps < 0 || config.cbf.prediction.backtracking_steps > 8 ||
                config.cbf.prediction.max_iterations < 1 || config.cbf.prediction.max_iterations > 12)
                throw std::invalid_argument("invalid bounded feedback SCP configuration");
        }
        const int candidate_row_cycles = request.value("candidate_row_cycles", 0);
        const bool candidate_rows_after_retry = request.value("candidate_rows_after_retry", false);
        if (candidate_row_cycles < 0) throw std::invalid_argument("negative candidate row cycle count");
        config.collision.safe_distance_m = request.at("safe_distance_m");
        const double terminal_clearance =
            request.value("terminal_environment_clearance_m", config.collision.safe_distance_m);
        if (!std::isfinite(terminal_clearance) || terminal_clearance < 0 ||
            terminal_clearance > config.collision.safe_distance_m)
            throw std::invalid_argument("terminal environment clearance must be within [0, initial clearance]");
        config.cbf.prediction.environment_clearance_reduction_m = config.collision.safe_distance_m - terminal_clearance;
        config.cbf.prediction.environment_clearance_full_steps = request.value("environment_clearance_full_steps", 1);
        config.collision.activation_distance_m = .060;
        config.collision.self_activation_distance_m = .020;
        config.collision.max_rows = config.collision.max_rows_per_group = 4096;
        return config;
    }
}  // namespace microi_mpc::experiment

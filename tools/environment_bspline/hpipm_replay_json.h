#pragma once
#include <microi_mpc/mpc/hpipm_solver.h>

#include <nlohmann/json.hpp>

namespace microi_mpc::experiment
{
    using ReplayJson = nlohmann::json;
#define MICROI_REPLAY_CONFIG(F)                                                                                      \
    F(horizon)                                                                                                       \
    F(dt)                                                                                                            \
    F(hpipm_riccati_algorithm) F(hpipm_condensed_horizon) F(hpipm_dual_warm_start) F(hpipm_hot_start)                \
        F(hpipm_state_scaling) F(hpipm_reachable_screening) F(weight_tracking) F(weight_velocity)                    \
            F(weight_acceleration) F(weight_jerk) F(weight_terminal_velocity) F(weight_terminal_acceleration)        \
                F(terminal_weight_factor) F(weight_track_velocity) F(weight_track_acceleration) F(weight_track_jerk) \
                    F(max_solver_iterations) F(solver_eps_abs) F(solver_eps_rel) F(solver_warm_start)
#define MICROI_REPLAY_SUBSET(F)    \
    F(hpipm_acceleration_cost_shift) \
    F(hpipm_column_repair_scan) \
    F(hpipm_capped_hessian_repair) \
    F(hpipm_riccati_metric) F(hpipm_seed_repair_iterations) \
    F(hpipm_primal_polish_iterations) F(hpipm_inset_tolerance_fraction) \
    F(hpipm_speed_mode) F(hpipm_scp_hot_start) F(hpipm_scp_hot_start_max_violation) \
    F(hpipm_geometry_backoff_m) \
    F(hpipm_mu0) F(hpipm_split_step) \
    F(hpipm_primal_check_after) F(hpipm_primal_check_interval) \
    F(hpipm_constraint_generation) F(hpipm_reference_row_hint) F(hpipm_lqr_row_hint) \
    F(hpipm_constraint_margin_m) F(hpipm_constraint_max_refinements) F(hpipm_optimality_screening)
    inline ReplayJson replayJson(const mpc::HpipmReplayProblem& p)
    {
        ReplayJson config;
#define PUT(f) config[#f] = p.config.f;
        MICROI_REPLAY_CONFIG(PUT)
        MICROI_REPLAY_SUBSET(PUT)
#undef PUT
        config["reference_mode"] = static_cast<int>(p.config.reference_mode);
        ReplayJson references = ReplayJson::array(), geometry = ReplayJson::array();
        for (const auto& r : p.reference)
            references.push_back(
                {{"q", r.position}, {"v", r.velocity}, {"a", r.acceleration}, {"j", r.jerk}, {"t", r.time_s}});
        for (const auto& k : p.geometry)
        {
            ReplayJson rows = ReplayJson::array();
            for (const auto& r : k.rows)
                rows.push_back({{"h", r.h},
                                {"g", r.grad},
                                {"external", r.external_h_dot_m_s},
                                {"key", r.pair_key},
                                {"active", r.active}});
            geometry.push_back({{"anchor", k.anchor}, {"rows", rows}});
        }
        return {{"config", config},
                {"limits",
                 {{"dof", p.limits.dof},
                  {"q_min", p.limits.position_min},
                  {"q_max", p.limits.position_max},
                  {"v", p.limits.velocity_max},
                  {"a", p.limits.acceleration_max},
                  {"j", p.limits.jerk_max}}},
                {"cbf",
                 {{"enabled", p.cbf.enabled},
                  {"max_rows", p.cbf.max_rows},
                  {"length", p.cbf.barrier_length_scale_m},
                  {"prediction", p.cbf.prediction.enabled},
                  {"samples", p.cbf.prediction.segment_samples},
                  {"compact", p.cbf.prediction.compact_qp},
                  {"accept_primal_feasible_qp", p.cbf.prediction.accept_primal_feasible_qp},
                  {"terminal_rest", p.cbf.prediction.terminal_rest},
                  {"correction_projection_iterations", p.cbf.prediction.correction_projection_iterations},
                  {"tolerance", p.cbf.prediction.tolerance_m}}},
                {"q", p.position},
                {"v", p.velocity},
                {"a", p.acceleration},
                {"reference", references},
                {"timed", p.timed_reference},
                {"geometry", geometry},
                {"seed", p.normalized_seed},
                {"trust", p.trust_region_rad},
                {"restoration", p.feasibility_only}};
    }
    inline mpc::HpipmReplayProblem replayProblem(const ReplayJson& j)
    {
        mpc::HpipmReplayProblem p;
        const auto& config = j.at("config");
#define GET(f) config.at(#f).get_to(p.config.f);
        MICROI_REPLAY_CONFIG(GET)
#undef GET
#define GET_OPTIONAL(f) \
    if (config.contains(#f)) config.at(#f).get_to(p.config.f);
        MICROI_REPLAY_SUBSET(GET_OPTIONAL)
#undef GET_OPTIONAL
        p.config.qp_backend = mpc::QpBackend::kHpipm;
        p.config.reference_mode = static_cast<mpc::ReferenceMode>(config.at("reference_mode").get<int>());
        const auto& l = j.at("limits");
        l.at("dof").get_to(p.limits.dof);
        l.at("q_min").get_to(p.limits.position_min);
        l.at("q_max").get_to(p.limits.position_max);
        l.at("v").get_to(p.limits.velocity_max);
        l.at("a").get_to(p.limits.acceleration_max);
        l.at("j").get_to(p.limits.jerk_max);
        const auto& b = j.at("cbf");
        b.at("enabled").get_to(p.cbf.enabled);
        b.at("max_rows").get_to(p.cbf.max_rows);
        b.at("length").get_to(p.cbf.barrier_length_scale_m);
        b.at("prediction").get_to(p.cbf.prediction.enabled);
        b.at("samples").get_to(p.cbf.prediction.segment_samples);
        b.at("compact").get_to(p.cbf.prediction.compact_qp);
        p.cbf.prediction.accept_primal_feasible_qp = b.value("accept_primal_feasible_qp", false);
        p.cbf.prediction.terminal_rest = b.value("terminal_rest", false);
        p.cbf.prediction.correction_projection_iterations = b.value("correction_projection_iterations", 0);
        b.at("tolerance").get_to(p.cbf.prediction.tolerance_m);
        j.at("q").get_to(p.position);
        j.at("v").get_to(p.velocity);
        j.at("a").get_to(p.acceleration);
        j.at("seed").get_to(p.normalized_seed);
        j.at("timed").get_to(p.timed_reference);
        j.at("trust").get_to(p.trust_region_rad);
        j.at("restoration").get_to(p.feasibility_only);
        for (const auto& r : j.at("reference"))
        {
            reference::NominalState s;
            r.at("q").get_to(s.position);
            r.at("v").get_to(s.velocity);
            r.at("a").get_to(s.acceleration);
            r.at("j").get_to(s.jerk);
            r.at("t").get_to(s.time_s);
            p.reference.push_back(s);
        }
        for (const auto& k : j.at("geometry"))
        {
            mpc::GeometryKnot knot;
            k.at("anchor").get_to(knot.anchor);
            for (const auto& r : k.at("rows"))
            {
                cbf::CbfRow row;
                r.at("h").get_to(row.h);
                r.at("g").get_to(row.grad);
                r.at("external").get_to(row.external_h_dot_m_s);
                r.at("key").get_to(row.pair_key);
                r.at("active").get_to(row.active);
                knot.rows.push_back(row);
            }
            p.geometry.push_back(std::move(knot));
        }
        return p;
    }
#undef MICROI_REPLAY_CONFIG
#undef MICROI_REPLAY_SUBSET
}  // namespace microi_mpc::experiment

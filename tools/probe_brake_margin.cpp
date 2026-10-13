// A/B evaluation: Safety/Decay margin.brake_margin_knots ALL vs NONE, simulation only.
//
// The question: on the product 16 ms x 16 configuration, does the v^2/(2a) brake-aware
// margin change anything, or is satisfying the discrete CBF inequality enough
// when no delay is charged? Two experiments, both in-process:
//
//   synthetic  one-axis wall h = wall - q0, closed loop through MPCSolver +
//              SafetyLimiter + analytic cubic end state. Sweeps speed_scale;
//              the wall sits inside the stopping distance so the margin has
//              something to do. Reports penetration, slack and how deep the
//              command went past the brake-aware set.
//   scene      real C12A park->load deep-through through MicroiMPC/SCM with the
//              product configuration; reports true clearance from barrierClearanceAt.
//
// No delay margin is charged, activation radius is the 0.5 m
// product default after the MR !11 merge.
//
//   cmake --build build -j$(nproc) --target microi_mpc_shared
//   g++ -O2 -std=c++17 -Iinclude -I/usr/include/eigen3 \
//       tools/probe_brake_margin.cpp -Lbuild -lmicroi_mpc \
//       -Wl,-rpath,$PWD/build -o build/probe_brake_margin
//   ./build/probe_brake_margin [all|synthetic|scene]

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <string>
#include <vector>

#include "microi_mpc/cbf/cbf_constraint_builder.h"
#include "microi_mpc/cbf/cbf_row.h"
#include "microi_mpc/collision/scene_loader.h"
#include "microi_mpc/constants.h"
#include "microi_mpc/estimation/state_estimator.h"
#include "microi_mpc/mpc/mpc_solver.h"
#include "microi_mpc/reference/reference_buffer.h"
#include "microi_mpc/robot_model/jbt_c12a_limits.h"
#include "microi_mpc/runtime/microi_mpc_runtime.h"
#include "microi_mpc/safety/safety_limiter.h"

using microi_mpc::JointPosition;
using microi_mpc::cbf::CbfConfig;
using microi_mpc::cbf::CbfRow;
using microi_mpc::estimation::StateEstimator;
using microi_mpc::mpc::MpcConfig;
using microi_mpc::mpc::MPCSolver;
using microi_mpc::reference::ReferenceBuffer;
using microi_mpc::robot_model::getJbtC12aDefaultLimits;
using microi_mpc::safety::SafetyLimiter;

namespace
{

    constexpr double kDt = microi_mpc::constants::kAgilebotSegmentPeriodSeconds;
    constexpr double kActivationM = 0.5;
    constexpr double kSlackHoldM = microi_mpc::constants::kBarrierHoldM;

    // Product 16 ms x 16 configuration (docs/tuning.md section 1).
    MpcConfig productMpc()
    {
        MpcConfig cfg;
        cfg.horizon = 16;
        cfg.dt = kDt;
        cfg.weight_tracking = 100.0;
        cfg.weight_jerk = 1.0;
        cfg.weight_velocity = 0.0;
        cfg.weight_acceleration = 0.0;
        cfg.solver_eps_abs = 1e-4;
        cfg.solver_eps_rel = 1e-4;
        cfg.max_solver_iterations = 200;
        cfg.solver_rho = 0.1;
        cfg.solver_adaptive_rho = true;
        cfg.solver_warm_start = true;
        cfg.polish = false;
        return cfg;
    }

    CbfConfig productCbf(bool brake_margin)
    {
        CbfConfig cfg;
        cfg.enabled = true;
        cfg.max_rows = 12;
        cfg.constrained_step_stride = 4;
        cfg.cbf.safety.margin.growth_per_step_m = 0.0005;
        cfg.cbf.slack.weight_quadratic = 1.0e6;
        cfg.cbf.slack.weight_linear = 1.0e3;
        cfg.cbf.safety.margin.brake_margin_knots = brake_margin ? cbf::KnotSelection::kAll : cbf::KnotSelection::kNone;
        cfg.cbf.decay.margin.brake_margin_knots = brake_margin ? cbf::KnotSelection::kAll : cbf::KnotSelection::kNone;
        return cfg;
    }

    microi_mpc::robot_model::JointLimit scaledLimit(double speed)
    {
        auto limit = getJbtC12aDefaultLimits();
        for (size_t j = 0; j < microi_mpc::robot_model::kC12aAxes; ++j)
        {
            limit.velocity_max[j] *= speed;
            limit.acceleration_max[j] *= speed;
            limit.jerk_max[j] *= speed;
        }
        return limit;
    }

    JointPosition toJoint(const double (&values)[microi_mpc::robot_model::kC12aAxes])
    {
        JointPosition q{};
        for (size_t j = 0; j < microi_mpc::robot_model::kC12aAxes; ++j)
        {
            q[j] = values[j];
        }
        return q;
    }

    // Analytic end state of the constant-jerk cubic the QP solved, matching
    // MicroiMPC::computeStep (no backward differencing).
    void cubicEndState(const JointPosition& v0, const JointPosition& a0, const JointPosition& jerk, double dt,
                       JointPosition& v_end, JointPosition& a_end)
    {
        for (size_t j = 0; j < microi_mpc::robot_model::kC12aAxes; ++j)
        {
            v_end[j] = v0[j] + a0[j] * dt + 0.5 * jerk[j] * dt * dt;
            a_end[j] = a0[j] + jerk[j] * dt;
        }
    }

    struct SyntheticStats
    {
        int windows = 0;
        double worst_h_mm = 1e30;
        double v_at_worst = 0.0;
        int penetration_windows = 0;
        double peak_slack_mm = 0.0;
        int slack_windows = 0;
        int slack_over_hold_windows = 0;
        // How far the state was past the brake-aware set while closing:
        // max(v^2/(2a) - h), i.e. the stopping distance the margin would
        // have charged but the raw row did not.
        double brake_over_h_mm = 0.0;
        int not_converged = 0;
        double peak_ms = 0.0;
        double final_h_mm = 0.0;
        // Largest closing speed while the command was within 10 mm of the wall.
        // The last-millimetre speed is what a "satisfy the row and stop in
        // time" claim has to keep small.
        double v_near = 0.0;
    };

    SyntheticStats runSynthetic(double wall, double target, double speed, bool brake_margin, double ramp_s)
    {
        SyntheticStats out;
        const auto limit = scaledLimit(speed);
        const double a_min = limit.acceleration_max[0];
        MPCSolver mpc(productMpc(), limit, productCbf(brake_margin));
        microi_mpc::cbf::CbfConstraintBuilder row_builder(productCbf(brake_margin), limit);
        SafetyLimiter safety(limit, kDt);
        StateEstimator est(kDt);
        est.reset(JointPosition{});

        const int steps = static_cast<int>(std::lround(2.5 / kDt));
        std::vector<JointPosition> traj(static_cast<size_t>(steps) + 64);
        for (size_t i = 0; i < traj.size(); ++i)
        {
            const double t = static_cast<double>(i) * kDt;
            const double s = (t >= ramp_s) ? 1.0 : 0.5 * (1.0 - std::cos(M_PI * t / ramp_s));
            traj[i][0] = target * s;
        }
        ReferenceBuffer ref;
        ref.setReference(traj);

        std::vector<CbfRow> rows;
        for (int k = 0; k < steps; ++k)
        {
            const double q0 = est.commandPosition()[0];
            const double h_raw = wall - q0;
            rows.clear();
            if (h_raw < kActivationM)
            {
                CbfRow row;
                row.h = h_raw;
                row.grad[0] = -1.0;
                row.active = true;
                rows.push_back(row);
                if (auto kept = row_builder.finalize(est, rows); !kept)
                {
                    std::printf("synthetic finalize failed at k=%d: %s\n", k, kept.message.c_str());
                    break;
                }
            }

            auto res = mpc.compute(est, ref, static_cast<size_t>(k), rows);
            if (!res.ok())
            {
                std::printf("synthetic compute failed at k=%d: %s\n", k, res.message.c_str());
                break;
            }
            ++out.windows;

            const auto raw = res.value.next_command;
            const auto cmd = safety.clampCommand(est, raw);
            JointPosition v_end{};
            JointPosition a_end{};
            cubicEndState(est.commandVelocity(), est.commandAcceleration(), res.value.next_jerk, kDt, v_end, a_end);
            est.setCommandState(cmd, v_end, a_end);

            const double h = wall - est.commandPosition()[0];
            const double v = est.commandVelocity()[0];
            out.worst_h_mm = std::min(out.worst_h_mm, h * 1000.0);
            if (h < 0.0)
            {
                ++out.penetration_windows;
            }
            if (h * 1000.0 <= out.worst_h_mm + 1e-12)
            {
                out.v_at_worst = v;
            }
            const double slack_mm = res.value.max_slack * 1000.0;
            out.peak_slack_mm = std::max(out.peak_slack_mm, slack_mm);
            if (res.value.max_slack > 0.0)
            {
                ++out.slack_windows;
            }
            if (res.value.max_slack > kSlackHoldM)
            {
                ++out.slack_over_hold_windows;
            }
            if (!res.value.solver_converged)
            {
                ++out.not_converged;
            }
            out.peak_ms = std::max(out.peak_ms, res.value.solve_time_ms);
            if (!rows.empty() && v > 0.0 && a_min > 0.0)
            {
                out.brake_over_h_mm = std::max(out.brake_over_h_mm, (v * v / (2.0 * a_min) - h) * 1000.0);
            }
            if (h < 0.01 && v > 0.0)
            {
                out.v_near = std::max(out.v_near, v);
            }
            out.final_h_mm = h * 1000.0;
        }
        return out;
    }

    // Track variant: the reference carries a constant speed through the wall
    // region, so every window may end at nonzero velocity and the brake margin
    // has real work to do. SGR instead makes each window stop-to-stop, which is
    // why the Regulate table barely moves when the margin is toggled.
    SyntheticStats runSyntheticTrack(double wall, double target, double v_ref, double a_scale, bool brake_margin,
                                     bool sudden, double sudden_gap, double sudden_t, double activation)
    {
        SyntheticStats out;
        auto limit = scaledLimit(1.0);
        for (size_t j = 0; j < microi_mpc::robot_model::kC12aAxes; ++j)
        {
            limit.acceleration_max[j] *= a_scale;
            limit.jerk_max[j] *= a_scale;
        }
        const double a_min = limit.acceleration_max[0];
        MpcConfig cfg = productMpc();
        cfg.reference_mode = microi_mpc::mpc::ReferenceMode::kPSF;
        MPCSolver mpc(cfg, limit, productCbf(brake_margin));
        microi_mpc::cbf::CbfConstraintBuilder row_builder(productCbf(brake_margin), limit);
        SafetyLimiter safety(limit, kDt);
        StateEstimator est(kDt);
        est.reset(JointPosition{});

        const int steps = static_cast<int>(std::lround(2.5 / kDt));
        std::vector<microi_mpc::reference::NominalState> states(static_cast<size_t>(steps) + 64);
        for (size_t i = 0; i < states.size(); ++i)
        {
            const double t = static_cast<double>(i) * kDt;
            const double q = std::min(v_ref * t, target);
            states[i].time_s = t;
            states[i].position[0] = q;
            states[i].velocity[0] = (q < target) ? v_ref : 0.0;
        }
        ReferenceBuffer ref;
        ref.setStateReference(std::move(states));

        std::vector<CbfRow> rows;
        double q_wall = wall;
        bool wall_active = !sudden;
        for (int k = 0; k < steps; ++k)
        {
            if (sudden && !wall_active && static_cast<double>(k) * kDt >= sudden_t)
            {
                q_wall = est.commandPosition()[0] + sudden_gap;
                wall_active = true;
            }
            const double q0 = est.commandPosition()[0];
            const double h_raw = wall_active ? (q_wall - q0) : 1e9;
            rows.clear();
            if (h_raw < activation)
            {
                CbfRow row;
                row.h = h_raw;
                row.grad[0] = -1.0;
                row.active = true;
                rows.push_back(row);
                if (auto kept = row_builder.finalize(est, rows); !kept)
                {
                    std::printf("track finalize failed at k=%d: %s\n", k, kept.message.c_str());
                    break;
                }
            }

            auto res = mpc.compute(est, ref, static_cast<size_t>(k), rows);
            if (!res.ok())
            {
                std::printf("track compute failed at k=%d: %s\n", k, res.message.c_str());
                break;
            }
            ++out.windows;

            const auto raw = res.value.next_command;
            const auto cmd = safety.clampCommand(est, raw);
            JointPosition v_end{};
            JointPosition a_end{};
            cubicEndState(est.commandVelocity(), est.commandAcceleration(), res.value.next_jerk, kDt, v_end, a_end);
            est.setCommandState(cmd, v_end, a_end);

            const double h = wall - est.commandPosition()[0];
            const double v = est.commandVelocity()[0];
            out.worst_h_mm = std::min(out.worst_h_mm, h * 1000.0);
            if (h < 0.0)
            {
                ++out.penetration_windows;
            }
            if (h * 1000.0 <= out.worst_h_mm + 1e-12)
            {
                out.v_at_worst = v;
            }
            out.peak_slack_mm = std::max(out.peak_slack_mm, res.value.max_slack * 1000.0);
            if (res.value.max_slack > 0.0)
            {
                ++out.slack_windows;
            }
            if (res.value.max_slack > kSlackHoldM)
            {
                ++out.slack_over_hold_windows;
            }
            if (!res.value.solver_converged)
            {
                ++out.not_converged;
            }
            out.peak_ms = std::max(out.peak_ms, res.value.solve_time_ms);
            if (!rows.empty() && v > 0.0 && a_min > 0.0)
            {
                out.brake_over_h_mm = std::max(out.brake_over_h_mm, (v * v / (2.0 * a_min) - h) * 1000.0);
            }
            if (h < 0.01 && v > 0.0)
            {
                out.v_near = std::max(out.v_near, v);
            }
            out.final_h_mm = h * 1000.0;
        }
        return out;
    }

    struct SceneStats
    {
        bool ran = false;
        int windows = 0;
        double min_h_mm = 1e30;
        double min_signed_mm = 1e30;
        double peak_slack_mm = 0.0;
        int slack_over_hold_windows = 0;
        int active_windows = 0;
        int not_converged = 0;
        double mean_ms = 0.0;
        double peak_ms = 0.0;
        double goal_err_mrad = 0.0;
        double final_speed = 0.0;
        bool settled = false;
        int active_cbf_windows = 0;
        // Windows that bought slack while the raw geometry was still clear:
        // the row was born with h_eff < 0, i.e. the activation radius was
        // smaller than the stopping distance the margin charged.
        int born_violated_windows = 0;
    };

    SceneStats runScene(double speed, bool brake_margin, double activation, const std::string& scene_dir)
    {
        using namespace microi_mpc;
        SceneStats out;
        const auto limit = scaledLimit(speed);

        MicroiMPC stream;
        stream.model().setJointLimit(limit);
        MicroiMPCConfig cfg;
        cfg.control_period = kDt;
        cfg.mpc = productMpc();
        cfg.cbf = productCbf(brake_margin);
        cfg.sgr.enabled = true;
        cfg.collision.activation_distance_m = activation;
        if (auto r = stream.configure(cfg); !r)
        {
            std::printf("scene configure failed: %s\n", r.message.c_str());
            return out;
        }
        if (auto r = stream.loadScene(scene_dir); !r)
        {
            std::printf("scene load failed: %s\n", r.message.c_str());
            return out;
        }
        stream.reset(toJoint(robot_model::kDefaultC12aPark));
        if (auto r = stream.setGoal(toJoint(robot_model::kDefaultC12aLoadGoal)); !r)
        {
            std::printf("scene setGoal failed: %s\n", r.message.c_str());
            return out;
        }
        out.ran = true;

        auto jointError = [](const JointPosition& a, const JointPosition& b)
        {
            double worst = 0.0;
            for (size_t j = 0; j < robot_model::kC12aAxes; ++j)
            {
                worst = std::max(worst, std::abs(a[j] - b[j]));
            }
            return worst;
        };

        int settle_windows = 0;
        const int max_windows = static_cast<int>(std::lround(8.0 / kDt));
        for (int k = 0; k < max_windows; ++k)
        {
            auto step = stream.computeStep();
            if (!step)
            {
                std::printf("scene computeStep failed at k=%d: %s\n", k, step.message.c_str());
                break;
            }
            ++out.windows;
            out.peak_slack_mm = std::max(out.peak_slack_mm, step.value.max_slack * 1000.0);
            if (step.value.max_slack > kSlackHoldM)
            {
                ++out.slack_over_hold_windows;
            }
            out.active_windows += (step.value.active_cbf_rows > 0) ? 1 : 0;
            if (!step.value.solver_converged)
            {
                ++out.not_converged;
            }
            out.peak_ms = std::max(out.peak_ms, step.value.solve_time_ms);
            out.mean_ms += step.value.solve_time_ms;
            if (step.value.max_slack > 0.0 && step.value.min_barrier_h > 0.0)
            {
                ++out.born_violated_windows;
            }
            if (step.value.active_cbf)
            {
                ++out.active_cbf_windows;
            }

            const auto q = stream.estimator().commandPosition();
            auto clear = stream.barrierClearanceAt(q);
            if (clear)
            {
                out.min_h_mm = std::min(out.min_h_mm, clear.value.h * 1000.0);
                out.min_signed_mm = std::min(out.min_signed_mm, clear.value.signed_distance_m * 1000.0);
            }

            double vmax = 0.0;
            for (size_t j = 0; j < robot_model::kC12aAxes; ++j)
            {
                vmax = std::max(vmax, std::abs(stream.estimator().commandVelocity()[j]));
            }
            const double err = jointError(q, toJoint(robot_model::kDefaultC12aLoadGoal));
            if (err < 0.01 && vmax < 0.05)
            {
                ++settle_windows;
                if (settle_windows > 20)
                {
                    out.settled = true;
                    out.goal_err_mrad = err * 1000.0;
                    out.final_speed = vmax;
                    break;
                }
            }
            else
            {
                settle_windows = 0;
            }
            out.goal_err_mrad = err * 1000.0;
            out.final_speed = vmax;
        }
        if (out.windows > 0)
        {
            out.mean_ms /= static_cast<double>(out.windows);
        }
        return out;
    }

}  // namespace

int main(int argc, char** argv)
{
    const std::string mode = argc > 1 ? argv[1] : "all";
    const bool run_synthetic = mode == "all" || mode == "synthetic";
    const bool run_scene = mode == "all" || mode == "scene";

    if (run_synthetic)
    {
        const double wall = 0.05;
        const double target = 0.8;
        const double ramp_s = 0.6;
        const double speeds[] = {0.05, 0.1, 0.2, 0.5, 1.0};

        std::printf(
            "== synthetic Regulate: h = %.3f - q0, static target %.1f, cosine ramp %.1f s, activation %.2f m ==\n",
            wall, target, ramp_s, kActivationM);
        std::printf("%6s %7s %8s %8s %9s %8s %8s %9s %7s %9s %8s %8s\n", "speed", "margin", "windows", "stop_gap",
                    "worst_h", "v_worst", "pen_win", "peak_slack", "slack>1", "brake_over", "not_conv", "peak_ms");
        for (const double speed : speeds)
        {
            for (const bool margin : {true, false})
            {
                const auto s = runSynthetic(wall, target, speed, margin, ramp_s);
                std::printf("%6.2f %7s %8d %8.1f %9.1f %8.2f %8d %9.2f %7d %9.1f %8d %8.2f\n", speed,
                            margin ? "on" : "off", s.windows, s.final_h_mm, s.worst_h_mm, s.v_at_worst,
                            s.penetration_windows, s.peak_slack_mm, s.slack_over_hold_windows, s.brake_over_h_mm,
                            s.not_converged, s.peak_ms);
            }
        }
        std::printf("units: stop_gap/worst_h/peak_slack/brake_over in mm; v_worst in rad/s\n\n");

        const double vrefs[] = {1.0, 1.9};
        const double a_scales[] = {1.0, 0.5, 0.25};
        std::printf(
            "== synthetic Track: constant reference speed through the wall, speed_scale 1.0, activation %.2f m ==\n",
            kActivationM);
        std::printf("%8s %8s %7s %8s %9s %9s %8s %9s %7s %9s %8s %8s\n", "v_ref", "a_scale", "margin", "windows",
                    "stop_gap", "worst_h", "pen_win", "peak_slack", "slack>1", "brake_over", "v_near", "not_conv");
        for (const double v_ref : vrefs)
        {
            for (const double a_scale : a_scales)
            {
                for (const bool margin : {true, false})
                {
                    const auto s =
                        runSyntheticTrack(wall, target, v_ref, a_scale, margin, false, 0.0, 0.0, kActivationM);
                    std::printf("%8.2f %8.2f %7s %8d %9.1f %9.1f %8d %9.2f %7d %9.1f %8.2f %8d\n", v_ref, a_scale,
                                margin ? "on" : "off", s.windows, s.final_h_mm, s.worst_h_mm, s.penetration_windows,
                                s.peak_slack_mm, s.slack_over_hold_windows, s.brake_over_h_mm, s.v_near,
                                s.not_converged);
                }
            }
        }
        std::printf(
            "units: stop_gap/worst_h/peak_slack/brake_over in mm; v_near in rad/s; stopping time "
            "v_max/a_max = %.2f / %.2f / %.2f s vs horizon %.2f s\n\n",
            2.0 / 6.0, 2.0 / 3.0, 2.0 / 1.5, static_cast<double>(productMpc().horizon) * kDt);

        const double sudden_gap = 0.10;
        const double sudden_t = 0.5;
        std::printf("== synthetic Track, obstacle appears at t=%.1f s, %.0f mm ahead ==\n", sudden_t,
                    sudden_gap * 1000.0);
        std::printf("%8s %8s %7s %8s %9s %9s %8s %9s %7s %9s %8s %8s\n", "v_ref", "a_scale", "margin", "windows",
                    "stop_gap", "worst_h", "pen_win", "peak_slack", "slack>1", "brake_over", "v_near", "not_conv");
        for (const double v_ref : vrefs)
        {
            for (const double a_scale : a_scales)
            {
                for (const bool margin : {true, false})
                {
                    const auto s = runSyntheticTrack(wall, target, v_ref, a_scale, margin, true, sudden_gap, sudden_t,
                                                     kActivationM);
                    std::printf("%8.2f %8.2f %7s %8d %9.1f %9.1f %8d %9.2f %7d %9.1f %8.2f %8d\n", v_ref, a_scale,
                                margin ? "on" : "off", s.windows, s.final_h_mm, s.worst_h_mm, s.penetration_windows,
                                s.peak_slack_mm, s.slack_over_hold_windows, s.brake_over_h_mm, s.v_near,
                                s.not_converged);
                }
            }
        }
        std::printf("units: stop_gap/worst_h/peak_slack/brake_over in mm; v_near in rad/s\n\n");

        const double far_wall = 1.5;
        const double far_target = 2.0;
        const double far_vref = 1.9;
        const struct
        {
            double activation;
            double a_scale;
        } far_cases[] = {{2.5, 0.25}, {0.5, 0.25}, {2.5, 1.0}, {0.5, 1.0}};
        std::printf(
            "== synthetic Track, wall %.1f rad out, target %.1f, v_ref %.1f; a_scale 0.25 needs %.2f rad "
            "to stop (> horizon travel %.2f rad) ==\n",
            far_wall, far_target, far_vref, far_vref * far_vref / (2.0 * 1.5), far_vref * 16 * kDt);
        std::printf("%8s %10s %7s %9s %9s %8s %9s %7s %8s %8s\n", "a_scale", "activ", "margin", "stop_gap", "worst_h",
                    "pen_win", "peak_slack", "slack>1", "v_near", "not_conv");
        for (const auto& c : far_cases)
        {
            for (const bool margin : {true, false})
            {
                const auto s =
                    runSyntheticTrack(far_wall, far_target, far_vref, c.a_scale, margin, false, 0.0, 0.0, c.activation);
                std::printf("%8.2f %10.2f %7s %9.1f %9.1f %8d %9.2f %7d %8.2f %8d\n", c.a_scale, c.activation,
                            margin ? "on" : "off", s.final_h_mm, s.worst_h_mm, s.penetration_windows, s.peak_slack_mm,
                            s.slack_over_hold_windows, s.v_near, s.not_converged);
            }
        }
        std::printf("units: stop_gap/worst_h/peak_slack in mm; v_near in rad/s\n\n");
    }

    if (run_scene)
    {
        const std::string scene_dir = microi_mpc::collision::SceneLoader::resolveSceneDir();
        if (scene_dir.empty())
        {
            std::printf("scene: no cell directory resolved, skipping\n");
        }
        else
        {
            const double speeds[] = {0.05, 0.1, 0.4, 1.0};
            std::printf("== C12A park->load deep-through (scene: %s) ==\n", scene_dir.c_str());
            std::printf("%6s %7s %8s %9s %11s %10s %8s %8s %9s %10s %9s %9s\n", "speed", "margin", "windows", "min_h",
                        "min_signed", "peak_slack", "slack>1", "active_w", "not_conv", "goal_err", "active_cbf",
                        "settled");
            for (const double speed : speeds)
            {
                for (const bool margin : {true, false})
                {
                    const auto s = runScene(speed, margin, kActivationM, scene_dir);
                    if (!s.ran)
                    {
                        continue;
                    }
                    std::printf("%6.2f %7s %8d %9.1f %11.1f %10.2f %8d %8d %9d %10.1f %9d %9s\n", speed,
                                margin ? "on" : "off", s.windows, s.min_h_mm, s.min_signed_mm, s.peak_slack_mm,
                                s.slack_over_hold_windows, s.active_windows, s.not_converged, s.goal_err_mrad,
                                s.active_cbf_windows, s.settled ? "yes" : "no");
                }
            }
            std::printf("units: h/slack in mm, goal_err in mrad\n\n");

            const double act_speeds[] = {0.4, 1.0};
            const double activations[] = {0.10, 0.15, 0.25, 0.35, 0.50, 0.75, 1.00};
            std::printf("== activation-radius sweep, brake margin on ==\n");
            std::printf("%6s %6s %8s %9s %11s %10s %8s %11s %8s %9s\n", "speed", "activ", "windows", "min_h",
                        "min_signed", "peak_slack", "slack>1", "born_viol", "mean_ms", "not_conv");
            for (const double speed : act_speeds)
            {
                for (const double activation : activations)
                {
                    const auto s = runScene(speed, true, activation, scene_dir);
                    if (!s.ran)
                    {
                        continue;
                    }
                    std::printf("%6.2f %6.2f %8d %9.1f %11.1f %10.2f %8d %11d %8.2f %9d\n", speed, activation,
                                s.windows, s.min_h_mm, s.min_signed_mm, s.peak_slack_mm, s.slack_over_hold_windows,
                                s.born_violated_windows, s.mean_ms, s.not_converged);
                }
            }
            std::printf("units: h/slack in mm; born_viol = windows that bought slack while geometry was clear\n");
        }
    }
    return 0;
}

// Scratch probe: per-step trace of the tracking MPC against a synthetic wall
// barrier on joint 0, h(q) = wall - q[0].
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <vector>

#include "microi_mpc/cbf/cbf_constraint_builder.h"
#include "microi_mpc/constants.h"
#include "microi_mpc/mpc/mpc_solver.h"
#include "microi_mpc/robot_model/jbt_c12a_limits.h"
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

int main(int argc, char **argv)
{
    constexpr double dt = microi_mpc::constants::kDefaultControlPeriodSeconds;
    const double wall = argc > 1 ? std::atof(argv[1]) : 0.05;
    const double target = argc > 2 ? std::atof(argv[2]) : 0.4;
    // Default span in seconds, not frames, so the probe covers the same motion
    // whatever the control period is.
    const int steps = argc > 3 ? std::atoi(argv[3]) : static_cast<int>(std::lround(0.96 / dt));
    const bool use_cbf = argc > 4 ? std::atoi(argv[4]) != 0 : true;
    const bool verbose = std::getenv("PROBE_VERBOSE") != nullptr;

    MpcConfig cfg;
    cfg.horizon = 16;
    cfg.dt = dt;
    cfg.weight_tracking = 50.0;
    cfg.weight_velocity = 0.05;
    cfg.weight_acceleration = 0.01;
    cfg.terminal_weight_factor = 8.0;

    CbfConfig cbf;
    cbf.enabled = true;
    cbf.max_rows = 4;
    cbf.safety.margin.growth_per_step_m = 0.0;
    cbf.safety.margin.brake_margin_knots = cbf::KnotSelection::kNone;
    cbf.decay.margin.brake_margin_knots = cbf::KnotSelection::kNone;
    if (argc > 5)
    {
        cbf.slack.weight_linear = std::atof(argv[5]);
    }
    if (argc > 6)
    {
        cbf.slack.weight_quadratic = std::atof(argv[6]);
    }
    if (argc > 7)
    {
        cbf.constrained_step_stride = std::atoi(argv[7]);
    }
    if (argc > 8)
    {
        cbf.safety.margin.growth_per_step_m = std::atof(argv[8]);
    }
    if (argc > 9)
    {
        cfg.max_solver_iterations = std::atoi(argv[9]);
    }
    if (argc > 10)
    {
        cfg.polish = std::atoi(argv[10]) != 0;
    }
    if (argc > 11)
    {
        cfg.solver_eps_abs = std::atof(argv[11]);
        cfg.solver_eps_rel = cfg.solver_eps_abs;
    }

    const auto limits = getJbtC12aDefaultLimits();
    MPCSolver mpc(cfg, limits, cbf);
    SafetyLimiter safety(limits, dt);
    StateEstimator est(dt);
    est.reset(JointPosition{});

    // Feasible smooth ramp to `target`, then hold: a cosine profile keeps
    // v/a/j well inside the C12A limits, so the tracking layer can follow it
    // exactly and any deviation is attributable to the barrier.
    const double ramp_s = 1.5;
    std::vector<JointPosition> traj(static_cast<size_t>(steps) + 64, JointPosition{});
    for (size_t i = 0; i < traj.size(); ++i)
    {
        const double t = static_cast<double>(i) * dt;
        const double s = (t >= ramp_s) ? 1.0 : 0.5 * (1.0 - std::cos(M_PI * t / ramp_s));
        traj[i][0] = target * s;
    }
    ReferenceBuffer ref;
    ref.setReference(traj);

    std::printf("wall=%.4f target=%.3f cbf=%d gamma=%.3f eps=%.0e maxit=%d\n", wall, target, use_cbf ? 1 : 0,
                cbf.decay_gamma, cfg.solver_eps_abs, cfg.max_solver_iterations);
    std::printf("%4s %9s %9s %9s %9s %9s %9s %8s %6s %6s %7s\n", "k", "q0", "h", "u0", "gamma*h", "v", "slack", "min_h",
                "clamp", "iters", "ms");

    double worst_h = 1e30;
    double peak_slack = 0.0;
    double peak_v = 0.0;
    int clamps = 0;
    double peak_clamp = 0.0;
    int peak_iters = 0;
    long total_iters = 0;
    double peak_ms = 0.0;
    int no_conv = 0;
    std::vector<CbfRow> rows;
    for (int k = 0; k < steps; ++k)
    {
        const double q0 = est.commandPosition()[0];
        const double h = wall - q0;
        rows.clear();
        if (use_cbf)
        {
            CbfRow row;
            row.h = h;
            row.grad[0] = -1.0;
            row.active = true;
            rows.push_back(row);
        }

        auto res = mpc.compute(est, ref, static_cast<size_t>(k), rows);
        if (!res.ok())
        {
            std::printf("compute failed at k=%d: %s\n", k, res.message.c_str());
            return 1;
        }
        const auto raw = res.value.next_command;
        const auto cmd = safety.clampCommand(est, raw);
        const bool clamped = std::abs(cmd[0] - raw[0]) > 1e-12;
        est.pushCommand(cmd);
        worst_h = std::min(worst_h, wall - est.commandPosition()[0]);
        peak_slack = std::max(peak_slack, res.value.max_slack);
        peak_iters = std::max(peak_iters, res.value.solver_iterations);
        total_iters += res.value.solver_iterations;
        peak_ms = std::max(peak_ms, res.value.solve_time_ms);
        no_conv += res.value.solver_converged ? 0 : 1;
        peak_v = std::max(peak_v, std::abs(est.commandVelocity()[0]));
        clamps += clamped ? 1 : 0;
        peak_clamp = std::max(peak_clamp, std::abs(cmd[0] - raw[0]));

        if (verbose && (k % 10 == 0 || h < 0.0 || res.value.solver_iterations > 400))
        {
            std::printf("%4d %+9.5f %+9.5f %+9.6f %+9.6f %+9.4f %9.6f %+8.4f %6s %6d %7.3f\n", k, q0, h, raw[0] - q0,
                        cbf.decay_gamma * h, est.commandVelocity()[0], res.value.max_slack, res.value.min_predicted_h,
                        res.value.solver_converged ? (clamped ? "yes" : "")
                                                   : (res.value.solver_iterations >= 4000 ? "MAXIT" : "STAT"),
                        res.value.solver_iterations, res.value.solve_time_ms);
        }
    }
    const auto q = est.commandPosition();
    std::printf(
        "\nfinal q0=%+.5f  worst_h=%+.5f (%.1f mm past the wall)  peak_slack=%.5f"
        "  peak_v=%.3f  clamps=%d/%d(max %.1e)  iters=%d(avg %.0f)  peak_ms=%.1f  not_conv=%d\n",
        q[0], worst_h, -worst_h * 1000.0, peak_slack, peak_v, clamps, steps, peak_clamp, peak_iters,
        static_cast<double>(total_iters) / steps, peak_ms, no_conv);
    return 0;
}

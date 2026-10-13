/*
 * microi_mpc - Shared fixtures for the C++ tests
 *
 * Builders several suites must agree on: the QP configuration the wall / limiter
 * assertions were tuned at, its matching CBF config, the synthetic wall row
 * and the scene-loading options the planner tests share. Header-only and
 * inline so the single GTest target picks it up without CMake changes.
 */

#pragma once

#include <utility>

#include "microi_mpc/cbf/cbf_config.h"
#include "microi_mpc/cbf/cbf_row.h"
#include "microi_mpc/collision/scene_loader.h"
#include "microi_mpc/constants.h"
#include "microi_mpc/mpc/mpc_config.h"

namespace microi_mpc::test
{

    /// QP configuration the wall-distance and limiter-correction assertions were
    /// tuned on: 32 ms window, 16 steps, warm-started, no jerk regularization.
    inline mpc::MpcConfig trackingConfig()
    {
        mpc::MpcConfig c;
        c.horizon = 16;
        c.dt = 0.032;
        c.weight_tracking = 50.0;
        c.weight_velocity = 0.05;
        c.weight_acceleration = 0.01;
        c.weight_jerk = 0.0;
        c.solver_eps_abs = 3.0e-5;
        c.solver_eps_rel = 3.0e-5;
        c.solver_warm_start = true;
        c.terminal_weight_factor = 8.0;
        return c;
    }

    /// CBF config that isolates the barrier from the margin machinery: no
    /// growth ramp, no brake margin, dense rows, slack balanced at the tuned
    /// 1e5 / 1e3.
    inline cbf::CbfConfig enabledCbf()
    {
        cbf::CbfConfig c;
        c.enabled = true;
        c.safety.hard_knots = cbf::KnotSelection::kNone;  // explicit soft-barrier fixture
        c.max_rows = 4;
        c.safety.margin.growth_per_step_m = 0.0;
        c.safety.margin.brake_margin_knots = cbf::KnotSelection::kNone;
        c.decay.margin.brake_margin_knots = cbf::KnotSelection::kNone;
        c.constrained_step_stride = 1;  // exercise the dense formulation
        c.slack.weight_quadratic = 1.0e5;
        c.slack.weight_linear = 1.0e3;  // wall-settling behaviour was tuned at 1e3
        return c;
    }

    /// A barrier that shrinks as joint 0 advances: h(q) = h_at_zero - q[0], so
    /// grad h = [-1, 0, ...] and the reachable set is q[0] <= h_at_zero.
    inline cbf::CbfRow wallOnJoint0(double h_at_zero, double q0_now)
    {
        cbf::CbfRow row;
        row.h = h_at_zero - q0_now;
        row.grad[0] = -1.0;
        row.active = true;
        row.link_index = 1;
        return row;
    }

    /// Pin a config to one backend. Tests that assert ADMM-specific behaviour
    /// (capped iterates, unconverged escalation, wall-clock timing) must pin
    /// OSQP; Clarabel coverage lives in test_qp_backends.cpp.
    inline mpc::MpcConfig withBackend(mpc::MpcConfig c, mpc::QpBackend backend)
    {
        c.qp_backend = backend;
        return c;
    }

    inline mpc::MpcConfig osqpConfig(mpc::MpcConfig c) { return withBackend(std::move(c), mpc::QpBackend::kOsqp); }

    inline mpc::MpcConfig clarabelConfig(mpc::MpcConfig c)
    {
        return withBackend(std::move(c), mpc::QpBackend::kClarabel);
    }

    /// Scene options the planner tests share: the table pieces excluded by the
    /// C12A declaration, no flange tools so the planned start / goal is the
    /// arm alone.
    inline collision::SceneLoaderOptions cellOptions()
    {
        collision::SceneLoaderOptions options;
        options.excluded_static_pieces = {constants::kC12aMachineTableDeviceId};
        options.load_flange_tools = false;
        return options;
    }

}  // namespace microi_mpc::test

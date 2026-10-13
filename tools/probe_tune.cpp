// One-factor sweep of the knobs in example/python/realtime.py --strategy regulate.
// Hysteresis / ADMM clip / synthetic wall have their own probes.
//
//   cmake --build build -j$(nproc) --target microi_mpc_shared
//   g++ -O2 -std=c++17 -Iinclude -I/usr/include/eigen3 \
//       tools/probe_tune.cpp -Lbuild -lmicroi_mpc \
//       -Wl,-rpath,$PWD/build -o build/probe_tune
//   ./build/probe_tune [scene_dir] [seconds]
#include <cmath>
#include <cstdio>
#include <functional>
#include <string>
#include <vector>

#include "microi_mpc/collision/scene_loader.h"
#include "microi_mpc/constants.h"
#include "microi_mpc/robot_model/jbt_c12a_limits.h"
#include "microi_mpc/runtime/microi_mpc_runtime.h"

using namespace microi_mpc;

namespace
{

    const JointPosition kStart{2.03518, 1.07961, -0.84365, 0.693947, -1.15733, -1.56964};
    const JointPosition kGoal{1.63518, 0.929613, -1.59365, 2.84395, 1.64267, -1.56964};

    constexpr double kSpeed = 0.05;
    constexpr double kPeriod = 0.032;
    constexpr int kHorizon = 32;

    MicroiMPCConfig baseline()
    {
        MicroiMPCConfig c;
        c.control_period = kPeriod;
        c.mpc.dt = kPeriod;
        c.mpc.horizon = kHorizon;
        c.mpc.weight_tracking = 100.0;
        c.mpc.weight_jerk = 0.5;
        c.mpc.polish = false;
        c.cbf.enabled = true;
        c.cbf.slack.weight_quadratic = 1.0e6;
        c.collision.safe_distance_m = 0.015;
        c.collision.witness_hysteresis_m = 0.005;
        return c;
    }

    struct Stats
    {
        bool ok = true;
        std::string error;
        int windows = 0;
        int converged = 0;
        int opposing = 0;
        int slack_1mm = 0;
        double max_slack = 0.0;
        double min_h = 1e9;
        double mean_ms = 0.0;
        double peak_ms = 0.0;
        double remain = 0.0;
        double max_w0 = 0.0;
        /// Cross-window first-window jerk jumps: count of |dw| > 0.5 j_max
        /// (scaled) and the worst jump in units of j_max. The wire-side
        /// smoothness reading the solver-side metrics above cannot give.
        int jerk_jumps = 0;
        double max_jump_j = 0.0;
        bool settled = false;
    };

    Stats runOnce(const MicroiMPCConfig& cfg, const std::string& scene, double max_s)
    {
        Stats out;
        auto limit = robot_model::getJbtC12aDefaultLimits();
        for (size_t j = 0; j < robot_model::kC12aAxes; ++j)
        {
            limit.velocity_max[j] *= kSpeed;
            limit.acceleration_max[j] *= kSpeed;
            limit.jerk_max[j] *= kSpeed;
        }

        MicroiMPC stream;
        stream.model().setJointLimit(limit);
        if (auto r = stream.configure(cfg); !r)
        {
            out.ok = false;
            out.error = r.message;
            return out;
        }
        if (cfg.cbf.enabled)
        {
            if (auto r = stream.loadScene(scene); !r)
            {
                out.ok = false;
                out.error = r.message;
                return out;
            }
        }
        stream.reset(kStart);
        if (auto r = stream.setGoal(kGoal); !r)
        {
            out.ok = false;
            out.error = r.message;
            return out;
        }

        const int max_windows = std::max(1, static_cast<int>(max_s / cfg.control_period));
        double sum_ms = 0.0;
        JointPosition prev_w{};
        bool have_prev = false;
        for (int k = 0; k < max_windows; ++k)
        {
            auto step = stream.computeStep();
            if (!step)
            {
                out.ok = false;
                out.error = step.message;
                return out;
            }
            ++out.windows;
            sum_ms += step.value.solve_time_ms;
            out.peak_ms = std::max(out.peak_ms, step.value.solve_time_ms);
            out.max_slack = std::max(out.max_slack, step.value.max_slack);
            out.min_h = std::min(out.min_h, step.value.min_barrier_h);
            out.max_w0 = std::max(out.max_w0, step.value.max_w0_tilde);
            {
                double jump = 0.0;
                if (have_prev)
                {
                    for (size_t j = 0; j < robot_model::kC12aAxes; ++j)
                    {
                        jump = std::max(jump, std::abs(step.value.jerk[j] - prev_w[j]));
                    }
                }
                const double j_lim = limit.jerk_max[0];
                if (jump > 0.5 * j_lim)
                {
                    ++out.jerk_jumps;
                }
                out.max_jump_j = std::max(out.max_jump_j, jump / j_lim);
                prev_w = step.value.jerk;
                have_prev = true;
            }
            if (step.value.solver_converged)
            {
                ++out.converged;
            }
            if (step.value.opposing_rows)
            {
                ++out.opposing;
            }
            if (step.value.max_slack > 0.001)
            {
                ++out.slack_1mm;
            }
            double dq = 0.0;
            for (size_t j = 0; j < robot_model::kC12aAxes; ++j)
            {
                dq = std::max(dq, std::abs(step.value.command_rad[j] - kGoal[j]));
            }
            out.remain = dq;
            if (dq < constants::kGoalSettleRad)
            {
                out.settled = true;
                break;
            }
        }
        out.mean_ms = out.windows > 0 ? sum_ms / static_cast<double>(out.windows) : 0.0;
        return out;
    }

    void printRow(const char* group, const char* tag, const Stats& st)
    {
        if (!st.ok)
        {
            std::printf("%-8s %-14s FAIL  %s\n", group, tag, st.error.c_str());
            return;
        }
        const double conv = st.windows > 0 ? 100.0 * st.converged / st.windows : 0.0;
        std::printf("%-8s %-14s %3d %d  %6.2f %7.2f  %3d %3d  %5.1f %4.2f %5.2f  %6.3f %6.4f  %4d %5.2f\n", group, tag,
                    st.windows, static_cast<int>(st.settled), st.max_slack * 1000.0, st.min_h * 1000.0, st.slack_1mm,
                    st.opposing, conv, st.mean_ms, st.peak_ms, st.remain, st.max_w0, st.jerk_jumps, st.max_jump_j);
    }

}  // namespace

int main(int argc, char** argv)
{
    const std::string scene = (argc > 1 && argv[1][0] != '\0') ? argv[1] : collision::SceneLoader::resolveSceneDir();
    const double max_s = argc > 2 ? std::atof(argv[2]) : 6.0;

    std::printf(
        "baseline  park→load  speed=%.2f  T=%.0f ms  N=%d  wt=100  wj=0.5  "
        "safe=15 mm  slackQ=1e6  stride=1  polish=off  %.1f s\n",
        kSpeed, kPeriod * 1000.0, kHorizon, max_s);
    std::printf("%-8s %-14s win S  ξmaxmm   hminmm  >1mm opp  conv%%  tms  peak  remain  |w0|  Δw50 maxΔw/j\n", "group",
                "knob");

    using Patch = std::function<void(MicroiMPCConfig&)>;
    const std::vector<std::pair<const char*, std::vector<std::pair<const char*, Patch>>>> groups = {
        {"base",
         {
             {"as-script", [](MicroiMPCConfig&) {}},
             {"cbf-off", [](MicroiMPCConfig& c) { c.cbf.enabled = false; }},
         }},
        {"cost",
         {
             {"wt=10", [](MicroiMPCConfig& c) { c.mpc.weight_tracking = 10.0; }},
             {"wt=200", [](MicroiMPCConfig& c) { c.mpc.weight_tracking = 200.0; }},
             {"wj=0", [](MicroiMPCConfig& c) { c.mpc.weight_jerk = 0.0; }},
             {"wj=0.05", [](MicroiMPCConfig& c) { c.mpc.weight_jerk = 0.05; }},
             {"wa=0", [](MicroiMPCConfig& c) { c.mpc.weight_acceleration = 0.0; }},
             {"wa=1", [](MicroiMPCConfig& c) { c.mpc.weight_acceleration = 1.0; }},
             {"wv=0", [](MicroiMPCConfig& c) { c.mpc.weight_velocity = 0.0; }},
             {"wv=10", [](MicroiMPCConfig& c) { c.mpc.weight_velocity = 10.0; }},
         }},
        {"cbf",
         {
             {"gamma=0", [](MicroiMPCConfig& c) { c.cbf.decay_gamma = 0.0; }},
             {"gamma=0.2", [](MicroiMPCConfig& c) { c.cbf.decay_gamma = 0.2; }},
             {"grow=0", [](MicroiMPCConfig& c) { c.cbf.safety.margin.growth_per_step_m = 0.0; }},
             {"grow=2mm", [](MicroiMPCConfig& c) { c.cbf.safety.margin.growth_per_step_m = 0.002; }},
             {"brake-off",
              [](MicroiMPCConfig& c)
              {
                  c.cbf.safety.margin.brake_margin_knots = cbf::KnotSelection::kNone;
                  c.cbf.decay.margin.brake_margin_knots = cbf::KnotSelection::kNone;
              }},
             {"stride=4", [](MicroiMPCConfig& c) { c.cbf.constrained_step_stride = 4; }},
             {"rows=4", [](MicroiMPCConfig& c) { c.cbf.max_rows = 4; }},
             {"scale=1mm", [](MicroiMPCConfig& c) { c.cbf.barrier_length_scale_m = 0.001; }},
             {"scale=100mm", [](MicroiMPCConfig& c) { c.cbf.barrier_length_scale_m = 0.100; }},
             {"softmin1mm", [](MicroiMPCConfig& c) { c.cbf.soft_min_temperature_m = 0.001; }},
             {"softmin2mm", [](MicroiMPCConfig& c) { c.cbf.soft_min_temperature_m = 0.002; }},
             {"softmin5mm", [](MicroiMPCConfig& c) { c.cbf.soft_min_temperature_m = 0.005; }},
         }},
        {"slack",
         {
             {"Q=1e4", [](MicroiMPCConfig& c) { c.cbf.slack.weight_quadratic = 1.0e4; }},
             {"Q=1e5", [](MicroiMPCConfig& c) { c.cbf.slack.weight_quadratic = 1.0e5; }},
             {"L=0", [](MicroiMPCConfig& c) { c.cbf.slack.weight_linear = 0.0; }},
             {"L=1e4", [](MicroiMPCConfig& c) { c.cbf.slack.weight_linear = 1.0e4; }},
         }},
        {"geom",
         {
             {"safe=5mm", [](MicroiMPCConfig& c) { c.collision.safe_distance_m = 0.005; }},
             {"safe=30mm", [](MicroiMPCConfig& c) { c.collision.safe_distance_m = 0.030; }},
             {"act=50mm", [](MicroiMPCConfig& c) { c.collision.activation_distance_m = 0.050; }},
             {"K=1", [](MicroiMPCConfig& c) { c.collision.max_rows_per_group = 1; }},
         }},
        {"term",
         {
             {"tf=2", [](MicroiMPCConfig& c) { c.mpc.terminal_weight_factor = 2.0; }},
             {"tf=10", [](MicroiMPCConfig& c) { c.mpc.terminal_weight_factor = 10.0; }},
             {"tv=0", [](MicroiMPCConfig& c) { c.mpc.weight_terminal_velocity = 0.0; }},
             {"tv=50", [](MicroiMPCConfig& c) { c.mpc.weight_terminal_velocity = 50.0; }},
             {"ta=0", [](MicroiMPCConfig& c) { c.mpc.weight_terminal_acceleration = 0.0; }},
             {"ta=10", [](MicroiMPCConfig& c) { c.mpc.weight_terminal_acceleration = 10.0; }},
         }},
        {"solver",
         {
             {"warm-off", [](MicroiMPCConfig& c) { c.mpc.solver_warm_start = false; }},
             {"rho=1", [](MicroiMPCConfig& c) { c.mpc.solver_rho = 1.0; }},
             {"adap-off", [](MicroiMPCConfig& c) { c.mpc.solver_adaptive_rho = false; }},
         }},
        {"window",
         {
             {"N=8", [](MicroiMPCConfig& c) { c.mpc.horizon = 8; }},
             {"N=64", [](MicroiMPCConfig& c) { c.mpc.horizon = 64; }},
             {"T=16ms",
              [](MicroiMPCConfig& c)
              {
                  c.control_period = 0.016;
                  c.mpc.dt = 0.016;
              }},
             {"T=64ms",
              [](MicroiMPCConfig& c)
              {
                  c.control_period = 0.064;
                  c.mpc.dt = 0.064;
              }},
         }},
    };

    int rc = 0;
    for (const auto& g : groups)
    {
        for (const auto& kn : g.second)
        {
            MicroiMPCConfig cfg = baseline();
            kn.second(cfg);
            printRow(g.first, kn.first, runOnce(cfg, scene, max_s));
        }
    }
    return rc;
}

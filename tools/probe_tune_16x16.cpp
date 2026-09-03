// RealtimeLoop sweep for the 16 ms x 16 horizon cabinet recipe.
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <functional>
#include <numeric>
#include <string>
#include <utility>
#include <vector>

#include "microi_mpc/collision/scene_loader.h"
#include "microi_mpc/constants.h"
#include "microi_mpc/logger.h"
#include "microi_mpc/robot_model/jbt_c12a_limits.h"
#include "microi_mpc/runtime/microi_mpc_runtime.h"
#include "microi_mpc/runtime/realtime_loop.h"
#include "microi_mpc/transport/recording_transport.h"

using namespace microi_mpc;

namespace
{

    const JointPosition kStart{2.03518, 1.07961, -0.84365, 0.693947, -1.15733, -1.56964};
    const JointPosition kGoal{1.63518, 0.929613, -1.59365, 2.84395, 1.64267, -1.56964};
    constexpr double kSpeed = 0.3;
    constexpr double kPeriod = 0.016;
    constexpr int kPoints = 16;
    constexpr int kHorizon = 16;
    constexpr double kMaxDuration = 40.0;

    struct Variant
    {
        const char* group;
        const char* tag;
        std::function<void(MicroiMPCConfig&)> patch;
    };

    struct Stats
    {
        bool ok = false;
        std::string error;
        int steps = 0;
        bool settled = false;
        int unconverged = 0;
        int opposing = 0;
        int slack_1mm = 0;
        double max_slack_mm = 0.0;
        double max_limit_ratio = 0.0;
        double mean_solve_ms = 0.0;
        double max_solve_ms = 0.0;
        double goal_error_mrad = 0.0;
        int jerk_jumps = 0;
        int jerk_flips = 0;
        double max_delta_jerk_ratio = 0.0;
        double rms_delta_jerk_ratio = 0.0;
    };

    MicroiMPCConfig baseline()
    {
        MicroiMPCConfig cfg;
        cfg.control_period = kPeriod;
        cfg.collision.witness_hysteresis_m = 0.0;
        cfg.mpc.dt = kPeriod;
        cfg.mpc.horizon = kHorizon;
        cfg.mpc.weight_tracking = 100.0;
        cfg.mpc.weight_velocity = 0.5;
        cfg.mpc.weight_acceleration = 0.5;
        cfg.mpc.weight_jerk = 0.5;
        cfg.mpc.polish = false;
        cfg.cbf.enabled = true;
        cfg.cbf.slack_weight_quadratic = 1.0e6;
        cfg.cbf.soft_min_temperature_m = 0.010;
        cfg.cbf.brake_delay_s = 0.150;
        cfg.collision.safe_distance_m = 0.015;
        return cfg;
    }

    Stats runOnce(const MicroiMPCConfig& cfg, const std::string& scene)
    {
        Stats stats;
        auto limit = robot_model::getJbtC12aDefaultLimits();
        for (size_t axis = 0; axis < constants::kNumArmAxes; ++axis)
        {
            limit.velocity_max[axis] *= kSpeed;
            limit.acceleration_max[axis] *= kSpeed;
            limit.jerk_max[axis] *= kSpeed;
        }

        MicroiMPC stream;
        stream.model().setJointLimit(limit);
        if (auto result = stream.configure(cfg); !result)
        {
            stats.error = result.message;
            return stats;
        }
        if (auto result = stream.loadScene(scene); !result)
        {
            stats.error = result.message;
            return stats;
        }
        stream.reset(kStart);
        if (auto result = stream.setGoal(kGoal); !result)
        {
            stats.error = result.message;
            return stats;
        }
        for (int i = 0; i < 8; ++i)
        {
            if (auto result = stream.computeStep(); !result)
            {
                stats.error = result.message;
                return stats;
            }
        }
        stream.reset(kStart);
        if (auto result = stream.setGoal(kGoal); !result)
        {
            stats.error = result.message;
            return stats;
        }
        if (auto result = stream.computeStep(); !result)
        {
            stats.error = result.message;
            return stats;
        }
        stream.reset(kStart);
        if (auto result = stream.setGoal(kGoal); !result)
        {
            stats.error = result.message;
            return stats;
        }

        double solve_sum = 0.0;
        RealtimeLoopConfig loop_cfg;
        loop_cfg.sleep = false;
        loop_cfg.use_feedback = false;
        loop_cfg.check_settle = true;
        loop_cfg.max_duration_s = kMaxDuration;
        loop_cfg.points_per_segment = kPoints;
        loop_cfg.sample_period_s = constants::kAgilebotSamplePeriodSeconds;
        loop_cfg.period_s = kPeriod;
        loop_cfg.startup_hold_segments = 1;
        loop_cfg.cbf_check_stride = 0;
        loop_cfg.on_segment = [&](const SegmentDiagnostics& diag)
        {
            solve_sum += diag.solve_ms;
            stats.max_solve_ms = std::max(stats.max_solve_ms, diag.solve_ms);
            stats.max_slack_mm = std::max(stats.max_slack_mm, diag.max_slack * 1000.0);
            if (!diag.solver_converged)
            {
                ++stats.unconverged;
            }
            if (diag.opposing_rows)
            {
                ++stats.opposing;
            }
            if (diag.max_slack > constants::kBarrierHoldM)
            {
                ++stats.slack_1mm;
            }
        };

        transport::RecordingTransport recorder;
        RealtimeLoop loop;
        auto result = loop.run(stream, recorder, loop_cfg);
        if (!result)
        {
            stats.error = result.message;
            return stats;
        }
        stats.ok = true;
        stats.steps = result.value.steps;
        stats.settled = result.value.settled;
        stats.max_limit_ratio = result.value.max_limit_ratio;
        stats.mean_solve_ms = stats.steps > 0 ? solve_sum / static_cast<double>(stats.steps) : 0.0;
        for (size_t axis = 0; axis < constants::kNumArmAxes; ++axis)
        {
            stats.goal_error_mrad =
                std::max(stats.goal_error_mrad, std::abs(result.value.final_command_rad[axis] - kGoal[axis]) * 1000.0);
        }

        std::vector<JointPosition> window_jerks;
        const auto& sent = loop.sent();
        for (size_t first = kPoints; first + kPoints <= sent.size(); first += kPoints)
        {
            JointPosition jerk{};
            for (size_t axis = 0; axis < constants::kNumArmAxes; ++axis)
            {
                std::vector<double> samples;
                samples.reserve(kPoints - 1);
                for (size_t sample = first; sample + 1 < first + kPoints; ++sample)
                {
                    samples.push_back(
                        (sent[sample + 1].acceleration_rad_s2[axis] - sent[sample].acceleration_rad_s2[axis]) /
                        constants::kAgilebotSamplePeriodSeconds);
                }
                const auto mid = samples.begin() + static_cast<long>(samples.size() / 2);
                std::nth_element(samples.begin(), mid, samples.end());
                jerk[axis] = *mid;
            }
            window_jerks.push_back(jerk);
        }

        double sum_sq = 0.0;
        size_t delta_count = 0;
        for (size_t window = 1; window < window_jerks.size(); ++window)
        {
            bool jump = false;
            for (size_t axis = 0; axis < constants::kNumArmAxes; ++axis)
            {
                const double previous = window_jerks[window - 1][axis];
                const double current = window_jerks[window][axis];
                const double ratio = std::abs(current - previous) / limit.jerk_max[axis];
                stats.max_delta_jerk_ratio = std::max(stats.max_delta_jerk_ratio, ratio);
                sum_sq += ratio * ratio;
                ++delta_count;
                jump = jump || ratio > 0.5;
                if (previous * current < 0.0 && std::abs(previous) > 0.1 * limit.jerk_max[axis] &&
                    std::abs(current) > 0.1 * limit.jerk_max[axis])
                {
                    ++stats.jerk_flips;
                }
            }
            if (jump)
            {
                ++stats.jerk_jumps;
            }
        }
        stats.rms_delta_jerk_ratio = delta_count > 0 ? std::sqrt(sum_sq / static_cast<double>(delta_count)) : 0.0;
        return stats;
    }

    void printRow(const Variant& variant, const Stats& stats)
    {
        if (!stats.ok)
        {
            std::printf("%-7s %-16s FAIL %s\n", variant.group, variant.tag, stats.error.c_str());
            return;
        }
        const double unconv_pct = stats.steps > 0 ? 100.0 * stats.unconverged / stats.steps : 0.0;
        std::printf("%-7s %-16s %5d %d %8.3f %4d %6.1f %4d %4d %6.3f %6.3f %6.3f %6.2f %6.2f %7.2f\n", variant.group,
                    variant.tag, stats.steps, stats.settled ? 1 : 0, stats.max_slack_mm, stats.slack_1mm, unconv_pct,
                    stats.jerk_jumps, stats.jerk_flips, stats.max_delta_jerk_ratio, stats.rms_delta_jerk_ratio,
                    stats.max_limit_ratio, stats.mean_solve_ms, stats.max_solve_ms, stats.goal_error_mrad);
    }

}  // namespace

int main(int argc, char** argv)
{
    Logger::getInstance().setLevel(LogLevel::OFF);
    const std::string scene = argc > 1 && argv[1][0] != '\0' ? argv[1] : collision::SceneLoader::resolveSceneDir();
    const std::string group_filter = argc > 2 ? argv[2] : "";
    const std::vector<Variant> variants{
        {"base", "current", [](MicroiMPCConfig&) {}},
        {"cost", "wv=0", [](MicroiMPCConfig& c) { c.mpc.weight_velocity = 0.0; }},
        {"cost", "wv=0.1", [](MicroiMPCConfig& c) { c.mpc.weight_velocity = 0.1; }},
        {"cost", "wv=1", [](MicroiMPCConfig& c) { c.mpc.weight_velocity = 1.0; }},
        {"cost", "wv=2", [](MicroiMPCConfig& c) { c.mpc.weight_velocity = 2.0; }},
        {"cost", "wa=0", [](MicroiMPCConfig& c) { c.mpc.weight_acceleration = 0.0; }},
        {"cost", "wa=0.1", [](MicroiMPCConfig& c) { c.mpc.weight_acceleration = 0.1; }},
        {"cost", "wa=1", [](MicroiMPCConfig& c) { c.mpc.weight_acceleration = 1.0; }},
        {"cost", "wa=2", [](MicroiMPCConfig& c) { c.mpc.weight_acceleration = 2.0; }},
        {"cost", "wj=0.1", [](MicroiMPCConfig& c) { c.mpc.weight_jerk = 0.1; }},
        {"cost", "wj=0.25", [](MicroiMPCConfig& c) { c.mpc.weight_jerk = 0.25; }},
        {"cost", "wj=1", [](MicroiMPCConfig& c) { c.mpc.weight_jerk = 1.0; }},
        {"cost", "wj=2", [](MicroiMPCConfig& c) { c.mpc.weight_jerk = 2.0; }},
        {"cost", "wt=50", [](MicroiMPCConfig& c) { c.mpc.weight_tracking = 50.0; }},
        {"cost", "wt=200", [](MicroiMPCConfig& c) { c.mpc.weight_tracking = 200.0; }},
        {"cbf", "soft=0", [](MicroiMPCConfig& c) { c.cbf.soft_min_temperature_m = 0.0; }},
        {"cbf", "soft=2mm", [](MicroiMPCConfig& c) { c.cbf.soft_min_temperature_m = 0.002; }},
        {"cbf", "soft=5mm", [](MicroiMPCConfig& c) { c.cbf.soft_min_temperature_m = 0.005; }},
        {"cbf", "hyst=1mm", [](MicroiMPCConfig& c) { c.collision.witness_hysteresis_m = 0.001; }},
        {"cbf", "hyst=5mm", [](MicroiMPCConfig& c) { c.collision.witness_hysteresis_m = 0.005; }},
        {"cbf", "delay=0", [](MicroiMPCConfig& c) { c.cbf.brake_delay_s = 0.0; }},
        {"cbf", "delay=50ms", [](MicroiMPCConfig& c) { c.cbf.brake_delay_s = 0.050; }},
        {"cbf", "stride=1", [](MicroiMPCConfig& c) { c.cbf.constrained_step_stride = 1; }},
        {"cbf", "stride=4", [](MicroiMPCConfig& c) { c.cbf.constrained_step_stride = 4; }},
        {"solver", "eps=1e-6", [](MicroiMPCConfig& c) { c.mpc.solver_eps_abs = c.mpc.solver_eps_rel = 1.0e-6; }},
        {"solver", "eps=1e-5", [](MicroiMPCConfig& c) { c.mpc.solver_eps_abs = c.mpc.solver_eps_rel = 1.0e-5; }},
        {"solver", "iter=400", [](MicroiMPCConfig& c) { c.mpc.max_solver_iterations = 400; }},
        {"solver", "polish=on", [](MicroiMPCConfig& c) { c.mpc.polish = true; }},
        {"fine", "wt50-wj0.5",
         [](MicroiMPCConfig& c)
         {
             c.mpc.weight_tracking = 50.0;
             c.mpc.weight_jerk = 0.5;
             c.mpc.weight_velocity = 0.0;
             c.mpc.weight_acceleration = 0.0;
             c.cbf.soft_min_temperature_m = 0.0;
             c.cbf.brake_delay_s = 0.050;
         }},
        {"fine", "wt50-wj1",
         [](MicroiMPCConfig& c)
         {
             c.mpc.weight_tracking = 50.0;
             c.mpc.weight_jerk = 1.0;
             c.mpc.weight_velocity = 0.0;
             c.mpc.weight_acceleration = 0.0;
             c.cbf.soft_min_temperature_m = 0.0;
             c.cbf.brake_delay_s = 0.050;
         }},
        {"fine", "wt50-wj2",
         [](MicroiMPCConfig& c)
         {
             c.mpc.weight_tracking = 50.0;
             c.mpc.weight_jerk = 2.0;
             c.mpc.weight_velocity = 0.0;
             c.mpc.weight_acceleration = 0.0;
             c.cbf.soft_min_temperature_m = 0.0;
             c.cbf.brake_delay_s = 0.050;
         }},
        {"fine", "wt100-wj0.75",
         [](MicroiMPCConfig& c)
         {
             c.mpc.weight_jerk = 0.75;
             c.mpc.weight_velocity = 0.0;
             c.mpc.weight_acceleration = 0.0;
             c.cbf.soft_min_temperature_m = 0.0;
             c.cbf.brake_delay_s = 0.050;
         }},
        {"fine", "wt100-wj1",
         [](MicroiMPCConfig& c)
         {
             c.mpc.weight_jerk = 1.0;
             c.mpc.weight_velocity = 0.0;
             c.mpc.weight_acceleration = 0.0;
             c.cbf.soft_min_temperature_m = 0.0;
             c.cbf.brake_delay_s = 0.050;
         }},
        {"fine", "wt100-wj1.5",
         [](MicroiMPCConfig& c)
         {
             c.mpc.weight_jerk = 1.5;
             c.mpc.weight_velocity = 0.0;
             c.mpc.weight_acceleration = 0.0;
             c.cbf.soft_min_temperature_m = 0.0;
             c.cbf.brake_delay_s = 0.050;
         }},
        {"fine", "wt100-wj2",
         [](MicroiMPCConfig& c)
         {
             c.mpc.weight_jerk = 2.0;
             c.mpc.weight_velocity = 0.0;
             c.mpc.weight_acceleration = 0.0;
             c.cbf.soft_min_temperature_m = 0.0;
             c.cbf.brake_delay_s = 0.050;
         }},
        {"fine", "wt200-wj1",
         [](MicroiMPCConfig& c)
         {
             c.mpc.weight_tracking = 200.0;
             c.mpc.weight_jerk = 1.0;
             c.mpc.weight_velocity = 0.0;
             c.mpc.weight_acceleration = 0.0;
             c.cbf.soft_min_temperature_m = 0.0;
             c.cbf.brake_delay_s = 0.050;
         }},
        {"fine", "wt200-wj2",
         [](MicroiMPCConfig& c)
         {
             c.mpc.weight_tracking = 200.0;
             c.mpc.weight_jerk = 2.0;
             c.mpc.weight_velocity = 0.0;
             c.mpc.weight_acceleration = 0.0;
             c.cbf.soft_min_temperature_m = 0.0;
             c.cbf.brake_delay_s = 0.050;
         }},
        {"fine", "best-iter400",
         [](MicroiMPCConfig& c)
         {
             c.mpc.weight_jerk = 1.0;
             c.mpc.weight_velocity = 0.0;
             c.mpc.weight_acceleration = 0.0;
             c.mpc.max_solver_iterations = 400;
             c.cbf.soft_min_temperature_m = 0.0;
             c.cbf.brake_delay_s = 0.050;
         }},
        {"fine", "best-iter800",
         [](MicroiMPCConfig& c)
         {
             c.mpc.weight_jerk = 1.0;
             c.mpc.weight_velocity = 0.0;
             c.mpc.weight_acceleration = 0.0;
             c.mpc.max_solver_iterations = 800;
             c.cbf.soft_min_temperature_m = 0.0;
             c.cbf.brake_delay_s = 0.050;
         }},
        {"fine", "best-rho0.3",
         [](MicroiMPCConfig& c)
         {
             c.mpc.weight_jerk = 1.0;
             c.mpc.weight_velocity = 0.0;
             c.mpc.weight_acceleration = 0.0;
             c.mpc.solver_rho = 0.3;
             c.cbf.soft_min_temperature_m = 0.0;
             c.cbf.brake_delay_s = 0.050;
         }},
        {"fine", "best-rho1",
         [](MicroiMPCConfig& c)
         {
             c.mpc.weight_jerk = 1.0;
             c.mpc.weight_velocity = 0.0;
             c.mpc.weight_acceleration = 0.0;
             c.mpc.solver_rho = 1.0;
             c.cbf.soft_min_temperature_m = 0.0;
             c.cbf.brake_delay_s = 0.050;
         }},
        {"final", "eps=5e-5",
         [](MicroiMPCConfig& c)
         {
             c.mpc.weight_jerk = 1.0;
             c.mpc.weight_velocity = 0.0;
             c.mpc.weight_acceleration = 0.0;
             c.mpc.solver_eps_abs = c.mpc.solver_eps_rel = 5.0e-5;
             c.cbf.soft_min_temperature_m = 0.0;
             c.cbf.brake_delay_s = 0.050;
         }},
        {"final", "eps=1e-4",
         [](MicroiMPCConfig& c)
         {
             c.mpc.weight_jerk = 1.0;
             c.mpc.weight_velocity = 0.0;
             c.mpc.weight_acceleration = 0.0;
             c.mpc.solver_eps_abs = c.mpc.solver_eps_rel = 1.0e-4;
             c.cbf.soft_min_temperature_m = 0.0;
             c.cbf.brake_delay_s = 0.050;
         }},
        {"final", "eps1e-4-i400",
         [](MicroiMPCConfig& c)
         {
             c.mpc.weight_jerk = 1.0;
             c.mpc.weight_velocity = 0.0;
             c.mpc.weight_acceleration = 0.0;
             c.mpc.solver_eps_abs = c.mpc.solver_eps_rel = 1.0e-4;
             c.mpc.max_solver_iterations = 400;
             c.cbf.soft_min_temperature_m = 0.0;
             c.cbf.brake_delay_s = 0.050;
         }},
        {"final", "Q=5e5",
         [](MicroiMPCConfig& c)
         {
             c.mpc.weight_jerk = 1.0;
             c.mpc.weight_velocity = 0.0;
             c.mpc.weight_acceleration = 0.0;
             c.cbf.slack_weight_quadratic = 5.0e5;
             c.cbf.soft_min_temperature_m = 0.0;
             c.cbf.brake_delay_s = 0.050;
         }},
        {"final", "Q=1e5",
         [](MicroiMPCConfig& c)
         {
             c.mpc.weight_jerk = 1.0;
             c.mpc.weight_velocity = 0.0;
             c.mpc.weight_acceleration = 0.0;
             c.cbf.slack_weight_quadratic = 1.0e5;
             c.cbf.soft_min_temperature_m = 0.0;
             c.cbf.brake_delay_s = 0.050;
         }},
        {"final", "L=1e3",
         [](MicroiMPCConfig& c)
         {
             c.mpc.weight_jerk = 1.0;
             c.mpc.weight_velocity = 0.0;
             c.mpc.weight_acceleration = 0.0;
             c.cbf.slack_weight_linear = 1.0e3;
             c.cbf.soft_min_temperature_m = 0.0;
             c.cbf.brake_delay_s = 0.050;
         }},
        {"last", "L=0",
         [](MicroiMPCConfig& c)
         {
             c.mpc.weight_jerk = 1.0;
             c.mpc.weight_velocity = 0.0;
             c.mpc.weight_acceleration = 0.0;
             c.cbf.slack_weight_linear = 0.0;
             c.cbf.soft_min_temperature_m = 0.0;
             c.cbf.brake_delay_s = 0.050;
         }},
        {"last", "L=1e3",
         [](MicroiMPCConfig& c)
         {
             c.mpc.weight_jerk = 1.0;
             c.mpc.weight_velocity = 0.0;
             c.mpc.weight_acceleration = 0.0;
             c.cbf.slack_weight_linear = 1.0e3;
             c.cbf.soft_min_temperature_m = 0.0;
             c.cbf.brake_delay_s = 0.050;
         }},
        {"last", "L=3e3",
         [](MicroiMPCConfig& c)
         {
             c.mpc.weight_jerk = 1.0;
             c.mpc.weight_velocity = 0.0;
             c.mpc.weight_acceleration = 0.0;
             c.cbf.slack_weight_linear = 3.0e3;
             c.cbf.soft_min_temperature_m = 0.0;
             c.cbf.brake_delay_s = 0.050;
         }},
        {"last", "L=5e3",
         [](MicroiMPCConfig& c)
         {
             c.mpc.weight_jerk = 1.0;
             c.mpc.weight_velocity = 0.0;
             c.mpc.weight_acceleration = 0.0;
             c.cbf.slack_weight_linear = 5.0e3;
             c.cbf.soft_min_temperature_m = 0.0;
             c.cbf.brake_delay_s = 0.050;
         }},
        {"last", "L1e3-eps1e-4",
         [](MicroiMPCConfig& c)
         {
             c.mpc.weight_jerk = 1.0;
             c.mpc.weight_velocity = 0.0;
             c.mpc.weight_acceleration = 0.0;
             c.mpc.solver_eps_abs = c.mpc.solver_eps_rel = 1.0e-4;
             c.cbf.slack_weight_linear = 1.0e3;
             c.cbf.soft_min_temperature_m = 0.0;
             c.cbf.brake_delay_s = 0.050;
         }},
        {"last", "L1e3-eps-i400",
         [](MicroiMPCConfig& c)
         {
             c.mpc.weight_jerk = 1.0;
             c.mpc.weight_velocity = 0.0;
             c.mpc.weight_acceleration = 0.0;
             c.mpc.solver_eps_abs = c.mpc.solver_eps_rel = 1.0e-4;
             c.mpc.max_solver_iterations = 400;
             c.cbf.slack_weight_linear = 1.0e3;
             c.cbf.soft_min_temperature_m = 0.0;
             c.cbf.brake_delay_s = 0.050;
         }},
        {"final", "wj1.5-i400",
         [](MicroiMPCConfig& c)
         {
             c.mpc.weight_jerk = 1.5;
             c.mpc.weight_velocity = 0.0;
             c.mpc.weight_acceleration = 0.0;
             c.mpc.max_solver_iterations = 400;
             c.cbf.soft_min_temperature_m = 0.0;
             c.cbf.brake_delay_s = 0.050;
         }},
    };

    std::printf("16 ms x 16, speed=0.3, safe=15mm, exact RealtimeLoop recipe\n");
    std::printf("%-7s %-16s steps S slackmm >1mm uncv%% jump flip maxdJ rmsdJ limit meanms peakms errmrad\n", "group",
                "variant");
    for (const auto& variant : variants)
    {
        if (!group_filter.empty() && group_filter != variant.group)
        {
            continue;
        }
        auto cfg = baseline();
        variant.patch(cfg);
        printRow(variant, runOnce(cfg, scene));
        std::fflush(stdout);
    }
    return 0;
}

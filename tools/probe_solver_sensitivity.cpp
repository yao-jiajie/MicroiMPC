// Scratch probe: why the closed loop moves when only the ADMM iteration cap
// moves. Runs the same MIR-planned motion (same reference, same barrier config)
// under two caps and reports where the two command streams part company and
// what the solver was doing there.
//
// Build:
//   g++ -O2 -std=c++17 -Iinclude -I/usr/include/eigen3 \
//       tools/probe_solver_sensitivity.cpp -Lbuild -lmicroi_mpc \
//       -Wl,-rpath,$PWD/build -o build/probe_solver_sensitivity
//
// Usage:
//   probe_solver_sensitivity <scene_dir> [cap_a] [cap_b] [steps]
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <string>
#include <vector>

#include "microi_mpc/constants.h"
#include "microi_mpc/robot_model/jbt_c12a_limits.h"
#include "microi_mpc/runtime/microi_mpc_runtime.h"

using microi_mpc::JointPosition;
using microi_mpc::MicroiMPC;
using microi_mpc::MicroiMPCConfig;

namespace
{

    constexpr double kDt = microi_mpc::constants::kDefaultControlPeriodSeconds;
    constexpr size_t kAxes = microi_mpc::robot_model::kC12aAxes;

    constexpr JointPosition kOutside{2.28517646, 1.42961299, -2.49365042, 1.09394666, -0.15733236, -1.56964306};
    constexpr JointPosition kMachineLoad{1.56411421, 0.93841741, -1.41958045, -0.04423401, 1.55078545, -0.02808721};

    struct Step
    {
        JointPosition command{};
        double barrier_h = 0.0;    // raw, before the brake margin
        double predicted_h = 0.0;  // linearized, after the brake margin
        double slack = 0.0;
        int iterations = 0;
        int status = 0;
        double primal_residual = 0.0;
        bool converged = false;
        int active_rows = 0;
    };

    /// OSQP status_val names, so the trace says what happened instead of a code.
    const char* statusName(int status)
    {
        switch (status)
        {
            case 1:
                return "solved";
            case 2:
                return "solved_inaccurate";
            case -2:
                return "max_iter";
            case 3:
                return "primal_infeasible";
            case 4:
                return "primal_infeasible_inacc";
            case -3:
                return "dual_infeasible";
            case -4:
                return "dual_infeasible_inacc";
            default:
                return "other";
        }
    }

    std::vector<Step> run(const std::string& scene_dir, int cap, int steps)
    {
        MicroiMPCConfig cfg;
        cfg.control_period = kDt;
        cfg.mpc.dt = kDt;
        cfg.mpc.horizon = 16;
        cfg.mpc.weight_tracking = 50.0;
        cfg.mpc.max_solver_iterations = cap;
        cfg.cbf.enabled = true;
        cfg.cbf.max_rows = 12;
        cfg.collision.safe_distance_m = 0.005;
        cfg.collision.max_rows = 12;

        MicroiMPC stream;
        if (auto configured = stream.configure(cfg); !configured)
        {
            std::fprintf(stderr, "configure: %s\n", configured.message.c_str());
            return {};
        }
        microi_mpc::collision::SceneLoaderOptions options;
        options.excluded_static_pieces = {microi_mpc::constants::kC12aMachineTableDeviceId};
        options.load_flange_tools = false;
        if (auto loaded = stream.loadScene(scene_dir, options); !loaded)
        {
            std::fprintf(stderr, "loadScene: %s\n", loaded.message.c_str());
            return {};
        }
        stream.reset(kOutside);
        if (auto targeted = stream.setGoal(kMachineLoad); !targeted)
        {
            std::fprintf(stderr, "setGoal: %s\n", targeted.message.c_str());
            return {};
        }

        std::vector<Step> trace;
        trace.reserve(static_cast<size_t>(steps));
        for (int i = 0; i < steps; ++i)
        {
            const auto step = stream.computeStep();
            if (!step)
            {
                std::printf("  cap %5d: aborted at step %d: %s\n", cap, i, step.message.c_str());
                break;
            }
            Step s;
            s.command = step.value.command_rad;
            s.barrier_h = step.value.min_barrier_h;
            s.predicted_h = step.value.min_predicted_h;
            s.slack = step.value.max_slack;
            s.iterations = step.value.solver_iterations;
            s.status = step.value.solver_status;
            s.primal_residual = step.value.solver_primal_residual;
            s.converged = step.value.solver_converged;
            s.active_rows = step.value.active_cbf_rows;
            trace.push_back(s);
        }
        return trace;
    }

    double distance(const JointPosition& a, const JointPosition& b)
    {
        double worst = 0.0;
        for (size_t j = 0; j < kAxes; ++j)
        {
            worst = std::max(worst, std::abs(a[j] - b[j]));
        }
        return worst;
    }

    void printStep(const char* tag, int index, const Step& s)
    {
        std::printf(
            "  %-4s step %5d  h_raw %8.2f mm  h_pred %8.2f mm  slack %8.3f mm  rows %2d  "
            "iter %5d  %-24s res %.2e\n",
            tag, index, s.barrier_h * 1000.0, s.predicted_h * 1000.0, s.slack * 1000.0, s.active_rows, s.iterations,
            statusName(s.status), s.primal_residual);
    }

}  // namespace

int main(int argc, char** argv)
{
    if (argc < 2)
    {
        std::fprintf(stderr, "usage: probe_solver_sensitivity <scene_dir> [cap_a] [cap_b] [steps]\n");
        return 2;
    }
    const std::string scene_dir = argv[1];
    const int cap_a = (argc > 2) ? std::atoi(argv[2]) : 200;
    const int cap_b = (argc > 3) ? std::atoi(argv[3]) : 400;
    const int steps = (argc > 4) ? std::atoi(argv[4]) : 2500;

    std::printf("same reference, same barrier, caps %d vs %d, %d steps at %.3f s\n", cap_a, cap_b, steps, kDt);
    const auto a = run(scene_dir, cap_a, steps);
    const auto b = run(scene_dir, cap_b, steps);
    const size_t common = std::min(a.size(), b.size());
    if (common == 0)
    {
        return 1;
    }

    // Where the caps stop producing the same command, and where the difference
    // stops being solver noise and becomes a different motion.
    size_t first_diff = common;
    size_t first_gross = common;
    for (size_t i = 0; i < common; ++i)
    {
        const double d = distance(a[i].command, b[i].command);
        if (first_diff == common && d > 0.0)
        {
            first_diff = i;
        }
        if (first_gross == common && d > 1e-3)  // 1 mrad
        {
            first_gross = i;
            break;
        }
    }

    std::printf("first differing command: step %zu\n", first_diff);
    std::printf("first difference above 1 mrad: %s\n",
                (first_gross < common) ? std::to_string(first_gross).c_str() : "never");

    const auto window = [&](size_t center)
    {
        const size_t from = (center > 3) ? center - 3 : 0;
        const size_t to = std::min(common, center + 4);
        for (size_t i = from; i < to; ++i)
        {
            printStep("A", static_cast<int>(i), a[i]);
            printStep("B", static_cast<int>(i), b[i]);
            std::printf("       |dq| %.3e rad\n", distance(a[i].command, b[i].command));
        }
    };

    if (first_diff < common)
    {
        std::printf("\naround the first differing command:\n");
        window(first_diff);
    }
    if (first_gross < common && first_gross != first_diff)
    {
        std::printf("\naround the first gross divergence:\n");
        window(first_gross);
    }

    // How each run's solves were classified, and how often slack was live.
    const auto summarize = [](const char* tag, const std::vector<Step>& t)
    {
        int solved = 0;
        int max_iter = 0;
        int infeasible = 0;
        int other = 0;
        int with_slack = 0;
        double worst_h = 1e9;
        for (const auto& s : t)
        {
            switch (s.status)
            {
                case 1:
                    ++solved;
                    break;
                case 2:
                    ++other;
                    break;
                case -2:
                    ++max_iter;
                    break;
                case 3:
                case 4:
                    ++infeasible;
                    break;
                default:
                    ++other;
                    break;
            }
            if (s.slack > 1e-9)
            {
                ++with_slack;
            }
            worst_h = std::min(worst_h, s.barrier_h);
        }
        std::printf(
            "%-4s steps %5zu  solved %5d  max_iter %5d  infeasible %5d  other %5d  "
            "slack>0 %5d  worst h_raw %8.2f mm\n",
            tag, t.size(), solved, max_iter, infeasible, other, with_slack, worst_h * 1000.0);
    };
    std::printf("\n");
    summarize("A", a);
    summarize("B", b);
    return 0;
}

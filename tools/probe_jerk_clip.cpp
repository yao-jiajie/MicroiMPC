// Count how often ADMM leaves |w/j_max| > 1, and which (iters, eps, polish)
// keep the raw iterate inside the box. Uses computeStep, not the 1 ms fill:
// clip happens on the QP decision, before fill.
//
//   cmake --build build -j$(nproc) --target microi_mpc_shared
//   g++ -O2 -std=c++17 -Iinclude -I/usr/include/eigen3 \
//       tools/probe_jerk_clip.cpp -Lbuild -lmicroi_mpc \
//       -Wl,-rpath,$PWD/build -o build/probe_jerk_clip
//   ./build/probe_jerk_clip [scene_dir]
#include <algorithm>
#include <cmath>
#include <cstdio>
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

    struct Sweep
    {
        const char* tag;
        int max_iter;
        double eps;
        bool polish;
        double speed;
        double weight_jerk;
        bool cbf;
        double period_s;
    };

    struct Stats
    {
        int windows = 0;
        int w0_eps = 0;  // |w0| > 1 + 1e-6
        int w0_ppt = 0;  // |w0| > 1.001
        int w0_pct = 0;  // |w0| > 1.01
        int hz_eps = 0;  // any horizon |w| > 1 + 1e-6
        int converged = 0;
        double max_w = 0.0;
        double max_w0 = 0.0;
        double peak_ms = 0.0;
        double mean_ms = 0.0;
        bool settled = false;
        bool ok = true;
        std::string error;
    };

    Stats runOnce(const Sweep& s, const std::string& scene_dir)
    {
        Stats out;
        auto limit = robot_model::getJbtC12aDefaultLimits();
        for (size_t j = 0; j < constants::kNumArmAxes; ++j)
        {
            limit.velocity_max[j] *= s.speed;
            limit.acceleration_max[j] *= s.speed;
            limit.jerk_max[j] *= s.speed;
        }

        MicroiMPC stream;
        stream.model().setJointLimit(limit);
        MicroiMPCConfig cfg;
        cfg.control_period = s.period_s;
        cfg.mpc.dt = s.period_s;
        cfg.mpc.horizon = 16;
        cfg.mpc.weight_tracking = 50.0;
        cfg.mpc.weight_jerk = s.weight_jerk;
        cfg.mpc.max_solver_iterations = s.max_iter;
        cfg.mpc.solver_eps_abs = s.eps;
        cfg.mpc.solver_eps_rel = s.eps;
        cfg.mpc.polish = s.polish;
        cfg.cbf.enabled = s.cbf;
        if (auto r = stream.configure(cfg); !r)
        {
            out.ok = false;
            out.error = r.message;
            return out;
        }
        if (s.cbf)
        {
            if (auto r = stream.loadScene(scene_dir); !r)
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

        const int max_windows = static_cast<int>(8.0 / s.period_s);
        double sum_ms = 0.0;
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
            out.max_w = std::max(out.max_w, step.value.max_w_tilde);
            out.max_w0 = std::max(out.max_w0, step.value.max_w0_tilde);
            if (step.value.max_w_tilde > 1.0 + 1e-6)
            {
                ++out.hz_eps;
            }
            if (step.value.max_w0_tilde > 1.0 + 1e-6)
            {
                ++out.w0_eps;
            }
            if (step.value.max_w0_tilde > 1.001)
            {
                ++out.w0_ppt;
            }
            if (step.value.max_w0_tilde > 1.01)
            {
                ++out.w0_pct;
            }
            if (step.value.solver_converged)
            {
                ++out.converged;
            }

            double dq = 0.0;
            const auto& q = step.value.command_rad;
            for (size_t j = 0; j < constants::kNumArmAxes; ++j)
            {
                dq = std::max(dq, std::abs(q[j] - kGoal[j]));
            }
            if (dq < constants::kGoalSettleRad)
            {
                out.settled = true;
                break;
            }
        }
        out.mean_ms = out.windows > 0 ? sum_ms / static_cast<double>(out.windows) : 0.0;
        return out;
    }

}  // namespace

int main(int argc, char** argv)
{
    const std::string scene = argc > 1 ? argv[1] : collision::SceneLoader::resolveSceneDir();

    // Cabinet path is polish=false. weight_jerk=0 rides the box (worst clip).
    const std::vector<Sweep> sweeps = {
        {"cab-loose", 200, 1e-3, false, 0.4, 0.0, false, 0.016},
        {"cab-200", 200, 1e-6, false, 0.4, 0.0, false, 0.016},
        {"cab-400", 400, 1e-6, false, 0.4, 0.0, false, 0.016},
        {"cab-1k", 1000, 1e-6, false, 0.4, 0.0, false, 0.016},
        {"cab-4k", 4000, 1e-6, false, 0.4, 0.0, false, 0.016},
        {"polish", 200, 1e-6, true, 0.4, 0.0, false, 0.016},
        {"wj0.05", 200, 1e-6, false, 0.4, 0.05, false, 0.016},
        {"wj0.5", 200, 1e-6, false, 0.4, 0.50, false, 0.016},
        // eps era after the 3e-5 default (library default is 3e-5 now):
        {"e3e5", 200, 3e-5, false, 0.4, 0.0, false, 0.016},
        {"e3e5-wj0.5", 200, 3e-5, false, 0.4, 0.5, false, 0.016},
        {"e1e-5-wj0.5", 200, 1e-5, false, 0.4, 0.5, false, 0.016},
        {"e3e5-400", 400, 3e-5, false, 0.4, 0.5, false, 0.016},
        {"demo", 200, 1e-6, false, 0.05, 0.50, true, 0.032},
        {"demo-3e5", 200, 3e-5, false, 0.05, 0.50, true, 0.032},
    };

    std::printf("scene %s\n", scene.c_str());
    std::printf(
        "%-10s iter  eps     pol  wj    win  w0>1+1e-6  w0>1.001  w0>1.01  "
        "max|w0|  hz>1+1e-6  max|w|  conv%%  tms  set\n",
        "tag");

    int rc = 0;
    for (const auto& s : sweeps)
    {
        const Stats st = runOnce(s, scene);
        if (!st.ok)
        {
            std::printf("%-10s FAIL  %s\n", s.tag, st.error.c_str());
            rc = 1;
            continue;
        }
        const auto pct = [&](int n) { return st.windows > 0 ? 100.0 * static_cast<double>(n) / st.windows : 0.0; };
        std::printf(
            "%-10s %5d  %.0e  %d    %.2f %4d  %8.1f  %8.1f  %7.1f  "
            "%7.4f  %8.1f  %6.4f  %5.1f  %4.2f  %d\n",
            s.tag, s.max_iter, s.eps, static_cast<int>(s.polish), s.weight_jerk, st.windows, pct(st.w0_eps),
            pct(st.w0_ppt), pct(st.w0_pct), st.max_w0, pct(st.hz_eps), st.max_w, pct(st.converged), st.mean_ms,
            static_cast<int>(st.settled));
    }
    return rc;
}

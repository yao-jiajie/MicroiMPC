// Offline settle-time benchmark for Regulate on the batch send path.
//
// Not in CMake (it links the built library directly):
//   g++ -O2 -std=c++17 -Iinclude -I/usr/include/eigen3 -o build/bench_regulate \
//       tools/bench_regulate.cpp -Lbuild -lmicroi_mpc -Wl,-rpath,$PWD/build
//   ./build/bench_regulate [speed] [sample_dt] [points] [max_s] [iters] [horizon]
//
// Reports how long a park->load move takes to settle and how much of the
// velocity box it actually used. `vmax` sitting on speed * 3.14 means the
// window fill is eating the box rather than overspeeding it.
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <vector>

#include "microi_mpc/robot_model/jbt_c12a_limits.h"
#include "microi_mpc/runtime/microi_mpc_runtime.h"
#include "microi_mpc/runtime/realtime_loop.h"
#include "microi_mpc/transport/recording_transport.h"

using namespace microi_mpc;

int main(int argc, char** argv)
{
    const double speed = (argc > 1) ? std::atof(argv[1]) : 0.4;
    const double sample_dt = (argc > 2) ? std::atof(argv[2]) : 0.001;
    const int points = (argc > 3) ? std::atoi(argv[3]) : 32;
    const double max_s = (argc > 4) ? std::atof(argv[4]) : 20.0;
    const int iters = (argc > 5) ? std::atoi(argv[5]) : 200;
    const int horizon = (argc > 6) ? std::atoi(argv[6]) : 16;

    const JointPosition start{2.03518, 1.07961, -0.84365, 0.693947, -1.15733, -1.56964};
    const JointPosition goal{1.63518, 0.929613, -1.59365, 2.84395, 1.64267, -1.56964};

    auto limit = robot_model::getJbtC12aDefaultLimits();
    for (size_t j = 0; j < constants::kNumArmAxes; ++j)
    {
        limit.velocity_max[j] *= speed;
        limit.acceleration_max[j] *= speed;
        limit.jerk_max[j] *= speed;
    }

    MicroiMPC s;
    s.model().setJointLimit(limit);
    MicroiMPCConfig c;
    const double period = sample_dt * points;
    c.control_period = period;
    c.mpc.dt = period;
    c.mpc.horizon = horizon;
    c.mpc.weight_tracking = 50.0;
    c.mpc.max_solver_iterations = iters;
    c.cbf.enabled = false;
    if (auto r = s.configure(c); !r)
    {
        std::printf("configure failed: %s\n", r.message.c_str());
        return 1;
    }
    s.reset(start);
    if (auto r = s.setGoal(goal); !r)
    {
        std::printf("setGoal failed: %s\n", r.message.c_str());
        return 1;
    }

    RealtimeLoopConfig l;
    l.sleep = false;
    l.use_feedback = false;
    l.check_settle = true;
    l.max_duration_s = max_s;
    l.points_per_segment = points;
    l.sample_period_s = sample_dt;
    l.period_s = period;

    transport::RecordingTransport t;
    RealtimeLoop loop;
    auto res = loop.run(s, t, l);
    if (!res)
    {
        std::printf("loop failed: %s\n", res.message.c_str());
    }
    if (t.sent.empty())
    {
        std::printf("no samples sent\n");
        return 1;
    }

    double vmax = 0.0;
    for (const auto& cmd : t.sent)
    {
        for (size_t j = 0; j < constants::kNumArmAxes; ++j)
        {
            vmax = std::max(vmax, std::abs(cmd.velocity_rad_s[j]));
        }
    }  // Where the time goes: reaching cruise, holding it, and coming off it.
    double t_up = 0.0;
    double t_down = 0.0;
    for (size_t i = 0; i < t.sent.size(); ++i)
    {
        double v = 0.0;
        for (size_t j = 0; j < constants::kNumArmAxes; ++j)
        {
            v = std::max(v, std::abs(t.sent[i].velocity_rad_s[j]));
        }
        const double at = static_cast<double>(i + 1) * sample_dt;
        if (t_up == 0.0 && v >= 0.95 * vmax)
        {
            t_up = at;
        }
        if (v >= 0.95 * vmax)
        {
            t_down = at;
        }
    }
    double d0 = 0.0;
    double d1 = 0.0;
    const auto& last = t.sent.back().position_rad;
    for (size_t j = 0; j < constants::kNumArmAxes; ++j)
    {
        d0 = std::max(d0, std::abs(start[j] - goal[j]));
        d1 = std::max(d1, std::abs(last[j] - goal[j]));
    }
    const double planned_s = static_cast<double>(t.sent.size()) * sample_dt;
    std::printf(
        "RESULT speed=%.2f sample=%.0fms points=%d horizon=%d iters=%d "
        "planned_t=%.2fs cruise=[%.2f,%.2f] progress=%.1f%% vmax=%.3f remaining=%.4f settled=%d\n",
        speed, sample_dt * 1000.0, points, horizon, iters, planned_s, t_up, t_down, 100.0 * (1.0 - d1 / d0), vmax, d1,
        res ? static_cast<int>(res.value.settled) : -1);
    return 0;
}

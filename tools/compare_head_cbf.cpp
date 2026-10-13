// Compare the current and HEAD runtime by compiling this same source against
// each build. Both runs use legal 1 ms wire samples and identical CBF tuning.
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <stdexcept>
#include <vector>

#include "microi_mpc/constants.h"
#include "microi_mpc/robot_model/jbt_c12a_limits.h"
#include "microi_mpc/runtime/microi_mpc_runtime.h"
#include "microi_mpc/runtime/realtime_loop.h"
#include "microi_mpc/transport/recording_transport.h"

using namespace microi_mpc;

int main(int argc, char** argv)
{
    if (argc < 2)
    {
        std::fprintf(stderr,
                     "usage: compare_head_cbf <scene_dir> [speed] [sample_dt] [points] [safe_m] [weight_jerk] "
                     "[slack_q] [slack_lin] [gamma] [margin_growth] [brake_delay: must be 0] [stride] [brake_margin] "
                     "[weight_tracking] [constrained_steps] [max_iterations]\n");
        return 2;
    }

    const double speed = argc > 2 ? std::atof(argv[2]) : 0.2;
    const double sample_dt = argc > 3 ? std::atof(argv[3]) : 0.001;
    const int points = argc > 4 ? std::atoi(argv[4]) : 16;
    const double period = sample_dt * static_cast<double>(points);
    const double safe_m = argc > 5 ? std::atof(argv[5]) : 0.010;
    const double weight_jerk = argc > 6 ? std::atof(argv[6]) : 0.0;
    const double slack_q = argc > 7 ? std::atof(argv[7]) : 1.0e5;
    const double slack_linear = argc > 8 ? std::atof(argv[8]) : 1.0e3;
    const double gamma = argc > 9 ? std::atof(argv[9]) : 0.05;
    const double margin_growth = argc > 10 ? std::atof(argv[10]) : 0.0005;
    const double brake_delay = argc > 11 ? std::atof(argv[11]) : 0.0;
    const int stride = argc > 12 ? std::atoi(argv[12]) : 4;
    const bool brake_margin = argc > 13 ? std::atoi(argv[13]) != 0 : true;
    const double weight_tracking = argc > 14 ? std::atof(argv[14]) : 50.0;
    const int constrained_steps = argc > 15 ? std::atoi(argv[15]) : 0;
    const int max_iterations = argc > 16 ? std::atoi(argv[16]) : 200;
    const JointPosition start{2.03518, 1.07961, -0.84365, 0.693947, -1.15733, -1.56964};
    const JointPosition goal{1.63518, 0.929613, -1.59365, 2.84395, 1.64267, -1.56964};

    auto limit = robot_model::getJbtC12aDefaultLimits();
    for (size_t j = 0; j < robot_model::kC12aAxes; ++j)
    {
        limit.velocity_max[j] *= speed;
        limit.acceleration_max[j] *= speed;
        limit.jerk_max[j] *= speed;
    }

    MicroiMPC stream;
    stream.model().setJointLimit(limit);
    MicroiMPCConfig config;
    config.control_period = period;
    config.mpc.dt = period;
    config.mpc.horizon = 16;
    config.mpc.weight_tracking = weight_tracking;
    config.mpc.weight_jerk = weight_jerk;
    config.mpc.max_solver_iterations = max_iterations;
    config.mpc.polish = false;
    config.cbf.enabled = true;
    config.cbf.max_rows = 12;
    config.cbf.slack.weight_quadratic = slack_q;
    config.cbf.slack.weight_linear = slack_linear;
    config.cbf.decay.gamma = gamma;
    config.cbf.safety.margin.growth_per_step_m = margin_growth;
    if (brake_delay != 0.0) throw std::invalid_argument("delay margin was removed; use zero for this legacy argument");
    config.cbf.constrained_step_stride = stride;
    config.cbf.constrained_steps = constrained_steps;
    config.cbf.safety.margin.brake_margin_knots = brake_margin ? cbf::KnotSelection::kAll : cbf::KnotSelection::kNone;
    config.cbf.decay.margin.brake_margin_knots = brake_margin ? cbf::KnotSelection::kAll : cbf::KnotSelection::kNone;
    config.collision.safe_distance_m = safe_m;
    config.collision.max_rows = 12;
    if (auto st = stream.configure(config); !st)
    {
        std::fprintf(stderr, "configure: %s\n", st.message.c_str());
        return 1;
    }

    collision::SceneLoaderOptions scene_options;
    scene_options.excluded_static_pieces.push_back(constants::kC12aMachineTableDeviceId);
    scene_options.load_flange_tools = false;
    if (auto st = stream.loadScene(argv[1], scene_options); !st)
    {
        std::fprintf(stderr, "loadScene: %s\n", st.message.c_str());
        return 1;
    }
    stream.reset(start);
    if (auto st = stream.setGoal(goal); !st)
    {
        std::fprintf(stderr, "setGoal: %s\n", st.message.c_str());
        return 1;
    }

    RealtimeLoopConfig loop;
    loop.sleep = false;
    loop.use_feedback = false;
    loop.check_settle = true;
    loop.max_duration_s = 40.0;
    loop.points_per_segment = points;
    loop.sample_period_s = sample_dt;
    loop.period_s = period;

    double observed_max_slack = 0.0;
    std::uint32_t max_slack_seq = 0;
    loop.on_segment = [&](const SegmentDiagnostics& diag)
    {
        if (diag.max_slack > observed_max_slack)
        {
            observed_max_slack = diag.max_slack;
            max_slack_seq = diag.seq;
        }
    };

    transport::RecordingTransport bus;
    auto result = RealtimeLoop().run(stream, bus, loop);
    if (!result)
    {
        std::fprintf(stderr, "run: %s\n", result.message.c_str());
        return 1;
    }

    int total_flips = 0;
    std::printf("RESULT duration=%.3f settled=%d samples=%zu min_h=%.6f max_slack=%.6f slack_t=%.3f ",
                static_cast<double>(bus.sent.size()) * sample_dt, result.value.settled ? 1 : 0, bus.sent.size(),
                result.value.min_barrier_h, result.value.max_slack, static_cast<double>(max_slack_seq) * period);
    for (size_t j = 0; j < robot_model::kC12aAxes; ++j)
    {
        int previous_sign = 0;
        for (const auto& command : bus.sent)
        {
            if (std::abs(command.velocity[j]) <= 0.01)
            {
                continue;
            }
            const int sign = command.velocity[j] > 0.0 ? 1 : -1;
            total_flips += previous_sign != 0 && sign != previous_sign ? 1 : 0;
            previous_sign = sign;
        }
    }
    std::printf("flips=%d\n", total_flips);
    for (size_t j = 0; j < robot_model::kC12aAxes; ++j)
    {
        int flips = 0;
        int previous_sign = 0;
        double q_min = start[j];
        double q_max = start[j];
        size_t first_near = bus.sent.size();
        for (size_t i = 0; i < bus.sent.size(); ++i)
        {
            const auto& command = bus.sent[i];
            q_min = std::min(q_min, command.position[j]);
            q_max = std::max(q_max, command.position[j]);
            if (first_near == bus.sent.size() && std::abs(command.position[j] - goal[j]) <= 0.01)
            {
                first_near = i;
            }
            if (std::abs(command.velocity[j]) > 0.01)
            {
                const int sign = command.velocity[j] > 0.0 ? 1 : -1;
                if (previous_sign != 0 && sign != previous_sign)
                {
                    ++flips;
                }
                previous_sign = sign;
            }
        }
        double tail_min = bus.sent.empty() ? start[j] : bus.sent.back().position[j];
        double tail_max = tail_min;
        for (size_t i = first_near; i < bus.sent.size(); ++i)
        {
            tail_min = std::min(tail_min, bus.sent[i].position[j]);
            tail_max = std::max(tail_max, bus.sent[i].position[j]);
        }
        std::printf("J%zu range=[%.6f,%.6f] flips=%d first_near=%.3f tail_p2p=%.3f_mrad\n", j, q_min, q_max, flips,
                    first_near < bus.sent.size() ? first_near * sample_dt : -1.0, (tail_max - tail_min) * 1000.0);
    }
    return 0;
}

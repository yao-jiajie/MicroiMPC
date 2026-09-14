#include "microi_mpc/reference/nominal_source.h"

#include <cmath>
#include <utility>
#include <vector>

namespace microi_mpc::reference
{

    MirNominalSource::MirNominalSource(robot_model::JointLimit limit)
        : MirNominalSource(std::move(limit), Config{})
    {
    }

    MirNominalSource::MirNominalSource(robot_model::JointLimit limit, Config config)
        : limit_(std::move(limit)), config_(config)
    {
    }

    Result<NominalWindow> MirNominalSource::planToGoal(const JointPosition& position, const JointPosition& velocity,
                                                       const JointPosition& acceleration, const JointPosition& goal,
                                                       std::uint64_t sequence)
    {
        using Out = Result<NominalWindow>;
        if (!(config_.dt > 0.0) || !std::isfinite(config_.dt))
        {
            return Out::failure(ErrorCode::kInvalidArgument, "NominalSource dt must be positive and finite");
        }

        MirPlanOptions options;
        options.dt = config_.dt;
        options.speed_scale = config_.speed_scale;
        options.hold_seconds = config_.hold_seconds;
        options.start_velocity = velocity;
        options.start_acceleration = acceleration;

        auto frames = mirPlanStates({position, goal}, limit_, options);
        if (!frames)
        {
            return Out::failure(frames.code, std::move(frames.message));
        }

        NominalWindow window;
        window.dt = config_.dt;
        window.sequence = sequence;
        // Left at zero: the mailbox stamps its own monotonic clock so age has
        // one basis.
        window.source_time_s = 0.0;
        window.samples.reserve(frames.value.size());
        for (const auto& frame : frames.value)
        {
            NominalState state;
            state.position = frame.position;
            state.velocity = frame.velocity;
            state.acceleration = frame.acceleration;
            state.jerk = frame.jerk;
            state.time_s = frame.time_s;
            window.samples.push_back(state);
        }
        return Out::success(std::move(window));
    }

}  // namespace microi_mpc::reference

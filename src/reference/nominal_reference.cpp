#include "microi_mpc/reference/nominal_reference.h"

#include <cmath>
#include <iterator>
#include <utility>

#include "microi_mpc/reference/mir_p2p.h"

namespace microi_mpc::reference
{

    namespace
    {

        const char* const kReasonNames[] = {
            "none",
            "empty window",
            "non-positive dt",
            "non-finite state",
            "sequence regression",
            "source time regression",
            "sample times inconsistent with dt",
            "position outside box",
            "velocity outside box",
            "acceleration outside box",
            "jerk outside box",
            "derivatives inconsistent with positions",
            "track disabled",
        };
        static_assert(std::size(kReasonNames) == static_cast<size_t>(ReferenceRejectReason::Count),
                      "every ReferenceRejectReason needs a name");

        double boxTolerance(double bound) noexcept { return 1e-9 * std::abs(bound) + 1e-12; }

        bool exceedsBox(double value, double bound) noexcept
        {
            if (!(bound > 0.0) || !std::isfinite(bound))
            {
                return std::abs(value) > boxTolerance(0.0);
            }
            return std::abs(value) > bound + boxTolerance(bound);
        }

        /// Jerk-implied bound on the finite-difference residual of one step,
        /// with the scale and floor applied.
        double consistencyBound(double jerk_max, double dt_power, const ReferenceValidator::Config& config) noexcept
        {
            const double jm = (std::isfinite(jerk_max) && jerk_max > 0.0) ? jerk_max : 0.0;
            return config.consistency_scale * jm * dt_power + config.consistency_floor;
        }

    }  // namespace

    NominalState toNominalState(const MirFrame& frame)
    {
        NominalState state;
        state.position = frame.position;
        state.velocity = frame.velocity;
        state.acceleration = frame.acceleration;
        state.jerk = frame.jerk;
        state.time_s = frame.time_s;
        return state;
    }

    SequenceCheck checkSampledSequence(const std::vector<NominalState>& samples, double dt,
                                       const robot_model::JointLimit& limit) noexcept
    {
        const double t_tol = 1e-9 + 1e-6 * dt;
        for (size_t i = 0; i < samples.size(); ++i)
        {
            const auto& sample = samples[i];
            for (size_t j = 0; j < limit.dof; ++j)
            {
                if (!std::isfinite(sample.position[j]) || !std::isfinite(sample.velocity[j]) ||
                    !std::isfinite(sample.acceleration[j]) || !std::isfinite(sample.jerk[j]))
                {
                    return {SequenceFailure::kNonFinite, i, 0};
                }
                if (sample.position[j] < limit.position_min[j] || sample.position[j] > limit.position_max[j])
                {
                    return {SequenceFailure::kPositionOutside, i, j};
                }
            }
            if (i == 0)
            {
                continue;
            }
            const double previous = samples[i - 1].time_s;
            if (i + 1 == samples.size())
            {
                // Continuous sampling keeps the exact segment end, which may
                // sit between grid points. Accept it as long as it is forward
                // and no farther than one step.
                if (sample.time_s < previous || sample.time_s > previous + dt * (1.0 + 1e-6))
                {
                    return {SequenceFailure::kTimeGrid, i, 0};
                }
            }
            else
            {
                const double expected = samples.front().time_s + static_cast<double>(i) * dt;
                if (std::abs(sample.time_s - expected) > t_tol)
                {
                    return {SequenceFailure::kTimeGrid, i, 0};
                }
            }
        }
        return {};
    }

    const char* referenceRejectReasonToString(ReferenceRejectReason reason) noexcept
    {
        const auto index = static_cast<size_t>(reason);
        return (index < std::size(kReasonNames)) ? kReasonNames[index] : "unknown";
    }

    ReferenceValidation ReferenceValidator::validateWindow(const NominalWindow& window,
                                                           const robot_model::JointLimit& limit) const
    {
        ReferenceValidation out;
        if (window.empty())
        {
            out.reason = ReferenceRejectReason::Empty;
            out.message = "window has no samples";
            return out;
        }
        if (!(window.dt > 0.0) || !std::isfinite(window.dt))
        {
            out.reason = ReferenceRejectReason::NonPositiveDt;
            out.message = "dt must be positive and finite";
            return out;
        }

        const double dt = window.dt;

        const SequenceCheck sequence = checkSampledSequence(window.samples, dt, limit);
        if (!sequence.ok())
        {
            switch (sequence.failure)
            {
                case SequenceFailure::kNonFinite:
                    out.reason = ReferenceRejectReason::NonFiniteState;
                    out.message = "sample " + std::to_string(sequence.sample) + " has a non-finite state";
                    return out;
                case SequenceFailure::kTimeGrid:
                    out.reason = ReferenceRejectReason::TimeInconsistent;
                    out.message = "sample " + std::to_string(sequence.sample) + " time does not follow the dt grid";
                    return out;
                case SequenceFailure::kPositionOutside:
                    out.reason = ReferenceRejectReason::PositionOutsideBox;
                    out.message = "sample " + std::to_string(sequence.sample) + " position outside the box at joint " +
                                  std::to_string(sequence.joint + 1);
                    return out;
                case SequenceFailure::kNone:
                    break;
            }
        }

        for (size_t i = 0; i < window.samples.size(); ++i)
        {
            const auto& sample = window.samples[i];
            for (size_t j = 0; j < limit.dof; ++j)
            {
                if (exceedsBox(sample.velocity[j], limit.velocity_max[j]))
                {
                    out.reason = ReferenceRejectReason::VelocityOutsideBox;
                    out.message =
                        "sample " + std::to_string(i) + " velocity outside the box at joint " + std::to_string(j + 1);
                    return out;
                }
                if (exceedsBox(sample.acceleration[j], limit.acceleration_max[j]))
                {
                    out.reason = ReferenceRejectReason::AccelerationOutsideBox;
                    out.message = "sample " + std::to_string(i) + " acceleration outside the box at joint " +
                                  std::to_string(j + 1);
                    return out;
                }
                if (exceedsBox(sample.jerk[j], limit.jerk_max[j]))
                {
                    out.reason = ReferenceRejectReason::JerkOutsideBox;
                    out.message =
                        "sample " + std::to_string(i) + " jerk outside the box at joint " + std::to_string(j + 1);
                    return out;
                }
            }
        }

        // Taylor residuals. A constant-jerk step is exact; a jerk switch inside
        // the step leaves at most the bound below, so a legitimate sampled
        // profile passes and a decorative derivative column does not. The
        // last step may be shorter than dt (continuous sampling), so the step
        // length is taken per pair.
        for (size_t i = 0; i + 1 < window.samples.size(); ++i)
        {
            const auto& a = window.samples[i];
            const auto& b = window.samples[i + 1];
            const double step = b.time_s - a.time_s;
            if (!(step > 0.0) || !std::isfinite(step))
            {
                out.reason = ReferenceRejectReason::TimeInconsistent;
                out.message = "sample times are not strictly increasing at sample " + std::to_string(i + 1);
                return out;
            }
            const double step2 = step * step;
            const double step3 = step2 * step;
            for (size_t j = 0; j < limit.dof; ++j)
            {
                const double jm = limit.jerk_max[j];
                const double q_expected = a.position[j] + a.velocity[j] * step + 0.5 * a.acceleration[j] * step2;
                if (std::abs(b.position[j] - q_expected) > consistencyBound(jm, step3 / 6.0, config_))
                {
                    out.reason = ReferenceRejectReason::DerivativeInconsistent;
                    out.message = "position step " + std::to_string(i) + " does not follow its derivatives at joint " +
                                  std::to_string(j + 1);
                    return out;
                }
                const double v_expected = a.velocity[j] + a.acceleration[j] * step;
                if (std::abs(b.velocity[j] - v_expected) > consistencyBound(jm, step2 / 2.0, config_))
                {
                    out.reason = ReferenceRejectReason::DerivativeInconsistent;
                    out.message = "velocity step " + std::to_string(i) + " does not follow its acceleration at joint " +
                                  std::to_string(j + 1);
                    return out;
                }
                if (std::abs(b.acceleration[j] - a.acceleration[j]) > consistencyBound(jm, step, config_))
                {
                    out.reason = ReferenceRejectReason::DerivativeInconsistent;
                    out.message = "acceleration step " + std::to_string(i) + " exceeds the jerk bound at joint " +
                                  std::to_string(j + 1);
                    return out;
                }
            }
        }

        return out;
    }

    ReferenceValidation ReferenceValidator::validate(const NominalWindow& window, const robot_model::JointLimit& limit,
                                                     ReferenceValidatorState& state) const
    {
        ReferenceValidation out = validateWindow(window, limit);
        if (!out.ok())
        {
            return out;
        }
        if (!std::isfinite(window.source_time_s))
        {
            out.reason = ReferenceRejectReason::NonFiniteState;
            out.message = "source_time_s is not finite";
            return out;
        }
        if (state.has_last)
        {
            if (window.sequence <= state.last_sequence)
            {
                out.reason = ReferenceRejectReason::SequenceRegression;
                out.message = "sequence " + std::to_string(window.sequence) + " does not follow " +
                              std::to_string(state.last_sequence);
                return out;
            }
            if (!(window.source_time_s > state.last_source_time_s))
            {
                out.reason = ReferenceRejectReason::SourceTimeRegression;
                out.message = "source time does not follow the previous window";
                return out;
            }
        }

        state.has_last = true;
        state.last_sequence = window.sequence;
        state.last_source_time_s = window.source_time_s;
        return out;
    }

    NominalReferenceMailbox::NominalReferenceMailbox(robot_model::JointLimit limit, ReferenceValidator validator,
                                                     double expected_dt)
        : limit_(std::move(limit)), validator_(std::move(validator)), expected_dt_(expected_dt)
    {
    }

    ReferenceRejectReason NominalReferenceMailbox::submit(NominalWindow window)
    {
        std::lock_guard<std::mutex> lock(mutex_);
        ++diag_.submitted;

        // A producer that does not run on the same clock leaves the field at
        // zero; stamp it here so age and stale handling have a basis.
        if (!(window.source_time_s > 0.0) || !std::isfinite(window.source_time_s))
        {
            window.source_time_s = steadyNowSeconds();
        }

        ReferenceValidatorState state;
        state.has_last = has_last_;
        state.last_sequence = last_accepted_sequence_;
        state.last_source_time_s = last_accepted_source_time_s_;
        const ReferenceValidation validation = validator_.validate(window, limit_, state);
        if (!validation.ok())
        {
            ++diag_.rejected_by_reason[static_cast<size_t>(validation.reason)];
            return validation.reason;
        }
        if (expected_dt_ > 0.0 && std::abs(window.dt - expected_dt_) > 1e-12)
        {
            ++diag_.rejected_by_reason[static_cast<size_t>(ReferenceRejectReason::TimeInconsistent)];
            return ReferenceRejectReason::TimeInconsistent;
        }

        if (pending_ != nullptr)
        {
            ++diag_.dropped;
        }
        ++diag_.accepted;
        diag_.last_accepted_sequence = window.sequence;
        diag_.last_source_time_s = window.source_time_s;
        has_last_ = true;
        last_accepted_sequence_ = window.sequence;
        last_accepted_source_time_s_ = window.source_time_s;
        pending_ = std::make_shared<NominalWindow>(std::move(window));
        return ReferenceRejectReason::None;
    }

    bool NominalReferenceMailbox::drain(std::shared_ptr<const NominalWindow>* out)
    {
        std::lock_guard<std::mutex> lock(mutex_);
        if (pending_ == nullptr)
        {
            return false;
        }
        *out = std::move(pending_);
        pending_.reset();
        ++diag_.applied;
        return true;
    }

    NominalReferenceDiagnostics NominalReferenceMailbox::diagnostics() const
    {
        std::lock_guard<std::mutex> lock(mutex_);
        return diag_;
    }

}  // namespace microi_mpc::reference

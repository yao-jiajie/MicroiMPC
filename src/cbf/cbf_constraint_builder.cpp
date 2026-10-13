#include "microi_mpc/cbf/cbf_constraint_builder.h"

#include <algorithm>
#include <cmath>
#include <limits>
#include <utility>

namespace microi_mpc::cbf
{

    namespace
    {

        /// Below this the row carries no usable direction; CollisionQuery already
        /// filters on a larger threshold, this only guards the arithmetic.
        constexpr double kMinGradientNorm = 1e-9;

    }  // namespace

    CbfConstraintBuilder::CbfConstraintBuilder(CbfConfig config, robot_model::JointLimit limit)
        : config_(config), limit_(std::move(limit))
    {
        min_acceleration_ = limit_.acceleration_max[0];
        for (size_t j = 1; j < limit_.dof; ++j)
        {
            min_acceleration_ = std::min(min_acceleration_, limit_.acceleration_max[j]);
        }
    }

    double CbfConstraintBuilder::brakeAwareMargin(double h, const JointPosition &grad, double v_n) const
    {
        if (v_n <= 0.0 || (config_.safety.margin.brake_margin_knots == KnotSelection::kNone &&
                           config_.decay.margin.brake_margin_knots == KnotSelection::kNone))
        {
            return h;  // receding, or moving tangentially: nothing to charge
        }

        // Exact dual l1 projection of axis-wise acceleration box [-a_max, a_max]
        // onto the gradient direction: a_n = sum_j |grad_j| * a_max_j.
        double a_n = 0.0;
        for (size_t j = 0; j < limit_.dof; ++j)
        {
            a_n += std::abs(grad[j]) * limit_.acceleration_max[j];
        }
        const double braking = (a_n > kMinGradientNorm) ? (v_n * v_n) / (2.0 * a_n) : 0.0;
        return h - braking;
    }

    double CbfConstraintBuilder::brakeAwareMargin(double h, double grad_norm, double v_n) const
    {
        if (v_n <= 0.0 || (config_.safety.margin.brake_margin_knots == KnotSelection::kNone &&
                           config_.decay.margin.brake_margin_knots == KnotSelection::kNone))
        {
            return h;  // receding, or moving tangentially: nothing to charge
        }

        const double a_n = min_acceleration_ * grad_norm;
        const double braking = (a_n > kMinGradientNorm) ? (v_n * v_n) / (2.0 * a_n) : 0.0;
        return h - braking;
    }

    Result<int> CbfConstraintBuilder::finalize(const estimation::StateEstimator &estimator,
                                               std::vector<CbfRow> &rows) const
    {
        if (config_.max_rows < 0)
        {
            return Result<int>::failure(ErrorCode::kInvalidArgument, "CbfConfig::max_rows is negative");
        }

        const auto v_cmd = estimator.commandVelocity();

        size_t kept = 0;
        for (auto &row : rows)
        {
            if (!row.active)
            {
                continue;
            }

            row.raw_h = row.h;
            row.has_raw_h = true;
            row.raw_grad = row.grad;
            row.raw_external_h_dot_m_s = row.external_h_dot_m_s;

            double h_dot = config_.enable_external_motion ? row.external_h_dot_m_s : 0.0;
            for (size_t j = 0; j < limit_.dof; ++j)
            {
                h_dot += row.grad[j] * v_cmd[j];
            }
            const double grad_norm = std::sqrt(gradientNormSq(row));
            if (!std::isfinite(grad_norm) || grad_norm < kMinGradientNorm)
            {
                continue;
            }

            // Retain geometric and brake-adjusted linearization data so
            // Safety and Decay can select their margins independently.
            row.h = brakeAwareMargin(row.h, row.grad, -h_dot);
            row.linearization_step = 0;
            rows[kept++] = row;
        }
        rows.resize(kept);

        // Closest first, so truncation drops the rows with the most margin.
        std::sort(rows.begin(), rows.end(), [](const CbfRow &a, const CbfRow &b) { return a.h < b.h; });
        if (rows.size() > static_cast<size_t>(config_.max_rows))
        {
            rows.resize(static_cast<size_t>(config_.max_rows));
        }
        return Result<int>::success(static_cast<int>(rows.size()));
    }

}  // namespace microi_mpc::cbf

namespace microi_mpc::cbf
{

    namespace
    {
        // One soft-min row per link. Closest-first input is assumed; the offset
        // by the group minimum keeps the exponentials bounded even for deeply
        // negative (penetrating) h.
        std::vector<CbfRow> aggregateSoftMinImpl(const std::vector<CbfRow> &rows, double temperature_m)
        {
            std::vector<CbfRow> out;
            const double inv_t = 1.0 / temperature_m;
            size_t i = 0;
            while (i < rows.size())
            {
                const int link = rows[i].link_index;
                if (link < 0)
                {
                    out.push_back(rows[i]);
                    ++i;
                    continue;
                }
                size_t j = i + 1;
                while (j < rows.size() && rows[j].link_index == link)
                {
                    ++j;
                }

                // Never fold rows that oppose: two barriers pushing against
                // each other on the same link are a squeeze (the stall signal
                // hasOpposingActiveRows keys on); their blended gradient would
                // cancel and blind the barrier. Keep such groups raw.
                bool oppose = false;
                for (size_t k = i; k < j && !oppose; ++k)
                {
                    for (size_t l = k + 1; l < j; ++l)
                    {
                        if (rowsOppose(rows[k], rows[l]))
                        {
                            oppose = true;
                            break;
                        }
                    }
                }
                if (oppose)
                {
                    for (size_t k = i; k < j; ++k)
                    {
                        out.push_back(rows[k]);
                    }
                    i = j;
                    continue;
                }

                // One pass: the weights are w = exp(-(h - h_min) / T), with
                // h_min the closest row of the group (input is sorted). The
                // weighted gradient is divided by the weight sum afterwards, so
                // each exponential is evaluated exactly once. sum >= 1 by
                // construction; the guard catches non-finite h instead.
                const double h_min = rows[i].h;
                CbfRow agg;
                double sum = 0.0;
                bool has_raw = true;
                double raw_min = std::numeric_limits<double>::infinity();
                for (size_t k = i; k < j; ++k)
                {
                    has_raw = has_raw && rows[k].has_raw_h;
                    raw_min = std::min(raw_min, rows[k].raw_h);
                }
                double raw_sum = 0.0;
                for (size_t k = i; k < j; ++k)
                {
                    const double w = std::exp(-(rows[k].h - h_min) * inv_t);
                    sum += w;
                    if (has_raw)
                    {
                        const double raw_w = std::exp(-(rows[k].raw_h - raw_min) * inv_t);
                        raw_sum += raw_w;
                        agg.raw_external_h_dot_m_s += raw_w * rows[k].raw_external_h_dot_m_s;
                        for (size_t a = 0; a < agg.raw_grad.size(); ++a)
                        {
                            agg.raw_grad[a] += raw_w * rows[k].raw_grad[a];
                        }
                    }
                    agg.external_h_dot_m_s += w * rows[k].external_h_dot_m_s;
                    for (size_t a = 0; a < agg.grad.size(); ++a)
                    {
                        agg.grad[a] += w * rows[k].grad[a];
                    }
                }
                if (!(sum > 1.0) || !std::isfinite(sum))
                {
                    out.push_back(rows[i]);
                    i = j;
                    continue;
                }

                agg.h = h_min - temperature_m * std::log(sum);
                if (has_raw && raw_sum > 0.0 && std::isfinite(raw_sum))
                {
                    agg.raw_h = raw_min - temperature_m * std::log(raw_sum);
                    agg.has_raw_h = true;
                    agg.raw_external_h_dot_m_s /= raw_sum;
                    for (double &g : agg.raw_grad) g /= raw_sum;
                }
                agg.external_h_dot_m_s /= sum;
                for (size_t a = 0; a < agg.grad.size(); ++a)
                {
                    agg.grad[a] /= sum;
                }
                agg.link_index = link;
                agg.is_self_collision = rows[i].is_self_collision;
                agg.active = true;
                out.push_back(agg);
                i = j;
            }
            std::sort(out.begin(), out.end(), [](const CbfRow &a, const CbfRow &b) { return a.h < b.h; });
            return out;
        }
    }  // namespace

    std::vector<CbfRow> CbfConstraintBuilder::aggregateSoftMin(const std::vector<CbfRow> &rows, double temperature_m)
    {
        if (temperature_m <= 0.0 || rows.size() < 2)
        {
            return rows;
        }
        return aggregateSoftMinImpl(rows, temperature_m);
    }

}  // namespace microi_mpc::cbf

#include "microi_mpc/cbf/cbf_constraint_builder.h"

#include <algorithm>
#include <cmath>
#include <utility>

namespace microi_mpc::cbf
{

    namespace
    {

        constexpr size_t kNumAxes = constants::kNumArmAxes;
        /// Below this the row carries no usable direction; CollisionQuery already
        /// filters on a larger threshold, this only guards the arithmetic.
        constexpr double kMinGradientNorm = 1e-9;

    }  // namespace

    CbfConstraintBuilder::CbfConstraintBuilder(CbfConfig config, robot_model::JointLimit limit)
        : config_(config), limit_(std::move(limit))
    {
    }

    double CbfConstraintBuilder::brakeAwareMargin(double h, double grad_norm, double v_n) const
    {
        if (!config_.enable_brake_margin || v_n <= 0.0)
        {
            return h;  // receding, or moving tangentially: nothing to charge
        }

        // Worst-case deceleration available along grad h. Projecting the per-axis
        // acceleration limits onto the gradient direction with the smallest axis
        // limit is conservative and costs nothing; the exact value would need a
        // small LP and does not change the answer much.
        double a_min = limit_.acceleration_max[0];
        for (size_t j = 1; j < kNumAxes; ++j)
        {
            a_min = std::min(a_min, limit_.acceleration_max[j]);
        }
        const double a_n = a_min * grad_norm;
        const double braking = (a_n > kMinGradientNorm) ? (v_n * v_n) / (2.0 * a_n) : 0.0;
        return h - braking - v_n * config_.brake_delay_s;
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

            double grad_sq = 0.0;
            double h_dot = 0.0;  // grad h . qdot = rate of change of clearance
            for (size_t j = 0; j < kNumAxes; ++j)
            {
                grad_sq += row.grad[j] * row.grad[j];
                h_dot += row.grad[j] * v_cmd[j];
            }
            const double grad_norm = std::sqrt(grad_sq);
            if (!std::isfinite(grad_norm) || grad_norm < kMinGradientNorm)
            {
                continue;
            }

            // Clearance shrinks when h_dot < 0, so the closing speed is -h_dot.
            row.h = brakeAwareMargin(row.h, grad_norm, -h_dot);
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
        constexpr size_t kAxesSoftMin = constants::kNumArmAxes;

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
                        double dot = 0.0;
                        double nk = 0.0;
                        double nl = 0.0;
                        for (size_t a = 0; a < kAxesSoftMin; ++a)
                        {
                            dot += rows[k].grad[a] * rows[l].grad[a];
                            nk += rows[k].grad[a] * rows[k].grad[a];
                            nl += rows[l].grad[a] * rows[l].grad[a];
                        }
                        if (nk > 0.0 && nl > 0.0 && dot < -0.5 * std::sqrt(nk * nl))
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

                const double h_min = rows[i].h;  // closest in this group (sorted)
                double sum = 0.0;
                for (size_t k = i; k < j; ++k)
                {
                    sum += std::exp(-(rows[k].h - h_min) * inv_t);
                }
                if (!(sum > 1.0) || !std::isfinite(sum))
                {
                    out.push_back(rows[i]);
                    i = j;
                    continue;
                }

                CbfRow agg;
                agg.h = h_min - temperature_m * std::log(sum);
                double wsum = 0.0;
                for (size_t k = i; k < j; ++k)
                {
                    const double w = std::exp(-(rows[k].h - h_min) * inv_t);
                    wsum += w;
                    for (size_t a = 0; a < kAxesSoftMin; ++a)
                    {
                        agg.grad[a] += w * rows[k].grad[a];
                    }
                }
                for (size_t a = 0; a < kAxesSoftMin; ++a)
                {
                    agg.grad[a] /= wsum;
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

    std::vector<CbfRow> CbfConstraintBuilder::aggregateSoftMin(const std::vector<CbfRow> &rows,
                                                               double temperature_m)
    {
        if (temperature_m <= 0.0 || rows.size() < 2)
        {
            return rows;
        }
        return aggregateSoftMinImpl(rows, temperature_m);
    }

}  // namespace microi_mpc::cbf

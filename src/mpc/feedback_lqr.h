#pragma once
#include <Eigen/Dense>
#include <algorithm>
#include <cmath>
#include <vector>

namespace microi_mpc::mpc::detail
{
    // Only curvature is cached. A changed reference/free response supplies
    // fresh linear terms for the backward pass on every solve.
    template<int Dimension>
    class FixedLqrCurvature
    {
        using M = Eigen::Matrix<double,Dimension,Dimension>;
        using V = Eigen::Matrix<double,Dimension,1>;
        M a_;
        V b_;
        struct Stage
        {
            Eigen::Matrix<double,1,Dimension> cross, gain;
            double denominator = 0;
        };
        std::vector<Stage> stages_;
        std::vector<double> affine_;
        bool valid_ = false;

       public:
        template<class StateCost, class InputCost>
        void initialize(int count, const M& a, const V& b, StateCost state_cost, InputCost input_cost)
        {
            a_ = a; b_ = b;
            stages_.resize(count);
            affine_.resize(count);
            valid_ = false;
            M p = state_cost(count);
            for (int k = count - 1; k >= 0; --k)
            {
                auto& s = stages_[k];
                s.denominator = input_cost(k) + b.dot(p * b);
                if (!std::isfinite(s.denominator) || s.denominator <= 0) return;
                s.cross = b.transpose() * p * a;
                s.gain = -s.cross / s.denominator;
                p = (state_cost(k) + a.transpose() * p * a -
                     s.cross.transpose() * s.cross / s.denominator).eval();
                p = (.5 * (p + p.transpose())).eval();
            }
            valid_ = true;
        }

        template<class StateLinear, class InputLinear, class Publish>
        bool solve(StateLinear state_linear, InputLinear input_linear, Publish publish, bool& clipped,
                   bool bound_inputs=true)
        {
            if (!valid_) return false;
            const int count = int(stages_.size());
            V linear = state_linear(count);
            for (int k = count - 1; k >= 0; --k)
            {
                const auto& s = stages_[k];
                const double rhs = input_linear(k) + b_.dot(linear);
                affine_[k] = -rhs / s.denominator;
                linear = (state_linear(k) + a_.transpose() * linear -
                          s.cross.transpose() * (rhs / s.denominator)).eval();
            }
            V x = V::Zero();
            for (int k = 0; k < count; ++k)
            {
                const double raw = stages_[k].gain.dot(x) + affine_[k];
                if (!std::isfinite(raw)) return false;
                const double u = bound_inputs ? std::clamp(raw, -1.0, 1.0) : raw;
                clipped |= bound_inputs && std::abs(raw) > 1;
                publish(k, u);
                x = (a_ * x + b_ * u).eval();
            }
            return true;
        }
    };
    using FeedbackLqrCurvature = FixedLqrCurvature<4>;
    using JointLqrCurvature = FixedLqrCurvature<3>;
}

/*
 * microi_mpc - shared fixtures for the dual-arm scene / 12-axis tests
 */

#pragma once

#include <filesystem>
#include <initializer_list>
#include <string>

#include "microi_mpc/constants.h"
#include "microi_mpc/microi_mpc.h"
#include "microi_mpc/robot_model/jbt_c12a_limits.h"

namespace microi_mpc::test
{

    constexpr double kDt = 0.016;

    /// Repo asset, independent of the site file's (possibly external) root.
    inline std::string dualSceneDir()
    {
        const auto dual = std::filesystem::path(MICROI_MPC_SOURCE_DIR) / "assets" / "dual_demo";
        if (!std::filesystem::is_regular_file(dual / "config.json"))
        {
            return {};
        }
        return dual.string();
    }

    /// One arm's pose from the first six values (aggregate zero-pads the rest).
    inline JointPosition pose6(std::initializer_list<double> values)
    {
        JointPosition q{};
        size_t i = 0;
        for (double v : values)
        {
            q[i++] = v;
        }
        return q;
    }

    /// One 12-axis command vector, arm A then arm B.
    inline JointPosition concat(const JointPosition &a, const JointPosition &b)
    {
        JointPosition out{};
        for (size_t j = 0; j < robot_model::kC12aAxes; ++j)
        {
            out[j] = a[j];
            out[robot_model::kC12aAxes + j] = b[j];
        }
        return out;
    }

    inline JointPosition lerp(const JointPosition &a, const JointPosition &b, double s)
    {
        JointPosition out{};
        for (size_t j = 0; j < a.size(); ++j)
        {
            out[j] = a[j] + (b[j] - a[j]) * s;
        }
        return out;
    }

    /// Both arms folded, clear of each other.
    inline const JointPosition kHome = pose6({0.0, 0.6, -1.2, 0.0, 0.6, 0.0});

    /// CBF config shared by the dual-arm tests (self collisions off so the
    /// measured minimum is the arm-arm pair).
    inline MicroiMPCConfig cfgDualArm(bool cbf)
    {
        MicroiMPCConfig config;
        config.control_period = kDt;
        config.mpc.dt = kDt;
        config.mpc.horizon = 16;
        config.cbf.enabled = cbf;
        config.cbf.max_rows = 24;
        config.collision.activation_distance_m = 0.25;
        config.collision.safe_distance_m = 0.03;
        config.collision.include_self_collision = false;
        return config;
    }

}  // namespace microi_mpc::test

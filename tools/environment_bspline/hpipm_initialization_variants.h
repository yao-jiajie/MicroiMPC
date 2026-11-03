#pragma once

#include <stdexcept>
#include <string>
#include <utility>

namespace microi_mpc::experiment
{
    // Initial values and update steps only; no cost, bound or tolerance changes.
    inline std::pair<double, int> initializationVariant(const std::string& name)
    {
        if (name == "init_baseline") return {0, -1};
        if (name == "init_mu001") return {.01, -1};
        if (name == "init_mu01") return {.1, -1};
        if (name == "init_mu1") return {1, -1};
        if (name == "init_split") return {0, 1};
        if (name == "init_mu01_split") return {.1, 1};
        throw std::invalid_argument("unknown HPIPM initialization variant");
    }
}

#pragma once

#include <stdexcept>
#include <string>
#include <utility>

namespace microi_mpc::experiment
{
    // The private C12A model has seven rigid bodies indexed 0..6. Compact
    // spelling preserves the ordered body pair and fits libstdc++'s local
    // string buffer; canonical spelling stays the experiment default.
    inline std::string selfPairKey(int a, int b, bool compact)
    {
        if (a < 0 || b > 6 || a >= b) throw std::invalid_argument("invalid C12A self pair identity");
        if (compact)
        {
            char key[] = "self/0/0";
            key[5] = char('0' + a); key[7] = char('0' + b);
            return key;
        }
        char key[] = "self/link0/link0";
        key[9] = char('0' + a); key[15] = char('0' + b);
        return key;
    }

    inline std::string canonicalSelfPairKey(const std::string& key)
    {
        if (key.size() == 8 && key.compare(0, 5, "self/") == 0 && key[6] == '/' &&
            key[5] >= '0' && key[5] <= '6' && key[7] >= '0' && key[7] <= '6' && key[5] < key[7])
            return selfPairKey(key[5] - '0', key[7] - '0', false);
        return key;
    }
}

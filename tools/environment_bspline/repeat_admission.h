#pragma once

#include <array>
#include <cstdint>
#include <cstring>

namespace microi_mpc::experiment
{
    // Fingerprints only decide whether to store a freshly computed result.
    // Cache lookup must still compare the complete exact pose and revision.
    // Collisions can waste an insertion; they can never supply a cached value.
    class RepeatAdmission
    {
       public:
        void clear() { recent_.fill(0); }
        template<std::size_t N>
        bool admit(const std::array<double,N>& pose)
        {
            std::uint64_t hash = 1469598103934665603ULL;
            for (double q:pose)
            {
                const double normalized = q == 0 ? 0. : q;
                std::uint64_t bits;
                std::memcpy(&bits,&normalized,sizeof(bits));
                hash = (hash ^ bits)*1099511628211ULL;
            }
            hash ^= hash>>33;
            hash *= 0xff51afd7ed558ccdULL;
            hash ^= hash>>33;
            if (!hash) hash = 1;
            auto& slot = recent_[hash%recent_.size()];
            const bool repeated = slot == hash;
            slot = hash;
            return repeated;
        }
       private:
        std::array<std::uint64_t,256> recent_{};
    };
}

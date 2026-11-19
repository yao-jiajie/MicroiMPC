#pragma once

#include <chrono>
#include <cstddef>
#include <stdexcept>

namespace microi_mpc_comm
{
    // Two packets prefill the stream. Subsequent releases share the second
    // send's fixed epoch, so sleep/send/ACK overhead cannot accumulate in it.
    class PacketPacer
    {
    public:
        using Clock = std::chrono::steady_clock;

        explicit PacketPacer(Clock::duration period) : period_(period)
        {
            if (period <= Clock::duration::zero()) throw std::invalid_argument("invalid packet period");
        }

        void sent(std::size_t seq, Clock::time_point time)
        {
            if (seq == 1)
            {
                epoch_ = time;
                anchored_ = true;
            }
        }

        Clock::time_point release(std::size_t seq) const
        {
            if (!anchored_ || seq < 2) throw std::logic_error("packet prefill is incomplete");
            return epoch_ + period_ * static_cast<Clock::duration::rep>(seq - 1);
        }

        bool expired(std::size_t seq, Clock::time_point now) const
        {
            // Reject an entire missed slot instead of replaying old releases.
            return now >= release(seq) + period_;
        }

    private:
        Clock::duration period_;
        Clock::time_point epoch_{};
        bool anchored_ = false;
    };
}

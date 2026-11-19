#include "packet_pacer.h"

#include <iostream>
#include <stdexcept>

namespace
{
    void check(bool value, const char* message)
    {
        if (!value) throw std::runtime_error(message);
    }
}

int main()
{
    using namespace std::chrono;
    using Pacer = microi_mpc_comm::PacketPacer;
    try
    {
        for (int packet_ms : {10, 16})
        {
            const auto period = milliseconds(packet_ms);
            const auto origin = Pacer::Clock::time_point{} + seconds(1);
            Pacer pacer(period);
            pacer.sent(0, origin);
            const auto second = origin + microseconds(7647);
            pacer.sent(1, second);
            // Reproduce persistent late wakeups across a complete 2105-packet
            // reset. Unlike relative pacing, phase error must stay bounded.
            auto actual = second;
            for (std::size_t seq = 2; seq < 2105; ++seq)
            {
                const auto due = pacer.release(seq);
                check(due == second + period * (seq - 1), "release epoch drifted");
                actual = due + microseconds(80);
                check(!pacer.expired(seq, actual), "ordinary late wakeup was rejected");
                pacer.sent(seq, actual);
            }
            check(actual - (second + period * 2103) == microseconds(80), "wake delay accumulated");
            const auto due = pacer.release(2105);
            check(!pacer.expired(2105, due + period - nanoseconds(1)), "partial slot is expired");
            check(pacer.expired(2105, due + period), "missed slot could be replayed");
            check(pacer.expired(2105, due + period * 8), "long pause could trigger a catch-up burst");
        }
        std::cout << "fixed packet phase and missed-slot checks passed\n";
        return 0;
    }
    catch (const std::exception& error)
    {
        std::cerr << error.what() << '\n';
        return 1;
    }
}

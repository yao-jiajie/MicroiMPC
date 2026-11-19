#pragma once

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <optional>
#include <stdexcept>

namespace c12b_test
{
    // Open-loop engineering estimate, NOT cabinet occupancy telemetry. The
    // protocol must enqueue each ACKed sample once and consume at most 1.001
    // samples per host millisecond. Anchor before the first socket write so
    // any later playback start only makes this lower estimate conservative.
    class AckedQueueGuard
    {
    public:
        using Clock = std::chrono::steady_clock;
        static constexpr double kClockAllowanceS = .005;
        static constexpr double kConsumptionRate = 1.001;
        static constexpr double kSendAckReserveS = .025; // 20 ms ACK + 5 ms host allowance
        static constexpr std::size_t kMaximumSamples = 65536;
        static double availableWorkSeconds(double headroom_s)
        {
            if(!std::isfinite(headroom_s))return 0;
            const double remaining=std::min(.032,headroom_s-.003-.0005);
            return remaining>=.001?remaining:0;
        }
        struct Admission
        {
            double headroom_s = 0;
            double required_s = 0;
            bool admitted = false;
        };
        explicit AckedQueueGuard(double work_cap_s):cap_s_(work_cap_s)
        {
            if(!std::isfinite(cap_s_) || cap_s_ < .016 || cap_s_ > .080)
                throw std::runtime_error("invalid open-loop queued work cap");
        }
        void start(Clock::time_point before_first_write)
        {
            if(anchor_)throw std::runtime_error("queue clock must not be restarted");
            anchor_=before_first_write;
        }
        bool acknowledge(std::uint32_t seq, std::size_t samples, Clock::time_point now)
        {
            if(poisoned_ || !anchor_ || now < *anchor_ || (last_ack_ && now < *last_ack_) ||
               seq != next_seq_ || samples != 16 || acknowledged_samples_+samples > kMaximumSamples)
            {poisoned_=true;return false;}
            acknowledged_samples_+=samples;++next_seq_;last_ack_=now;return true;
        }
        void invalidate() { poisoned_=true; }
        double headroom(Clock::time_point now) const
        {
            if(poisoned_ || !anchor_ || !last_ack_ || now < *last_ack_)return -INFINITY;
            return .001*acknowledged_samples_ -
                kConsumptionRate*std::chrono::duration<double>(now-*anchor_).count()-kClockAllowanceS;
        }
        Admission admit(Clock::time_point now) const
        {
            const double h=headroom(now), required=cap_s_+kSendAckReserveS;
            return {h,required,std::isfinite(h) && h > required};
        }
        bool canSend(Clock::time_point now) const { return headroom(now)>kSendAckReserveS; }
        std::size_t acknowledgedSamples() const { return acknowledged_samples_; }
        double workCap() const { return cap_s_; }
    private:
        double cap_s_;
        bool poisoned_=false;
        std::optional<Clock::time_point> anchor_,last_ack_;
        std::size_t acknowledged_samples_=0;
        std::uint32_t next_seq_=0;
    };
}

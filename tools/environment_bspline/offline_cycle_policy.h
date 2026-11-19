#pragma once

#include <charconv>
#include <chrono>
#include <cstdint>
#include <fcntl.h>
#include <nlohmann/json.hpp>
#include <stdexcept>
#include <string_view>
#include <thread>
#include <unistd.h>

namespace microi_mpc::experiment
{
    struct OfflineCyclePolicy
    {
        bool deferred_audit = false;
        bool capture_scheduler = false;
        double period_s = 0;

        explicit OfflineCyclePolicy(const nlohmann::json& request)
        {
            const auto audit = request.value("original_audit_mode", std::string("interleaved"));
            if (audit != "interleaved" && audit != "deferred")
                throw std::invalid_argument("original_audit_mode must be interleaved or deferred; audit cannot be disabled");
            deferred_audit = audit == "deferred";
            capture_scheduler = request.value("capture_cycle_scheduler", false);
            period_s = request.value("offline_period_s", 0.0);
            if (period_s != 0 && period_s != .016)
                throw std::invalid_argument("offline_period_s must be zero or the original 16 ms control period");
            if (period_s != 0 && !deferred_audit)
                throw std::invalid_argument("paced offline cycles require deferred original geometry audit");
        }
    };

    class AbsoluteCycleRelease
    {
       public:
        using Clock = std::chrono::steady_clock;
        explicit AbsoluteCycleRelease(double period_s)
            : period_(std::chrono::duration_cast<Clock::duration>(std::chrono::duration<double>(period_s))) {}

        Clock::time_point wait()
        {
            if (!started_) { next_ = Clock::now(); started_ = true; }
            const auto release = next_;
            if (period_ != Clock::duration::zero()) std::this_thread::sleep_until(release);
            next_ += period_;
            return release;
        }
        Clock::time_point next() const { return next_; }

       private:
        Clock::duration period_{};
        Clock::time_point next_{};
        bool started_ = false;
    };

    // Calling-thread diagnostics only. Both proc reads are outside the measured
    // computeStep; unavailable counters remain explicitly unavailable.
    class CycleScheduleProbe
    {
       public:
        struct Sample { std::uint64_t runtime_ns = 0, runqueue_ns = 0, slices = 0; bool valid = false; };
        explicit CycleScheduleProbe(bool enabled)
            : fd_(enabled ? ::open("/proc/thread-self/schedstat", O_RDONLY | O_CLOEXEC) : -1) {}
        ~CycleScheduleProbe() { if (fd_ >= 0) ::close(fd_); }
        CycleScheduleProbe(const CycleScheduleProbe&) = delete;
        CycleScheduleProbe& operator=(const CycleScheduleProbe&) = delete;
        static Sample parse(std::string_view text)
        {
            Sample result;
            const char* at = text.data(); const char* end = at + text.size();
            for (auto* value : {&result.runtime_ns, &result.runqueue_ns, &result.slices})
            {
                while (at != end && (*at == ' ' || *at == '\t' || *at == '\n')) ++at;
                const auto parsed = std::from_chars(at, end, *value);
                if (parsed.ec != std::errc()) return {};
                at = parsed.ptr;
            }
            while (at != end && (*at == ' ' || *at == '\t' || *at == '\n')) ++at;
            result.valid = at == end;
            return result;
        }
        Sample read() const
        {
            if (fd_ < 0) return {};
            char buffer[160]; const auto count = ::pread(fd_, buffer, sizeof(buffer), 0);
            return count > 0 ? parse(std::string_view(buffer, static_cast<std::size_t>(count))) : Sample{};
        }
       private:
        int fd_ = -1;
    };
}

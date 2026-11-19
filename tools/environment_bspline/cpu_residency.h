#pragma once

#include <atomic>
#include <chrono>
#include <condition_variable>
#include <cmath>
#include <mutex>
#include <nlohmann/json.hpp>
#include <pthread.h>
#include <sched.h>
#include <stdexcept>
#include <thread>
#include <time.h>
#include <vector>

namespace microi_mpc::experiment
{
    // Own-process auxiliary load. It is accounted separately from controller
    // work, has an absolute lifetime, and cannot survive the sender process.
    class CpuResidency
    {
        using Clock = std::chrono::steady_clock;
        struct Worker { int cpu; double seconds = 0; unsigned long long checksum = 0; bool valid = false; };
        bool enabled_ = false, joined_ = false;
        std::atomic<bool> stop_{false}, expired_{false};
        std::vector<Worker> workers_;
        std::vector<std::thread> threads_;
        std::mutex mutex_;
        std::condition_variable ready_;
        std::size_t started_ = 0;
        bool failed_ = false;
        Clock::time_point began_{}, ended_{}, deadline_{};
        double limit_s_ = 0;
        int duty_percent_ = 100;
        std::atomic<bool>* cancel_ = nullptr;

        void join() noexcept
        {
            if (joined_) return;
            stop_.store(true, std::memory_order_relaxed);
            for (auto& thread : threads_) if (thread.joinable()) thread.join();
            ended_ = Clock::now();
            joined_ = true;
        }
       public:
        CpuResidency(bool enabled, const std::vector<int>& cpus, double maximum_seconds,
                     std::atomic<bool>* cancel = nullptr, int duty_percent = 100)
            : duty_percent_(duty_percent), cancel_(cancel)
        {
            if(duty_percent < 1 || duty_percent > 100)
                throw std::invalid_argument("CPU residency duty must be in 1..100 percent");
            if (!enabled) return;
            if (cpus.empty() || cpus.size() > 8 || !std::isfinite(maximum_seconds) ||
                maximum_seconds <= 0 || maximum_seconds > 660)
                throw std::invalid_argument("invalid bounded CPU residency configuration");
            cpu_set_t seen; CPU_ZERO(&seen);
            for (int cpu : cpus)
            {
                if (cpu < 0 || cpu >= CPU_SETSIZE || CPU_ISSET(cpu, &seen))
                    throw std::invalid_argument("invalid residency CPU map");
                CPU_SET(cpu, &seen);
                workers_.push_back({cpu});
            }
            enabled_ = true;
            limit_s_ = maximum_seconds;
            began_ = Clock::now();
            deadline_ = began_ + std::chrono::duration_cast<Clock::duration>(std::chrono::duration<double>(maximum_seconds));
            try
            {
                for (std::size_t lane = 0; lane < workers_.size(); ++lane)
                    threads_.emplace_back([&, lane] {
                        auto& worker = workers_[lane];
                        pthread_setname_np(pthread_self(), "mmpc_idle");
                        cpu_set_t mask; CPU_ZERO(&mask); CPU_SET(worker.cpu, &mask);
                        sched_param parameter{};
                        timespec first{}, last{};
                        const bool valid = sched_setaffinity(0, sizeof(mask), &mask) == 0 &&
                            sched_setscheduler(0, SCHED_IDLE, &parameter) == 0 && sched_getscheduler(0) == SCHED_IDLE &&
                            clock_gettime(CLOCK_THREAD_CPUTIME_ID, &first) == 0;
                        {
                            std::lock_guard<std::mutex> lock(mutex_);
                            failed_ |= !valid; ++started_;
                        }
                        ready_.notify_one();
                        if (!valid) return;
                        unsigned long long sum = lane + 1;
                        while (!stop_.load(std::memory_order_relaxed))
                        {
                            const auto period_begin = Clock::now();
                            const auto busy_end = period_begin + std::chrono::microseconds(10*duty_percent_);
                            do
                            {
                            for (int i = 0; i < 4096; ++i)
                                sum = sum * 6364136223846793005ULL + 1442695040888963407ULL;
                            std::atomic_signal_fence(std::memory_order_seq_cst);
                            // The default retains the continuous auxiliary
                            // load. A smaller duty only changes our own load;
                            // missed periods never cause catch-up spinning.
                            } while(duty_percent_ < 100 && !stop_.load(std::memory_order_relaxed) && Clock::now()<busy_end);
                            if (Clock::now() >= deadline_)
                            {
                                expired_.store(true);
                                if (cancel_) cancel_->store(true);
                                stop_.store(true);
                            }
                            if(duty_percent_ < 100 && !stop_.load(std::memory_order_relaxed))
                                std::this_thread::sleep_until(std::min(period_begin+std::chrono::milliseconds(1),deadline_));
                        }
                        worker.valid = clock_gettime(CLOCK_THREAD_CPUTIME_ID, &last) == 0;
                        worker.seconds = (last.tv_sec-first.tv_sec) + (last.tv_nsec-first.tv_nsec)*1e-9;
                        worker.checksum = sum;
                    });
                std::unique_lock<std::mutex> lock(mutex_);
                ready_.wait(lock, [&] { return started_ == workers_.size(); });
                if (failed_) throw std::runtime_error("cannot verify own SCHED_IDLE residency policy/affinity");
            }
            catch (...) { join(); throw; }
        }
        CpuResidency(const CpuResidency&) = delete;
        CpuResidency& operator=(const CpuResidency&) = delete;
        ~CpuResidency() { join(); }
        nlohmann::json finish()
        {
            join();
            if (!enabled_) return {{"enabled", false}, {"threads_joined", true}};
            auto rows = nlohmann::json::array();
            double total = 0;
            for (const auto& worker : workers_)
            {
                total += worker.seconds;
                rows.push_back({{"cpu", worker.cpu}, {"cpu_seconds", worker.seconds},
                                {"checksum", worker.checksum}, {"timing_valid", worker.valid}});
            }
            const double wall = std::chrono::duration<double>(ended_-began_).count();
            return {{"enabled", true}, {"policy", "SCHED_IDLE"}, {"threads_joined", true},
                {"duty_percent", duty_percent_}, {"period_us", duty_percent_ == 100 ? 0 : 1000},
                {"maximum_seconds", limit_s_}, {"expired", expired_.load()}, {"workers", rows},
                {"wall_seconds", wall}, {"total_cpu_seconds", total}, {"mean_additional_cores", total/wall},
                {"scope", "own auxiliary threads; additional CPU cost, separate from control-cycle work; stopped before offline audit"}};
        }
    };
}

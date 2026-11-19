#pragma once

#include <algorithm>
#include <atomic>
#include <condition_variable>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <exception>
#include <functional>
#include <mutex>
#include <stdexcept>
#include <thread>
#include <utility>
#include <vector>

namespace microi_mpc::experiment
{
    // Single-caller synchronous dispatch. A completed call owns no outstanding
    // batch callbacks; unadmitted workers may skip directly to a later epoch.
    class QueryBatchExecutor
    {
       public:
        struct Callbacks
        {
            std::function<void(int, std::size_t)> task;
            std::function<void(int, std::uint64_t)> enter, leave;
            std::function<void(int, std::thread::native_handle_type)> configure;
            // Startup hook also permits deterministic delayed-worker tests.
            std::function<void(int)> start;
        };
        struct Report
        {
            std::uint64_t epoch = 0;
            std::size_t admitted_workers = 0;
            bool spin_completed=false, parked=false;
        };
        QueryBatchExecutor(int workers, int chunk, bool dynamic, bool completion, Callbacks callbacks,
                           bool caller = false, int wait_spin_us = 0, int worker_spin_us = 0)
            : workers_(workers), chunk_(chunk), wait_spin_us_(wait_spin_us), worker_spin_us_(worker_spin_us),
              dynamic_(dynamic), completion_(completion),
              caller_(caller), callbacks_(std::move(callbacks))
        {
            if (workers < 1 || chunk < 1 || !callbacks_.task || (completion && !dynamic) ||
                (caller && (!dynamic || !completion)) || wait_spin_us<0 || wait_spin_us>2000 ||
                worker_spin_us<0 || worker_spin_us>5000)
                throw std::invalid_argument("invalid query executor configuration");
            try
            {
                for (int lane=0; lane<workers_-int(caller_); ++lane)
                {
                    threads_.emplace_back([this,lane] { worker(lane); });
                    if (callbacks_.configure) callbacks_.configure(lane,threads_.back().native_handle());
                }
            }
            catch (...) { stop(); throw; }
        }
        ~QueryBatchExecutor() { stop(); }
        QueryBatchExecutor(const QueryBatchExecutor&) = delete;
        QueryBatchExecutor& operator=(const QueryBatchExecutor&) = delete;
        void stop()
        {
            {
                std::lock_guard<std::mutex> lock(mutex_);
                stopping_ = true;
                stop_requested_.store(true,std::memory_order_release);
            }
            wake_.notify_all();
            for (auto& thread:threads_) if (thread.joinable()) thread.join();
        }
        Report run(std::size_t jobs)
        {
            std::unique_lock<std::mutex> lock(mutex_);
            if (open_ || stopping_) throw std::logic_error("query executor unavailable");
            if (!jobs) return {epoch_,0};
            size_ = jobs;
            next_.store(0,std::memory_order_relaxed);
            completed_ = active_ = arrived_ = admitted_ = 0;
            error_ = nullptr;
            open_ = true;
            ready_.store(false,std::memory_order_relaxed);
            ++epoch_;
            published_epoch_.store(epoch_,std::memory_order_release);
            // Reserve the caller's first block before waking the background
            // lanes. Total parallelism still equals workers_, not workers_+1.
            if (caller_)
            {
                const auto epoch = epoch_;
                const auto block = next_.fetch_add(chunk_,std::memory_order_relaxed);
                ++active_;
                ++admitted_;
                wake_.notify_all();
                lock.unlock();
                execute(workers_-1,epoch,jobs,block);
                lock.lock();
            }
            else
                wake_.notify_all();
            bool spin_completed=false;
            if(wait_spin_us_ && !ready_.load(std::memory_order_acquire))
            {
                lock.unlock();
                const auto end=std::chrono::steady_clock::now()+std::chrono::microseconds(wait_spin_us_);
                std::size_t iteration=0;
                while(!ready_.load(std::memory_order_acquire))
                {
#if defined(__x86_64__) || defined(__i386__)
                    __asm__ __volatile__("pause");
#else
                    std::atomic_signal_fence(std::memory_order_acq_rel);
#endif
                    if((++iteration&63)==0 && std::chrono::steady_clock::now()>=end)break;
                }
                spin_completed=ready_.load(std::memory_order_acquire);
                lock.lock();
            }
            const bool parked=!ready_.load(std::memory_order_acquire);
            done_.wait(lock,[&] { return completed_ == size_ && active_ == 0 &&
                                        (completion_ || arrived_ == std::size_t(workers_)); });
            open_ = false;
            const Report result{epoch_,admitted_,spin_completed,parked};
            auto error = error_;
            lock.unlock();
            if (error) std::rethrow_exception(error);
            return result;
        }

       private:
        int workers_,chunk_,wait_spin_us_,worker_spin_us_;
        bool dynamic_,completion_,caller_,stopping_ = false,open_ = false;
        Callbacks callbacks_;
        alignas(64) std::atomic<std::size_t> next_{0};
        alignas(64) std::atomic<bool> ready_{false};
        alignas(64) std::atomic<std::uint64_t> published_epoch_{0};
        std::atomic<bool> stop_requested_{false};
        alignas(64) std::mutex mutex_;
        std::condition_variable wake_,done_;
        std::vector<std::thread> threads_;
        std::uint64_t epoch_ = 0;
        std::size_t size_ = 0,completed_ = 0,active_ = 0,arrived_ = 0,admitted_ = 0;
        std::exception_ptr error_;
        void execute(int lane,std::uint64_t epoch,std::size_t size,std::size_t block)
        {
            std::size_t completed = 0;
            std::exception_ptr error;
            const auto invoke = [&](auto&& f)
            {
                try { f(); } catch (...) { if (!error) error = std::current_exception(); }
            };
            if (callbacks_.enter) invoke([&] { callbacks_.enter(lane,epoch); });
            for (;block<size;block=dynamic_ ? next_.fetch_add(chunk_,std::memory_order_relaxed)
                                             : block+workers_*chunk_)
                for (std::size_t i=block;i<std::min(size,block+chunk_);++i)
                {
                    invoke([&] { callbacks_.task(lane,i); });
                    ++completed;
                }
            if (callbacks_.leave) invoke([&] { callbacks_.leave(lane,epoch); });
            std::lock_guard<std::mutex> lock(mutex_);
            if (error && !error_) error_ = error;
            completed_ += completed;
            --active_;
            ++arrived_;
            if (completed_ == size_ && active_ == 0 &&
                (completion_ || arrived_ == std::size_t(workers_)))
            {
                ready_.store(true,std::memory_order_release);
                done_.notify_one();
            }
        }
        void worker(int lane)
        {
            if (callbacks_.start) callbacks_.start(lane);
            std::uint64_t observed = 0;
            for (;;)
            {
                // Retention only polls publication. Batch-buffer admission and
                // lifetime ownership still require the original mutex below.
                // Never spin before the first dispatch; stop interrupts a spin.
                if(worker_spin_us_ && observed &&
                   published_epoch_.load(std::memory_order_acquire)==observed)
                {
                    const auto end=std::chrono::steady_clock::now()+std::chrono::microseconds(worker_spin_us_);
                    std::size_t iteration=0;
                    while(published_epoch_.load(std::memory_order_acquire)==observed &&
                          !stop_requested_.load(std::memory_order_acquire))
                    {
#if defined(__x86_64__) || defined(__i386__)
                        __asm__ __volatile__("pause");
#else
                        std::atomic_signal_fence(std::memory_order_acq_rel);
#endif
                        if((++iteration&63)==0 && std::chrono::steady_clock::now()>=end)break;
                    }
                }
                std::unique_lock<std::mutex> lock(mutex_);
                wake_.wait(lock,[&] { return stopping_ || epoch_ != observed; });
                if (stopping_) return;
                observed = epoch_;
                // Admission and final publication share this mutex. Workers
                // missing an epoch cannot read that epoch's caller buffers.
                if (!open_) continue;
                const auto size = size_;
                auto block = dynamic_ ? next_.fetch_add(chunk_,std::memory_order_relaxed)
                                      : std::size_t(lane)*chunk_;
                if (completion_ && block >= size) continue;
                ++active_;
                ++admitted_;
                lock.unlock();
                execute(lane,observed,size,block);
            }
        }
    };
}  // namespace microi_mpc::experiment

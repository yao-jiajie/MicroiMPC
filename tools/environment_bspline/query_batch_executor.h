#pragma once

#include <algorithm>
#include <atomic>
#include <condition_variable>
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
        };
        QueryBatchExecutor(int workers, int chunk, bool dynamic, bool completion, Callbacks callbacks,
                           bool caller = false)
            : workers_(workers), chunk_(chunk), dynamic_(dynamic), completion_(completion),
              caller_(caller), callbacks_(std::move(callbacks))
        {
            if (workers < 1 || chunk < 1 || !callbacks_.task || (completion && !dynamic) ||
                (caller && (!dynamic || !completion)))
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
            { std::lock_guard<std::mutex> lock(mutex_); stopping_ = true; }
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
            ++epoch_;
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
            done_.wait(lock,[&] { return completed_ == size_ && active_ == 0 &&
                                        (completion_ || arrived_ == std::size_t(workers_)); });
            open_ = false;
            const Report result{epoch_,admitted_};
            auto error = error_;
            lock.unlock();
            if (error) std::rethrow_exception(error);
            return result;
        }

       private:
        int workers_,chunk_;
        bool dynamic_,completion_,caller_,stopping_ = false,open_ = false;
        Callbacks callbacks_;
        alignas(64) std::atomic<std::size_t> next_{0};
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
                (completion_ || arrived_ == std::size_t(workers_))) done_.notify_one();
        }
        void worker(int lane)
        {
            if (callbacks_.start) callbacks_.start(lane);
            std::uint64_t observed = 0;
            for (;;)
            {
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
